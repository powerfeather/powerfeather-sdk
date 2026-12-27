"""Boot a merged ESP32-S3 test image in esp-emu and validate its UART and GPIO trace."""

import argparse
import json
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
# Keep the guest assertion selector independent of the modem's fault inputs.
CASES = {
    "normal": "Wing",
    "bypass": "bypass",
    "no_sim": "rejected connection",
    "denied": "rejected connection",
    "no_carrier": "rejected connection",
    "hang_shutdown": "shutdown timeout",
    "retained_ppp": "retained data safe",
    "miswired": "missing UART",
    "searching": "registration timeout",
    "late_connect": "late CONNECT isolated",
}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def board_for(case, part):
    board = json.loads((HERE / "board.json").read_text())
    wing = board["parts"]["wing"]
    wing["module"] = str(part.resolve())
    pins = wing["pins"]
    selection = list(CASES).index(case)
    for bit, pin in enumerate((15, 16, 17, 21)):
        if selection & (1 << bit):
            pins[f"TEST_{bit}"] = pin
    if case == "bypass":
        pins["PROBE_CLK"] = pins.pop("CLK")
    elif case == "miswired":
        pins["TX"] = 41
    elif case in {"no_sim", "denied", "no_carrier", "hang_shutdown", "searching", "late_connect"}:
        pins[case.upper()] = 0
    return board, selection


def check_trace(case, trace, framework):
    zephyr = framework == "zephyr"
    key = False
    clock_data, widths = [], []
    key_rise = status_fall = None
    dial_ms = connect_ms = None
    dial = b"ATD*99***1#\r" if zephyr else b"ATD*99#\r"
    tx, rx = bytearray(), bytearray()
    for row in trace.splitlines():
        event = json.loads(row)
        msg = event["msg"]
        ms = event["t_ns"] / 1_000_000
        if "UartTx" in msg:
            require(msg["UartTx"]["port"] == 1, "unexpected UART")
            tx.extend(msg["UartTx"]["data"])
            if case == "late_connect" and dial_ms is None and dial in tx:
                dial_ms = ms
        if "UartRx" in msg:
            rx.extend(msg["UartRx"]["data"])
            if case == "late_connect" and connect_ms is None and b"CONNECT\r\n" in rx:
                connect_ms = ms
        driven = msg.get("GpioDrive", {})
        if driven.get("pin") == 2 and not driven["level"]:
            status_fall = ms
        gpio = msg.get("GpioLevel", {})
        if gpio.get("pin") == 18:
            key = gpio["level"]
            if key:
                require(ms >= 350, "D10 asserted during latch reset")
                key_rise = ms
            elif key_rise is not None:
                widths.append(ms - key_rise)
                key_rise = None
        if gpio.get("pin") == 45 and gpio["level"]:
            clock_data.append(key)
            if not key:
                require(b"NORMAL POWER DOWN" in rx, "cut VBAT before confirmation")
                require(status_fall is not None and ms - status_fall >= 2000,
                        "cut VBAT before the shutdown guard interval")

    expected = [] if case == "bypass" else [True]
    if case == "normal":
        expected.append(False)
    require(clock_data == expected, f"unexpected latch samples {clock_data}")
    require(not key and len(widths) == (1 if case == "bypass" else 2),
            f"unexpected key pulses {widths}")
    require(1000 <= widths[-1] < 1200, f"unsafe PWRKEY width {widths[-1]} ms")
    if case != "bypass":
        require(widths[0] < 1000, "boost selection held PWRKEY too long")
    dials = {"normal": 1 if zephyr else 2, "no_carrier": 1,
             "retained_ppp": 1, "late_connect": 1}.get(case, 0)
    require(tx.count(dial) == dials, f"unexpected number of dial attempts ({tx.count(dial)})")
    if case == "late_connect":
        require(dial_ms is not None and connect_ms is not None and connect_ms - dial_ms >= 4400,
                "expected a CONNECT arriving after dial timeout")
        require(b"AT+CGMM" not in tx.split(dial)[1], "reused the abandoned terminal")
    if case == "searching":
        require(tx.count(b"AT+CEREG?") >= 3, "missing registration polls")
    if case in {"no_sim", "denied", "searching"}:
        require(b"AT+CGDCONT=" not in tx, "configured a PDP context without admission")
    if case in {"normal", "bypass", "hang_shutdown"}:
        require(tx.count(b"AT+CPOWD=1\r") == 1, "expected one normal shutdown request")
    else:
        require(b"AT+CPOWD" not in tx, "unexpected modem shutdown")
    if case == "normal":
        if zephyr:
            require(b"AT+CMUX=0,0,5,127\r" in tx, "missing CMUX setup")
        else:
            require(rx.count(b"NO CARRIER") == 2, "missing PPP hangup")
        require(b"AT+CMGS=10" in tx and b"AT+CGNSINF" in tx, "missing SMS or GNSS")
        if framework == "idf":
            require(tx.count(b"AT+CMGS=10\r000100\x1b") == 1, "partial SMS was not cancelled")
            require(tx.count(b"AT+CMGS=10\r0001000281240000029B32\x1a") == 1,
                    "expected exactly one SMS submission")
        require(tx.find(b"AT+CPSMS=1") > tx.find(b"AT+CPSMS=0") >= 0, "missing PSM transition")
        # Zephyr can send the trailing CR in a separate CMUX frame on DLCI 3.
        require(tx.count(b"AT+CEDRXRDP") == 2, "missing eDRX network decisions")
        require(b"AT+SGPIO=0,4,1,1" not in tx, "enabled antenna bias without permission")
        require(tx.count(b"AT+SGPIO=0,4,1,0") == 2, "missing passive antenna bias cleanup")


def run(args, case):
    directory = args.output / case
    directory.mkdir(parents=True, exist_ok=True)
    board, selection = board_for(case, args.part)
    config = directory / "board.json"
    config.write_text(json.dumps(board, indent=2))
    trace = directory / "trace.jsonl"
    log = directory / "console.log"
    command = [
        "esp-emu", "--chip", "esp32s3", "--net", "user,net=10.0.2.0/24",
        "--firmware", str(args.image), "--cosim-board", str(config),
        "--cosim-log", str(trace), "--timeout", "120s", "--exit-on", "END Wing",
    ]
    with log.open("wb") as stream:
        result = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT, timeout=150)
    output = log.read_text(errors="replace")
    lines = output.splitlines()
    require(result.returncode == 0 and "END Wing" in lines and "FAIL " not in output,
            f"guest failed or timed out\n{output[-900:]}")
    require(f"Wing scenario {selection}" in lines, "guest read the wrong jumpers")
    require(f"PASS {CASES[case]}" in lines, "guest missed the expected result")
    zephyr = args.framework == "zephyr"
    if case == "normal" and zephyr:
        for marker in ["CMUX", "GNSS", "SMS", "power settings", "PPP", "DNS and UDP", "sleep and wake"]:
            require(f"PASS {marker}" in lines, f"missing {marker} check")
    elif case == "normal":
        for marker in ["cold start", "retained start", "GNSS and RI", "SMS", "power settings",
                       "PPP", "DNS and UDP", "disconnect", "reconnect"]:
            require(f"PASS {marker}" in lines, f"missing {marker} check")
        if args.framework == "idf":
            require("PASS interrupted SMS" in lines, "missing short write test")
            require("PASS HTTPS" in lines, "HTTPS request did not complete")
    if case == "retained_ppp":
        require("PASS data before reset" in lines, "reset without a data session")
    check_trace(case, trace.read_text(), args.framework)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("framework", choices=["idf", "arduino", "zephyr"])
    parser.add_argument("image", type=Path)
    parser.add_argument("part", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--case", choices=CASES, action="append")
    args = parser.parse_args()
    failed = []
    for case in args.case or CASES:
        try:
            run(args, case)
            print(f"PASS {args.framework}/{case}", flush=True)
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
            print(f"FAIL {args.framework}/{case} in {args.output / case}\n{error}", flush=True)
            failed.append(case)
    if failed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
