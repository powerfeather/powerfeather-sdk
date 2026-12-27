"""Boot a merged ESP32-S3 test image in esp-emu and validate its UART and GPIO trace."""

import argparse
from ipaddress import IPv4Address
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
    "dual": "two Wings",
    "dual_hung": "two Wings",
    "dual_transfer": "two Wings",
}
DUAL = {"dual", "dual_hung", "dual_transfer"}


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
    elif case in DUAL:
        aux = {
            "TX": 13, "RX": 12, "PWRKEY": 5, "CLK": 6, "DTR": 7,
            "STATUS": 11, "RI": 14, "CTS": 10, "EN_3V3": 4, "AUXILIARY": 0,
        }
        if case == "dual_hung":
            aux["HANG_SHUTDOWN"] = 0
        board["parts"]["aux"] = {"module": wing["module"], "pins": aux}
    elif case in {"no_sim", "denied", "no_carrier", "hang_shutdown", "searching", "late_connect"}:
        pins[case.upper()] = 0
    return board, selection


def echo_packets(tx, times, zephyr):
    if zephyr:
        # Reassemble the PPP channel. A payload can span several basic-mode
        # UIH frames, and 0xf9 is legal inside a frame's information field.
        stream, stamps = bytearray(), []
        pos = tx.find(b"\xf9")
        while pos >= 0 and pos + 6 <= len(tx):
            if tx[pos + 1] == 0xf9:
                pos += 1
                continue
            end = pos + 5 + (tx[pos + 3] >> 1)
            require(tx[pos + 3] & 1 and end < len(tx) and tx[end] == 0xf9, "invalid CMUX frame")
            if tx[pos + 1:pos + 3] == b"\x0b\xef":  # DLCI 2, UIH
                stream.extend(tx[pos + 4:end - 1])
                stamps.extend(times[pos + 4:end - 1])
            # A new owner can open another CMUX session after raw AT.
            pos = tx.find(b"\xf9", end + 1)
        tx, times = stream, stamps

    frame = bytearray()
    escaped = False
    for byte, ms in zip(tx, times):
        if byte == 0x7e:
            if frame.startswith(b"\xff\x03\x00\x21"):
                ip = frame[4:-2]  # Exclude PPP address, control, protocol and FCS.
                if len(ip) >= 28 and ip[9] == 17:
                    udp = ip[(ip[0] & 15) * 4:]
                    if udp[2:4] == b"\x00\x07":
                        yield ms, bytes(ip[12:20]), bytes(udp[8:])
            frame.clear()
            escaped = False
        elif escaped:
            frame.append(byte ^ 0x20)
            escaped = False
        elif byte == 0x7d:
            escaped = True
        else:
            frame.append(byte)


def check_trace(case, trace, framework, part="wing"):
    zephyr = framework == "zephyr"
    second = part == "aux"
    uart, key_pin, clock_pin, status_pin = (0, 5, 6, 11) if second else (1, 18, 45, 2)
    confirmed = case == "normal" or (case in DUAL and not (second and case == "dual_hung"))
    key = False
    clock_data, widths = [], []
    key_rise = status_rise = status_fall = None
    sim_ms = dial_ms = connect_ms = None
    aux_asleep = primary_probed = False
    dial = b"ATD*99***1#\r" if zephyr else b"ATD*99#\r"
    times, packet_ms, shutdown_ms = [], [], None
    tx, rx = bytearray(), bytearray()
    for row in trace.splitlines():
        event = json.loads(row)
        msg = event["msg"]
        ms = event["t_ns"] / 1_000_000
        if ("UartTx" in msg or "UartRx" in msg) and event["part"] != part:
            continue
        if "UartTx" in msg:
            require(msg["UartTx"]["port"] == uart, f"unexpected UART on {part}")
            before = len(tx)
            tx.extend(msg["UartTx"]["data"])
            if case in DUAL:
                times.extend([ms] * len(msg["UartTx"]["data"]))
                if not second and aux_asleep and tx.find(b"AT+CGMR", max(0, before - 6)) >= 0:
                    primary_probed = True
                if shutdown_ms is None and b"AT+CPOWD=1\r" in tx:
                    shutdown_ms = ms
            if case == "dual_transfer" and sim_ms is None and b"AT+CPIN?" in tx:
                sim_ms = ms
            if case in {"dual_transfer", "late_connect"} and dial_ms is None and dial in tx:
                dial_ms = ms
        if "UartRx" in msg:
            rx.extend(msg["UartRx"]["data"])
            if case == "late_connect" and connect_ms is None and b"CONNECT\r\n" in rx:
                connect_ms = ms
        driven = msg.get("GpioDrive", {})
        if driven.get("pin") == status_pin:
            require(event["part"] == part, f"incorrect STATUS driver on {part}")
            if driven["level"]:
                status_rise, status_fall = ms, None
            elif status_rise is not None:
                status_fall = ms
        gpio = msg.get("GpioLevel", {})
        if gpio.get("pin") == 7:
            aux_asleep = gpio["level"]
        if gpio.get("pin") == key_pin:
            key = gpio["level"]
            if key:
                require(ms >= 350, f"{part} key asserted during latch reset")
                key_rise = ms
            elif key_rise is not None:
                widths.append(ms - key_rise)
                key_rise = None
        if gpio.get("pin") == clock_pin and gpio["level"]:
            clock_data.append(key)
            if not key:
                require(b"NORMAL POWER DOWN" in rx, "cut VBAT before confirmation")
                require(status_fall is not None and ms - status_fall >= 2000,
                        "cut VBAT before the shutdown guard interval")

    expected = [] if case == "bypass" else [True]
    if confirmed:
        expected.append(False)
    require(clock_data == expected, f"unexpected latch samples {clock_data}")
    require(not key and len(widths) == (1 if case == "bypass" else 2),
            f"unexpected key pulses {widths}")
    require(1000 <= widths[-1] < 1200, f"unsafe PWRKEY width {widths[-1]} ms")
    if case != "bypass":
        require(widths[0] < 1000, "boost selection held PWRKEY too long")
    dials = {"normal": 1 if zephyr else 2, "no_carrier": 1, "dual": 1, "dual_hung": 1,
             "dual_transfer": 2 if second else 1,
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
    if case in DUAL:
        if not second:
            require(primary_probed, "missing primary command with auxiliary DTR high")
        apn, other_apn = (b"aux.apn", b"test.apn") if second else (b"test.apn", b"aux.apn")
        label = b"pf-auxiliary" if second else b"pf-primary"
        prefix = "198.51.100" if second else "192.0.2"
        endpoints = IPv4Address(prefix + ".2").packed + IPv4Address(prefix + ".1").packed
        for ms, addresses, payload in echo_packets(tx, times, zephyr):
            require(addresses == endpoints and payload == label, f"misrouted UDP on {part}")
            packet_ms.append(ms)
        expected_packets = {"dual": (1, 2), "dual_hung": (3, 1), "dual_transfer": (3, 2)}[case][second]
        require(apn in tx and other_apn not in tx, f"incorrect APN on {part}")
        require(len(packet_ms) == expected_packets, f"unexpected UDP count on {part}: {packet_ms}")
        require((b"NORMAL POWER DOWN" in rx) == confirmed, f"shutdown mismatch on {part}")
        require((status_fall is not None) == confirmed, f"STATUS mismatch on {part}")
    if case in {"normal", "bypass", "hang_shutdown"} | DUAL:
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
    return packet_ms, shutdown_ms, sim_ms, dial_ms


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
    if case in DUAL or args.framework == "zephyr":
        command.extend(["--console", "usb-jtag"])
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
    wire = trace.read_text()
    primary, primary_stop, sim, dial = check_trace(case, wire, args.framework)
    if case in DUAL:
        for marker in ["independent UARTs", "simultaneous PPP", "surviving PPP"]:
            require(f"PASS {marker}" in output, f"missing {marker} check")
        auxiliary, auxiliary_stop, aux_sim, aux_dial = check_trace(case, wire, args.framework, "aux")
        if case == "dual":
            require(auxiliary[0] < primary_stop < auxiliary[1], "missing auxiliary traffic after shutdown")
        elif case == "dual_transfer":
            require("PASS owner transfer" in lines, "missing transfer check")
            require(sim is not None and aux_sim is not None and max(sim, aux_sim) < min(dial, aux_dial),
                    "connections did not overlap during registration")
            require(auxiliary[0] < primary[1] < auxiliary[1] < auxiliary_stop < primary[2],
                    "missing traffic during or after owner transfer")
        else:
            require("PASS concurrent access" in lines, "missing parallel task check")
            require(primary[0] < auxiliary_stop < primary[1] < primary[2],
                    "missing primary traffic during stalled shutdown")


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
