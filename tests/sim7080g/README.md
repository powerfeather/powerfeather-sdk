# Virtual SIM7080G Wing

Build real ESP32-S3 test firmware and boot it against a simulated Wing in
[esp-emu 1.6.0](https://github.com/espressif/esp-emulator/releases/tag/v1.6.0).
The [WebAssembly part](wing/src) runs inside the emulator. It has its own
power latch, UART, command interpreter, basic CMUX and IPv4 PPP peer.
It retains state across host resets. Keep these test images off physical
boards. They drive GPIOs, send a synthetic SMS and delete a test record.

Use dedicated development environments with their own home, toolchains
and caches. Commands below start at the SDK root. Use a fresh working
directory for each toolchain version. The ESP-IDF component manager also
writes ignored files beneath the test application.

```sh
sdk="$PWD"
work="$sdk/.dev/tmp/sim7080g"
mkdir -p "$work"
```

## Fast tests

The C++ tests need CMake and a C++11 compiler. They exercise the driver
through a fake port, feed partial AT responses byte by byte and check SMS
encoding and decoding. The timer tests cover exact PSM requests and
radio-specific eDRX encoding and readback. GCC and Clang builds disable
exceptions and RTTI.

```sh
cmake -S tests/sim7080g -B "$work/host" \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer -no-pie"
cmake --build "$work/host" --parallel 3
ctest --test-dir "$work/host" --output-on-failure
```

For the independent Zephyr cellular lifecycle test, follow the
[native_sim instructions](../../zephyr/README.md#native-simulation).

## Build the virtual Wing

Use Rust with the `wasm32-unknown-unknown` target. Cargo pins the
`esp-part` dependency to the emulator release. Put `esp-emu` on PATH.

```sh
export CARGO_TARGET_DIR="$work/target"
manifest=tests/sim7080g/wing/Cargo.toml
cargo test --locked --manifest-path "$manifest"
cargo build --locked --release --target wasm32-unknown-unknown \
  --manifest-path "$manifest"
part="$CARGO_TARGET_DIR/wasm32-unknown-unknown/release/sim7080g_wing.wasm"
```

## Run one or more firmware suites

Each suite takes a single flash image and the same WebAssembly part.
The runner generates a board definition for each scenario. Add one or
more `--case` arguments to select individual cases. For each case the
output directory contains `board.json`, `console.log` and `trace.jsonl`.
A nonzero exit indicates a build-independent test failure or timeout.

### ESP-IDF

Use an exported ESP-IDF 5.2 or 5.5 environment with the ESP32-S3 toolchain,
Ninja and Component Manager. The [test manifest](esp_idf/main/idf_component.yml)
uses the local SDK with `esp_modem` 2.1. The test targets PowerFeather V2.
Merge the image using the offsets in the generated flash arguments.

```sh
export IDF_TARGET=esp32s3
idf.py -C tests/sim7080g/esp_idf -B "$work/idf" \
  -DSDKCONFIG="$work/idf/sdkconfig" reconfigure
ninja -C "$work/idf" -j4
(
  cd "$work/idf"
  esptool.py --chip esp32s3 merge_bin -o merged.bin @flash_args
)
python3 tests/sim7080g/run.py idf \
  "$work/idf/merged.bin" "$part" "$work/idf_runs"
```

### Arduino-ESP32

Use Arduino CLI with Espressif's ESP32 platform 3.3.13 or 4.0.0 installed.
The [emulator sketch](../../extras/sim7080g/WingTest) shares its assertions
with ESP-IDF. The default board revision is V1.

```sh
arduino-cli compile --jobs 3 \
  --fqbn esp32:esp32:esp32s3_powerfeather \
  --library "$sdk" --build-path "$work/arduino" \
  extras/sim7080g/WingTest
python3 tests/sim7080g/run.py arduino \
  "$work/arduino/WingTest.ino.merged.bin" "$part" "$work/arduino_runs"
```

### Zephyr

Use a Zephyr 4.5.1 west workspace with `hal_espressif`, `hal_xtensa`,
esptool and the Zephyr SDK ESP32-S3 Xtensa toolchain. The
[test application](../zephyr/esp32s3) selects the Wing shield. Its
ESP32-S3 base target supplies the simulated SoC. Logs use USB Serial/JTAG.
Use this target only for the emulator fixture.

```sh
(
  cd "$ZEPHYR_BASE"
  ZEPHYR_TOOLCHAIN_VARIANT=zephyr west build \
    -b esp32s3_devkitc/esp32s3/procpu -d "$work/zephyr_s3" \
    "$sdk/tests/zephyr/esp32s3" --build-opt=-j4
)
python3 tests/sim7080g/run.py zephyr \
  "$work/zephyr_s3/zephyr/zephyr.bin" "$part" "$work/zephyr_runs"
```

Zephyr Simple Boot generates an image without an appended SHA-256 digest.
The emulator prints `SHA-256 comparison failed` before Zephyr starts. The
same message appeared with Zephyr's unmodified Hello World sample on this
target. The image checksum reported by esptool was valid. The runner keeps
the boot log and checks guest assertions and wire traffic. It does not
test secure boot or validate a digest.

## What the runner checks

| Case | Expected behavior |
|---|---|
| `normal` | Cold start, identification during startup indications, SMS, GNSS, power requests and grants, PPP, DNS, binary UDP, sleep, wake and confirmed shutdown |
| `bypass` | Power key and confirmed shutdown with no boost clock edge |
| `no_sim` | Diagnostics succeed without a SIM. No context setup or dial |
| `denied` | Registration denial stops the connection before a dial |
| `no_carrier` | The peer rejects data admission. No retry or power cycle |
| `hang_shutdown` | A plain OK gives no shutdown confirmation. Boost stays latched |
| `retained_ppp` | Host reset after IP traffic. The modem retains the data session. A failed probe leaves the power controls alone |
| `miswired` | UART data goes to the wrong host pin. No second key pulse |
| `searching` | Registration polling reaches its deadline. Command access remains available |
| `late_connect` | CONNECT arrives 4.5 seconds after a dial with a shorter deadline. The abandoned session rejects further commands |
| `dual` | Independent UARTs, two simultaneous PPP links, normal primary shutdown and continuing auxiliary traffic |
| `dual_hung` | Second Wing stalls on shutdown. A separate task checks the busy lock and sends on the first Wing during the stall. The first link also works after the timeout |
| `dual_transfer` | Two tasks connect in parallel. A new owner attaches to the still-powered auxiliary Wing and redials while the primary stays online |

The primary Wing uses host TX GPIO44 and RX GPIO42. [board.json](board.json) names
the UART lines from the modem's perspective. The firmware reads the expected
scenario on GPIO15, GPIO16, GPIO17 and GPIO21. Fault inputs in the part
operate independently of those test jumpers. The runner checks PWRKEY width,
latch data at each clock edge, dial count, the power-down indication, STATUS
and the guard interval before releasing boost.

### Two Wings

The [shared firmware checks](../../extras/sim7080g/WingTest/TwoWings.h)
run against two separate instances of the same WebAssembly part.
Both share the virtual header 3V3 enable on GPIO4. Their identity,
power state, UART and network are independent. The emulator routes
external parts to UART0 and UART1, so dual cases move console output to
USB Serial/JTAG. These pins describe an emulator fixture only.

| Wing | MCU UART, TX, RX | Key, clock, DTR, STATUS, RI | APN | Local and peer IPv4 |
|---|---|---|---|---|
| Primary | 1, 44, 42 | 18, 45, 3, 2, 8 | `test.apn` | `192.0.2.2` and `192.0.2.1` |
| Auxiliary | 0, 12, 13 | 5, 6, 7, 11, 14 | `aux.apn` | `198.51.100.2` and `198.51.100.1` |

All three tests check that a second owner fails and that one UART can carry
commands while the other's DTR is high. The guest binds UDP sockets to
the two different interface indices. The runner checks each part's dial
count, power signals and actual PPP traffic, including packets split
across CMUX frames. It verifies the source and destination addresses,
payload and timing relative to the other Wing's power-down request.
The surviving interface must keep its original index without redialing.
For a handoff, both SIM queries must precede the first dial. Only the
auxiliary port may dial twice. Neither Wing may receive another power-key
pulse when the new instance attaches.

To run only those cases against the ESP-IDF image, use the same build
and part paths as above.

```sh
python3 tests/sim7080g/run.py idf \
  "$work/idf/merged.bin" "$part" "$work/idf_runs" \
  --case dual --case dual_hung --case dual_transfer
```

### Network and coverage limits

The primary peer assigns the guest `192.0.2.2` and answers DNS for `echo.test` at
`192.0.2.1`. Its UDP echo service accepts binary payloads on port 7.
The ESP-IDF fixture also runs a TLS client and server in the guest. The
peer reflects TCP traffic on port 443 across the PPP link. The client checks
the name, trust and time against a short-lived test certificate generated in
guest memory. Both sockets stay inside the emulator. The firmware never
starts Wi-Fi. No host network listener or real carrier is required.

ESP-IDF and Arduino also exercise a host restart with a retained command
session, disabled header translators and a second data connection. The
ESP-IDF test interrupts an SMS body after six bytes. The runner checks
that the host sends ESC, then submits exactly one complete message
after reattaching. Zephyr uses separate CMUX control, PPP and SDK channels.
The model covers only the commands and link options needed by these
scenarios. It cannot establish analog timing, current consumption, RF
performance, actual network grants, real message delivery or physical
wake from deep sleep.
