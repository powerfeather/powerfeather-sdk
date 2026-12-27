# Virtual SIM7080G Wing

This test fixture runs **inside esp-emu 1.6.0**. The ESP32-S3 firmware sees
the Wing through UART1 and GPIO. No host serial port, SIM card, network
listener or real board is needed. Keep this firmware off physical boards.

The fixture uses the Wing schematic's power sequence. D10 drives both PWRKEY
and the boost latch data input. D11 clocks the latch. Removing CLK from
the board description selects the JP1 bypass configuration. STATUS can go
low while the modem is still powered if the mainboard's header supply is off.
Resetting the emulated ESP32-S3 preserves the state of the Wing.

Build the part from the SDK root with Rust and the WebAssembly target installed.

```sh
export CARGO_TARGET_DIR="$PWD/.dev/tmp/sim7080g/target"
cargo test --locked --manifest-path tests/sim7080g/wing/Cargo.toml
cargo build --locked --release --target wasm32-unknown-unknown \
  --manifest-path tests/sim7080g/wing/Cargo.toml
```

For a custom ESP-IDF or Arduino test image, place the board definition next
to the compiled part. Supply a merged ESP32-S3 flash image in FIRMWARE.

```sh
part_dir="$CARGO_TARGET_DIR/wasm32-unknown-unknown/release"
cp tests/sim7080g/board.json "$part_dir/"
esp-emu --chip esp32s3 --net user --firmware "$FIRMWARE" \
  --cosim-board "$part_dir/board.json" \
  --cosim-log "$CARGO_TARGET_DIR/wing.jsonl" --timeout 30s
```

The board file names TX and RX from the modem's perspective. The firmware
should transmit on GPIO44 and receive on GPIO42. Use UART0 for test output.
The model checks digital behavior. It cannot validate supply droop, strap
levels, real boot timing, RF behavior or current consumption.
