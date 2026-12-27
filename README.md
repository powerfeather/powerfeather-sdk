# PowerFeather-SDK

The following boards are supported:

| Board                 | Arduino Support | ESP-IDF Support   |
|-----------------------|-----------------|-------------------|
| ESP32-S3 PowerFeather | Yes             | Yes               |
| ESP32-S3 PowerFeather V2   | Yes             | Yes               |

## Setup

Setup for supported platforms is documented on [docs.powerfeather.dev/sdk/setup](https://docs.powerfeather.dev/sdk/setup).

## SIM7080G Wing

The [SIM7080G Wing guide](docs/sim7080g.md) covers power sequencing,
cellular data over PPP, GNSS, SMS, UART sleep, PSM and eDRX. The C++ API
is part of the same SDK. Each physical Wing has its own instance, UART,
control pins and PPP interface. See [two Wings on one MCU](docs/sim7080g.md#two-wings-on-one-mcu)
for custom wiring and interface selection.

ESP-IDF applications opt in through menuconfig.
Arduino-ESP32 uses the bundled modem stack. The full source checkout
includes a [Zephyr module and shield](zephyr/README.md) that can be
used independently of the Mainboard implementation.

Wing support is experimental. The [virtual Wing tests](tests/sim7080g/README.md)
exercise one or two modems on an emulated ESP32-S3. Physical board
and carrier validation are still needed.

## V2 API Units

The high-level `Mainboard` voltage APIs use `float` values in volts. Current APIs use `float` values in milliamperes.
For example, V1 code that passed `4600` mV to `setSupplyMaintainVoltage()` should pass `4.6f`
with the V2 API, while a charging current limit of `100` mA should be passed as `100.0f`.

## Examples

### Arduino

- [EnterShipMode](https://github.com/PowerFeather/powerfeather-sdk/tree/main/examples/EnterShipMode) - Demonstrates how to enter ship mode for Arduino.
- [SupplyAndBatteryInfo](https://github.com/PowerFeather/powerfeather-sdk/tree/main/examples/SupplyAndBatteryInfo) - Demonstrates how to retrieve basic information about the external supply and battery for Arduino.
- [SIM7080GDiagnostics](examples/SIM7080GDiagnostics) - Identify the modem and inspect SIM and network status without dialing.
- [SIM7080GMailbox](examples/SIM7080GMailbox) - Respond to ring indication (RI) and inspect unread messages without deleting them.

### ESP-IDF

- [enter_ship_mode](https://github.com/PowerFeather/powerfeather-sdk/tree/main/examples/enter_ship_mode) - Demonstrates how to enter ship mode for ESP-IDF.
- [supply_and_battery_info](https://github.com/PowerFeather/powerfeather-sdk/tree/main/examples/supply_and_battery_info) - Demonstrates how to retrieve basic information about the external supply and battery for ESP-IDF.
- [sim7080g_telemetry](examples/sim7080g_telemetry) - Check battery charge, send a verified HTTPS POST over PPP and shut down the modem.

## Links

- [Discussions](https://forum.powerfeather.dev/t/firmware-sdk)
- [Issue Tracker](https://github.com/PowerFeather/powerfeather-sdk/issues)
- [Repository](https://github.com/PowerFeather/powerfeather-sdk.git)
- [Documentation](https://docs.powerfeather.dev/category/sdk)
