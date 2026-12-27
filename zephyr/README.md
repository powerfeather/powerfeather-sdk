# SIM7080G Wing on Zephyr 4.5.1

The Zephyr module builds the C++ [Wing API](../src/Wings/SIM7080G.h)
and a device profile for Zephyr's cellular, CMUX and PPP drivers. Your
application manages the mainboard supplies and host sleep. Include the
Wing header directly.

```cpp
#include <Wings/SIM7080G.h>
```

## Add the module and shield

If the SDK is a sibling of the application, add these lines to the
application's CMakeLists.txt before `find_package(Zephyr ...)`.

```cmake
list(APPEND EXTRA_ZEPHYR_MODULES "${CMAKE_CURRENT_SOURCE_DIR}/../powerfeather-sdk")
set(SHIELD powerfeather_sim7080g)
```

The [shield overlay](boards/shields/powerfeather_sim7080g/powerfeather_sim7080g.overlay)
uses the ESP32-S3 PowerFeather header layout. The application needs a
matching board definition and must free the listed pins. In particular,
GPIO44 is UART1 TX and can conflict with UART0 RX. The
[emulator console overlay](../tests/zephyr/esp32s3/app.overlay) shows how
the fixture moves console output to USB Serial/JTAG and assigns UART0
to a second Wing. Keep the console off both modem UARTs.

Set the following options in `prj.conf`. The empty static APN and on-demand
PPP interface allow diagnostics before a SIM or network is available.

```conf
CONFIG_CPP=y
CONFIG_STD_CPP11=y
CONFIG_SERIAL=y
CONFIG_UART_INTERRUPT_DRIVEN=y
CONFIG_GPIO=y
CONFIG_PM_DEVICE=y
CONFIG_PM_DEVICE_RUNTIME=y
CONFIG_NETWORKING=y
CONFIG_NET_IPV4=y
CONFIG_NET_IPV6=n
CONFIG_NET_L2_PPP=y
CONFIG_MODEM=y
CONFIG_MODEM_CELLULAR=y
CONFIG_MODEM_CELLULAR_ON_DEMAND_CONNECT=y
CONFIG_MODEM_CELLULAR_APN=""
CONFIG_MODEM_BACKEND_UART_ASYNC=n
CONFIG_POWERFEATHER_SIM7080G=y
CONFIG_MAIN_STACK_SIZE=8192
CONFIG_SYSTEM_WORKQUEUE_STACK_SIZE=4096
CONFIG_MODEM_DEDICATED_WORKQUEUE_STACK_SIZE=4096
```

For socket applications that use the PPP link's DNS servers, also enable

```conf
CONFIG_NET_SOCKETS=y
CONFIG_DNS_RESOLVER=y
CONFIG_NET_L2_PPP_OPTION_DNS_USE=y
```

See the [ESP32-S3 test configuration](../tests/zephyr/esp32s3/prj.conf)
for a complete example. The devkit target used for emulation supplies an
ESP32-S3 SoC model. Use a board definition matching your actual hardware
for physical validation.

## Multiple Wings

Declare one `powerfeather,sim7080g-wing` modem per UART. The
[second modem overlay](../tests/zephyr/esp32s3/app.overlay) supplies
an independent pinctrl group and five GPIOs. Use `GPIO_ACTIVE_HIGH`
for each property. The adapter reads physical levels and interprets RI
as active low. Set `zephyr,pm-device-runtime-auto` on every modem.
Avoid overlapping pins, including UART routes. The ESP32-S3 adapter
checks Wing pinctrl masks at claim time. Other SoCs rely on the board
definition for UART pin isolation.

The standard constructor selects the `powerfeather-wing` alias supplied
by the shield or, without an alias, the sole enabled Wing. When there
are several nodes, choose each explicitly or set the alias for the
default. These declarations use the shield and the test overlay.

```cpp
#include <Wings/SIM7080G.h>
#include <zephyr/device.h>

using PowerFeather::Wings::SIM7080G;
using Supply = SIM7080G::Supply;

SIM7080G primary{Supply::Boost};
SIM7080G secondary{{DEVICE_DT_GET(DT_NODELABEL(aux_wing))}, Supply::Boost};
```

Budget IPv4 interfaces for every active Wing and any other networks.
For example, with two PPP links and sockets bound by interface name,
include these settings in `prj.conf`.

```conf
CONFIG_NET_IF_MAX_IPV4_COUNT=2
CONFIG_NET_INTERFACE_NAME=y
```

Use `getInterfaceIndex` in data mode with `net_if_get_by_index` and
`net_if_get_name` to bind the intended socket. The [shared test](../extras/sim7080g/WingTest/TwoWings.h)
exercises both links while one shutdown stalls.

## Driver contract

* Run blocking calls from an application thread. Keep the system and
  modem workqueues free to process events. The fixture uses an 8 KiB
  application stack. Size your stack for your own clients as well.
* The modem must initially respond to raw AT at 115200 8N1 with CMUX
  support. The driver uses basic mode with 127-byte frames. DLCI 1 handles
  cellular control, DLCI 2 carries PPP and DLCI 3 handles SDK commands.
  Follow the [portable command and data lifecycle](../docs/sim7080g.md).
* Reserve the modem's runtime PM reference and PPP interface for the SDK.
  An external manager raising the interface can trigger a dial once an
  APN is configured. The SDK checks for an acquired IPv4 address on this
  interface. Zephyr can redial while the interface is administratively up.
* Use a single APN of up to 31 bytes per Wing per host boot. Zephyr
  caches it across `disconnect()` and `detach()`. A later session can
  reapply that APN before the next SIM check. Changing it can return
  `Result::InvalidState`.
* A timed-out AT transaction or an abandoned dial blocks further commands
  until the application detaches and probes again. A late CONNECT can
  still place the remote data channel in PPP mode. An MCU reset can also
  leave the modem in CMUX where a raw AT probe cannot reach it. The SDK
  never automatically pulses PWRKEY to recover.
* `allowUartSleep()` waits for the cellular control channel to go idle before
  allowing UART sleep. It pauses Zephyr registration queries until the
  next successful dial. `wakeUart()` lowers DTR and verifies the AT channel.
  Detaching while asleep temporarily lowers DTR for CMUX teardown.
* Explicit shutdown leaves CMUX, checks for a raw AT response and sends
  a single `AT+CPOWD=1` only inside a five-second dispatch window. The
  shutdown script waits up to 24 seconds for `NORMAL POWER DOWN`. A plain
  OK or a low STATUS cannot authorize clearing the boost latch.
* PPP teardown and device suspension have separate timeouts. Cleanup can
  extend a blocking call. A failed runtime PM release is reported. The
  next session retries pending cleanup before touching power pins.

The module uses the Zephyr 4.5.1 cellular driver's workqueue state to
check for a quiet command channel and join the UART close. It also
filters the driver's PPP events by interface. Otherwise a PPP shutdown
on one modem can trigger a redial on another. Review these driver
internals when moving to another Zephyr release. The interrupt-driven backend
is the tested configuration. With the 4.5.1 native UART emulator, the
optional asynchronous backend can stall waiting for release of the queued
second receive buffer at the first UART close.

## Native simulation

Use a dedicated Zephyr 4.5.1 west environment and start at the SDK root.

```sh
sdk="$PWD"
build="$sdk/.dev/tmp/zephyr_sim7080g/wing"
(
  cd "$ZEPHYR_BASE"
  ZEPHYR_TOOLCHAIN_VARIANT=host west build \
    -b native_sim/native/64 -d "$build" "$sdk/tests/zephyr" \
    --build-opt=-j4
)
"$build/zephyr/zephyr.exe"
```

The [native test](../tests/zephyr/main.cpp) uses emulated GPIO and UART,
a second Zephyr CMUX instance and a small PPP peer. It checks diagnostics
without a SIM, a late dial result, a new session with PPP IPv4, command
pipe loss with and without PPP, clean hangup, UART silence with DTR high,
PM failure and retry, and several
unconfirmed shutdowns. SMS tests cover success, a partial write, a lost
prompt and a lost acknowledgment after submission. Expected timeouts
are part of the test.
Look for `PROJECT EXECUTION SUCCESSFUL`. The
[ESP32-S3 suite](../tests/sim7080g/README.md) separately boots a Zephyr
image in esp-emu with the same virtual Wing as ESP-IDF and Arduino.
