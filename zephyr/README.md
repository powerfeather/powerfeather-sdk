# SIM7080G Wing on Zephyr 4.5.1

The module builds the C++ Wing API and Zephyr's cellular, CMUX and PPP
drivers. Include the Wing header directly. The ESP-IDF Mainboard API
is outside this module.

```cpp
#include <Wings/SIM7080G.h>
```

If the SDK is a sibling of the application, add the module before
the application's `find_package(Zephyr ...)` call in CMakeLists.txt.

```cmake
list(APPEND EXTRA_ZEPHYR_MODULES "${CMAKE_CURRENT_SOURCE_DIR}/../powerfeather-sdk")
```

Enable the following options in prj.conf. Leave the static APN empty to
allow modem diagnostics before a SIM or network is available.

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
CONFIG_NET_L2_PPP=y
CONFIG_MODEM=y
CONFIG_MODEM_CELLULAR=y
CONFIG_MODEM_CELLULAR_ON_DEMAND_CONNECT=y
CONFIG_MODEM_CELLULAR_APN=""
CONFIG_POWERFEATHER_SIM7080G=y
```

## Board wiring

Use one dedicated 115200 8N1 UART. This overlay fragment assumes the
ESP32-S3 PowerFeather pin mapping. GPIO45 is pin 13 of the second GPIO
bank. Make sure the console and other peripherals leave all these pins
free, especially GPIO44, which can also serve as UART0 RX. The board
must provide header 3.3 V and a stable battery supply.

```dts
#include <zephyr/dt-bindings/gpio/gpio.h>
#include <zephyr/dt-bindings/pinctrl/esp32s3-pinctrl.h>

&pinctrl {
    wing_uart_default: wing_uart_default {
        group1 {
            pinmux = <UART1_TX_GPIO44>;
            output-high;
        };
        group2 {
            pinmux = <UART1_RX_GPIO42>;
            bias-pull-up;
        };
    };
};

&uart1 {
    status = "okay";
    current-speed = <115200>;
    pinctrl-0 = <&wing_uart_default>;
    pinctrl-names = "default";

    modem {
        compatible = "powerfeather,sim7080g-wing";
        zephyr,pm-device-runtime-auto;
        key-gpios = <&gpio0 18 GPIO_ACTIVE_HIGH>;
        clock-gpios = <&gpio1 13 GPIO_ACTIVE_HIGH>;
        dtr-gpios = <&gpio0 3 GPIO_ACTIVE_HIGH>;
        status-gpios = <&gpio0 2 GPIO_ACTIVE_HIGH>;
        ring-gpios = <&gpio0 8 GPIO_ACTIVE_HIGH>;
    };
};
```

The SDK reads physical levels, including the low pulse on RI. Only
the Wing sequencer controls D10 (PWRKEY and latch data) and D11
(latch clock). Zephyr runtime PM opens and closes the UART session.
Closing the session leaves the modem powered. A low A4 reading alone
cannot prove shutdown.

## Operation and limits

Call the SDK from an application thread with enough stack for command
responses and SMS encoding. The native test uses 8 KiB. The modem must
start in AT mode with CMUX support. Zephyr runs its control scripts on
DLCI 1, dials on DLCI 2 and leaves DLCI 3 for SDK commands. Keep the PPP
interface under SDK control. An external network manager raising it can
trigger a dial once an APN is configured.

* Use one nonempty APN up to 31 bytes. Zephyr caches it in the cellular
  device across `disconnect()` and `deinit()`. A later `init()` can reapply
  that APN before the next SIM check. Changing it after setup can return
  `Result::InvalidState`. A host reboot after a clean detach clears the cache.
* Connection success requires an IPv4 address on this PPP interface.
  Zephyr can redial while the interface remains administratively up.
  The profile leaves the modem's radio and operator settings unchanged.
* Call `sleep()` after disconnecting. The adapter waits for the control
  channel to go idle before enabling sleep and raising DTR. It pauses
  Zephyr's registration queries until the next successful dial.
  `wake()` lowers DTR and checks the AT channel. Calling `deinit()`
  while asleep briefly lowers DTR to close CMUX, then restores it.
* A timed-out SDK command can leave a late reply on DLCI 3. The adapter
  blocks further commands until `deinit()` and a new `init()`.
* PPP teardown and device suspension have their own Zephyr timeouts.
  Cleanup can extend the time a blocking SDK call takes.
* Explicit shutdown first leaves CMUX, then sends `AT+CPOWD=1` over the
  UART. The adapter allows five seconds for the UART to become available
  and waits up to 24 seconds for `NORMAL POWER DOWN`. The SDK checks
  STATUS before clearing the boost latch. A missing acknowledgment keeps
  the supply latched, even if the modem returned `OK` and STATUS fell.
  After a failed shutdown, detach with `deinit()` and check the physical
  state before restarting.
* A host reset may leave a powered modem in CMUX mode where the initial
  AT probe cannot reach it. Recovery never pulses the key automatically.

## Native simulation

From the SDK root in a Zephyr 4.5.1 west environment, build and run
the test with the host toolchain.

```sh
ZEPHYR_TOOLCHAIN_VARIANT=host west build \
  -b native_sim/native/64 -d .dev/tmp/zephyr_sim7080g/wing \
  tests/zephyr
.dev/tmp/zephyr_sim7080g/wing/zephyr/zephyr.exe
```

The test uses an emulated UART, GPIOs and a second Zephyr CMUX instance.
It checks diagnostics without a SIM, SMS submission, cancellation of a
stalled dial, PPP negotiation of an IPv4 address and clean hangup. It
checks UART silence with DTR high and verifies that a delayed shutdown
or missing acknowledgment leaves the latch untouched. The simulated link
has no external network access. Board wiring, power timing, CMUX sleep
behavior and carrier operation need hardware validation.
