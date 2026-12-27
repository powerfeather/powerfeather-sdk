// esp-emu fixture only. Never flash this image to a physical board.
#include <driver/uart.h>
bool testHttps();
#include "../../../../extras/sim7080g/WingTest/Fixture.h"

// Interrupt only the first synthetic SMS. Deliver a real prefix to the
// virtual modem and let the driver decide what to do with the short write.
extern "C" int __real_uart_write_bytes(uart_port_t, const void *, size_t);
extern "C" int __wrap_uart_write_bytes(uart_port_t port, const void *data, size_t size)
{
    static bool interrupted = false;
    constexpr char pdu[] = "0001000281240000029B32\x1a";
    if (port == UART_NUM_1 && size == sizeof(pdu) - 1 && !memcmp(data, pdu, size) && !interrupted)
    {
        interrupted = true;
        size = 6;
    }
    return __real_uart_write_bytes(port, data, size);
}

extern "C" void app_main()
{
    runWingTest();
}
