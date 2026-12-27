// Emulator fixture for the PowerFeather pinout. Do not flash this test image.
#include <Wings/SIM7080G.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/net/socket.h>
#include <zephyr/sys/reboot.h>
#include <string.h>

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080G;

#define CHECK(expr) do { Result rc = (expr); if (rc != Result::Ok) { \
    printk("FAIL %d %s result %d\n", __LINE__, #expr, int(rc)); return 1; } } while (0)

static bool testUdp()
{
    zsock_addrinfo hints = {};
    hints.ai_family = NET_AF_INET;
    hints.ai_socktype = NET_SOCK_DGRAM;
    zsock_addrinfo *peer = nullptr;
    if (zsock_getaddrinfo("echo.test", "7", &hints, &peer)) return false;
    zsock_pollfd poll = {};
    poll.fd = zsock_socket(NET_AF_INET, NET_SOCK_DGRAM, NET_IPPROTO_UDP);
    poll.events = ZSOCK_POLLIN;
    const uint8_t data[] = {0x00, 0x01, 0x7d, 0x7e, 0xf9, 0xff};
    uint8_t reply[sizeof(data) + 1];
    bool ok = poll.fd >= 0 && !zsock_connect(poll.fd, peer->ai_addr, peer->ai_addrlen) &&
              zsock_send(poll.fd, data, sizeof(data), 0) == sizeof(data) &&
              zsock_poll(&poll, 1, 3000) > 0 &&
              zsock_recv(poll.fd, reply, sizeof(reply), 0) == sizeof(data) &&
              !memcmp(data, reply, sizeof(data));
    zsock_freeaddrinfo(peer);
    if (poll.fd >= 0) zsock_close(poll.fd);
    return ok;
}

enum Scenario { Normal, Bypass, MissingSim, Denied, DialFailed, ShutdownHung, RetainedPpp,
                Miswired, Searching, LateConnect };

static int testWing()
{
    const device *gpio = DEVICE_DT_GET(DT_NODELABEL(gpio0));
    constexpr gpio_pin_t pins[] = {15, 16, 17, 21};
    int scenario = Normal;
    for (int i = 0; i < 4; ++i)
    {
        if (gpio_pin_configure(gpio, pins[i], GPIO_INPUT | GPIO_PULL_UP)) return 1;
        if (!gpio_pin_get_raw(gpio, pins[i])) scenario |= 1 << i;
    }
    printk("Wing scenario %d\n", scenario);
    if (gpio_pin_configure(gpio, 4, GPIO_OUTPUT_HIGH)) return 1;
    if (gpio_pin_configure(gpio, 2, GPIO_INPUT)) return 1;
    k_msleep(10);
    SIM7080G modem;
    if (scenario == RetainedPpp && gpio_pin_get_raw(gpio, 2))
    {
        if (modem.init() == Result::Ok) return 1;
        printk("PASS retained data safe\n");
        return 0;
    }
    auto supply = scenario == Bypass ? SIM7080G::Supply::Bypass : SIM7080G::Supply::Boost;
    Result start = modem.init(SIM7080G::Startup::ColdStart, supply);
    if (scenario == Miswired && start == Result::Timeout)
    {
        printk("PASS missing UART\n");
        return 0;
    }
    CHECK(start);
    char model[40];
    CHECK(modem.getModel(model, sizeof(model)));
    if (strcmp(model, "SIMCOM_SIM7080")) return 1;
    printk("PASS CMUX\n");
    if (scenario == Bypass)
    {
        CHECK(modem.shutdown());
        printk("PASS bypass\n");
        return 0;
    }
    if (scenario == ShutdownHung)
    {
        if (modem.shutdown() != Result::Timeout || !gpio_pin_get_raw(gpio, 2)) return 1;
        CHECK(modem.deinit());
        printk("PASS shutdown timeout\n");
        return 0;
    }
    if (scenario == Searching)
    {
        if (modem.connect("test.apn", 3500) != Result::Timeout) return 1;
        SIM7080G::Registration registration;
        CHECK(modem.getRegistration(registration));
        if (registration != SIM7080G::Registration::Searching) return 1;
        CHECK(modem.deinit());
        printk("PASS registration timeout\n");
        return 0;
    }
    if (scenario == LateConnect)
    {
        if (modem.connect("test.apn", 3200) != Result::Timeout) return 1;
        k_msleep(4000);
        if (modem.getModel(model, sizeof(model)) != Result::NotReady ||
            modem.shutdown() != Result::NotReady) return 1;
        CHECK(modem.deinit());
        printk("PASS late CONNECT isolated\n");
        return 0;
    }
    if (scenario == MissingSim || scenario == Denied || scenario == DialFailed)
    {
        Result result = modem.connect("test.apn", 3000);
        if (result != (scenario == DialFailed ? Result::Timeout : Result::Failure)) return 1;
        if (scenario == DialFailed)
        {
            if (modem.getModel(model, sizeof(model)) != Result::NotReady) return 1;
        }
        else CHECK(modem.getModel(model, sizeof(model)));
        CHECK(modem.deinit());
        printk("PASS rejected connection\n");
        return 0;
    }
    if (scenario == RetainedPpp)
    {
        CHECK(modem.connect("test.apn", 30000));
        if (!testUdp()) return 1;
        printk("PASS data before reset\n");
        k_msleep(50);
        sys_reboot(SYS_REBOOT_WARM);
    }
    CHECK(modem.enableGnss(true));
    SIM7080G::Fix fix;
    if (modem.getFix(fix) != Result::NotReady) return 1;
    CHECK(modem.getFix(fix));
    CHECK(modem.enableGnss(false));
    printk("PASS GNSS\n");
    uint16_t indices[2];
    size_t count;
    bool more;
    CHECK(modem.listUnreadSms(indices, 2, count, more));
    if (count != 2 || more || indices[0] != 7 || indices[1] != 0) return 1;
    char sender[22], text[321];
    CHECK(modem.readSms(indices[1], sender, sizeof(sender), text, sizeof(text)));
    if (strcmp(sender, "+123") || strcmp(text, "日本")) return 1;
    CHECK(modem.sendSms("42", "€"));
    printk("PASS SMS\n");
    SIM7080G::Psm psm;
    CHECK(modem.requestPsm("01000111", "00100100"));
    CHECK(modem.getPsm(psm));
    if (!psm.enabled || psm.networkActiveSeconds != 120 || psm.networkExtendedTauSeconds != 144000)
        return 1;
    CHECK(modem.disablePsm());
    SIM7080G::Edrx edrx;
    CHECK(modem.requestEdrx(SIM7080G::Radio::CatM, "0010"));
    CHECK(modem.getEdrx(edrx));
    if (strcmp(edrx.networkCycle, "0011")) return 1;
    CHECK(modem.requestEdrx(SIM7080G::Radio::NbIoT, "1010"));
    if (modem.getEdrx(edrx) != Result::NotReady) return 1;
    CHECK(modem.disableEdrx());
    printk("PASS power settings\n");
    CHECK(modem.connect("test.apn", 30000));
    bool up;
    CHECK(modem.isConnected(up));
    if (!up) return 1;
    printk("PASS PPP\n");
    if (!testUdp()) return 1;
    printk("PASS DNS and UDP\n");
    CHECK(modem.disconnect());
    CHECK(modem.sleep());
    CHECK(modem.wake());
    printk("PASS sleep and wake\n");
    CHECK(modem.shutdown());
    printk("PASS Wing\n");
    return 0;
}

int main()
{
    int result = testWing();
    if (result) printk("FAIL Zephyr Wing\n");
    printk("END Wing\n");
    return result;
}
