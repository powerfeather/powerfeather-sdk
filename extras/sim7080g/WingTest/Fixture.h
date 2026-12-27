#pragma once
#include <PowerFeather.h>
#include <driver/gpio.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <lwip/inet.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>
#include <string.h>
#include <unistd.h>

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080G;

#define EXPECT(expr) do { if (!(expr)) { \
    esp_rom_printf("FAIL %d %s\n", __LINE__, #expr); return; } } while (0)
#define CHECK(expr) do { Result r = (expr); if (r != Result::Ok) { \
    esp_rom_printf("FAIL %d %s result %d\n", __LINE__, #expr, (int)r); return; } } while (0)

static bool testUdp()
{
    addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    addrinfo *response = nullptr;
    if (getaddrinfo("echo.test", nullptr, &hints, &response) != 0) return false;
    auto peer = *reinterpret_cast<sockaddr_in *>(response->ai_addr);
    freeaddrinfo(response);
    if (peer.sin_addr.s_addr != inet_addr("192.0.2.1")) return false;
    peer.sin_port = htons(7);
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return false;
    timeval timeout = {3, 0};
    uint8_t out[] = {0, 1, 2, 10, 13, 0x7d, 0x7e, 0xff};
    uint8_t in[sizeof(out) + 1];
    bool ok = setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0 &&
              connect(fd, reinterpret_cast<sockaddr *>(&peer), sizeof(peer)) == 0 &&
              send(fd, out, sizeof(out), 0) == sizeof(out) &&
              recv(fd, in, sizeof(in), 0) == sizeof(out) && !memcmp(in, out, sizeof(out));
    close(fd);
    return ok;
}

enum Scenario { Normal, Bypass, MissingSim, Denied, DialFailed, ShutdownHung, RetainedPpp,
                Miswired, Searching, LateConnect };

static void exerciseWing()
{
    // Active-low jumpers select assertions independently of the modem.
    constexpr gpio_num_t pins[] = {GPIO_NUM_15, GPIO_NUM_16, GPIO_NUM_17, GPIO_NUM_21};
    int scenario = Normal;
    for (int i = 0; i < 4; ++i)
    {
        auto pin = pins[i];
        EXPECT(gpio_set_direction(pin, GPIO_MODE_INPUT) == ESP_OK);
        EXPECT(gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY) == ESP_OK);
        if (!gpio_get_level(pin)) scenario |= 1 << i;
    }
    esp_rom_printf("Wing scenario %d\n", scenario);
    // The board fixture has a 3V3 switch but no charger or fuel gauge.
    EXPECT(gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT) == ESP_OK);
    EXPECT(gpio_set_level(GPIO_NUM_4, 1) == ESP_OK);
    SIM7080G modem;
    char model[48];
    if (esp_reset_reason() != ESP_RST_SW)
    {
        EXPECT(modem.init() == Result::Timeout); // No keying on an ambiguous STATUS.
        if (scenario == Miswired)
        {
            EXPECT(modem.init(SIM7080G::Startup::ColdStart) == Result::Timeout);
            esp_rom_printf("PASS missing UART\n");
            return;
        }
        auto supply = scenario == Bypass ? SIM7080G::Supply::Bypass : SIM7080G::Supply::Boost;
        CHECK(modem.init(SIM7080G::Startup::ColdStart, supply));
        CHECK(modem.getModel(model, sizeof(model)));
        EXPECT(!strcmp(model, "SIMCOM_SIM7080"));
        esp_rom_printf("PASS cold start\n");
        if (scenario == Bypass)
        {
            CHECK(modem.shutdown());
            esp_rom_printf("PASS bypass\n");
            return;
        }
        if (scenario == ShutdownHung)
        {
            EXPECT(modem.shutdown() == Result::Timeout);
            EXPECT(gpio_get_level(GPIO_NUM_2));
            CHECK(modem.deinit());
            esp_rom_printf("PASS shutdown timeout\n");
            return;
        }
        if (scenario == Searching)
        {
            EXPECT(modem.connect("test.apn", 3500) == Result::Timeout);
            SIM7080G::Registration registration;
            CHECK(modem.getRegistration(registration));
            EXPECT(registration == SIM7080G::Registration::Searching);
            CHECK(modem.deinit());
            esp_rom_printf("PASS registration timeout\n");
            return;
        }
        if (scenario == LateConnect)
        {
            EXPECT(modem.connect("test.apn", 3200) == Result::Timeout);
            vTaskDelay(pdMS_TO_TICKS(4000)); // The late CONNECT is now on the wire.
            EXPECT(modem.getModel(model, sizeof(model)) == Result::InvalidState);
            EXPECT(modem.shutdown() == Result::InvalidState);
            CHECK(modem.deinit());
            esp_rom_printf("PASS late CONNECT isolated\n");
            return;
        }
        if (scenario == MissingSim || scenario == Denied || scenario == DialFailed)
        {
            EXPECT(modem.connect("test.apn", 5000) == Result::Failure);
            CHECK(modem.getModel(model, sizeof(model)));
            CHECK(modem.deinit());
            esp_rom_printf("PASS rejected connection\n");
            return;
        }
        if (scenario == RetainedPpp)
        {
            CHECK(modem.connect("test.apn", 30000));
            EXPECT(testUdp());
            esp_rom_printf("PASS data before reset\n");
        }
        vTaskDelay(pdMS_TO_TICKS(80));
        esp_restart();
    }

    if (scenario == RetainedPpp)
    {
        // A raw AT probe cannot take ownership of a live PPP session.
        EXPECT(modem.init() == Result::Timeout);
        esp_rom_printf("PASS retained data safe\n");
        return;
    }
    EXPECT(scenario == Normal);
    EXPECT(gpio_set_level(GPIO_NUM_4, 0) == ESP_OK); // Translators disabled.
    EXPECT(modem.init() == Result::Timeout);
    EXPECT(gpio_set_level(GPIO_NUM_4, 1) == ESP_OK);
    CHECK(modem.init());
    esp_rom_printf("PASS retained start\n");
    CHECK(modem.getFirmware(model, sizeof(model)));
    EXPECT(strstr(model, "SIM7080"));
    uint8_t rssi, ber;
    CHECK(modem.getSignalQuality(rssi, ber));
    EXPECT(rssi == 21 && ber == 99);
    SIM7080G::SimState sim;
    CHECK(modem.getSimState(sim));
    EXPECT(sim == SIM7080G::SimState::Ready);

    CHECK(modem.enableSmsNotifications(true));
    CHECK(modem.enableGnss(true));
    SIM7080G::Fix fix;
    EXPECT(modem.getFix(fix) == Result::NotReady);
    CHECK(modem.getFix(fix)); // The modem also announces an incoming SMS here.
    EXPECT(fix.latitude > 35.68123 && fix.latitude < 35.68124);
    EXPECT(fix.longitude > 139.76712 && fix.longitude < 139.76713);
    EXPECT(!strcmp(fix.utc, "20261201000000.000"));
    bool ring;
    CHECK(modem.isRingActive(ring));
    EXPECT(ring);
    CHECK(modem.enableGnss(false));
    esp_rom_printf("PASS GNSS and RI\n");

    uint16_t indices[2];
    size_t count;
    bool more;
    CHECK(modem.listUnreadSms(indices, 1, count, more));
    EXPECT(count == 1 && indices[0] == 7 && more);
    CHECK(modem.listUnreadSms(indices, 2, count, more));
    EXPECT(count == 2 && indices[0] == 7 && indices[1] == 0 && !more);
    char sender[22], text[321];
    EXPECT(modem.readSms(indices[0], sender, sizeof(sender), text, sizeof(text)) == Result::Failure);
    CHECK(modem.readSms(indices[1], sender, sizeof(sender), text, sizeof(text)));
    EXPECT(!strcmp(sender, "+123") && !strcmp(text, "日本"));
#ifndef ARDUINO
    // The IDF fixture interrupts this write before Ctrl-Z reaches the modem.
    EXPECT(modem.sendSms("42", "€") == Result::Failure);
    EXPECT(modem.getModel(model, sizeof(model)) == Result::InvalidState);
    EXPECT(modem.shutdown() == Result::InvalidState);
    CHECK(modem.deinit());
    CHECK(modem.init());
    esp_rom_printf("PASS interrupted SMS\n");
#endif
    CHECK(modem.sendSms("42", "€"));
    CHECK(modem.deleteSms(indices[1]));
    CHECK(modem.listUnreadSms(indices, 2, count, more));
    EXPECT(count == 1 && indices[0] == 7 && !more);
    CHECK(modem.enableSmsNotifications(false));
    esp_rom_printf("PASS SMS\n");

    CHECK(modem.requestPsm("01000111", "00100100"));
    SIM7080G::Psm psm;
    CHECK(modem.getPsm(psm));
    EXPECT(psm.enabled && psm.requestedTauSeconds == 252000 && psm.requestedActiveSeconds == 240);
    EXPECT(psm.networkActiveSeconds == 120 && psm.networkExtendedTauSeconds == 144000);
    CHECK(modem.disablePsm());
    CHECK(modem.getPsm(psm));
    EXPECT(!psm.enabled);
    SIM7080G::Edrx edrx;
    CHECK(modem.requestEdrx(SIM7080G::Radio::CatM, "0010"));
    CHECK(modem.getEdrx(edrx));
    EXPECT(!strcmp(edrx.requestedCycle, "0010") && !strcmp(edrx.networkCycle, "0011"));
    CHECK(modem.requestEdrx(SIM7080G::Radio::NbIoT, "1010"));
    EXPECT(modem.getEdrx(edrx) == Result::NotReady);
    CHECK(modem.disableEdrx());
    CHECK(modem.sleep());
    EXPECT(modem.getSimState(sim) == Result::InvalidState);
    CHECK(modem.wake());
    esp_rom_printf("PASS power settings\n");

    bool up;
    CHECK(modem.isConnected(up));
    EXPECT(!up);
    EXPECT(modem.connect("invalid\"\r") == Result::InvalidArg);
    CHECK(modem.connect("test.apn", 30000));
    CHECK(modem.isConnected(up));
    EXPECT(up);
    EXPECT(modem.getModel(model, sizeof(model)) == Result::InvalidState);
    esp_rom_printf("PASS PPP\n");
    EXPECT(testUdp());
    esp_rom_printf("PASS DNS and UDP\n");
#ifndef ARDUINO
    EXPECT(testHttps());
    esp_rom_printf("PASS HTTPS\n");
#endif
    CHECK(modem.disconnect());
    CHECK(modem.getModel(model, sizeof(model)));
    esp_rom_printf("PASS disconnect\n");
    CHECK(modem.connect("test.apn", 30000));
    EXPECT(testUdp());
    CHECK(modem.disconnect());
    esp_rom_printf("PASS reconnect\n");
    CHECK(modem.shutdown());
    EXPECT(gpio_get_level(GPIO_NUM_2) == 0);
    esp_rom_printf("PASS Wing\n");
}

static void runWingTest()
{
    exerciseWing();
    esp_rom_printf("END Wing\n");
}
