#pragma once
#include <PowerFeather.h>
#include <driver/gpio.h>
#include <esp_rom_sys.h>
#include <esp_rom_uart.h>
#include <esp_rom_caps.h>
#include <esp_idf_version.h>
#include <esp_log.h>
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

#include "TwoWings.h"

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
                Miswired, Searching, LateConnect, Dual, DualHung };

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
    if (scenario == Dual || scenario == DualHung)
    {
        // esp-emu 1.6 routes serial parts to UART0 and UART1. Free UART0
        // for the auxiliary Wing and keep console output off its command line.
        esp_log_level_set("*", ESP_LOG_NONE);
        esp_rom_install_uart_printf();
        esp_rom_install_channel_putc(2, nullptr);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 4, 0)
        esp_rom_output_set_as_console(ESP_ROM_USB_SERIAL_DEVICE_NUM);
#else
        esp_rom_uart_set_as_console(ESP_ROM_USB_SERIAL_DEVICE_NUM);
#endif
    }
    esp_rom_printf("Wing scenario %d\n", scenario);
    // The board fixture has a 3V3 switch but no charger or fuel gauge.
    EXPECT(gpio_set_direction(GPIO_NUM_4, GPIO_MODE_OUTPUT) == ESP_OK);
    EXPECT(gpio_set_level(GPIO_NUM_4, 1) == ESP_OK);
    auto supply = scenario == Bypass ? SIM7080G::Supply::Bypass : SIM7080G::Supply::Boost;
    SIM7080G modem{supply};
    SIM7080G::Status state;
    SIM7080G::ShutdownReport report;
    SIM7080G::Identity identity;
    if (esp_reset_reason() != ESP_RST_SW)
    {
        EXPECT(modem.attach() == Result::Timeout); // No keying on an ambiguous STATUS.
        if (scenario == Miswired)
        {
            EXPECT(modem.startFromKnownOff() == Result::Timeout);
            esp_rom_printf("PASS missing UART\n");
            return;
        }
        CHECK(modem.startFromKnownOff());
        CHECK(modem.getIdentity(identity));
        EXPECT(!strcmp(identity.model, "SIMCOM_SIM7080"));
        esp_rom_printf("PASS cold start\n");
        if (scenario == Dual || scenario == DualHung)
        {
            EXPECT(twoWings(modem, scenario == DualHung));
            esp_rom_printf("PASS two Wings\n");
            return;
        }
        if (scenario == Bypass)
        {
            CHECK(modem.shutdown());
            esp_rom_printf("PASS bypass\n");
            return;
        }
        if (scenario == ShutdownHung)
        {
            EXPECT(modem.shutdown(&report) == Result::Timeout);
            EXPECT(report.powerDown == SIM7080G::PowerDown::Unconfirmed);
            EXPECT(gpio_get_level(GPIO_NUM_2));
            CHECK(modem.getStatus(state));
            EXPECT(state.mode == SIM7080G::Mode::Detached);
            esp_rom_printf("PASS shutdown timeout\n");
            return;
        }
        if (scenario == Searching)
        {
            EXPECT(modem.connect("test.apn", 3500) == Result::Timeout);
            SIM7080G::Registration registration;
            CHECK(modem.getRegistration(registration));
            EXPECT(registration == SIM7080G::Registration::Searching);
            CHECK(modem.detach());
            esp_rom_printf("PASS registration timeout\n");
            return;
        }
        if (scenario == LateConnect)
        {
            EXPECT(modem.connect("test.apn", 3200) == Result::Timeout);
            vTaskDelay(pdMS_TO_TICKS(4000)); // The late CONNECT is now on the wire.
            EXPECT(modem.getIdentity(identity) == Result::InvalidState);
            CHECK(modem.getStatus(state));
            EXPECT(state.mode == SIM7080G::Mode::RecoveryRequired);
            EXPECT(modem.shutdown(&report) == Result::InvalidState);
            EXPECT(report.powerDown == SIM7080G::PowerDown::NotAttempted);
            esp_rom_printf("PASS late CONNECT isolated\n");
            return;
        }
        if (scenario == MissingSim || scenario == Denied || scenario == DialFailed)
        {
            if (scenario == MissingSim)
            {
                SIM7080G::SimState sim;
                CHECK(modem.getSimState(sim));
                EXPECT(sim == SIM7080G::SimState::Absent);
            }
            Result expected = scenario == MissingSim ? Result::NotReady : Result::Failure;
            EXPECT(modem.connect("test.apn", 5000) == expected);
            CHECK(modem.getIdentity(identity));
            CHECK(modem.detach());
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
        EXPECT(modem.attach() == Result::Timeout);
        esp_rom_printf("PASS retained data safe\n");
        return;
    }
    EXPECT(scenario == Normal);
    EXPECT(gpio_set_level(GPIO_NUM_4, 0) == ESP_OK); // Translators disabled.
    EXPECT(modem.attach() == Result::Timeout);
    EXPECT(gpio_set_level(GPIO_NUM_4, 1) == ESP_OK);
    CHECK(modem.attach());
    esp_rom_printf("PASS retained start\n");
    CHECK(modem.getIdentity(identity));
    EXPECT(strstr(identity.firmware, "SIM7080"));
    SIM7080G::SignalQuality signal;
    CHECK(modem.getSignalQuality(signal));
    EXPECT(signal.rssi == 21 && signal.ber == 99);
    SIM7080G::SimState sim;
    CHECK(modem.getSimState(sim));
    EXPECT(sim == SIM7080G::SimState::Ready);

    CHECK(modem.enableSmsNotifications(true));
    CHECK(modem.startGnss());
    SIM7080G::Fix fix;
    EXPECT(modem.getFix(fix) == Result::NotReady);
    CHECK(modem.getFix(fix)); // The modem also announces an incoming SMS here.
    EXPECT(fix.latitude > 35.68123 && fix.latitude < 35.68124);
    EXPECT(fix.longitude > 139.76712 && fix.longitude < 139.76713);
    EXPECT(!strcmp(fix.utc, "20261201000000.000"));
    bool ring;
    CHECK(modem.isRingActive(ring));
    EXPECT(ring);
    CHECK(modem.stopGnss());
    esp_rom_printf("PASS GNSS and RI\n");

    SIM7080G::Unread<1> page;
    CHECK(modem.listUnreadSms(page));
    EXPECT(page.count == 1 && page.slots[0] == 0 && page.more && page.nextSlot == 7);
    SIM7080G::Sms sms;
    CHECK(modem.readSms(page.slots[0], sms));
    EXPECT(!strcmp(sms.sender, "+123") && !strcmp(sms.text, "日本"));
    CHECK(modem.listUnreadSms(page, page.nextSlot));
    EXPECT(page.count == 1 && page.slots[0] == 7 && !page.more);
    EXPECT(modem.readSms(page.slots[0], sms) == Result::Failure);
#ifndef ARDUINO
    // The IDF fixture interrupts this write before Ctrl-Z reaches the modem.
    EXPECT(modem.sendSms("42", "€") == Result::Failure);
    EXPECT(modem.getIdentity(identity) == Result::InvalidState);
    CHECK(modem.getStatus(state));
    EXPECT(state.mode == SIM7080G::Mode::RecoveryRequired);
    CHECK(modem.detach());
    CHECK(modem.attach());
    esp_rom_printf("PASS interrupted SMS\n");
#endif
    CHECK(modem.sendSms("42", "€"));
    CHECK(modem.deleteSms(0));
    CHECK(modem.listUnreadSms(page));
    EXPECT(page.count == 1 && page.slots[0] == 7 && !page.more);
    CHECK(modem.enableSmsNotifications(false));
    esp_rom_printf("PASS SMS\n");

    CHECK(modem.requestPsm({252000, 240}));
    SIM7080G::PsmStatus psm;
    CHECK(modem.getPsm(psm));
    EXPECT(psm.enabled && psm.requestedTau.seconds == 252000 && psm.requestedActive.seconds == 240);
    EXPECT(psm.networkActive.seconds == 120 && psm.networkExtendedTau.seconds == 144000);
    CHECK(modem.disablePsm());
    CHECK(modem.getPsm(psm));
    EXPECT(!psm.enabled);
    SIM7080G::EdrxStatus edrx;
    CHECK(modem.requestEdrx(SIM7080G::Radio::CatM, 20480));
    CHECK(modem.getEdrx(edrx));
    EXPECT(edrx.requestedCycle.milliseconds == 20480 && edrx.networkCycle.milliseconds == 40960);
    EXPECT(edrx.pagingWindow.present && edrx.pagingWindow.milliseconds == 6400);
    CHECK(modem.requestEdrx(SIM7080G::Radio::NbIoT, 327680));
    EXPECT(modem.getEdrx(edrx) == Result::NotReady);
    CHECK(modem.disableEdrx());
    CHECK(modem.allowUartSleep());
    EXPECT(modem.getSimState(sim) == Result::InvalidState);
    CHECK(modem.wakeUart());
    esp_rom_printf("PASS power settings\n");

    CHECK(modem.getStatus(state));
    EXPECT(state.mode == SIM7080G::Mode::Command && !state.hasIpv4);
    EXPECT(modem.connect("invalid\"\r") == Result::InvalidArg);
    CHECK(modem.connect("test.apn", 30000));
    CHECK(modem.getStatus(state));
    EXPECT(state.mode == SIM7080G::Mode::Data && state.hasIpv4);
    EXPECT(modem.getIdentity(identity) == Result::InvalidState);
    esp_rom_printf("PASS PPP\n");
    EXPECT(testUdp());
    esp_rom_printf("PASS DNS and UDP\n");
#ifndef ARDUINO
    EXPECT(testHttps());
    esp_rom_printf("PASS HTTPS\n");
#endif
    CHECK(modem.disconnect());
    CHECK(modem.getIdentity(identity));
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
