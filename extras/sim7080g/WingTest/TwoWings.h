#pragma once

// The two co-simulated PPP peers have different addresses.
// Bind by the SDK's interface index so the default route cannot mask a mixup.
#ifdef __ZEPHYR__
#include <zephyr/net/net_if.h>
#define WING_LOG printk
#else
#include <esp_netif.h>
#include <freertos/semphr.h>
#define WING_LOG esp_rom_printf
#endif

static bool boundEcho(int index, bool auxiliary)
{
    const char *address = auxiliary ? "198.51.100.1" : "192.0.2.1";
    const char *payload = auxiliary ? "pf-auxiliary" : "pf-primary";
    const int length = strlen(payload);
    char reply[24];
#ifdef __ZEPHYR__
    net_if *iface = net_if_get_by_index(index);
    net_ifreq device = {};
    if (!iface || net_if_get_name(iface, device.ifr_name, sizeof(device.ifr_name)) <= 0)
        return false;
    net_sockaddr_in peer = {};
    peer.sin_family = NET_AF_INET;
    peer.sin_port = net_htons(7);
    if (net_addr_pton(NET_AF_INET, address, &peer.sin_addr) != 0) return false;
    zsock_pollfd poll = {};
    poll.fd = zsock_socket(NET_AF_INET, NET_SOCK_DGRAM, NET_IPPROTO_UDP);
    poll.events = ZSOCK_POLLIN;
    if (poll.fd < 0) return false;
    bool ok = !zsock_setsockopt(poll.fd, ZSOCK_SOL_SOCKET, ZSOCK_SO_BINDTODEVICE,
                                &device, sizeof(device)) &&
              !zsock_connect(poll.fd, reinterpret_cast<net_sockaddr *>(&peer), sizeof(peer)) &&
              zsock_send(poll.fd, payload, length, 0) == length &&
              zsock_poll(&poll, 1, 3000) > 0 &&
              zsock_recv(poll.fd, reply, sizeof(reply), 0) == length;
    zsock_close(poll.fd);
#else
    // ESP-IDF 5.2 can build without lwIP's optional if_indextoname support.
    auto iface = esp_netif_find_if([](esp_netif_t *candidate, void *arg) {
        return esp_netif_get_netif_impl_index(candidate) == *static_cast<int *>(arg);
    }, &index);
    ifreq device = {};
    if (!iface || esp_netif_get_netif_impl_name(iface, device.ifr_name) != ESP_OK) return false;
    sockaddr_in peer = {};
    peer.sin_family = AF_INET;
    peer.sin_port = htons(7);
    peer.sin_addr.s_addr = inet_addr(address);
    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (fd < 0) return false;
    timeval timeout = {3, 0};
    bool ok = !setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) &&
              !setsockopt(fd, SOL_SOCKET, SO_BINDTODEVICE, &device, sizeof(device)) &&
              !connect(fd, reinterpret_cast<sockaddr *>(&peer), sizeof(peer)) &&
              send(fd, payload, length, 0) == length &&
              recv(fd, reply, sizeof(reply), 0) == length;
    close(fd);
#endif
    return ok && !memcmp(payload, reply, length);
}

#define VERIFY_WINGS(expr) do { if (!(expr)) { \
    WING_LOG("FAIL two Wings %d %s\n", __LINE__, #expr); return false; } } while (0)

// Exercise the other modem from a second task while shutdown is blocked.
// The trace also checks that this packet follows the stalled power command.
struct Probe
{
    SIM7080G &active;
    SIM7080G &busy;
    int index;
    bool passed;
#ifndef __ZEPHYR__
    SemaphoreHandle_t done;
#endif

    bool exercise()
    {
        SIM7080G::Status status;
        int current;
        return busy.getStatus(status) == Result::LockFailed &&
               active.getInterfaceIndex(current) == Result::Ok && current == index &&
               boundEcho(current, false) && busy.getStatus(status) == Result::LockFailed;
    }
};

#ifdef __ZEPHYR__
K_THREAD_STACK_DEFINE(probeStack, 4096);
static k_thread probeThread;

static void probeLink(void *arg, void *, void *)
{
    Probe &probe = *static_cast<Probe *>(arg);
    probe.passed = probe.exercise();
}
#else
static void probeLink(void *arg)
{
    Probe &probe = *static_cast<Probe *>(arg);
    vTaskDelay(pdMS_TO_TICKS(5000));
    probe.passed = probe.exercise();
    xSemaphoreGive(probe.done);
    vTaskDelete(nullptr);
}
#endif

static bool stalledShutdown(SIM7080G &active, SIM7080G &busy, int index,
                            SIM7080G::ShutdownReport &report)
{
#ifdef __ZEPHYR__
    Probe probe{active, busy, index, false};
    k_tid_t task = k_thread_create(&probeThread, probeStack, K_THREAD_STACK_SIZEOF(probeStack),
                                   probeLink, &probe, nullptr, nullptr, 5, 0, K_SECONDS(5));
    Result rc = busy.shutdown(&report);
    k_thread_join(task, K_FOREVER);
#else
    Probe probe{active, busy, index, false, xSemaphoreCreateBinary()};
    if (!probe.done) return false;
    if (xTaskCreate(probeLink, "wing-probe", 4096, &probe, 3, nullptr) != pdPASS)
    {
        vSemaphoreDelete(probe.done);
        return false;
    }
    Result rc = busy.shutdown(&report);
    xSemaphoreTake(probe.done, portMAX_DELAY);
    vSemaphoreDelete(probe.done);
#endif
    VERIFY_WINGS(rc == Result::Timeout && probe.passed);
    WING_LOG("PASS concurrent access\n");
    return true;
}

static bool twoWings(SIM7080G &primary, bool hung)
{
    using Supply = SIM7080G::Supply;
    using Mode = SIM7080G::Mode;
    using PowerDown = SIM7080G::PowerDown;
#ifdef __ZEPHYR__
    const SIM7080G::Port port{DEVICE_DT_GET(DT_NODELABEL(aux_wing))};
#else
    constexpr SIM7080G::Port port{0, 12, 13, 5, 6, 7, 11, 14};
    // Reject both a shared control line and a duplicated pin in a mapping.
    SIM7080G collision{{0, 12, 13, 18, 6, 7, 11, 14}, Supply::Boost};
    SIM7080G invalid{{0, 12, 13, 5, 6, 7, 11, 11}, Supply::Boost};
    VERIFY_WINGS(collision.startFromKnownOff() == Result::InvalidState);
    VERIFY_WINGS(invalid.attach() == Result::InvalidArg);
#endif
    SIM7080G secondary{port, Supply::Boost};
    SIM7080G::Identity id;
    VERIFY_WINGS(secondary.startFromKnownOff() == Result::Ok);
    VERIFY_WINGS(secondary.getIdentity(id) == Result::Ok);
    VERIFY_WINGS(!strcmp(id.firmware, "Revision:1951B02SIM7080-AUX"));
    VERIFY_WINGS(secondary.allowUartSleep() == Result::Ok);
    VERIFY_WINGS(primary.getIdentity(id) == Result::Ok);
    VERIFY_WINGS(!strcmp(id.firmware, "Revision:1951B02SIM7080"));
    VERIFY_WINGS(secondary.wakeUart() == Result::Ok);
    WING_LOG("PASS independent UARTs\n");

    VERIFY_WINGS(primary.connect("test.apn", 30000) == Result::Ok);
    VERIFY_WINGS(secondary.connect("aux.apn", 30000) == Result::Ok);
    int first, second;
    VERIFY_WINGS(primary.getInterfaceIndex(first) == Result::Ok);
    VERIFY_WINGS(secondary.getInterfaceIndex(second) == Result::Ok);
    VERIFY_WINGS(first > 0 && second > 0 && first != second);
    {
        SIM7080G duplicate{port, Supply::Bypass};
        VERIFY_WINGS(duplicate.startFromKnownOff() == Result::InvalidState);
        VERIFY_WINGS(duplicate.shutdown() == Result::InvalidState);
        VERIFY_WINGS(duplicate.detach() == Result::InvalidState);
    }
    VERIFY_WINGS(boundEcho(first, false));
    VERIFY_WINGS(boundEcho(second, true));
    WING_LOG("PASS simultaneous PPP %d %d\n", first, second);

    SIM7080G &leaving = hung ? secondary : primary;
    SIM7080G &remaining = hung ? primary : secondary;
    SIM7080G::Status status;
    SIM7080G::ShutdownReport report;
    if (hung)
        VERIFY_WINGS(stalledShutdown(remaining, leaving, first, report));
    else
        VERIFY_WINGS(leaving.shutdown(&report) == Result::Ok);
    VERIFY_WINGS(report.powerDown == (hung ? PowerDown::Unconfirmed : PowerDown::Confirmed));
    VERIFY_WINGS(report.latch == (hung ? Result::NotReady : Result::Ok));
    VERIFY_WINGS(report.cleanup == Result::Ok);
    VERIFY_WINGS(leaving.getStatus(status) == Result::Ok && status.mode == Mode::Detached);
    VERIFY_WINGS(remaining.getStatus(status) == Result::Ok && status.mode == Mode::Data && status.hasIpv4);
    int stillActive;
    VERIFY_WINGS(remaining.getInterfaceIndex(stillActive) == Result::Ok);
    VERIFY_WINGS(stillActive == (hung ? first : second));
    VERIFY_WINGS(boundEcho(stillActive, !hung));
    WING_LOG("PASS surviving PPP\n");
    VERIFY_WINGS(remaining.disconnect() == Result::Ok);
    VERIFY_WINGS(remaining.getIdentity(id) == Result::Ok);
    VERIFY_WINGS((strstr(id.firmware, "-AUX") != nullptr) == !hung);
    VERIFY_WINGS(remaining.shutdown(&report) == Result::Ok);
    VERIFY_WINGS(report.powerDown == PowerDown::Confirmed && report.latch == Result::Ok);
    return true;
}

#undef VERIFY_WINGS
#undef WING_LOG
