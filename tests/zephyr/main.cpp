/**
 *  POWERFEATHER 4-CLAUSE LICENSE
 *
 *  Copyright (C) 2026, PowerFeather.
 *
 *  Redistribution and use in source and binary forms, with or without modification,
 *  are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice, this
 *      list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *
 *  3. Neither the name of PowerFeather nor the names of its contributors may be
 *      used to endorse or promote products derived from this software without
 *      specific prior written permission.
 *
 *  4. This software, with or without modification, must only be run on official
 *      PowerFeather boards.
 *
 *  THIS SOFTWARE IS PROVIDED BY POWERFEATHER “AS IS” AND ANY EXPRESS OR IMPLIED
 *  WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 *  MERCHANTABILITY, NONINFRINGEMENT, AND FITNESS FOR A PARTICULAR PURPOSE ARE
 *  DISCLAIMED. IN NO EVENT SHALL POWERFEATHER OR CONTRIBUTORS BE LIABLE FOR ANY
 *  DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 *  (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 *  ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 *  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

// Exercise the real cellular driver against a second Zephyr CMUX on an
// emulated UART, as in Zephyr's tests/drivers/modem/cellular_on_demand_connect.
#include "Wings/SIM7080G.h"
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/serial/uart_emul.h>
#include <zephyr/modem/cmux.h>
#include <zephyr/modem/pipelink.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/ppp.h>
#include <zephyr/pm/device_runtime.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>
#include <string.h>

extern "C"
{
#include <modem_backend_mock.h>
MODEM_PIPELINK_DT_DECLARE(DT_NODELABEL(wing), wing_at);
}

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080G;

static const device *const uart = DEVICE_DT_GET(DT_NODELABEL(wing_uart));
static modem_backend_mock bus;
static modem_cmux peer;
static k_thread pump;
static K_THREAD_STACK_DEFINE(pumpStack, 4096);
static atomic_t stopPeer;
static atomic_t multiplexed;
static atomic_t simReady, allowConnect, dials, contexts, polls, unexpected, terminations;
static atomic_t delayShutdown, confirmShutdown, shutdowns, latchClocks;
static atomic_t failSuspend, ignoreProbe;
static atomic_t interruptSms, ignorePrompt, ignoreReceipt, submissions, cancellations;
static constexpr char smsPdu[] = "0001000281240000029B32";
static const device *const gpio = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static bool dataMode;

// A failed suspend retains the caller's runtime PM reference.
extern "C" int __real_pm_device_runtime_put(const device *dev);
extern "C" int __wrap_pm_device_runtime_put(const device *dev)
{
    if (dev == DEVICE_DT_GET(DT_NODELABEL(wing)) && atomic_cas(&failSuspend, 1, 0))
        return -EIO;
    return __real_pm_device_runtime_put(dev);
}

// A partial write followed by a transport error leaves the modem in the
// SMS editor. Pass the prefix through the actual pipe so the peer sees it.
extern "C" int __real_modem_pipe_transmit_chain(modem_pipe *, const modem_pipe_data_fragment *, size_t);
extern "C" int __wrap_modem_pipe_transmit_chain(modem_pipe *pipe,
                                               const modem_pipe_data_fragment *frags, size_t count)
{
    constexpr size_t prefix = 6;
    if (count == 1 && frags->size == sizeof(smsPdu) - 1 &&
        !memcmp(frags->data, smsPdu, frags->size) && atomic_cas(&interruptSms, 1, 2))
    {
        auto fragment = *frags;
        fragment.size = prefix;
        return __real_modem_pipe_transmit_chain(pipe, &fragment, 1);
    }
    if (count == 1 && frags->size == sizeof(smsPdu) - 1 - prefix &&
        !memcmp(frags->data, smsPdu + prefix, frags->size) && atomic_cas(&interruptSms, 2, 0))
        return -EIO;
    return __real_modem_pipe_transmit_chain(pipe, frags, count);
}

struct Channel
{
    modem_cmux_dlci dlci;
    modem_pipe *pipe;
    uint8_t rx[256];
    char line[96];
    size_t used;
};

// Index zero is the raw UART before CMUX. Channels 1–3 are real DLCIs.
static Channel channels[4];

// Only the RFC 1661/1332 control exchanges needed by this IPv4-only fixture.
// The driver's PPP layer must perform its own negotiation and assign the IP.
static void sendControl(uint16_t protocol, uint8_t code, uint8_t id,
                        const uint8_t *options = nullptr, size_t count = 0)
{
    uint8_t frame[64] = {0xff, 3};
    sys_put_be16(protocol, frame + 2);
    frame[4] = code;
    frame[5] = id;
    sys_put_be16(4 + count, frame + 6);
    if (count) memcpy(frame + 8, options, count);
    sys_put_le16(~crc16_ccitt(0xffff, frame, 8 + count), frame + 8 + count);

    uint8_t wire[2 * sizeof(frame) + 2] = {0x7e};
    size_t n = 1;
    for (size_t i = 0; i < 10 + count; ++i)
    {
        uint8_t byte = frame[i];
        if (byte < 0x20 || byte == 0x7d || byte == 0x7e)
        {
            wire[n++] = 0x7d;
            byte ^= 0x20;
        }
        wire[n++] = byte;
    }
    wire[n++] = 0x7e;
    if (modem_pipe_transmit(channels[2].pipe, wire, n) != static_cast<int>(n))
        atomic_inc(&unexpected);
}

static void handleControl(const uint8_t *frame, size_t size)
{
    if (size < 10 || sys_get_be16(frame) != 0xff03 || sys_get_be16(frame + 6) != size - 6 ||
        crc16_ccitt(0xffff, frame, size) != 0xf0b8)
    {
        atomic_inc(&unexpected);
        return;
    }
    uint16_t protocol = sys_get_be16(frame + 2);
    uint8_t code = frame[4], id = frame[5];
    if (code == PPP_TERMINATE_REQ)
    {
        sendControl(protocol, PPP_TERMINATE_ACK, id);
        if (protocol == PPP_LCP)
        {
            dataMode = false;
            atomic_inc(&terminations);
        }
    }
    if (code != PPP_CONFIGURE_REQ) return;
    if (protocol == PPP_LCP)
    {
        const uint8_t mru[] = {LCP_OPTION_MRU, 4, 5, 0xdc};
        sendControl(protocol, PPP_CONFIGURE_REQ, 1, mru, sizeof(mru));
        sendControl(protocol, PPP_CONFIGURE_ACK, id, frame + 8, size - 10);
    }
    else if (protocol == PPP_IPCP)
    {
        const uint8_t local[] = {IPCP_OPTION_IP_ADDRESS, 6, 192, 0, 2, 1};
        const uint8_t remote[] = {IPCP_OPTION_IP_ADDRESS, 6, 192, 0, 2, 2};
        if (size == 16 && !memcmp(frame + 8, remote, sizeof(remote)))
        {
            sendControl(protocol, PPP_CONFIGURE_ACK, id, remote, sizeof(remote));
        }
        else
        {
            sendControl(protocol, PPP_CONFIGURE_REQ, 2, local, sizeof(local));
            sendControl(protocol, PPP_CONFIGURE_NACK, id, remote, sizeof(remote));
        }
    }
}

static void feedPpp(const uint8_t *data, int count)
{
    static uint8_t frame[64];
    static size_t used;
    static bool escape;
    for (int i = 0; i < count; ++i)
    {
        if (data[i] == 0x7e)
        {
            if (used) handleControl(frame, used);
            used = 0;
            escape = false;
        }
        else if (data[i] == 0x7d)
        {
            escape = true;
        }
        else if (used < sizeof(frame))
        {
            frame[used++] = data[i] ^ (escape ? 0x20 : 0);
            escape = false;
        }
    }
}

static void enter_mux();

static const char *reply(size_t index, const char *line)
{
    if (index == 0)
    {
        if (!strcmp(line, "AT") && atomic_get(&ignoreProbe)) return nullptr;
        if (!strcmp(line, "AT") || !strcmp(line, "ATE0")) return "OK\r\n";
        if (!strcmp(line, "AT+CGSN")) return "359123456789012\r\nOK\r\n";
        if (!strcmp(line, "AT+CMUX=0,0,5,127"))
        {
            enter_mux();
            return nullptr;
        }
        if (!strcmp(line, "AT+CPOWD=1"))
        {
            atomic_inc(&shutdowns);
            gpio_emul_input_set(gpio, 2, 0);
            return atomic_get(&confirmShutdown) ? "NORMAL POWER DOWN\r\n" : "OK\r\n";
        }
    }
    if (index == 1)
    {
        if (!strcmp(line, "AT+CGDCONT=1,\"IP\",\"test.apn\""))
        {
            atomic_inc(&contexts);
            return "OK\r\n";
        }
        if (!strcmp(line, "AT+CEREG?"))
        {
            atomic_inc(&polls);
            return "+CEREG: 1,1\r\nOK\r\n";
        }
    }
    if (index == 2 && !strcmp(line, "ATD*99***1#"))
    {
        atomic_inc(&dials);
        dataMode = atomic_get(&allowConnect);
        return dataMode ? "CONNECT\r\n" : nullptr;
    }
    if (index == 3)
    {
        if (!strcmp(line, "AT")) return "OK\r\n";
        if (!strcmp(line, "AT+CSCLK=1")) return "OK\r\n";
        if (!strcmp(line, "AT+CGMM")) return "AT+CGMM\r\nSIM7080G\r\nOK\r\n";
        if (!strcmp(line, "AT+CGMR")) return "Revision:1951B02SIM7080\r\nOK\r\n";
        if (!atomic_get(&simReady)) return "+CME ERROR: 10\r\n";
        if (!strcmp(line, "AT+CMGF=0")) return "OK\r\n";
        if (!strcmp(line, "AT+CPIN?")) return "+CPIN: READY\r\nOK\r\n";
        if (!strcmp(line, "AT+CEREG?")) return "+CEREG: 1,1\r\nOK\r\n";
        if (!strcmp(line, "AT+CMGS=10")) return atomic_get(&ignorePrompt) ? nullptr : "\r\n> ";
        if (!strcmp(line, smsPdu))
        {
            atomic_inc(&submissions);
            return atomic_get(&ignoreReceipt) ? nullptr : "\r\n+CMGS: 7\r\nOK\r\n";
        }
    }
    atomic_inc(&unexpected);
    return "ERROR\r\n";
}

static void feed(size_t index, const uint8_t *data, int count)
{
    if (index == 2 && dataMode)
    {
        feedPpp(data, count);
        return;
    }
    Channel &ch = channels[index];
    for (int i = 0; i < count; ++i)
    {
        if (index == 3 && data[i] == 0x1b)
        {
            atomic_inc(&cancellations);
            ch.used = 0;
            continue;
        }
        if (data[i] != '\r' && data[i] != 0x1a)
        {
            if (ch.used < sizeof(ch.line) - 1) ch.line[ch.used++] = data[i];
            continue;
        }
        ch.line[ch.used] = '\0';
        ch.used = 0;
        uint8_t terminator = ch.line[0] == '0' ? 0x1a : '\r';
        if (data[i] != terminator) atomic_inc(&unexpected);
        const char *text = reply(index, ch.line);
        if (!text) continue;
        auto *bytes = reinterpret_cast<const uint8_t *>(text);
        int written = index ? modem_pipe_transmit(ch.pipe, bytes, strlen(text))
                            : uart_emul_put_rx_data(uart, bytes, strlen(text));
        if (written != static_cast<int>(strlen(text))) atomic_inc(&unexpected);
    }
}

static void pump_uart()
{
    uint8_t data[256];
    int n = uart_emul_get_tx_data(uart, data, sizeof(data));
    if (n > 0 && gpio_emul_output_get(gpio, 3) == 1) atomic_inc(&unexpected);
    if (!atomic_get(&multiplexed))
    {
        feed(0, data, n);
    }
    else
    {
        if (n > 0) modem_backend_mock_put(&bus, data, n);
        n = modem_backend_mock_get(&bus, data, sizeof(data));
        if (n > 0) uart_emul_put_rx_data(uart, data, n);
        for (size_t i = 1; i < ARRAY_SIZE(channels); ++i)
        {
            n = modem_pipe_receive(channels[i].pipe, data, sizeof(data));
            feed(i, data, n);
        }
    }
}

// net_if_down can block the system workqueue on the PPP interface lock.
// The peer must still deliver Terminate-Ack while that lock is held.
static void run_peer(void *, void *, void *)
{
    while (!atomic_get(&stopPeer))
    {
        pump_uart();
        k_msleep(1);
    }
}

static void cmux_event(modem_cmux *, modem_cmux_event event, void *)
{
    if (event == MODEM_CMUX_EVENT_DISCONNECTED)
    {
        atomic_clear(&multiplexed);
        // Hold the shared modem workqueue beyond the shutdown dispatch window.
        if (atomic_get(&delayShutdown)) k_msleep(6000);
    }
}

static void enter_mux()
{
    // Start each session with fresh DLCI states, even on immediate reattach.
    modem_cmux_release(&peer);
    dataMode = false;
    static uint8_t rx[2048], tx[2048], cmux_rx[512], cmux_tx[512];
    modem_backend_mock_config wire = {rx, sizeof(rx), tx, sizeof(tx), 256};
    auto *pipe = modem_backend_mock_init(&bus, &wire);
    zassert_ok(modem_pipe_open(pipe, K_SECONDS(1)));
    modem_cmux_config config = {};
    config.callback = cmux_event;
    config.receive_buf = cmux_rx;
    config.receive_buf_size = sizeof(cmux_rx);
    config.transmit_buf = cmux_tx;
    config.transmit_buf_size = sizeof(cmux_tx);
    modem_cmux_init(&peer, &config);
    for (uint8_t i = 1; i < ARRAY_SIZE(channels); ++i)
    {
        Channel &ch = channels[i];
        ch.used = 0;
        modem_cmux_dlci_config dlci = {i, ch.rx, sizeof(ch.rx)};
        ch.pipe = modem_cmux_dlci_init(&peer, &ch.dlci, &dlci);
    }
    zassert_ok(modem_cmux_attach(&peer, pipe));
    atomic_set(&multiplexed, 1);
}

static void start_peer()
{
    atomic_clear(&stopPeer);
    k_thread_create(&pump, pumpStack, K_THREAD_STACK_SIZEOF(pumpStack), run_peer,
                    nullptr, nullptr, nullptr, K_PRIO_PREEMPT(1), 0, K_NO_WAIT);
}

static void stop_peer()
{
    atomic_set(&stopPeer, 1);
    zassert_ok(k_thread_join(&pump, K_SECONDS(1)));
    modem_cmux_release(&peer);
    zassert_false(atomic_get(&multiplexed));
}

static void pin_event(const device *port, gpio_callback *, gpio_port_pins_t mask)
{
    if ((mask & BIT(18)) && gpio_emul_output_get(port, 18) == 1) atomic_inc(&unexpected);
    if ((mask & BIT(19)) && gpio_emul_output_get(port, 19) == 1) atomic_inc(&latchClocks);
}

ZTEST(wing, test_wing_lifecycle)
{
    auto *ppp = net_if_get_first_by_type(&NET_L2_GET_NAME(PPP));
    zassert_not_null(ppp);
    static gpio_callback monitor;
    gpio_init_callback(&monitor, pin_event, BIT(18) | BIT(19));
    zassert_ok(gpio_add_callback(gpio, &monitor));
    start_peer();
    zassert_ok(gpio_pin_configure(gpio, 2, GPIO_INPUT));
    zassert_ok(gpio_emul_input_set(gpio, 2, 1));
    using Mode = SIM7080G::Mode;
    using Supply = SIM7080G::Supply;
    SIM7080G::Status status;
    SIM7080G::ShutdownReport report;
    SIM7080G modem{Supply::Boost};
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(gpio_emul_output_get(gpio, 18), 0);
    zassert_equal(gpio_emul_output_get(gpio, 19), 0);
    {
        SIM7080G conflict{{DEVICE_DT_GET(DT_NODELABEL(wing))}, Supply::Bypass};
        zassert_equal(conflict.startFromKnownOff(), Result::InvalidState);
        zassert_equal(conflict.shutdown(), Result::InvalidState);
    }
    SIM7080G::Identity identity;
    zassert_equal(modem.getIdentity(identity), Result::Ok);
    zassert_equal(strcmp(identity.model, "SIM7080G"), 0);
    SIM7080G::SimState sim;
    zassert_equal(modem.getSimState(sim), Result::Ok);
    zassert_equal(sim, SIM7080G::SimState::Absent);
    zassert_equal(modem.connect("test.apn"), Result::NotReady);
    zassert_false(net_if_is_admin_up(ppp));
    zassert_equal(atomic_get(&contexts), 0);
    zassert_equal(atomic_get(&dials), 0);

    atomic_set(&simReady, 1);
    zassert_equal(modem.getSimState(sim), Result::Ok);
    zassert_equal(sim, SIM7080G::SimState::Ready);
    SIM7080G::Registration registration;
    zassert_equal(modem.getRegistration(registration), Result::Ok);
    zassert_equal(registration, SIM7080G::Registration::Home);
    zassert_equal(modem.sendSms("42", "€"), Result::Ok);
    zassert_equal(atomic_get(&submissions), 1);
    zassert_equal(atomic_get(&cancellations), 0);
    zassert_equal(modem.connect("test.apn", 2000), Result::Timeout);
    // The modem can complete a dial even after the local chat was cancelled.
    const uint8_t late[] = "CONNECT\r\n";
    zassert_equal(modem_pipe_transmit(channels[2].pipe, late, sizeof(late) - 1), sizeof(late) - 1);
    k_msleep(100);
    zassert_equal(modem.allowUartSleep(), Result::InvalidState);
    zassert_equal(modem.connect("test.apn", 2000), Result::InvalidState);
    zassert_equal(atomic_get(&contexts), 1);
    zassert_equal(atomic_get(&dials), 1);
    zassert_false(net_if_is_admin_up(ppp));
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_false(status.hasIpv4);
    zassert_equal(status.mode, Mode::RecoveryRequired);
    zassert_equal(modem.detach(), Result::Ok);
    stop_peer();
    start_peer();
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(modem.getIdentity(identity), Result::Ok);
    zassert_equal(modem.allowUartSleep(), Result::Ok);
    zassert_equal(gpio_emul_output_get(gpio, 3), 1);
    k_msleep(3000);
    zassert_equal(atomic_get(&polls), 0);
    zassert_equal(modem.wakeUart(), Result::Ok);
    zassert_equal(gpio_emul_output_get(gpio, 3), 0);

    atomic_set(&allowConnect, 1);
    zassert_equal(modem.connect("test.apn", 15000), Result::Ok);
    zassert_true(atomic_get(&polls) > 0);
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_true(status.hasIpv4);
    zassert_equal(status.mode, Mode::Data);
    int index;
    zassert_equal(modem.getInterfaceIndex(index), Result::Ok);
    zassert_equal(index, net_if_get_by_iface(ppp));
    const auto *ip = net_if_ipv4_get_global_addr(ppp, NET_ADDR_PREFERRED);
    zassert_not_null(ip);
    const uint8_t expected[] = {192, 0, 2, 2};
    zassert_mem_equal(ip->s4_addr, expected, sizeof(expected));
    // DLCI 3 availability and the IPv4 address on DLCI 2 are independent.
    auto *at = MODEM_PIPELINK_DT_GET(DT_NODELABEL(wing), wing_at);
    modem_pipelink_notify_disconnected(at);
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_true(status.hasIpv4);
    zassert_equal(status.mode, Mode::Data);
    modem_pipelink_notify_connected(at);
    Result disconnected = modem.disconnect();
    zassert_equal(disconnected, Result::Ok, "rc=%d terminations=%ld unexpected=%ld",
                  static_cast<int>(disconnected), (long)atomic_get(&terminations),
                  (long)atomic_get(&unexpected));
    zassert_equal(modem.allowUartSleep(), Result::Ok);
    zassert_equal(gpio_emul_output_get(gpio, 3), 1);
    k_msleep(3000);
    zassert_equal(modem.wakeUart(), Result::Ok);
    zassert_equal(atomic_get(&terminations), 1);
    zassert_false(net_if_is_admin_up(ppp));
    zassert_equal(atomic_get(&dials), 2);
    zassert_equal(modem.getIdentity(identity), Result::Ok);
    modem_pipelink_notify_disconnected(at);
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_equal(status.mode, Mode::RecoveryRequired);
    modem_pipelink_notify_connected(at);
    zassert_equal(modem.getIdentity(identity), Result::InvalidState);
    zassert_equal(modem.detach(), Result::Ok);
    stop_peer();
    zassert_equal(atomic_get(&shutdowns), 0);
    zassert_equal(atomic_get(&latchClocks), 0);

    // When submission is interrupted, an AT command could become SMS text.
    // Cancel before Ctrl-Z and require a fresh session even after cancellation.
    atomic_t *faults[] = {&interruptSms, &ignorePrompt, &ignoreReceipt};
    for (auto *fault : faults)
    {
        atomic_clear(&cancellations);
        atomic_clear(&submissions);
        start_peer();
        zassert_equal(modem.attach(), Result::Ok);
        atomic_set(fault, 1);
        const Result expected = fault == &interruptSms ? Result::Failure : Result::Timeout;
        zassert_equal(modem.sendSms("42", "€"), expected);
        if (fault == &interruptSms) zassert_equal(atomic_get(fault), 0);
        atomic_clear(fault);
        k_msleep(100);
        // Only the case with a lost receipt reached Ctrl-Z. Retrying it
        // could create a duplicate.
        zassert_equal(atomic_get(&cancellations), fault == &ignoreReceipt ? 0 : 1);
        zassert_equal(atomic_get(&submissions), fault == &ignoreReceipt ? 1 : 0);
        zassert_equal(modem.getIdentity(identity), Result::InvalidState);
        zassert_equal(modem.shutdown(&report), Result::InvalidState);
        zassert_equal(report.powerDown, SIM7080G::PowerDown::NotAttempted);
        zassert_equal(report.cleanup, Result::Ok);
        stop_peer();
    }

    // After a failed PM put, retry the outstanding release on the next init.
    start_peer();
    zassert_equal(modem.attach(), Result::Ok);
    atomic_set(&failSuspend, 1);
    zassert_equal(modem.detach(), Result::Failure);
    zassert_equal(pm_device_runtime_usage(DEVICE_DT_GET(DT_NODELABEL(wing))), 1);
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(modem.detach(), Result::Ok);
    zassert_equal(pm_device_runtime_usage(DEVICE_DT_GET(DT_NODELABEL(wing))), 0);
    stop_peer();

    // A local CMUX close event does not prove that the peer is in AT mode.
    start_peer();
    zassert_equal(modem.attach(), Result::Ok);
    atomic_set(&ignoreProbe, 1);
    zassert_equal(modem.shutdown(&report), Result::Timeout);
    atomic_clear(&ignoreProbe);
    zassert_equal(report.cleanup, Result::Ok);
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_equal(status.mode, Mode::Detached);
    stop_peer();
    zassert_equal(atomic_get(&shutdowns), 0);
    zassert_equal(atomic_get(&latchClocks), 0);

    // A delayed driver cannot start shutdown after the one-shot request expires.
    start_peer();
    atomic_set(&delayShutdown, 1);
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(modem.shutdown(&report), Result::Timeout);
    zassert_equal(report.cleanup, Result::Ok);
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_equal(status.mode, Mode::Detached);
    stop_peer();
    atomic_clear(&delayShutdown);
    zassert_equal(atomic_get(&shutdowns), 0);
    zassert_equal(atomic_get(&latchClocks), 0);

    // Neither OK nor a low translated STATUS proves the modem is off.
    start_peer();
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(modem.shutdown(&report), Result::Timeout);
    zassert_equal(atomic_get(&shutdowns), 1);
    zassert_equal(atomic_get(&latchClocks), 0);
    zassert_equal(report.cleanup, Result::Ok);
    zassert_equal(modem.getStatus(status), Result::Ok);
    zassert_equal(status.mode, Mode::Detached);
    stop_peer();

    // A fresh session must not inherit a stale shutdown request.
    start_peer();
    zassert_ok(gpio_emul_input_set(gpio, 2, 1));
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(modem.allowUartSleep(), Result::Ok);
    zassert_equal(modem.detach(), Result::Ok);
    zassert_equal(gpio_emul_output_get(gpio, 3), 1);
    stop_peer();
    zassert_equal(atomic_get(&shutdowns), 1);
    zassert_equal(atomic_get(&latchClocks), 0);

    start_peer();
    atomic_set(&confirmShutdown, 1);
    zassert_equal(modem.attach(), Result::Ok);
    zassert_equal(modem.shutdown(&report), Result::Ok);
    zassert_equal(report.powerDown, SIM7080G::PowerDown::Confirmed);
    zassert_equal(report.latch, Result::Ok);
    stop_peer();
    zassert_equal(atomic_get(&shutdowns), 2);
    zassert_equal(atomic_get(&latchClocks), 1);
    zassert_equal(atomic_get(&dials), 2);
    zassert_equal(atomic_get(&unexpected), 0);
    zassert_equal(gpio_emul_output_get(gpio, 18), 0);
    zassert_equal(gpio_emul_output_get(gpio, 19), 0);
    zassert_ok(gpio_remove_callback(gpio, &monitor));
}

ZTEST_SUITE(wing, nullptr, nullptr, nullptr, nullptr, nullptr);
