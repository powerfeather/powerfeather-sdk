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

#include "Wings/SIM7080G/Response.h"

#include <zephyr/drivers/cellular.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/modem/pipelink.h>
#include <zephyr/net/net_if.h>
#include <zephyr/pm/device_runtime.h>

#define DT_DRV_COMPAT powerfeather_sim7080g_wing

extern "C"
{
#define WING_DECLARE(inst) MODEM_PIPELINK_DT_INST_DECLARE(inst, wing_at);
    DT_INST_FOREACH_STATUS_OKAY(WING_DECLARE)
    struct net_if *powerfeather_sim7080g_iface(const device *modem);
    void powerfeather_sim7080g_poll(const device *modem, bool enable);
    bool powerfeather_sim7080g_parked(const device *modem);
    int powerfeather_sim7080g_shutdown(const device *modem, bool *sent, bool *confirmed);
    int powerfeather_sim7080g_finish_close(const device *modem);
}

#if defined(CONFIG_SOC_SERIES_ESP32S3)
#include <zephyr/dt-bindings/pinctrl/esp-pinctrl-common.h>
// The ESP32-S3 UART driver applies the first pinctrl state during boot.
// Include every pin in that state, across both GPIO banks.
#define WING_UART_PIN(node, prop, idx) \
    | BIT64((DT_PROP_BY_IDX(node, prop, idx) >> ESP32_PIN_NUM_SHIFT) & ESP32_PIN_NUM_MASK)
#define WING_UART_PINS(inst) \
    (0 DT_FOREACH_CHILD_VARGS(DT_PHANDLE(DT_INST_BUS(inst), pinctrl_0), \
                              DT_FOREACH_PROP_ELEM, pinmux, WING_UART_PIN)),
#else
// On other SoCs the board must supply independent UART pinctrl routes.
#define WING_UART_PINS(inst)
#endif

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    struct Context
    {
        const device *modem;
        const device *uart;
        modem_pipelink *link;
        gpio_dt_spec pins[5]; // Physical levels in Pin order, including active-low RI.
#if defined(CONFIG_SOC_SERIES_ESP32S3)
        uint64_t uartPins;
#endif
        modem_pipe *channel;
        bool resumed;
        bool closing;
        bool dtrHigh;
        bool claimed;
    };

#define WING_CONTEXT(inst) \
    { DEVICE_DT_INST_GET(inst), DEVICE_DT_GET(DT_INST_BUS(inst)), \
      MODEM_PIPELINK_DT_INST_GET(inst, wing_at), \
      { GPIO_DT_SPEC_INST_GET(inst, key_gpios), GPIO_DT_SPEC_INST_GET(inst, clock_gpios), \
        GPIO_DT_SPEC_INST_GET(inst, dtr_gpios), GPIO_DT_SPEC_INST_GET(inst, status_gpios), \
        GPIO_DT_SPEC_INST_GET(inst, ring_gpios) }, \
      WING_UART_PINS(inst) nullptr, false, false, false, false },

    static Context contexts[] = { DT_INST_FOREACH_STATUS_OKAY(WING_CONTEXT) };
    static k_spinlock claimLock;

    SIM7080G::Port defaultPort()
    {
#if DT_NODE_HAS_STATUS_OKAY(DT_ALIAS(powerfeather_wing))
        return {DEVICE_DT_GET(DT_ALIAS(powerfeather_wing))};
#elif DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) == 1
        return {DEVICE_DT_INST_GET(0)};
#else
        return {nullptr};
#endif
    }

    static bool samePin(const gpio_dt_spec &a, const gpio_dt_spec &b)
    {
        return a.port == b.port && a.pin == b.pin;
    }

    static bool validWiring(const Context &ctx)
    {
        for (size_t i = 0; i < ARRAY_SIZE(ctx.pins); ++i)
        {
            const auto &pin = ctx.pins[i];
            const auto *config = static_cast<const gpio_driver_config *>(pin.port->config);
            if ((pin.dt_flags & GPIO_ACTIVE_LOW) ||
                !gpio_port_pin_is_supported(config->port_pin_mask, pin.pin)) return false;
            for (size_t j = 0; j < i; ++j)
                if (samePin(pin, ctx.pins[j])) return false;
#if defined(CONFIG_SOC_SERIES_ESP32S3)
            unsigned pad = pin.pin;
            if (pin.port == DEVICE_DT_GET_OR_NULL(DT_NODELABEL(gpio1))) pad += 32;
            else if (pin.port != DEVICE_DT_GET(DT_NODELABEL(gpio0))) continue;
            // UART pinctrl can already be active before either Wing is claimed.
            for (const auto &other : contexts)
                if (other.uartPins & BIT64(pad)) return false;
#endif
        }
#if defined(CONFIG_SOC_SERIES_ESP32S3)
        if (__builtin_popcountll(ctx.uartPins) < 2) return false;
        for (const auto &other : contexts)
            if (&ctx != &other && ctx.uart != other.uart && (ctx.uartPins & other.uartPins))
                return false;
#endif
        return true;
    }

    static bool conflicts(const Context &ctx)
    {
        for (const auto &other : contexts)
        {
            if (&other == &ctx || (!other.claimed && !other.resumed && !other.closing)) continue;
            if (ctx.uart == other.uart) return true;
            for (const auto &pin : ctx.pins)
                for (const auto &used : other.pins)
                    if (samePin(pin, used)) return true;
        }
        return false;
    }

    Result claim(const SIM7080G::Port &wiring, Context *&context)
    {
        for (auto &ctx : contexts)
        {
            if (ctx.modem != wiring.device) continue;
            if (!validWiring(ctx)) return Result::InvalidArg;
            // Only admission is shared. No GPIO, UART or PM calls under this lock.
            auto key = k_spin_lock(&claimLock);
            bool granted = !ctx.claimed && !conflicts(ctx);
            if (granted) ctx.claimed = true;
            k_spin_unlock(&claimLock, key);
            if (!granted) return Result::InvalidState;
            context = &ctx;
            return Result::Ok;
        }
        return Result::InvalidArg;
    }

    void unclaim(Context &ctx)
    {
        auto key = k_spin_lock(&claimLock);
        ctx.claimed = false;
        k_spin_unlock(&claimLock, key);
    }

    Result prepare(Context &ctx)
    {
        if (!device_is_ready(ctx.modem) || !device_is_ready(ctx.uart) ||
            !pm_device_runtime_is_enabled(ctx.modem))
        {
            return Result::NotReady;
        }
        // A failed PM put retains the reference. Finish the old session
        // before touching a power control or admitting another owner.
        if (ctx.resumed || ctx.closing)
        {
            Result result = close(ctx);
            if (result != Result::Ok) return result;
        }
        if (pm_device_runtime_usage(ctx.modem) != 0 ||
            net_if_is_admin_up(powerfeather_sim7080g_iface(ctx.modem))) return Result::InvalidState;
        for (const auto &pin : ctx.pins)
            if (!gpio_is_ready_dt(&pin)) return Result::NotReady;
        for (size_t i = 0; i < ARRAY_SIZE(ctx.pins); ++i)
        {
            auto mode = i <= static_cast<size_t>(Pin::Dtr) ? GPIO_OUTPUT_LOW : GPIO_INPUT;
            if (gpio_pin_configure_dt(&ctx.pins[i], mode)) return Result::Failure;
        }
        ctx.dtrHigh = false;
        return Result::Ok;
    }

    void release(Context &ctx)
    {
        // Never clock a high key level into the supply latch on detach.
        write(ctx, Pin::Clock, false);
        write(ctx, Pin::Key, false);
    }

    Result write(Context &ctx, Pin pin, bool high)
    {
        if (pin != Pin::Key && pin != Pin::Clock && pin != Pin::Dtr)
        {
            return Result::InvalidArg;
        }
        const auto &io = ctx.pins[static_cast<size_t>(pin)];
        if (!gpio_is_ready_dt(&io)) return Result::NotReady;
#if defined(CONFIG_SOC_SERIES_ESP32S3)
        if (io.port == DEVICE_DT_GET_OR_NULL(DT_NODELABEL(gpio1)))
        {
            // Zephyr 4.5.1's pin configuration path uses the GPIO peripheral
            // base and absolute pad number, including D11 (GPIO45). Its port
            // write path uses the second bank's separate devicetree address.
            const auto level = high ? GPIO_OUTPUT_HIGH : GPIO_OUTPUT_LOW;
            if (gpio_pin_configure_dt(&io, level)) return Result::Failure;
        }
        else
#endif
        {
            if (gpio_pin_set_raw(io.port, io.pin, high)) return Result::Failure;
        }
        if (pin == Pin::Dtr) ctx.dtrHigh = high;
        return Result::Ok;
    }

    Result read(Context &ctx, Pin pin, bool &high)
    {
        if (pin != Pin::Status && pin != Pin::Ring)
        {
            return Result::InvalidArg;
        }
        const auto &io = ctx.pins[static_cast<size_t>(pin)];
        if (!gpio_is_ready_dt(&io))
        {
            return Result::NotReady;
        }
        int level = gpio_pin_get_raw(io.port, io.pin);
        if (level < 0)
        {
            return Result::Failure;
        }
        high = level != 0;
        return Result::Ok;
    }

    void delayMs(uint32_t ms) { k_sleep(K_MSEC(ms)); }
    uint32_t nowMs() { return k_uptime_get_32(); }

    bool ready(Context &ctx)
    {
        return ctx.channel && modem_pipelink_is_connected(ctx.link);
    }

    static Result finishClose(Context &ctx, int pmResult)
    {
        ctx.resumed = pmResult < 0;
        if (ctx.resumed) return Result::Failure;
        ctx.closing = powerfeather_sim7080g_finish_close(ctx.modem) != 0;
        return ctx.closing ? Result::Failure : Result::Ok;
    }

    static Result suspend(Context &ctx)
    {
        if (ctx.resumed)
        {
            ctx.channel = nullptr;
            return finishClose(ctx, pm_device_runtime_put(ctx.modem));
        }
        return ctx.closing ? finishClose(ctx, 0) : Result::Ok;
    }

    Result close(Context &ctx)
    {
        if (!ctx.resumed) return suspend(ctx);
        // Temporarily wake the UART for the CMUX disconnect handshake.
        const bool sleeping = ctx.dtrHigh;
        if (sleeping)
        {
            if (write(ctx, Pin::Dtr, false) != Result::Ok) return Result::Failure;
            delayMs(100);
        }
        Result result = disconnect(ctx, 2000);
        Result closed = suspend(ctx);
        if (sleeping && write(ctx, Pin::Dtr, true) != Result::Ok) return Result::Failure;
        return result == Result::Ok ? closed : result;
    }

    Result open(Context &ctx, uint32_t timeoutMs)
    {
        if (ctx.resumed)
        {
            return ready(ctx) ? Result::Ok : Result::InvalidState;
        }
        // An already admitted interface can trigger a dial when the driver resumes.
        if (net_if_is_admin_up(powerfeather_sim7080g_iface(ctx.modem)))
        {
            return Result::InvalidState;
        }
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        powerfeather_sim7080g_poll(ctx.modem, false);
        if (pm_device_runtime_get(ctx.modem) < 0)
        {
            return Result::Failure;
        }
        ctx.resumed = true;
        while (!sys_timepoint_expired(deadline))
        {
            if (modem_pipelink_is_connected(ctx.link))
            {
                auto *pipe = modem_pipelink_get_pipe(ctx.link);
                int rc = modem_pipe_open(pipe, sys_timepoint_timeout(deadline));
                if (rc == 0)
                {
                    ctx.channel = pipe;
                    return Result::Ok;
                }
                close(ctx);
                return rc == -EAGAIN ? Result::Timeout : Result::Failure;
            }
            delayMs(10);
        }
        close(ctx);
        return Result::Timeout;
    }

    static Result send(Context &ctx, const char *data, k_timepoint_t deadline)
    {
        size_t left = strlen(data);
        while (left)
        {
            if (!ready(ctx))
            {
                return Result::NotReady;
            }
            if (sys_timepoint_expired(deadline))
            {
                return Result::Timeout;
            }
            int n = modem_pipe_transmit(ctx.channel, reinterpret_cast<const uint8_t *>(data), left);
            if (n < 0)
            {
                return Result::Failure;
            }
            if (!n)
            {
                delayMs(2);
            }
            data += n;
            left -= n;
        }
        return Result::Ok;
    }

    // The SMS prompt has no line delimiter and the body ends with Ctrl-Z.
    // Handle both phases on DLCI 3, leaving Zephyr's control and PPP pipes alone.
    static Result exchange(Context &ctx, const char *text, Response &reply, k_timepoint_t deadline)
    {
        // A transport error can leave a partial line or late reply in the
        // pipe. Only a final modem response permits reuse of the channel.
        auto interrupted = [&ctx, &reply](Result result, bool terminatorSent) {
            if (reply.needsEscape(terminatorSent) && ready(ctx))
            {
                const uint8_t escape = 0x1b;
                modem_pipe_transmit(ctx.channel, &escape, 1);
            }
            ctx.channel = nullptr;
            return result;
        };
        Result rc = send(ctx, text, deadline);
        if (rc == Result::Ok)
        {
            rc = send(ctx, reply.terminator(), deadline);
        }
        if (rc != Result::Ok)
        {
            return interrupted(rc, false);
        }
        while (!sys_timepoint_expired(deadline))
        {
            if (!ready(ctx))
            {
                return interrupted(Result::NotReady, true);
            }
            uint8_t data[128];
            int n = modem_pipe_receive(ctx.channel, data, sizeof(data));
            if (n < 0)
            {
                return interrupted(Result::Failure, true);
            }
            if (n == 0)
            {
                delayMs(2);
                continue;
            }
            rc = reply.feed(data, n);
            if (rc != Result::NotReady)
            {
                return rc;
            }
        }
        return interrupted(Result::Timeout, true);
    }

    Result powerDown(Context &ctx, bool &sent)
    {
        sent = false;
        if (!ready(ctx)) return Result::NotReady;
        if (net_if_is_admin_up(powerfeather_sim7080g_iface(ctx.modem))) return Result::InvalidState;
        bool confirmed;
        ctx.channel = nullptr;
        int rc = powerfeather_sim7080g_shutdown(ctx.modem, &sent, &confirmed);
        // close() joins UART teardown independently of the power-down reply.
        ctx.resumed = rc < 0;
        ctx.closing = !ctx.resumed;
        if (rc < 0 && !confirmed) return Result::Failure;
        return confirmed ? Result::Ok : Result::Timeout;
    }

    int interfaceIndex(Context &ctx)
    {
        return net_if_get_by_iface(powerfeather_sim7080g_iface(ctx.modem));
    }

    Result command(Context &ctx, const char *request, char *out, size_t size, uint32_t timeoutMs,
                   const char *smsBody, SmsList *list)
    {
        if (!ready(ctx))
        {
            return Result::NotReady;
        }
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        if (!strcmp(request, "AT+CSCLK=1"))
        {
            while (!powerfeather_sim7080g_parked(ctx.modem))
            {
                if (!ready(ctx) || sys_timepoint_expired(deadline)) return Result::NotReady;
                delayMs(10);
            }
        }
        Result rc;
        {
            Response reply(request, out, size, smsBody ? Phase::SmsPrompt : Phase::Command, list);
            rc = exchange(ctx, request, reply, deadline);
        }
        if (smsBody && rc == Result::Ok)
        {
            Response finalReply(request, out, size, Phase::SmsBody);
            rc = exchange(ctx, smsBody, finalReply, deadline);
        }
        return rc;
    }

    bool connected(Context &ctx)
    {
        auto *iface = powerfeather_sim7080g_iface(ctx.modem);
        if (!ready(ctx) || !net_if_is_up(iface))
        {
            return false;
        }
        const auto *ip = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
        return ip && !net_ipv4_is_addr_unspecified(ip);
    }

    Result disconnect(Context &ctx, uint32_t timeoutMs)
    {
        auto *iface = powerfeather_sim7080g_iface(ctx.modem);
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        powerfeather_sim7080g_poll(ctx.modem, false);
        int rc = net_if_down(iface);
        if (rc && rc != -EALREADY)
        {
            // Unanswered LCP termination can leave the interface admitted.
            // Stop CMUX to prevent redial, then retry after carrier loss.
            suspend(ctx);
            net_if_down(iface);
            return Result::Failure;
        }
        while (net_if_is_carrier_ok(iface))
        {
            if (sys_timepoint_expired(deadline))
            {
                ctx.channel = nullptr;
                return Result::Timeout;
            }
            delayMs(10);
        }
        return Result::Ok;
    }

    Result connect(Context &ctx, const char *apn, uint32_t timeoutMs)
    {
        if (!ready(ctx))
        {
            return Result::NotReady;
        }
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        int rc = cellular_set_apn(ctx.modem, apn);
        if (rc && rc != -EALREADY)
        {
            return rc == -EINVAL ? Result::InvalidArg : Result::InvalidState;
        }
        auto *iface = powerfeather_sim7080g_iface(ctx.modem);
        rc = net_if_up(iface);
        if (rc && rc != -EALREADY)
        {
            return Result::Failure;
        }
        bool polling = false;
        while (ready(ctx) && !sys_timepoint_expired(deadline))
        {
            // Start registration polling after CONNECT, once the control
            // script has switched away from the PPP dial channel.
            if (!polling && net_if_is_carrier_ok(iface))
            {
                powerfeather_sim7080g_poll(ctx.modem, true);
                polling = true;
            }
            if (connected(ctx))
            {
                return Result::Ok;
            }
            delayMs(20);
        }
        Result result = ready(ctx) ? Result::Timeout : Result::NotReady;
        // Down cancels Zephyr's chat, but an outstanding ATD can still
        // switch DLCI 2 to PPP. Require a new session before any reuse.
        ctx.channel = nullptr;
        return disconnect(ctx, 2000) == Result::Ok ? result : Result::Failure;
    }
}
}
}
