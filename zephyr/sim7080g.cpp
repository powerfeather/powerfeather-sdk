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

#define WING DT_COMPAT_GET_ANY_STATUS_OKAY(powerfeather_sim7080g_wing)

extern "C"
{
    MODEM_PIPELINK_DT_DECLARE(WING, wing_at);
    struct net_if *powerfeather_sim7080g_iface(void);
    void powerfeather_sim7080g_poll(bool enable);
    bool powerfeather_sim7080g_parked(void);
    int powerfeather_sim7080g_shutdown(bool *confirmed);
    int powerfeather_sim7080g_finish_close(void);
}

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    static const device *const modem = DEVICE_DT_GET(WING);
    static modem_pipelink *const link = MODEM_PIPELINK_DT_GET(WING, wing_at);
    static modem_pipe *channel;
    static bool resumed;
    static bool closing;
    static bool dtrHigh;

    // Physical pin levels in Pin enum order. No logical inversion on RI.
    static const gpio_dt_spec pins[] = {
        GPIO_DT_SPEC_GET(WING, key_gpios),
        GPIO_DT_SPEC_GET(WING, clock_gpios),
        GPIO_DT_SPEC_GET(WING, dtr_gpios),
        GPIO_DT_SPEC_GET(WING, status_gpios),
        GPIO_DT_SPEC_GET(WING, ring_gpios),
    };

    Result prepare()
    {
        if (!device_is_ready(modem) || !pm_device_runtime_is_enabled(modem))
        {
            return Result::NotReady;
        }
        // A failed PM put retains the reference. Finish the old session
        // before touching a power control or admitting another owner.
        if (resumed || closing)
        {
            Result result = close();
            if (result != Result::Ok) return result;
        }
        if (pm_device_runtime_usage(modem) != 0) return Result::InvalidState;
        for (size_t i = 0; i < ARRAY_SIZE(pins); ++i)
        {
            auto mode = i <= static_cast<size_t>(Pin::Dtr) ? GPIO_OUTPUT_LOW : GPIO_INPUT;
            if (!gpio_is_ready_dt(&pins[i]) || gpio_pin_configure_dt(&pins[i], mode))
            {
                return Result::Failure;
            }
        }
        dtrHigh = false;
        return Result::Ok;
    }

    void release()
    {
        // Never clock a high key level into the supply latch on detach.
        write(Pin::Clock, false);
        write(Pin::Key, false);
    }

    Result write(Pin pin, bool high)
    {
        if (pin != Pin::Key && pin != Pin::Clock && pin != Pin::Dtr)
        {
            return Result::InvalidArg;
        }
        const auto &io = pins[static_cast<size_t>(pin)];
#if defined(CONFIG_SOC_SERIES_ESP32S3)
        if (pin == Pin::Clock)
        {
            // D11 is GPIO45. Zephyr 4.5.1's pin configuration path uses the
            // GPIO peripheral base and the absolute pad number. Its port
            // write path uses the second bank's separate devicetree address.
            const auto level = high ? GPIO_OUTPUT_HIGH : GPIO_OUTPUT_LOW;
            return gpio_pin_configure_dt(&io, level) ? Result::Failure : Result::Ok;
        }
#endif
        if (!gpio_is_ready_dt(&io) || gpio_pin_set_raw(io.port, io.pin, high))
        {
            return Result::Failure;
        }
        if (pin == Pin::Dtr) dtrHigh = high;
        return Result::Ok;
    }

    Result read(Pin pin, bool &high)
    {
        if (pin != Pin::Status && pin != Pin::Ring)
        {
            return Result::InvalidArg;
        }
        const auto &io = pins[static_cast<size_t>(pin)];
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

    static bool ready()
    {
        return channel && modem_pipelink_is_connected(link);
    }

    static Result finishClose(int pmResult)
    {
        resumed = pmResult < 0;
        if (resumed) return Result::Failure;
        closing = powerfeather_sim7080g_finish_close() != 0;
        return closing ? Result::Failure : Result::Ok;
    }

    static Result suspend()
    {
        if (resumed)
        {
            channel = nullptr;
            return finishClose(pm_device_runtime_put(modem));
        }
        return closing ? finishClose(0) : Result::Ok;
    }

    Result close()
    {
        if (!resumed) return suspend();
        // Temporarily wake the UART for the CMUX disconnect handshake.
        const bool sleeping = dtrHigh;
        if (sleeping)
        {
            if (write(Pin::Dtr, false) != Result::Ok) return Result::Failure;
            delayMs(100);
        }
        Result result = disconnect(2000);
        Result closed = suspend();
        if (sleeping && write(Pin::Dtr, true) != Result::Ok) return Result::Failure;
        return result == Result::Ok ? closed : result;
    }

    Result open(uint32_t timeoutMs)
    {
        if (resumed)
        {
            return ready() ? Result::Ok : Result::InvalidState;
        }
        // An already admitted interface can trigger a dial when the driver resumes.
        if (net_if_is_admin_up(powerfeather_sim7080g_iface()))
        {
            return Result::InvalidState;
        }
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        powerfeather_sim7080g_poll(false);
        if (pm_device_runtime_get(modem) < 0)
        {
            return Result::Failure;
        }
        resumed = true;
        while (!sys_timepoint_expired(deadline))
        {
            if (modem_pipelink_is_connected(link))
            {
                auto *pipe = modem_pipelink_get_pipe(link);
                int rc = modem_pipe_open(pipe, sys_timepoint_timeout(deadline));
                if (rc == 0)
                {
                    channel = pipe;
                    return Result::Ok;
                }
                close();
                return rc == -EAGAIN ? Result::Timeout : Result::Failure;
            }
            delayMs(10);
        }
        close();
        return Result::Timeout;
    }

    static Result send(const char *data, k_timepoint_t deadline)
    {
        size_t left = strlen(data);
        while (left)
        {
            if (!ready())
            {
                return Result::NotReady;
            }
            if (sys_timepoint_expired(deadline))
            {
                return Result::Timeout;
            }
            int n = modem_pipe_transmit(channel, reinterpret_cast<const uint8_t *>(data), left);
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
    static Result exchange(const char *text, Response &reply, k_timepoint_t deadline)
    {
        // A transport error can leave a partial line or late reply in the
        // pipe. Only a final modem response permits reuse of the channel.
        auto interrupted = [&reply](Result result, bool terminatorSent) {
            if (reply.needsEscape(terminatorSent) && ready())
            {
                const uint8_t escape = 0x1b;
                modem_pipe_transmit(channel, &escape, 1);
            }
            channel = nullptr;
            return result;
        };
        Result rc = send(text, deadline);
        if (rc == Result::Ok)
        {
            rc = send(reply.terminator(), deadline);
        }
        if (rc != Result::Ok)
        {
            return interrupted(rc, false);
        }
        while (!sys_timepoint_expired(deadline))
        {
            if (!ready())
            {
                return interrupted(Result::NotReady, true);
            }
            uint8_t data[128];
            int n = modem_pipe_receive(channel, data, sizeof(data));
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

    Result command(const char *request, char *out, size_t size, uint32_t timeoutMs,
                   const char *smsBody, SmsList *list)
    {
        if (!ready())
        {
            return Result::NotReady;
        }
        if (!strcmp(request, "AT+CPOWD=1"))
        {
            if (timeoutMs < 30000 || net_if_is_admin_up(powerfeather_sim7080g_iface()))
            {
                return Result::InvalidState;
            }
            bool confirmed;
            channel = nullptr;
            if (finishClose(powerfeather_sim7080g_shutdown(&confirmed)) != Result::Ok)
                return Result::Failure;
            return confirmed ? Result::Ok : Result::Timeout;
        }
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        if (!strcmp(request, "AT+CSCLK=1"))
        {
            while (!powerfeather_sim7080g_parked())
            {
                if (!ready() || sys_timepoint_expired(deadline)) return Result::NotReady;
                delayMs(10);
            }
        }
        Result rc;
        {
            Response reply(request, out, size, smsBody ? Phase::SmsPrompt : Phase::Command, list);
            rc = exchange(request, reply, deadline);
        }
        if (smsBody && rc == Result::Ok)
        {
            Response finalReply(request, out, size, Phase::SmsBody);
            rc = exchange(smsBody, finalReply, deadline);
        }
        return rc;
    }

    bool connected()
    {
        auto *iface = powerfeather_sim7080g_iface();
        if (!ready() || !net_if_is_up(iface))
        {
            return false;
        }
        const auto *ip = net_if_ipv4_get_global_addr(iface, NET_ADDR_PREFERRED);
        return ip && !net_ipv4_is_addr_unspecified(ip);
    }

    Result disconnect(uint32_t timeoutMs)
    {
        auto *iface = powerfeather_sim7080g_iface();
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        powerfeather_sim7080g_poll(false);
        int rc = net_if_down(iface);
        if (rc && rc != -EALREADY)
        {
            // Unanswered LCP termination can leave the interface admitted.
            // Stop CMUX to prevent redial, then retry after carrier loss.
            suspend();
            net_if_down(iface);
            return Result::Failure;
        }
        while (net_if_is_carrier_ok(iface))
        {
            if (sys_timepoint_expired(deadline))
            {
                channel = nullptr;
                return Result::Timeout;
            }
            delayMs(10);
        }
        return Result::Ok;
    }

    Result connect(const char *apn, uint32_t timeoutMs)
    {
        if (!ready())
        {
            return Result::NotReady;
        }
        auto deadline = sys_timepoint_calc(K_MSEC(timeoutMs));
        int rc = cellular_set_apn(modem, apn);
        if (rc && rc != -EALREADY)
        {
            return rc == -EINVAL ? Result::InvalidArg : Result::InvalidState;
        }
        auto *iface = powerfeather_sim7080g_iface();
        rc = net_if_up(iface);
        if (rc && rc != -EALREADY)
        {
            return Result::Failure;
        }
        bool polling = false;
        while (ready() && !sys_timepoint_expired(deadline))
        {
            // Start registration polling after CONNECT, once the control
            // script has switched away from the PPP dial channel.
            if (!polling && net_if_is_carrier_ok(iface))
            {
                powerfeather_sim7080g_poll(true);
                polling = true;
            }
            if (connected())
            {
                return Result::Ok;
            }
            delayMs(20);
        }
        Result result = ready() ? Result::Timeout : Result::NotReady;
        // Down cancels Zephyr's chat, but an outstanding ATD can still
        // switch DLCI 2 to PPP. Require a new session before any reuse.
        channel = nullptr;
        return disconnect(2000) == Result::Ok ? result : Result::Failure;
    }
}
}
}
