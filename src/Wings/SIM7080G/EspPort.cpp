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

#if __has_include(<sdkconfig.h>)
#include <sdkconfig.h>
#endif

#if defined(ARDUINO) && defined(CONFIG_IDF_TARGET_ESP32S3) && CONFIG_LWIP_PPP_SUPPORT && \
    CONFIG_ESP_MODEM_USE_PPP_MODE && __has_include(<esp_arduino_version.h>) && \
    __has_include(<esp_modem_api.h>) && __has_include(<cxx_include/esp_modem_api.hpp>)
#include <esp_arduino_version.h>
// The port relies on esp_modem 2.1's serialized UART callback replacement.
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 13)
#define POWERFEATHER_SIM7080G_ARDUINO_PORT
#endif
#endif

#if defined(CONFIG_POWERFEATHER_SIM7080G) || defined(POWERFEATHER_SIM7080G_ARDUINO_PORT)

#if !CONFIG_ESP_MODEM_USE_PPP_MODE || !CONFIG_LWIP_PPP_SUPPORT
#error "The SIM7080G Wing requires ESP_MODEM_USE_PPP_MODE and LWIP_PPP_SUPPORT"
#endif

#include <algorithm>
#include <memory>
#include <mutex>
#include <stdio.h>
#include <string>

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_event.h>
#include <esp_modem_config.h>
#include <esp_netif.h>
#include <esp_netif_ppp.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cxx_include/esp_modem_dte.hpp>
#include <cxx_include/esp_modem_api.hpp>
#include <cxx_include/esp_modem_dce_module.hpp>

#include "Response.h"

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    struct Context
    {
        SIM7080G::Port pins{-1, -1, -1, -1, -1, -1, -1, -1};
        uint64_t reserved = 0;
        bool claimed = false;
        bool synchronized = false;
        std::shared_ptr<esp_modem::DTE> terminal;
        esp_netif_t *netif = nullptr;
        esp_event_handler_instance_t ipEvents = nullptr;
        esp_event_handler_instance_t pppEvents = nullptr;
        SemaphoreHandle_t stopped = nullptr;
        char key[16] = {};
    };

    namespace
    {
        // One slot per controller, including any cleanup that outlives the
        // public object. The registry lock is never held across modem I/O.
        Context ports[UART_NUM_MAX];
        portMUX_TYPE claimLock = portMUX_INITIALIZER_UNLOCKED;

        gpio_num_t gpio(const Context &ctx, Pin pin)
        {
            const auto &p = ctx.pins;
            switch (pin)
            {
            case Pin::Key: return static_cast<gpio_num_t>(p.pwrKey);
            case Pin::Clock: return static_cast<gpio_num_t>(p.latchClock);
            case Pin::Dtr: return static_cast<gpio_num_t>(p.dtr);
            case Pin::Status: return static_cast<gpio_num_t>(p.status);
            case Pin::Ring: return static_cast<gpio_num_t>(p.ri);
            }
            return GPIO_NUM_NC;
        }

        uint64_t pinMask(const SIM7080G::Port &p)
        {
            uint64_t mask = 0;
            const int pads[] = {p.tx, p.pwrKey, p.latchClock, p.dtr, p.rx, p.status, p.ri};
            for (size_t i = 0; i < sizeof(pads) / sizeof(pads[0]); ++i)
            {
                int pin = pads[i];
                if (pin < 0 || pin >= GPIO_NUM_MAX || !GPIO_IS_VALID_GPIO(pin) ||
                    (i < 4 && !GPIO_IS_VALID_OUTPUT_GPIO(pin))) return 0;
                uint64_t bit = 1ULL << pin;
                if (mask & bit) return 0;
                mask |= bit;
            }
            return mask;
        }

        bool sameWiring(const SIM7080G::Port &a, const SIM7080G::Port &b)
        {
            return a.uart == b.uart && a.tx == b.tx && a.rx == b.rx &&
                   a.pwrKey == b.pwrKey && a.latchClock == b.latchClock &&
                   a.dtr == b.dtr && a.status == b.status && a.ri == b.ri;
        }

        // Arduino can also be built with a separately locked esp_modem.
        // Its 2.1 headers added context_id alongside serialized UART callback
        // replacement. Keep older bundles usable for Mainboard-only sketches.
        template <typename Config>
        constexpr auto supportsUartCallbacks(int) -> decltype(&Config::context_id, bool())
        {
            return true;
        }

        template <typename Config>
        constexpr bool supportsUartCallbacks(...)
        {
            return false;
        }

        uint32_t remaining(uint32_t start, uint32_t timeout)
        {
            uint32_t elapsed = nowMs() - start;
            return elapsed < timeout ? timeout - elapsed : 0;
        }

        // Use the DTE byte stream for both normal responses and unterminated
        // prompts. The C API string limit is too small for a full GNSS fix.
        Result exchange(Context &ctx, const char *text, Response &response, uint32_t timeoutMs,
                        bool *dispatched = nullptr)
        {
            // A partial write or a late status cannot be associated with
            // another command. Escape an unfinished SMS editor if possible.
            auto interrupted = [&response, &ctx](Result result, bool terminatorSent) {
                ctx.synchronized = false;
                if (response.needsEscape(terminatorSent))
                {
                    uint8_t escape = 0x1b;
                    ctx.terminal->send(&escape, 1, 0);
                }
                return result;
            };
            SemaphoreHandle_t done = timeoutMs ? xSemaphoreCreateBinary() : nullptr;
            if (!done)
            {
                Result error = timeoutMs ? Result::Failure : Result::Timeout;
                return response.inSmsEditor() ? interrupted(error, false) : error;
            }

            std::string wire = std::string(text) + response.terminator();
            Result result = Result::NotReady;
            ctx.terminal->on_read([&response, &result, done](uint8_t *data, size_t length) {
                if (result == Result::NotReady)
                {
                    result = response.feed(data, length);
                    if (result != Result::NotReady)
                    {
                        xSemaphoreGive(done);
                    }
                }
                return esp_modem::command_result::TIMEOUT; // Caller removes the callback.
            });
            if (dispatched) *dispatched = true; // Even a partial write makes the outcome uncertain.
            int sent = ctx.terminal->send(reinterpret_cast<uint8_t *>(wire.data()), wire.size(), 0);
            bool complete = sent == static_cast<int>(wire.size()) &&
                            xSemaphoreTake(done, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
            // In esp_modem 2.1 UART callback removal holds the same lock as
            // RX delivery. Even on timeout this drains the callback before
            // the semaphore or the caller's response buffer can go away.
            ctx.terminal->on_read(nullptr);
            vSemaphoreDelete(done);
            if (sent != static_cast<int>(wire.size()))
            {
                return interrupted(Result::Failure, false);
            }
            return complete ? result : interrupted(Result::Timeout, true);
        }

        Result sync(Context &ctx, uint32_t timeoutMs)
        {
            uint32_t start = nowMs();
            while (uint32_t left = remaining(start, timeoutMs))
            {
                Response response("AT", nullptr, 0);
                Result result = exchange(ctx, "AT", response, std::min<uint32_t>(left, 500));
                if (result != Result::Timeout)
                {
                    ctx.synchronized = result == Result::Ok;
                    return result;
                }
                delayMs(10);
            }
            return Result::Timeout;
        }

        // esp_modem 2.1's built-in Netif registers its callbacks globally.
        // Use the DTE with esp_netif directly so every handler has its own
        // lifetime and checks the interface that actually produced the event.
        esp_err_t transmit(void *handle, void *data, size_t len)
        {
            auto &ctx = *static_cast<Context *>(handle);
            return ctx.terminal->write(static_cast<uint8_t *>(data), len) == static_cast<int>(len)
                       ? ESP_OK : ESP_FAIL;
        }

        void onPpp(void *arg, esp_event_base_t, int32_t event, void *data)
        {
            auto &ctx = *static_cast<Context *>(arg);
            if (!data || event <= NETIF_PPP_ERRORNONE || event >= NETIF_PP_PHASE_OFFSET) return;
            if (*static_cast<esp_netif_t **>(data) == ctx.netif) xSemaphoreGive(ctx.stopped);
        }

        void onIp(void *arg, esp_event_base_t base, int32_t event, void *data)
        {
            if (!data || (event != IP_EVENT_PPP_GOT_IP && event != IP_EVENT_PPP_LOST_IP)) return;
            auto &ctx = *static_cast<Context *>(arg);
            if (static_cast<ip_event_got_ip_t *>(data)->esp_netif != ctx.netif) return;
            if (event == IP_EVENT_PPP_GOT_IP)
                esp_netif_action_connected(ctx.netif, base, event, data);
            else
                esp_netif_action_disconnected(ctx.netif, base, event, data);
        }

        void releasePpp(Context &ctx)
        {
            if (ctx.ipEvents)
                esp_event_handler_instance_unregister(IP_EVENT, ESP_EVENT_ANY_ID, ctx.ipEvents);
            if (ctx.pppEvents)
                esp_event_handler_instance_unregister(NETIF_PPP_STATUS, ESP_EVENT_ANY_ID, ctx.pppEvents);
            if (ctx.netif) esp_netif_destroy(ctx.netif);
            if (ctx.stopped) vSemaphoreDelete(ctx.stopped);
            ctx.ipEvents = ctx.pppEvents = nullptr;
            ctx.stopped = nullptr;
            ctx.netif = nullptr;
        }

        Result preparePpp(Context &ctx)
        {
            {
                // Serialize first-time initialization across independent dials.
                static std::mutex initLock;
                std::lock_guard<std::mutex> lock(initLock);
                if (esp_netif_init() != ESP_OK) return Result::Failure;
                esp_err_t err = esp_event_loop_create_default();
                if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return Result::Failure;
            }

            esp_netif_config_t config = ESP_NETIF_DEFAULT_PPP();
            esp_netif_inherent_config_t base = *config.base;
            snprintf(ctx.key, sizeof(ctx.key), "PF_PPP_%d", ctx.pins.uart);
            base.if_key = ctx.key;
            base.if_desc = ctx.key;
            config.base = &base;
            esp_netif_driver_ifconfig_t driver = {};
            driver.handle = &ctx;
            driver.transmit = transmit;
            config.driver = &driver;
            ctx.netif = esp_netif_new(&config);
            if (!ctx.netif) return Result::Failure;
            ctx.stopped = xSemaphoreCreateBinary();
            esp_netif_ppp_config_t ppp = {};
            ppp.ppp_error_event_enabled = true;
            if (!ctx.stopped || esp_netif_ppp_set_params(ctx.netif, &ppp) != ESP_OK ||
                esp_event_handler_instance_register(NETIF_PPP_STATUS, ESP_EVENT_ANY_ID, onPpp,
                                                    &ctx, &ctx.pppEvents) != ESP_OK ||
                esp_event_handler_instance_register(IP_EVENT, ESP_EVENT_ANY_ID, onIp,
                                                    &ctx, &ctx.ipEvents) != ESP_OK)
            {
                releasePpp(ctx);
                return Result::Failure;
            }
            return Result::Ok;
        }

        Result stopPpp(Context &ctx, uint32_t timeoutMs)
        {
            esp_netif_action_stop(ctx.netif, nullptr, 0, nullptr);
            if (xSemaphoreTake(ctx.stopped, pdMS_TO_TICKS(timeoutMs)) != pdTRUE)
            {
                // The stack can still transmit. Keep the interface, UART and
                // its claim intact until PPP reports that termination finished.
                return Result::Timeout;
            }
            ctx.terminal->set_read_cb(nullptr);
            releasePpp(ctx);
            return Result::Ok;
        }
    }

    SIM7080G::Port defaultPort() { return {1, 44, 42, 18, 45, 3, 2, 8}; }

    Result claim(const SIM7080G::Port &wiring, Context *&context)
    {
        if (wiring.uart < 0 || wiring.uart >= UART_NUM_MAX) return Result::InvalidArg;
        const uint64_t mask = pinMask(wiring);
        if (!mask) return Result::InvalidArg;
        auto &ctx = ports[wiring.uart];
        portENTER_CRITICAL(&claimLock);
        bool conflict = ctx.claimed || (ctx.reserved && !sameWiring(ctx.pins, wiring));
        for (const auto &other : ports)
            if (&other != &ctx && (mask & other.reserved)) conflict = true;
        if (!conflict)
        {
            ctx.claimed = true;
            ctx.reserved = mask;
            ctx.pins = wiring;
            context = &ctx;
        }
        portEXIT_CRITICAL(&claimLock);
        return conflict ? Result::InvalidState : Result::Ok;
    }

    void unclaim(Context &ctx)
    {
        portENTER_CRITICAL(&claimLock);
        if (!ctx.netif) ctx.reserved = 0;
        ctx.claimed = false;
        portEXIT_CRITICAL(&claimLock);
    }

    Result prepare(Context &ctx)
    {
        if (ctx.netif)
        {
            Result rc = close(ctx);
            if (rc != Result::Ok) return rc;
        }
        if (!supportsUartCallbacks<esp_modem_dce_config_t>(0) ||
            uart_is_driver_installed(static_cast<uart_port_t>(ctx.pins.uart)))
            return Result::InvalidState;
        // Preload low outputs. A rising clock would sample PWRKEY and could
        // change an already latched supply before the application probes it.
        if (write(ctx, Pin::Key, false) != Result::Ok || write(ctx, Pin::Clock, false) != Result::Ok ||
            write(ctx, Pin::Dtr, false) != Result::Ok)
            return Result::Failure;
        const auto &p = ctx.pins;
        gpio_config_t config = {};
        config.mode = GPIO_MODE_OUTPUT;
        config.pin_bit_mask = (1ULL << p.pwrKey) | (1ULL << p.latchClock) | (1ULL << p.dtr);
        if (gpio_config(&config) != ESP_OK) return Result::Failure;
        config.mode = GPIO_MODE_INPUT;
        config.pin_bit_mask = (1ULL << p.status) | (1ULL << p.ri);
        return gpio_config(&config) == ESP_OK ? Result::Ok : Result::Failure;
    }

    void release(Context &ctx)
    {
        // gpio_reset_pin enables a pull-up. Keep the latch inputs inactive.
        write(ctx, Pin::Clock, false);
        write(ctx, Pin::Key, false);
        if (!ctx.netif) gpio_set_direction(gpio(ctx, Pin::Dtr), GPIO_MODE_INPUT);
    }

    Result write(Context &ctx, Pin pin, bool high)
    {
        if (pin != Pin::Key && pin != Pin::Clock && pin != Pin::Dtr) return Result::InvalidArg;
        return gpio_set_level(gpio(ctx, pin), high) == ESP_OK ? Result::Ok : Result::Failure;
    }

    Result read(Context &ctx, Pin pin, bool &high)
    {
        if (pin != Pin::Status && pin != Pin::Ring) return Result::InvalidArg;
        high = gpio_get_level(gpio(ctx, pin)) != 0;
        return Result::Ok;
    }

    void delayMs(uint32_t ms)
    {
        // A delay can start just before a tick. Meet the minimum pulse width.
        vTaskDelay((static_cast<uint64_t>(ms) * configTICK_RATE_HZ + 999) / 1000 + 1);
    }

    uint32_t nowMs()
    {
        return static_cast<uint32_t>(esp_timer_get_time() / 1000);
    }

    Result open(Context &ctx, uint32_t timeoutMs)
    {
        if (ctx.netif)
        {
            return Result::InvalidState;
        }
        uint32_t start = nowMs();
        if (!ctx.terminal)
        {
            // esp_modem may abort on driver installation failure without C++ exceptions.
            auto uart = static_cast<uart_port_t>(ctx.pins.uart);
            if (uart_is_driver_installed(uart))
            {
                return Result::InvalidState;
            }
            esp_modem_dte_config_t config = ESP_MODEM_DTE_DEFAULT_CONFIG();
            config.uart_config.port_num = uart;
            config.uart_config.tx_io_num = ctx.pins.tx;
            config.uart_config.rx_io_num = ctx.pins.rx;
            config.uart_config.rts_io_num = UART_PIN_NO_CHANGE;
            config.uart_config.cts_io_num = UART_PIN_NO_CHANGE;
            config.uart_config.flow_control = ESP_MODEM_FLOW_CONTROL_NONE;
            config.uart_config.baud_rate = 115200;
            ctx.terminal = esp_modem::create_uart_dte(&config);
            if (!ctx.terminal)
            {
                return Result::Failure;
            }
        }
        Result result = sync(ctx, remaining(start, timeoutMs));
        if (result == Result::Ok)
        {
            result = command(ctx, "ATE0", nullptr, 0, remaining(start, timeoutMs));
        }
        if (result != Result::Ok)
        {
            ctx.terminal.reset();
            ctx.synchronized = false;
        }
        return result;
    }

    Result close(Context &ctx)
    {
        ctx.synchronized = false;
        Result result = ctx.netif ? stopPpp(ctx, 1000) : Result::Ok;
        if (!ctx.netif) ctx.terminal.reset();
        return result;
    }

    bool ready(Context &ctx)
    {
        return ctx.terminal && !ctx.netif && ctx.synchronized;
    }

    Result powerDown(Context &ctx, bool &sent)
    {
        if (!ready(ctx)) return Result::InvalidState;
        Response reply("AT+CPOWD=1", nullptr, 0);
        return exchange(ctx, "AT+CPOWD=1", reply, 30000, &sent);
    }

    Result command(Context &ctx, const char *request, char *out, size_t size, uint32_t timeoutMs,
                   const char *smsBody, SmsList *list)
    {
        if (!ready(ctx))
        {
            return Result::InvalidState;
        }
        if (!timeoutMs)
        {
            return Result::Timeout;
        }
        uint32_t start = nowMs();
        Result result;
        {
            Response response(request, out, size, smsBody ? Phase::SmsPrompt : Phase::Command, list);
            result = exchange(ctx, request, response, timeoutMs);
        }
        if (smsBody && result == Result::Ok)
        {
            Response submission(request, out, size, Phase::SmsBody);
            result = exchange(ctx, smsBody, submission, remaining(start, timeoutMs));
        }
        return result;
    }

    bool connected(Context &ctx)
    {
        esp_netif_ip_info_t info = {};
        return ctx.netif && esp_netif_is_netif_up(ctx.netif) &&
               esp_netif_get_ip_info(ctx.netif, &info) == ESP_OK && info.ip.addr != 0;
    }

    int interfaceIndex(Context &ctx)
    {
        return ctx.netif ? esp_netif_get_netif_impl_index(ctx.netif) : -1;
    }

    Result connect(Context &ctx, const char *apn, uint32_t timeoutMs)
    {
        if (!apn) return Result::InvalidArg;
        if (!ready(ctx)) return Result::InvalidState;
        uint32_t start = nowMs();
        std::string context = std::string("AT+CGDCONT=1,\"IP\",\"") + apn + "\"";
        Result result = command(ctx, context.c_str(), nullptr, 0, timeoutMs);
        if (result != Result::Ok) return result;
        result = preparePpp(ctx);
        if (result != Result::Ok) return result;

        Response dial("ATD*99#", nullptr, 0);
        result = exchange(ctx, "ATD*99#", dial, remaining(start, timeoutMs));
        if (result != Result::Ok)
        {
            releasePpp(ctx);
            return result;
        }

        ctx.synchronized = false;
        ctx.terminal->set_read_cb([&ctx](uint8_t *data, size_t length) {
            return esp_netif_receive(ctx.netif, data, length, nullptr) == ESP_OK;
        });
        esp_netif_action_start(ctx.netif, nullptr, 0, nullptr);
        while (uint32_t left = remaining(start, timeoutMs))
        {
            if (connected(ctx)) return Result::Ok;
            delayMs(std::min<uint32_t>(left, 50));
        }
        // PPP cleanup has its own bounded waits outside the dial budget.
        disconnect(ctx, 5000);
        return Result::Timeout;
    }

    Result disconnect(Context &ctx, uint32_t timeoutMs)
    {
        if (!ctx.netif) return Result::InvalidState;
        Result result = stopPpp(ctx, timeoutMs);
        if (result != Result::Ok) return result;

        // A split NO CARRIER can be lost at the PPP/AT boundary. Probe before
        // using esp_modem's guarded escape so +++ cannot prefix an AT line.
        if (sync(ctx, 1000) == Result::Ok) return Result::Ok;
        esp_modem_dce_config_t config = ESP_MODEM_DCE_DEFAULT_CONFIG("");
        esp_modem::GenericModule module(ctx.terminal, &config);
        if (!module.set_mode(esp_modem::modem_mode::COMMAND_MODE)) return Result::Failure;
        return sync(ctx, timeoutMs);
    }
}
}
}

#endif
