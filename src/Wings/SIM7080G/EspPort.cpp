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
#include <string>

#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_event.h>
#include <esp_modem_config.h>
#include <esp_netif.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

#include <cxx_include/esp_modem_dte.hpp>
#include <cxx_include/esp_modem_api.hpp>
#include <cxx_include/esp_modem_dce_factory.hpp>

#include "Response.h"

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    namespace
    {
        constexpr gpio_num_t kKey = GPIO_NUM_18;
        constexpr gpio_num_t kClock = GPIO_NUM_45;
        constexpr gpio_num_t kDtr = GPIO_NUM_3;
        constexpr gpio_num_t kStatus = GPIO_NUM_2;
        constexpr gpio_num_t kRing = GPIO_NUM_8;
        constexpr uart_port_t kUart = UART_NUM_1;

        std::shared_ptr<esp_modem::DTE> terminal;
        std::unique_ptr<esp_modem::DCE> modem;
        esp_netif_t *ppp = nullptr;
        bool synchronized = false;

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

        class WingModule : public esp_modem::GenericModule
        {
        public:
            using GenericModule::GenericModule;

            bool set_mode(esp_modem::modem_mode mode) override
            {
                // After LCP closes, esp_modem looks for NO CARRIER in a single
                // read. A split indication can leave a command-ready modem on
                // the escape path. Probe first so +++ cannot prefix an AT line.
                if (mode == esp_modem::modem_mode::COMMAND_MODE &&
                    sync() == esp_modem::command_result::OK)
                {
                    return true;
                }
                return GenericModule::set_mode(mode);
            }
        };

        uint32_t remaining(uint32_t start, uint32_t timeout)
        {
            uint32_t elapsed = nowMs() - start;
            return elapsed < timeout ? timeout - elapsed : 0;
        }

        // Use the DTE byte stream for both normal responses and unterminated
        // prompts. The C API string limit is too small for a full GNSS fix.
        Result exchange(const char *text, Response &response, uint32_t timeoutMs)
        {
            // A partial write or a late status cannot be associated with
            // another command. Escape an unfinished SMS editor if possible.
            auto interrupted = [&response](Result result, bool terminatorSent) {
                synchronized = false;
                if (response.needsEscape(terminatorSent))
                {
                    uint8_t escape = 0x1b;
                    terminal->send(&escape, 1, 0);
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
            terminal->on_read([&response, &result, done](uint8_t *data, size_t length) {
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
            int sent = terminal->send(reinterpret_cast<uint8_t *>(wire.data()), wire.size(), 0);
            bool complete = sent == static_cast<int>(wire.size()) &&
                            xSemaphoreTake(done, pdMS_TO_TICKS(timeoutMs)) == pdTRUE;
            // In esp_modem 2.1 UART callback removal holds the same lock as
            // RX delivery. Even on timeout this drains the callback before
            // the semaphore or the caller's response buffer can go away.
            terminal->on_read(nullptr);
            vSemaphoreDelete(done);
            if (sent != static_cast<int>(wire.size()))
            {
                return interrupted(Result::Failure, false);
            }
            return complete ? result : interrupted(Result::Timeout, true);
        }

        Result sync(uint32_t timeoutMs)
        {
            uint32_t start = nowMs();
            while (uint32_t left = remaining(start, timeoutMs))
            {
                Response response("AT", nullptr, 0);
                Result result = exchange("AT", response, std::min<uint32_t>(left, 500));
                if (result != Result::Timeout)
                {
                    synchronized = result == Result::Ok;
                    return result;
                }
                delayMs(10);
            }
            return Result::Timeout;
        }

        void releasePpp()
        {
            modem.reset();
            if (ppp)
            {
                esp_netif_destroy(ppp);
                ppp = nullptr;
            }
        }

        Result preparePpp(const char *apn)
        {
            if (esp_netif_init() != ESP_OK)
            {
                return Result::Failure;
            }
            esp_err_t err = esp_event_loop_create_default();
            if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
            {
                return Result::Failure;
            }

            esp_netif_config_t netConfig = ESP_NETIF_DEFAULT_PPP();
            ppp = esp_netif_new(&netConfig);
            if (!ppp)
            {
                return Result::Failure;
            }
            esp_modem_dce_config_t config = ESP_MODEM_DCE_DEFAULT_CONFIG(apn);
            modem = esp_modem::dce_factory::Factory::create_unique_dce_from<WingModule>(
                &config, terminal, ppp);
            if (!modem)
            {
                releasePpp();
                return Result::Failure;
            }
            return Result::Ok;
        }
    }

    Result prepare()
    {
        if (!supportsUartCallbacks<esp_modem_dce_config_t>(0) || uart_is_driver_installed(kUart))
            return Result::InvalidState;
        // Load low levels before enabling the outputs. A rising clock edge
        // samples the key and could change an already latched boost supply.
        if (gpio_set_level(kKey, 0) != ESP_OK || gpio_set_level(kClock, 0) != ESP_OK ||
            gpio_set_level(kDtr, 0) != ESP_OK)
        {
            return Result::Failure;
        }

        gpio_config_t config = {};
        config.mode = GPIO_MODE_OUTPUT;
        config.pin_bit_mask = (1ULL << kKey) | (1ULL << kClock) | (1ULL << kDtr);
        if (gpio_config(&config) != ESP_OK)
        {
            return Result::Failure;
        }
        config.mode = GPIO_MODE_INPUT;
        config.pin_bit_mask = (1ULL << kStatus) | (1ULL << kRing);
        return gpio_config(&config) == ESP_OK ? Result::Ok : Result::Failure;
    }

    void release()
    {
        // gpio_reset_pin enables a pull-up. Keep the latch inputs inactive.
        gpio_set_level(kClock, 0);
        gpio_set_level(kKey, 0);
        gpio_set_direction(kDtr, GPIO_MODE_INPUT);
    }

    Result write(Pin pin, bool high)
    {
        gpio_num_t gpio;
        switch (pin)
        {
        case Pin::Key: gpio = kKey; break;
        case Pin::Clock: gpio = kClock; break;
        case Pin::Dtr: gpio = kDtr; break;
        default: return Result::InvalidArg;
        }
        return gpio_set_level(gpio, high) == ESP_OK ? Result::Ok : Result::Failure;
    }

    Result read(Pin pin, bool &high)
    {
        if (pin != Pin::Status && pin != Pin::Ring)
        {
            return Result::InvalidArg;
        }
        high = gpio_get_level(pin == Pin::Status ? kStatus : kRing) != 0;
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

    Result open(uint32_t timeoutMs)
    {
        if (modem)
        {
            return Result::InvalidState;
        }
        uint32_t start = nowMs();
        if (!terminal)
        {
            // esp_modem may abort on driver installation failure without C++ exceptions.
            if (uart_is_driver_installed(kUart))
            {
                return Result::InvalidState;
            }
            esp_modem_dte_config_t config = ESP_MODEM_DTE_DEFAULT_CONFIG();
            config.uart_config.port_num = kUart;
            config.uart_config.tx_io_num = GPIO_NUM_44;
            config.uart_config.rx_io_num = GPIO_NUM_42;
            config.uart_config.rts_io_num = UART_PIN_NO_CHANGE;
            config.uart_config.cts_io_num = UART_PIN_NO_CHANGE;
            config.uart_config.flow_control = ESP_MODEM_FLOW_CONTROL_NONE;
            config.uart_config.baud_rate = 115200;
            terminal = esp_modem::create_uart_dte(&config);
            if (!terminal)
            {
                return Result::Failure;
            }
        }
        Result result = sync(remaining(start, timeoutMs));
        if (result == Result::Ok)
        {
            result = command("ATE0", nullptr, 0, remaining(start, timeoutMs));
        }
        if (result != Result::Ok)
        {
            terminal.reset();
            synchronized = false;
        }
        return result;
    }

    Result close()
    {
        Result result = modem ? disconnect(1000) : Result::Ok;
        terminal.reset();
        synchronized = false;
        return result;
    }

    Result command(const char *request, char *out, size_t size, uint32_t timeoutMs,
                   const char *smsBody, SmsList *list)
    {
        if (!terminal || modem || !synchronized)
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
            result = exchange(request, response, timeoutMs);
        }
        if (smsBody && result == Result::Ok)
        {
            Response submission(request, out, size, Phase::SmsBody);
            result = exchange(smsBody, submission, remaining(start, timeoutMs));
        }
        return result;
    }

    bool connected()
    {
        esp_netif_ip_info_t info = {};
        return ppp && esp_netif_is_netif_up(ppp) &&
               esp_netif_get_ip_info(ppp, &info) == ESP_OK && info.ip.addr != 0;
    }

    Result connect(const char *apn, uint32_t timeoutMs)
    {
        if (!apn)
        {
            return Result::InvalidArg;
        }
        if (!terminal || modem)
        {
            return Result::InvalidState;
        }
        uint32_t start = nowMs();
        std::string context = std::string("AT+CGDCONT=1,\"IP\",\"") + apn + "\"";
        Result result = command(context.c_str(), nullptr, 0, timeoutMs);
        if (result != Result::Ok)
        {
            return result;
        }
        result = preparePpp(apn);
        if (result != Result::Ok)
        {
            return result;
        }

        // Dial once within the caller's budget. RESUME_DATA_MODE starts PPP
        // on the established connection without sending another dial command.
        uint32_t remainingMs = remaining(start, timeoutMs);
        if (!remainingMs)
        {
            releasePpp(); // No dial was sent. The terminal is still in command mode.
            return Result::Timeout;
        }
        Response dial("ATD*99#", nullptr, 0);
        result = exchange("ATD*99#", dial, remainingMs);
        if (result == Result::Ok) synchronized = false;
        if (result != Result::Ok || !modem->set_mode(esp_modem::modem_mode::RESUME_DATA_MODE))
        {
            releasePpp();
            return result == Result::Ok ? Result::Failure : result;
        }
        while (uint32_t left = remaining(start, timeoutMs))
        {
            if (connected())
            {
                return Result::Ok;
            }
            delayMs(std::min<uint32_t>(left, 50));
        }

        // esp_modem performs synchronous PPP teardown and escape retries
        // with its own bounded waits outside the connection deadline.
        disconnect(1000);
        return Result::Timeout;
    }

    Result disconnect(uint32_t timeoutMs)
    {
        if (!modem)
        {
            return Result::Ok;
        }
        // DTE::set_read_cb(f) assigns on_data before installing the UART
        // callback. Drain its old reader first. The transition installs its
        // own PPP reader before requesting termination, so it sees the ACK.
        terminal->set_read_cb(nullptr);
        bool stopped = modem->set_mode(esp_modem::modem_mode::COMMAND_MODE);
        releasePpp();
        return stopped ? sync(timeoutMs) : Result::Failure;
    }
}
}
}

#endif
