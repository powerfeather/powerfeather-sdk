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

#include "Wings/SIM7080G.h"
#include "Response.h"
#include "Sms.h"
#include "Timers.h"

#include <stdio.h>
#include <string.h>

namespace PowerFeather
{
namespace Wings
{
    namespace Io = SIM7080GPort;
    namespace Pdu = Sms;
    using Io::Pin;
    using Io::after;
    using Io::parseNumber;

    namespace
    {
        uint32_t remaining(uint32_t start, uint32_t timeout)
        {
            uint32_t elapsed = Io::nowMs() - start;
            return elapsed < timeout ? timeout - elapsed : 0;
        }

        // Always release the pin, including after a failed assertion.
        Result pulse(Io::Context &ctx, Pin pin, uint32_t ms)
        {
            Result rc = Io::write(ctx, pin, true);
            if (rc == Result::Ok) Io::delayMs(ms);
            Result low = Io::write(ctx, pin, false);
            return rc == Result::Ok ? low : rc;
        }

        Result start(Io::Context &ctx, SIM7080G::Supply supply)
        {
            // U8 holds U7 reset for up to 350 ms after the battery stabilizes.
            Io::delayMs(360);
            bool high;
            Result rc = Io::read(ctx, Pin::Status, high);
            if (rc != Result::Ok || high) return rc; // Already running. Probe only.

            if (supply == SIM7080G::Supply::Boost)
            {
                rc = Io::write(ctx, Pin::Key, true); // D10 is also U7's data input.
                if (rc == Result::Ok) rc = pulse(ctx, Pin::Clock, 1);
                Result low = Io::write(ctx, Pin::Key, false);
                if (rc != Result::Ok) return rc;
                if (low != Result::Ok) return low;
            }
            Io::delayMs(30); // At least 20 ms of stable VBAT before PWRKEY.
            return pulse(ctx, Pin::Key, 1100);
        }

        Result status(Io::Context &ctx, bool expected, uint32_t timeout)
        {
            uint32_t start = Io::nowMs();
            do
            {
                bool high;
                Result rc = Io::read(ctx, Pin::Status, high);
                if (rc != Result::Ok || high == expected) return rc;
                Io::delayMs(20);
            } while (remaining(start, timeout));
            return Result::Timeout;
        }

        bool isModel(const char *model)
        {
            if (!strncmp(model, "SIMCOM_", 7)) model += 7;
            return !strcmp(model, "SIM7080") || !strcmp(model, "SIM7080G");
        }

        bool validApn(const char *apn)
        {
            if (!apn || !*apn) return false;
            // Both platform adapters must accept the same bounded APN.
            for (size_t i = 0; apn[i]; ++i)
            {
                char c = apn[i];
                if (i >= 31) return false;
                if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                    (c >= '0' && c <= '9')) continue;
                if (c != '.' && c != '-') return false;
                if (!i || !apn[i + 1] || apn[i - 1] == '.' ||
                    (c == '.' && apn[i - 1] == '-')) return false;
            }
            return true;
        }

        Result simState(Io::Context &ctx, SIM7080G::SimState &state, uint32_t timeout)
        {
            char reply[48];
            Result rc = Io::command(ctx, "AT+CPIN?", reply, sizeof(reply), timeout);
            if (rc != Result::Ok) return rc;
            if (!strcmp(reply, "+CME ERROR: 10"))
            {
                state = SIM7080G::SimState::Absent;
                return Result::Ok;
            }
            const char *s = after(reply, "+CPIN:");
            if (!s || !*s) return Result::Failure;
            if (!strcmp(s, "READY")) state = SIM7080G::SimState::Ready;
            else if (!strcmp(s, "SIM PIN")) state = SIM7080G::SimState::PinRequired;
            else if (!strcmp(s, "SIM PUK")) state = SIM7080G::SimState::PukRequired;
            else if (!strcmp(s, "PH_SIM PIN") || !strcmp(s, "PH_SIM PUK") || !strcmp(s, "PH_NET PIN") ||
                     !strncmp(s, "PH-", 3) || !strcmp(s, "SIM PIN2") || !strcmp(s, "SIM PUK2"))
                state = SIM7080G::SimState::Locked;
            else return Result::Failure;
            return Result::Ok;
        }

        Result registration(Io::Context &ctx, SIM7080G::Registration &state, uint32_t timeout)
        {
            char reply[192];
            Result rc = Io::command(ctx, "AT+CEREG?", reply, sizeof(reply), timeout);
            if (rc != Result::Ok) return rc;

            // A +CEREG notification can precede the solicited <n>,<stat> line.
            for (const char *line = reply; line; )
            {
                const char *s = after(line, "+CEREG:");
                unsigned mode, value;
                if (parseNumber(s, mode) && (mode <= 2 || mode == 4) &&
                    (s = after(s, ",")) && parseNumber(s, value) && value <= 5 &&
                    (!*s || *s == ',' || *s == '\n'))
                {
                    state = static_cast<SIM7080G::Registration>(value);
                    return Result::Ok;
                }
                line = strchr(line, '\n');
                if (line) ++line;
            }
            return Result::Failure;
        }
    }

    // Each Wing serializes its own commands. Other ports remain available
    // while a modem waits for registration, an SMS prompt or shutdown.
    class SIM7080G::Lock
    {
        SIM7080G &_wing;

        // The command pipe can disappear between calls or during an exchange.
        // In Data mode the PPP interface has its own availability check.
        void checkChannel()
        {
            if ((_wing._mode == Mode::Command || _wing._mode == Mode::UartSleep) &&
                !Io::ready(*_wing._context))
                _wing._mode = Mode::RecoveryRequired;
        }

    public:
        const bool held;

        explicit Lock(SIM7080G &wing) : _wing(wing),
            held(!__atomic_exchange_n(&wing._busy, 1u, __ATOMIC_ACQUIRE))
        {
            if (held) checkChannel();
        }

        ~Lock()
        {
            if (!held) return;
            checkChannel();
            __atomic_store_n(&_wing._busy, 0u, __ATOMIC_RELEASE);
        }
    };

    SIM7080G::SIM7080G(Supply supply) : SIM7080G(Io::defaultPort(), supply) {}

    SIM7080G::SIM7080G(Port port, Supply supply) : _port(port), _supply(supply) {}

    SIM7080G::~SIM7080G()
    {
        if (_context) detach();
    }

    Result SIM7080G::attach() { return begin(false); }
    Result SIM7080G::startFromKnownOff() { return begin(true); }

    Result SIM7080G::begin(bool cold)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_context) return Result::InvalidState;
        if (_supply != Supply::Boost && _supply != Supply::Bypass) return Result::InvalidArg;

        Io::Context *ctx = nullptr;
        Result rc = Io::claim(_port, ctx);
        if (rc != Result::Ok) return rc;
        rc = Io::prepare(*ctx);
        if (rc != Result::Ok)
        {
            Io::unclaim(*ctx);
            return rc;
        }
        if (cold) rc = start(*ctx, _supply);
        if (rc == Result::Ok) rc = status(*ctx, true, cold ? 10000 : 1000);
        if (rc == Result::Ok) rc = Io::open(*ctx, cold ? 15000 : 5000);
        if (rc == Result::Ok)
        {
            char model[40];
            rc = Io::command(*ctx, "AT+CGMM", model, sizeof(model), 3000);
            if (rc == Result::Ok && !isModel(model)) rc = Result::Failure;
            if (rc != Result::Ok) Io::close(*ctx);
        }
        if (rc != Result::Ok)
        {
            // An ambiguous probe must never trigger a second pulse or cut VBAT.
            Io::release(*ctx);
            Io::unclaim(*ctx);
            return rc;
        }
        _context = ctx;
        _mode = Mode::Command;
        return Result::Ok;
    }

    Result SIM7080G::getStatus(Status &out)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        out = {_mode, _mode == Mode::Data && Io::connected(*_context)};
        return Result::Ok;
    }

    Result SIM7080G::detach() { return finish(false, nullptr); }
    Result SIM7080G::shutdown(ShutdownReport *report) { return finish(true, report); }

    Result SIM7080G::finish(bool turnOff, ShutdownReport *out)
    {
        ShutdownReport report = {PowerDown::NotAttempted, Result::NotReady, Result::NotReady};
        if (out) *out = report;
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (!_context) return Result::InvalidState;

        // Stop PPP before power-down. A failed transition or an uncertain
        // command channel precludes any further power command.
        Result rc = _mode == Mode::Data ? endData() : Result::Ok;
        report.cleanup = rc;
        if (turnOff && rc == Result::Ok)
        {
            if (_mode == Mode::UartSleep) rc = wake();
            if (rc == Result::Ok)
                rc = _mode == Mode::Command ? powerOff(report) : Result::InvalidState;
        }

        Result closed = Io::close(*_context);
        if (report.cleanup == Result::Ok) report.cleanup = closed;
        Io::release(*_context);
        Io::unclaim(*_context);
        _context = nullptr;
        _mode = Mode::Detached;
        if (out) *out = report;
        return rc == Result::Ok ? closed : rc;
    }

    Result SIM7080G::powerOff(ShutdownReport &report)
    {
        Io::Context &ctx = *_context;
        bool high;
        Result rc = Io::read(ctx, Pin::Status, high);
        if (rc != Result::Ok) return rc;
        if (!high || !Io::ready(ctx)) return Result::NotReady;
        bool sent = false;
        rc = Io::powerDown(ctx, sent);
        if (sent) report.powerDown = PowerDown::Unconfirmed;
        if (rc != Result::Ok) return rc;
        if (!sent) return Result::Failure;
        rc = status(ctx, false, 10000);
        if (rc != Result::Ok) return rc;

        // VDD_EXT is available only at a test point. Retain both rails
        // through the guard interval and sample translated STATUS again.
        Io::delayMs(2100);
        rc = Io::read(ctx, Pin::Status, high);
        if (rc != Result::Ok) return rc;
        if (high) return Result::NotReady;
        report.powerDown = PowerDown::Confirmed;
        if (_supply == Supply::Boost)
        {
            rc = Io::write(ctx, Pin::Key, false);
            if (rc == Result::Ok) rc = pulse(ctx, Pin::Clock, 1);
            report.latch = rc;
        }
        return rc;
    }

    // Called under the instance lock. A lost transport blocks a second
    // command in the same operation as well as subsequent public calls.
    Result SIM7080G::query(const char *request, char *out, size_t capacity, uint32_t timeoutMs)
    {
        if (_mode != Mode::Command || !Io::ready(*_context)) return Result::InvalidState;
        return Io::command(*_context, request, out, capacity, timeoutMs);
    }

    Result SIM7080G::getIdentity(Identity &identity)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        Identity result = {};
        Result rc = query("AT+CGMM", result.model, sizeof(result.model));
        if (rc != Result::Ok) return rc;
        if (!isModel(result.model)) return Result::Failure;
        rc = query("AT+CGMR", result.firmware, sizeof(result.firmware));
        if (rc != Result::Ok) return rc;
        if (!*result.firmware) return Result::Failure;
        identity = result;
        return Result::Ok;
    }

    Result SIM7080G::getSimState(SimState &state)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        return simState(*_context, state, 5000);
    }

    Result SIM7080G::getRegistration(Registration &state)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        return registration(*_context, state, 3000);
    }

    Result SIM7080G::getSignalQuality(SignalQuality &quality)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        char reply[32];
        Result rc = query("AT+CSQ", reply, sizeof(reply));
        if (rc != Result::Ok) return rc;
        const char *s = after(reply, "+CSQ:");
        unsigned a, b;
        if (!parseNumber(s, a) || !(s = after(s, ",")) || !parseNumber(s, b) || *s ||
            (a > 31 && a != 99) || (b > 7 && b != 99)) return Result::Failure;
        quality = {static_cast<uint8_t>(a), static_cast<uint8_t>(b)};
        return Result::Ok;
    }

    Result SIM7080G::connect(const char *apn, uint32_t timeoutMs)
    {
        if (!validApn(apn) || !timeoutMs) return Result::InvalidArg;
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        uint32_t start = Io::nowMs();
        SimState sim;
        Result rc = simState(*_context, sim, timeoutMs < 5000 ? timeoutMs : 5000);
        if (rc != Result::Ok) return rc;
        if (sim != SimState::Ready) return Result::NotReady;
        while (uint32_t left = remaining(start, timeoutMs))
        {
            Registration state;
            rc = registration(*_context, state, left < 3000 ? left : 3000);
            if (rc != Result::Ok) return rc;
            if (state == Registration::Denied) return Result::Failure;
            left = remaining(start, timeoutMs);
            if (!left) break;
            if (state == Registration::Home || state == Registration::Roaming)
            {
                rc = Io::connect(*_context, apn, left);
                if (rc == Result::Ok) _mode = Mode::Data;
                return rc;
            }
            Io::delayMs(left < 1000 ? left : 1000);
        }
        return Result::Timeout;
    }

    Result SIM7080G::getInterfaceIndex(int &index)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Data) return Result::InvalidState;
        int value = Io::interfaceIndex(*_context);
        if (value <= 0) return Result::NotReady;
        index = value;
        return Result::Ok;
    }

    Result SIM7080G::disconnect()
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Data) return Result::InvalidState;
        return endData();
    }

    Result SIM7080G::endData()
    {
        Result rc = Io::disconnect(*_context, 5000);
        _mode = rc == Result::Ok ? Mode::Command : Mode::RecoveryRequired;
        return rc;
    }

    Result SIM7080G::sendSms(const char *number, const char *text)
    {
        char pdu[361];
        size_t bytes;
        Result rc = Pdu::encode(number, text, pdu, sizeof(pdu), bytes);
        if (rc != Result::Ok) return rc;
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        rc = query("AT+CMGF=0");
        if (rc != Result::Ok) return rc;
        char request[24], reply[96];
        snprintf(request, sizeof(request), "AT+CMGS=%u", static_cast<unsigned>(bytes));
        rc = Io::command(*_context, request, reply, sizeof(reply), 65000, pdu);
        if (rc != Result::Ok) return rc;
        const char *s = after(reply, "+CMGS:");
        unsigned reference;
        return parseNumber(s, reference) && reference <= 255 && (!*s || *s == ',')
                   ? Result::Ok : Result::Failure;
    }

    Result SIM7080G::listSlots(uint16_t *slots, size_t capacity, uint16_t firstSlot,
                              size_t &count, bool &more, uint16_t &nextSlot)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        Result rc = query("AT+CMGF=0");
        if (rc != Result::Ok) return rc;
        Io::SmsList list = {slots, capacity, 0, false, firstSlot, 0};
        count = 0;
        more = false;
        nextSlot = 0;
        rc = Io::command(*_context, "AT+CMGL=0,1", nullptr, 0, 25000, nullptr, &list);
        if (rc != Result::Ok) return rc;
        count = list.count;
        more = list.more;
        nextSlot = list.nextSlot;
        return Result::Ok;
    }

    Result SIM7080G::readSms(uint16_t index, Sms &message)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        Result rc = query("AT+CMGF=0");
        if (rc != Result::Ok) return rc;
        char request[24], reply[512];
        snprintf(request, sizeof(request), "AT+CMGR=%u,1", static_cast<unsigned>(index));
        rc = Io::command(*_context, request, reply, sizeof(reply), 5000);
        if (rc != Result::Ok) return rc;

        char *pdu = strchr(reply, '\n');
        if (!pdu) return Result::Failure;
        *pdu++ = '\0';
        const char *s = after(reply, "+CMGR:");
        unsigned state, bytes;
        if (!parseNumber(s, state) || state > 1 || *s != ',') return Result::Failure;
        s = after(strrchr(s, ','), ",");
        if (!parseNumber(s, bytes) || !bytes || *s) return Result::Failure;
        Sms result = {};
        rc = Pdu::decode(pdu, result.sender, sizeof(result.sender), result.text, sizeof(result.text), bytes);
        if (rc == Result::Ok) message = result;
        return rc;
    }

    Result SIM7080G::deleteSms(uint16_t index)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        char request[24];
        snprintf(request, sizeof(request), "AT+CMGD=%u", static_cast<unsigned>(index));
        return query(request, nullptr, 0, 5000);
    }

    Result SIM7080G::enableSmsNotifications(bool enable)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        Result rc = Io::command(*_context, enable ? "AT+CNMI=2,1,0,0,0" : "AT+CNMI=0,0,0,0,0",
                                  nullptr, 0, 3000);
        if (rc != Result::Ok) return rc;
        return Io::command(*_context, enable ? "AT+CFGRI=1" : "AT+CFGRI=0", nullptr, 0, 3000);
    }

    Result SIM7080G::isRingActive(bool &active)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (!_context) return Result::InvalidState;
        bool high;
        Result rc = Io::read(*_context, Pin::Ring, high);
        if (rc == Result::Ok) active = !high;
        return rc;
    }

    Result SIM7080G::allowUartSleep()
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::Command) return Result::InvalidState;
        Result rc = Io::command(*_context, "AT+CSCLK=1", nullptr, 0, 3000);
        if (rc != Result::Ok) return rc;
        rc = Io::write(*_context, Pin::Dtr, true);
        if (rc == Result::Ok) _mode = Mode::UartSleep;
        return rc;
    }

    Result SIM7080G::wakeUart()
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        if (_mode != Mode::UartSleep) return Result::InvalidState;
        return wake();
    }

    Result SIM7080G::wake()
    {
        Result rc = Io::write(*_context, Pin::Dtr, false);
        if (rc != Result::Ok) return rc;
        Io::delayMs(100);
        rc = Io::command(*_context, "AT", nullptr, 0, 3000);
        if (rc == Result::Ok) _mode = Mode::Command;
        return rc;
    }

    Result SIM7080G::requestPsm(const PsmRequest &request)
    {
        char tau[9], active[9];
        Result rc = Timers::encodePsm(request, tau, active);
        if (rc != Result::Ok) return rc;
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        // SIMCom negotiates timers on the transition from disabled to enabled.
        rc = query("AT+CPSMS=0");
        if (rc != Result::Ok) return rc;
        char cmd[40];
        snprintf(cmd, sizeof(cmd), "AT+CPSMS=1,,,\"%s\",\"%s\"", tau, active);
        return query(cmd);
    }

    Result SIM7080G::getPsm(PsmStatus &parameters)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        char reply[96];
        Result rc = query("AT+CPSMRDP", reply, sizeof(reply));
        return rc == Result::Ok ? Timers::parsePsm(reply, parameters) : rc;
    }

    Result SIM7080G::disablePsm()
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        return query("AT+CPSMS=0");
    }

    Result SIM7080G::requestEdrx(Radio radio, uint32_t cycleMs)
    {
        char cycle[5];
        Result rc = Timers::encodeEdrx(radio, cycleMs, cycle);
        if (rc != Result::Ok) return rc;
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        char request[28];
        snprintf(request, sizeof(request), "AT+CEDRXS=1,%d,\"%s\"", radio == Radio::CatM ? 4 : 5, cycle);
        return query(request);
    }

    Result SIM7080G::getEdrx(EdrxStatus &parameters)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        char reply[64];
        Result rc = query("AT+CEDRXRDP", reply, sizeof(reply));
        return rc == Result::Ok ? Timers::parseEdrx(reply, parameters) : rc;
    }

    Result SIM7080G::disableEdrx()
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        return query("AT+CEDRXS=0");
    }

    Result SIM7080G::startGnss(Antenna antenna)
    {
        if (antenna != Antenna::Passive && antenna != Antenna::ActiveWithBias)
            return Result::InvalidArg;
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        const bool bias = antenna == Antenna::ActiveWithBias;
        Result rc = query(bias ? "AT+SGPIO=0,4,1,1" : "AT+SGPIO=0,4,1,0");
        if (rc == Result::Ok) rc = query("AT+CGNSPWR=1", nullptr, 0, 10000);
        if (bias && rc != Result::Ok) query("AT+SGPIO=0,4,1,0");
        return rc;
    }

    Result SIM7080G::stopGnss()
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        Result rc = query("AT+CGNSPWR=0", nullptr, 0, 10000);
        Result bias = query("AT+SGPIO=0,4,1,0");
        return rc == Result::Ok ? bias : rc;
    }

    namespace
    {
        bool utcValid(const char *s)
        {
            if (strlen(s) != 18 || s[14] != '.') return false;
            for (unsigned i = 0; i < 18; ++i)
                if (i != 14 && (s[i] < '0' || s[i] > '9')) return false;
            auto pair = [s](unsigned i) { return 10 * (s[i] - '0') + s[i + 1] - '0'; };
            int year = pair(0) * 100 + pair(2);
            int month = pair(4);
            if (year < 1980 || month < 1 || month > 12) return false;
            constexpr int days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
            bool leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
            return pair(6) >= 1 && pair(6) <= days[month - 1] + (month == 2 && leap) &&
                   pair(8) < 24 && pair(10) < 60 && pair(12) <= 60;
        }

        // SIMCom sends fixed point ASCII. Avoid float scanf support and locale
        // dependencies on targets with a minimal C library.
        bool decimal(const char *s, double &value)
        {
            if (strlen(s) > 12) return false;
            bool negative = *s == '-';
            if (negative || *s == '+') ++s;
            if (*s < '0' || *s > '9') return false;
            double n = 0;
            while (*s >= '0' && *s <= '9') n = n * 10 + (*s++ - '0');
            double scale = 1;
            if (*s == '.')
            {
                ++s;
                if (*s < '0' || *s > '9') return false;
                while (*s >= '0' && *s <= '9')
                {
                    n = n * 10 + (*s++ - '0');
                    scale *= 10;
                }
            }
            value = (negative ? -n : n) / scale;
            return !*s;
        }
    }

    Result SIM7080G::getFix(Fix &fix)
    {
        Lock lock(*this);
        if (!lock.held) return Result::LockFailed;
        char reply[256];
        Result rc = query("AT+CGNSINF", reply, sizeof(reply));
        if (rc != Result::Ok) return rc;
        const char *info = after(reply, "+CGNSINF:");
        if (!info) return Result::Failure;
        if (after(info, "0,") || after(info, "1,0,") || after(info, "1,,"))
            return Result::NotReady;
        const char *first = after(info, "1,1,");
        if (!first) return Result::Failure;
        char *start = reply + (first - reply);
        const char *fields[5];
        for (auto &field : fields)
        {
            field = start;
            char *end = strchr(start, ',');
            if (!end) return Result::Failure;
            *end = '\0';
            start = end + 1;
        }
        Fix result = {};
        double altitude, speed;
        if (!utcValid(fields[0]) ||
            !decimal(fields[1], result.latitude) || result.latitude < -90 || result.latitude > 90 ||
            !decimal(fields[2], result.longitude) || result.longitude < -180 || result.longitude > 180 ||
            !decimal(fields[3], altitude) || altitude < -99999 || altitude > 99999 ||
            !decimal(fields[4], speed) || speed < 0 || speed > 999.99)
            return Result::Failure;
        memcpy(result.utc, fields[0], sizeof(result.utc));
        result.altitudeMeters = static_cast<float>(altitude);
        result.speedKph = static_cast<float>(speed);
        fix = result;
        return Result::Ok;
    }
}
}
