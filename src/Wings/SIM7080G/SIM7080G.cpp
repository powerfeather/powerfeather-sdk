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
#include "Port.h"
#include "Sms.h"

#include <stdio.h>
#include <string.h>

namespace PowerFeather
{
namespace Wings
{
    namespace Port = SIM7080GPort;
    using Port::Pin;

    namespace
    {
        // One physical socket and one command stream, even across instances.
        // Never spin in a high priority task waiting for a lower priority owner.
        SIM7080G *owner;
        unsigned busy;
        struct Lock
        {
            bool held = !__atomic_exchange_n(&busy, 1u, __ATOMIC_ACQUIRE);
            ~Lock() { if (held) __atomic_store_n(&busy, 0u, __ATOMIC_RELEASE); }
        };

        uint32_t remaining(uint32_t start, uint32_t timeout)
        {
            uint32_t elapsed = Port::nowMs() - start;
            return elapsed < timeout ? timeout - elapsed : 0;
        }

        // Always release the pin, including after a failed assertion.
        Result pulse(Pin pin, uint32_t ms)
        {
            Result rc = Port::write(pin, true);
            if (rc == Result::Ok) Port::delayMs(ms);
            Result low = Port::write(pin, false);
            return rc == Result::Ok ? low : rc;
        }

        Result start(SIM7080G::Supply supply)
        {
            // U8 holds U7 reset for up to 350 ms after the battery stabilizes.
            Port::delayMs(360);
            bool high;
            Result rc = Port::read(Pin::Status, high);
            if (rc != Result::Ok || high) return rc; // Already running. Probe only.

            if (supply == SIM7080G::Supply::Boost)
            {
                rc = Port::write(Pin::Key, true); // D10 is also U7's data input.
                if (rc == Result::Ok) rc = pulse(Pin::Clock, 1);
                Result low = Port::write(Pin::Key, false);
                if (rc != Result::Ok) return rc;
                if (low != Result::Ok) return low;
            }
            Port::delayMs(30); // At least 20 ms of stable VBAT before PWRKEY.
            return pulse(Pin::Key, 1100);
        }

        Result status(bool expected, uint32_t timeout)
        {
            uint32_t start = Port::nowMs();
            do
            {
                bool high;
                Result rc = Port::read(Pin::Status, high);
                if (rc != Result::Ok || high == expected) return rc;
                Port::delayMs(20);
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

        const char *after(const char *s, const char *prefix)
        {
            size_t n = strlen(prefix);
            if (strncmp(s, prefix, n)) return nullptr;
            s += n;
            while (*s == ' ') ++s;
            return s;
        }

        bool parseNumber(const char *&s, unsigned &value, unsigned maximum = 65535)
        {
            if (!s || *s < '0' || *s > '9') return false;
            value = 0;
            do
            {
                unsigned digit = *s++ - '0';
                if (value > maximum / 10 || (value == maximum / 10 && digit > maximum % 10))
                    return false;
                value = value * 10 + digit;
            } while (*s >= '0' && *s <= '9');
            while (*s == ' ') ++s;
            return true;
        }

        Result simState(SIM7080G::SimState &state, uint32_t timeout)
        {
            char reply[48];
            Result rc = Port::command("AT+CPIN?", reply, sizeof(reply), timeout);
            if (rc != Result::Ok) return rc;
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

        Result registration(SIM7080G::Registration &state, uint32_t timeout)
        {
            char reply[192];
            Result rc = Port::command("AT+CEREG?", reply, sizeof(reply), timeout);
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

    SIM7080G::~SIM7080G()
    {
        // Another instance can briefly hold the lock while checking ownership.
        // Its rejected call must not leave a dangling owner after destruction.
        while (__atomic_load_n(&owner, __ATOMIC_ACQUIRE) == this && deinit() == Result::LockFailed)
            Port::delayMs(1);
    }

    Result SIM7080G::init(Startup startup, Supply supply)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (owner) return Result::InvalidState;
        if ((startup != Startup::Resume && startup != Startup::ColdStart) ||
            (supply != Supply::Boost && supply != Supply::Bypass)) return Result::InvalidArg;

        Result rc = Port::prepare();
        if (rc != Result::Ok) return rc;
        bool cold = startup == Startup::ColdStart;
        if (cold) rc = start(supply);
        if (rc == Result::Ok) rc = status(true, cold ? 10000 : 1000);
        if (rc == Result::Ok) rc = Port::open(cold ? 15000 : 5000);
        if (rc == Result::Ok)
        {
            char model[40];
            rc = Port::command("AT+CGMM", model, sizeof(model), 3000);
            if (rc == Result::Ok && !isModel(model)) rc = Result::Failure;
            if (rc != Result::Ok) Port::close();
        }
        if (rc != Result::Ok)
        {
            // A missing response is ambiguous. Never retry PWRKEY or cut VBAT.
            Port::release();
            return rc;
        }
        __atomic_store_n(&owner, this, __ATOMIC_RELEASE);
        _supply = supply;
        _data = _sleeping = false;
        return Result::Ok;
    }

    Result SIM7080G::deinit()
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (owner != this) return Result::InvalidState;
        Result rc = _data ? Port::disconnect(5000) : Result::Ok;
        Result closed = Port::close();
        Port::release();
        __atomic_store_n(&owner, nullptr, __ATOMIC_RELEASE);
        return rc == Result::Ok ? closed : rc;
    }

    bool SIM7080G::canCommand() const
    {
        return owner == this && !_data && !_sleeping;
    }

    Result SIM7080G::shutdown()
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        bool high;
        Result rc = Port::read(Pin::Status, high);
        if (rc != Result::Ok) return rc;
        if (!high) return Result::NotReady;
        // The port requires NORMAL POWER DOWN. An OK alone is insufficient.
        rc = Port::command("AT+CPOWD=1", nullptr, 0, 30000);
        if (rc != Result::Ok) return rc;
        rc = status(false, 10000);
        if (rc != Result::Ok) return rc;

        // Keep both rails up during the guard interval. VDD_EXT is a test
        // point, so the application must still verify physical restart timing.
        Port::delayMs(2100);
        rc = Port::read(Pin::Status, high);
        if (rc != Result::Ok) return rc;
        if (high) return Result::NotReady;
        if (_supply == Supply::Boost)
        {
            rc = Port::write(Pin::Key, false);
            if (rc == Result::Ok) rc = pulse(Pin::Clock, 1);
        }
        Result closed = Port::close();
        Port::release();
        __atomic_store_n(&owner, nullptr, __ATOMIC_RELEASE);
        return rc == Result::Ok ? closed : rc;
    }

    Result SIM7080G::query(const char *request, char *out, size_t capacity, uint32_t timeoutMs)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        return Port::command(request, out, capacity, timeoutMs);
    }

    Result SIM7080G::getModel(char *model, size_t capacity)
    {
        if (!model || !capacity) return Result::InvalidArg;
        Result rc = query("AT+CGMM", model, capacity);
        return rc == Result::Ok && !isModel(model) ? Result::Failure : rc;
    }

    Result SIM7080G::getFirmware(char *version, size_t capacity)
    {
        if (!version || !capacity) return Result::InvalidArg;
        Result rc = query("AT+CGMR", version, capacity);
        return rc == Result::Ok && !*version ? Result::Failure : rc;
    }

    Result SIM7080G::getSimState(SimState &state)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        return simState(state, 5000);
    }

    Result SIM7080G::getRegistration(Registration &state)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        return registration(state, 3000);
    }

    Result SIM7080G::getSignalQuality(uint8_t &rssi, uint8_t &ber)
    {
        char reply[32];
        Result rc = query("AT+CSQ", reply, sizeof(reply));
        if (rc != Result::Ok) return rc;
        const char *s = after(reply, "+CSQ:");
        unsigned a, b;
        if (!parseNumber(s, a) || !(s = after(s, ",")) || !parseNumber(s, b) || *s ||
            (a > 31 && a != 99) || (b > 7 && b != 99)) return Result::Failure;
        rssi = a;
        ber = b;
        return Result::Ok;
    }

    Result SIM7080G::connect(const char *apn, uint32_t timeoutMs)
    {
        if (!validApn(apn) || !timeoutMs) return Result::InvalidArg;
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        uint32_t start = Port::nowMs();
        SimState sim;
        Result rc = simState(sim, timeoutMs < 5000 ? timeoutMs : 5000);
        if (rc != Result::Ok) return rc;
        if (sim != SimState::Ready) return Result::NotReady;
        while (uint32_t left = remaining(start, timeoutMs))
        {
            Registration state;
            rc = registration(state, left < 3000 ? left : 3000);
            if (rc != Result::Ok) return rc;
            if (state == Registration::Denied) return Result::Failure;
            left = remaining(start, timeoutMs);
            if (!left) break;
            if (state == Registration::Home || state == Registration::Roaming)
            {
                rc = Port::connect(apn, left);
                _data = rc == Result::Ok;
                return rc;
            }
            Port::delayMs(left < 1000 ? left : 1000);
        }
        return Result::Timeout;
    }

    Result SIM7080G::isConnected(bool &up)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (owner != this) return Result::InvalidState;
        up = _data && Port::connected();
        return Result::Ok;
    }

    Result SIM7080G::disconnect()
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (owner != this || !_data) return Result::InvalidState;
        Result rc = Port::disconnect(5000);
        _data = false;
        return rc;
    }

    namespace
    {
        Result selectPdu()
        {
            return Port::command("AT+CMGF=0", nullptr, 0, 3000);
        }
    }

    Result SIM7080G::sendSms(const char *number, const char *text)
    {
        char pdu[361];
        size_t bytes;
        Result rc = Sms::encode(number, text, pdu, sizeof(pdu), bytes);
        if (rc != Result::Ok) return rc;
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        rc = selectPdu();
        if (rc != Result::Ok) return rc;
        char request[24], reply[96];
        snprintf(request, sizeof(request), "AT+CMGS=%u", static_cast<unsigned>(bytes));
        rc = Port::command(request, reply, sizeof(reply), 65000, pdu);
        if (rc != Result::Ok) return rc;
        const char *s = after(reply, "+CMGS:");
        unsigned reference;
        return parseNumber(s, reference) && reference <= 255 && (!*s || *s == ',')
                   ? Result::Ok : Result::Failure;
    }

    Result SIM7080G::getUnreadSmsIndex(uint16_t &index)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        Result rc = selectPdu();
        if (rc != Result::Ok) return rc;
        char header[128];
        rc = Port::command("AT+CMGL=0,1", header, sizeof(header), 25000);
        if (rc != Result::Ok) return rc;
        if (!*header) return Result::NotReady;
        const char *s = after(header, "+CMGL:");
        unsigned value;
        if (!parseNumber(s, value) || !(s = after(s, ",")) || !after(s, "0,"))
            return Result::Failure;
        index = value;
        return Result::Ok;
    }

    Result SIM7080G::readSms(uint16_t index, char *sender, size_t senderCapacity,
                             char *text, size_t textCapacity)
    {
        if (!sender || !senderCapacity || !text || !textCapacity)
            return Result::InvalidArg;
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        Result rc = selectPdu();
        if (rc != Result::Ok) return rc;
        char request[24], reply[512];
        snprintf(request, sizeof(request), "AT+CMGR=%u,1", static_cast<unsigned>(index));
        rc = Port::command(request, reply, sizeof(reply), 5000);
        if (rc != Result::Ok) return rc;

        char *pdu = strchr(reply, '\n');
        if (!pdu) return Result::Failure;
        *pdu++ = '\0';
        const char *s = after(reply, "+CMGR:");
        unsigned state, bytes;
        if (!parseNumber(s, state) || state > 1 || *s != ',') return Result::Failure;
        s = after(strrchr(s, ','), ",");
        if (!parseNumber(s, bytes) || !bytes || *s) return Result::Failure;
        return Sms::decode(pdu, sender, senderCapacity, text, textCapacity, bytes);
    }

    Result SIM7080G::deleteSms(uint16_t index)
    {
        char request[24];
        snprintf(request, sizeof(request), "AT+CMGD=%u", static_cast<unsigned>(index));
        return query(request, nullptr, 0, 5000);
    }

    Result SIM7080G::enableSmsNotifications(bool enable)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        Result rc = Port::command(enable ? "AT+CNMI=2,1,0,0,0" : "AT+CNMI=0,0,0,0,0",
                                  nullptr, 0, 3000);
        if (rc != Result::Ok) return rc;
        return Port::command(enable ? "AT+CFGRI=1" : "AT+CFGRI=0", nullptr, 0, 3000);
    }

    Result SIM7080G::isRingActive(bool &active)
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (owner != this) return Result::InvalidState;
        bool high;
        Result rc = Port::read(Pin::Ring, high);
        if (rc == Result::Ok) active = !high;
        return rc;
    }

    Result SIM7080G::sleep()
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        Result rc = Port::command("AT+CSCLK=1", nullptr, 0, 3000);
        if (rc != Result::Ok) return rc;
        rc = Port::write(Pin::Dtr, true);
        if (rc == Result::Ok) _sleeping = true;
        return rc;
    }

    Result SIM7080G::wake()
    {
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (owner != this || !_sleeping) return Result::InvalidState;
        Result rc = Port::write(Pin::Dtr, false);
        if (rc != Result::Ok) return rc;
        Port::delayMs(100);
        rc = Port::command("AT", nullptr, 0, 3000);
        if (rc == Result::Ok) _sleeping = false;
        return rc;
    }

    namespace
    {
        bool bits(const char *s, size_t count)
        {
            if (!s) return false;
            for (size_t i = 0; i < count; ++i)
                if (s[i] != '0' && s[i] != '1') return false;
            return !s[count];
        }
    }

    Result SIM7080G::requestPsm(const char *periodicTau, const char *activeTime)
    {
        if (!bits(periodicTau, 8) || !bits(activeTime, 8)) return Result::InvalidArg;
        Lock lock;
        if (!lock.held) return Result::LockFailed;
        if (!canCommand()) return Result::InvalidState;
        // SIMCom negotiates timers on the transition from disabled to enabled.
        Result rc = Port::command("AT+CPSMS=0", nullptr, 0, 3000);
        if (rc != Result::Ok) return rc;
        char request[40];
        snprintf(request, sizeof(request), "AT+CPSMS=1,,,\"%s\",\"%s\"", periodicTau, activeTime);
        return Port::command(request, nullptr, 0, 3000);
    }

    Result SIM7080G::getPsm(Psm &parameters)
    {
        char reply[96];
        Result rc = query("AT+CPSMRDP", reply, sizeof(reply));
        if (rc != Result::Ok) return rc;
        const char *s = after(reply, "+CPSMRDP:");
        unsigned mode, seconds[5] = {};
        if (!parseNumber(s, mode) || mode > 1) return Result::Failure;
        if (mode || *s)
        {
            for (unsigned &value : seconds)
                if (!(s = after(s, ",")) || !parseNumber(s, value, UINT32_MAX))
                    return Result::Failure;
            if (*s) return Result::Failure;
        }
        parameters = {mode != 0, seconds[0], seconds[1], seconds[2], seconds[3], seconds[4]};
        return Result::Ok;
    }

    Result SIM7080G::disablePsm()
    {
        return query("AT+CPSMS=0");
    }

    Result SIM7080G::requestEdrx(Radio radio, const char *cycle)
    {
        if ((radio != Radio::CatM && radio != Radio::NbIoT) || !bits(cycle, 4))
            return Result::InvalidArg;
        char request[28];
        snprintf(request, sizeof(request), "AT+CEDRXS=1,%d,\"%s\"", radio == Radio::CatM ? 4 : 5, cycle);
        return query(request);
    }

    Result SIM7080G::getEdrx(Edrx &parameters)
    {
        char reply[64];
        Result rc = query("AT+CEDRXRDP", reply, sizeof(reply));
        if (rc != Result::Ok) return rc;
        const char *s = after(reply, "+CEDRXRDP:");
        unsigned radio;
        if (!parseNumber(s, radio)) return Result::Failure;
        if (!radio && !*s) return Result::NotReady;
        if (radio != 4 && radio != 5) return Result::Failure;
        Edrx result = {};
        result.radio = radio == 4 ? Radio::CatM : Radio::NbIoT;
        char *fields[] = {result.requestedCycle, result.networkCycle, result.pagingWindow};
        for (char *field : fields)
        {
            if (!*s) break;
            if (!(s = after(s, ",")) || *s++ != '"') return Result::Failure;
            for (unsigned i = 0; i < 4; ++i)
            {
                if (*s != '0' && *s != '1') return Result::Failure;
                field[i] = *s++;
            }
            if (*s++ != '"') return Result::Failure;
            while (*s == ' ') ++s;
        }
        if (*s) return Result::Failure;
        parameters = result;
        return Result::Ok;
    }

    Result SIM7080G::disableEdrx()
    {
        return query("AT+CEDRXS=0");
    }

    Result SIM7080G::enableGnss(bool enable)
    {
        return query(enable ? "AT+CGNSPWR=1" : "AT+CGNSPWR=0", nullptr, 0, 10000);
    }

    Result SIM7080G::enableAntennaBias(bool enable)
    {
        return query(enable ? "AT+SGPIO=0,4,1,1" : "AT+SGPIO=0,4,1,0");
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
