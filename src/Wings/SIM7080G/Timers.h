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

#pragma once

#include "Wings/SIM7080G.h"
#include "Response.h"

namespace PowerFeather
{
namespace Wings
{
namespace Timers
{
    template <size_t N>
    inline void writeBits(unsigned code, char (&bits)[N])
    {
        bits[N - 1] = '\0';
        for (size_t i = N - 1; i; --i)
        {
            bits[i - 1] = (code & 1u) ? '1' : '0';
            code >>= 1;
        }
    }

    struct Unit
    {
        uint32_t seconds;
        unsigned code;
    };

    // A timer octet has a three-bit unit and a five-bit count. Try the
    // smallest unit first and never silently round a requested duration.
    template <size_t N>
    inline bool timerCode(uint32_t seconds, const Unit (&units)[N], unsigned &code)
    {
        for (const Unit &unit : units)
        {
            if (seconds > 31 * unit.seconds || seconds % unit.seconds) continue;
            code = (unit.code << 5) | (seconds / unit.seconds);
            return true;
        }
        return false;
    }

    inline Result encodePsm(const SIM7080G::PsmRequest &request, char (&tau)[9], char (&active)[9])
    {
        // SIMCom Low Power Mode Application Note V1.02, tables 1 and 2.
        static constexpr Unit t3412[] = {
            {2, 3}, {30, 4}, {60, 5}, {600, 0}, {3600, 1}, {36000, 2}, {1152000, 6}
        };
        static constexpr Unit t3324[] = {{2, 0}, {60, 1}, {360, 2}};
        unsigned periodicCode, activeCode;
        if (!timerCode(request.periodicTauSeconds, t3412, periodicCode) ||
            !timerCode(request.activeSeconds, t3324, activeCode))
            return Result::InvalidArg;
        writeBits(periodicCode, tau);
        writeBits(activeCode, active);
        return Result::Ok;
    }

    inline Result parsePsm(const char *reply, SIM7080G::PsmStatus &out)
    {
        using namespace SIM7080GPort;
        const char *s = reply ? after(reply, "+CPSMRDP:") : nullptr;
        unsigned mode;
        if (!parseNumber(s, mode, 1)) return Result::Failure;

        SIM7080G::PsmStatus status = {};
        status.enabled = mode != 0;
        if (status.enabled || *s)
        {
            // Preserve a reported zero (including denial of network active
            // time) distinctly from an omitted value. Disabled may be just 0.
            SIM7080G::Timer *fields[] = {
                &status.requestedActive, &status.requestedTau, &status.networkActive,
                &status.networkExtendedTau, &status.networkTau
            };
            for (auto *field : fields)
            {
                s = after(s, ",");
                if (!s) return Result::Failure;
                if (!*s || *s == ',') continue;
                unsigned seconds;
                if (!parseNumber(s, seconds, UINT32_MAX)) return Result::Failure;
                *field = {true, seconds};
            }
            if (*s) return Result::Failure;
        }
        out = status;
        return Result::Ok;
    }

    inline uint32_t cycleMilliseconds(unsigned code)
    {
        static constexpr uint32_t cycles[] = {
            5120, 10240, 20480, 40960, 61440, 81920, 102400, 122880,
            143360, 163840, 327680, 655360, 1310720, 2621440, 5242880, 10485760
        };
        return cycles[code];
    }

    // TS 24.008, section 10.5.5.32, notes 4-6. A zero result means
    // the receiving radio treats the eDRX information element as absent.
    inline uint32_t networkMilliseconds(SIM7080G::Radio radio, unsigned code)
    {
        if (radio == SIM7080G::Radio::CatM)
            return cycleMilliseconds(code > 13 ? 13 : code);
        if (code < 2) return 0;
        if (code == 4 || (code >= 6 && code <= 8)) code = 2;
        return cycleMilliseconds(code);
    }

    inline Result encodeEdrx(SIM7080G::Radio radio, uint32_t cycleMs, char (&cycle)[5])
    {
        if (radio != SIM7080G::Radio::CatM && radio != SIM7080G::Radio::NbIoT)
            return Result::InvalidArg;
        for (unsigned code = 0; code < 16; ++code)
        {
            if (cycleMilliseconds(code) == cycleMs && networkMilliseconds(radio, code) == cycleMs)
            {
                writeBits(code, cycle);
                return Result::Ok;
            }
        }
        return Result::InvalidArg;
    }

    inline bool readNibble(const char *&s, unsigned &code)
    {
        s = SIM7080GPort::after(s, ",");
        if (!s || *s++ != '"') return false;
        code = 0;
        for (unsigned i = 0; i < 4; ++i)
        {
            if (*s != '0' && *s != '1') return false;
            code = (code << 1) | (*s++ - '0');
        }
        if (*s++ != '"') return false;
        while (*s == ' ') ++s;
        return true;
    }

    inline Result parseEdrx(const char *reply, SIM7080G::EdrxStatus &out)
    {
        using namespace SIM7080GPort;
        const char *s = reply ? after(reply, "+CEDRXRDP:") : nullptr;
        unsigned radio;
        if (!parseNumber(s, radio)) return Result::Failure;
        if (!radio && !*s) return Result::NotReady;
        if (radio != 4 && radio != 5) return Result::Failure;

        SIM7080G::EdrxStatus status = {};
        status.radio = radio == 4 ? SIM7080G::Radio::CatM : SIM7080G::Radio::NbIoT;
        unsigned code;
        if (*s)
        {
            // SIMCom can report a nominal request outside the radio's set
            // (e.g. 0000 for NB-IoT in the Low Power note, section 7.2.1).
            if (!readNibble(s, code)) return Result::Failure;
            status.requestedCycle = {true, cycleMilliseconds(code)};
        }
        if (*s)
        {
            if (!readNibble(s, code)) return Result::Failure;
            uint32_t ms = networkMilliseconds(status.radio, code);
            status.networkCycle = {ms != 0, ms};
        }
        if (*s)
        {
            if (!readNibble(s, code) || *s) return Result::Failure;
            if (status.networkCycle.present)
                status.pagingWindow = {true, (code + 1u) * (radio == 4 ? 1280u : 2560u)};
        }
        out = status;
        return Result::Ok;
    }
}
}
}
