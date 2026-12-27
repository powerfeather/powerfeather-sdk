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

#include "Wings/SIM7080G/Timers.h"

#include <assert.h>
#include <string.h>

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080G;
using Radio = SIM7080G::Radio;
namespace Timers = PowerFeather::Wings::Timers;

static void psmRequests()
{
    struct Example
    {
        SIM7080G::PsmRequest request;
        const char *tau;
        const char *active;
    };
    const Example cases[] = {
        {{0, 0}, "01100000", "00000000"},
        {{62, 62}, "01111111", "00011111"},
        {{90, 120}, "10000011", "00100010"},
        {{930, 1860}, "10011111", "00111111"},
        {{960, 2160}, "10110000", "01000110"},
        {{1860, 11160}, "10111111", "01011111"},
        {{2400, 2}, "00000100", "00000001"},
        {{18600, 60}, "00011111", "00011110"},
        {{21600, 180}, "00100110", "00100011"},
        {{111600, 240}, "00111111", "00100100"},
        {{252000, 240}, "01000111", "00100100"},
        {{1116000, 240}, "01011111", "00100100"},
        {{35712000, 240}, "11011111", "00100100"}
    };
    char tau[9], active[9];
    for (const auto &example : cases)
    {
        assert(Timers::encodePsm(example.request, tau, active) == Result::Ok);
        assert(!strcmp(tau, example.tau) && !strcmp(active, example.active));
    }

    const SIM7080G::PsmRequest invalid[] = {
        {1, 2}, {64, 60}, {950, 60}, {1920, 60}, {35712001, 60}, {UINT32_MAX, 60},
        {21600, 1}, {21600, 90}, {21600, 1920}, {21600, 11161}, {21600, UINT32_MAX}
    };
    for (const auto &request : invalid)
    {
        assert(Timers::encodePsm(request, tau, active) == Result::InvalidArg);
        assert(!strcmp(tau, "11011111") && !strcmp(active, "00100100"));
    }
}

static void psmReports()
{
    SIM7080G::PsmStatus psm = {};
    assert(Timers::parsePsm("+CPSMRDP: 1,240,252000,120,144000,3600", psm) == Result::Ok);
    assert(psm.enabled && psm.requestedActive.present && psm.requestedActive.seconds == 240);
    assert(psm.requestedTau.present && psm.requestedTau.seconds == 252000);
    assert(psm.networkActive.present && psm.networkActive.seconds == 120);
    assert(psm.networkExtendedTau.present && psm.networkExtendedTau.seconds == 144000);
    assert(psm.networkTau.present && psm.networkTau.seconds == 3600);

    const char *invalid[] = {
        nullptr, "", "+CPSMS: 0", "+CPSMRDP: 2", "+CPSMRDP: 1", "+CPSMRDP: 1,1,2,3,4",
        "+CPSMRDP: 0,1,2,3,4,5,6", "+CPSMRDP: 1,0,4294967296,0,0,0",
        "+CPSMRDP: 1,1,2,-1,4,5", "+CPSMRDP: 1,1,2,3,4,5\nOK"
    };
    for (const auto *reply : invalid)
    {
        assert(Timers::parsePsm(reply, psm) == Result::Failure);
        assert(psm.enabled && psm.networkTau.seconds == 3600);
    }

    assert(Timers::parsePsm("+CPSMRDP: 1, 240, 252000, 0, , 3600", psm) == Result::Ok);
    assert(psm.networkActive.present && psm.networkActive.seconds == 0);
    assert(!psm.networkExtendedTau.present && psm.networkTau.seconds == 3600);
    assert(Timers::parsePsm("+CPSMRDP: 0,0,0,0,0,0", psm) == Result::Ok);
    assert(!psm.enabled && psm.requestedTau.present && !psm.requestedTau.seconds);
    assert(Timers::parsePsm("+CPSMRDP: 0", psm) == Result::Ok);
    assert(!psm.enabled && !psm.requestedTau.present && !psm.networkActive.present);
}

static void edrxRequests()
{
    struct Cycle
    {
        uint32_t ms;
        const char *bits;
        bool catM;
        bool nb;
    };
    const Cycle cycles[] = {
        {5120, "0000", true, false}, {10240, "0001", true, false},
        {20480, "0010", true, true}, {40960, "0011", true, true},
        {61440, "0100", true, false}, {81920, "0101", true, true},
        {102400, "0110", true, false}, {122880, "0111", true, false},
        {143360, "1000", true, false}, {163840, "1001", true, true},
        {327680, "1010", true, true}, {655360, "1011", true, true},
        {1310720, "1100", true, true}, {2621440, "1101", true, true},
        {5242880, "1110", false, true}, {10485760, "1111", false, true}
    };
    char bits[5];
    for (const auto &cycle : cycles)
    {
        assert(Timers::encodeEdrx(Radio::CatM, cycle.ms, bits) ==
               (cycle.catM ? Result::Ok : Result::InvalidArg));
        if (cycle.catM) assert(!strcmp(bits, cycle.bits));
        assert(Timers::encodeEdrx(Radio::NbIoT, cycle.ms, bits) ==
               (cycle.nb ? Result::Ok : Result::InvalidArg));
        if (cycle.nb) assert(!strcmp(bits, cycle.bits));
    }
    assert(Timers::encodeEdrx(Radio::NbIoT, 0, bits) == Result::InvalidArg);
    assert(Timers::encodeEdrx(Radio::CatM, 20481, bits) == Result::InvalidArg);
    assert(Timers::encodeEdrx(static_cast<Radio>(9), 20480, bits) == Result::InvalidArg);
}

static void edrxReports()
{
    SIM7080G::EdrxStatus edrx = {};
    assert(Timers::parseEdrx("+CEDRXRDP: 5,\"0000\",\"0010\",\"0100\"", edrx) == Result::Ok);
    assert(edrx.radio == Radio::NbIoT);
    assert(edrx.requestedCycle.present && edrx.requestedCycle.milliseconds == 5120);
    assert(edrx.networkCycle.present && edrx.networkCycle.milliseconds == 20480);
    assert(edrx.pagingWindow.present && edrx.pagingWindow.milliseconds == 12800);
    assert(Timers::parseEdrx("+CEDRXRDP: 0", edrx) == Result::NotReady);
    const char *invalid[] = {
        nullptr, "", "+CEDRXRDP: 1", "+CEDRXRDP: 0,\"0010\"", "+CEDRXRDP: 4,\"101\"",
        "+CEDRXRDP: 5,\"0112\"", "+CEDRXRDP: 4,\"0010\",", "+CEDRXRDP: 5,0010",
        "+CEDRXRDP: 4,\"1000\"x", "+CEDRXRDP: 5,\"0010\",\"0011\",\"1111\",\"1111\""
    };
    for (const auto *reply : invalid)
    {
        assert(Timers::parseEdrx(reply, edrx) == Result::Failure);
        assert(edrx.radio == Radio::NbIoT && edrx.pagingWindow.milliseconds == 12800);
    }

    assert(Timers::parseEdrx("+CEDRXRDP: 4, \"0010\", \"0011\", \"0100\"", edrx) == Result::Ok);
    assert(edrx.radio == Radio::CatM && edrx.pagingWindow.milliseconds == 6400);
    assert(Timers::parseEdrx("+CEDRXRDP: 4,\"0011\",\"1111\"", edrx) == Result::Ok);
    assert(edrx.networkCycle.milliseconds == 2621440 && !edrx.pagingWindow.present);
    assert(Timers::parseEdrx("+CEDRXRDP: 5,\"0011\",\"0110\"", edrx) == Result::Ok);
    assert(edrx.networkCycle.milliseconds == 20480);
    assert(Timers::parseEdrx("+CEDRXRDP: 5,\"0011\",\"0001\",\"0010\"", edrx) == Result::Ok);
    assert(!edrx.networkCycle.present && !edrx.pagingWindow.present);
    assert(Timers::parseEdrx("+CEDRXRDP: 4,\"0011\"", edrx) == Result::Ok);
    assert(edrx.requestedCycle.milliseconds == 40960 && !edrx.networkCycle.present);
    assert(Timers::parseEdrx("+CEDRXRDP: 4", edrx) == Result::Ok);
    assert(!edrx.requestedCycle.present && !edrx.networkCycle.present && !edrx.pagingWindow.present);
}

int main()
{
    psmRequests();
    psmReports();
    edrxRequests();
    edrxReports();
}
