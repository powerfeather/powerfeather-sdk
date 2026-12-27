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

// Deterministic power and protocol failures that are awkward to cause on a board.
#include "Wings/SIM7080G.h"
#include "Wings/SIM7080G/Response.h"
#include <assert.h>
#include <string.h>
#include <deque>
#include <string>

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080G;
using Pin = PowerFeather::Wings::SIM7080GPort::Pin;

namespace
{
    struct Reply
    {
        const char *request;
        const char *text;
        Result result;
        const char *body;
    };

    struct Fixture
    {
        std::deque<Reply> replies;
        uint32_t time = 0, keySince = 0, boostSince = 0;
        unsigned keys = 0, clocks = 0, dials = 0, closes = 0;
        bool status = true, dtr = false, key = false, latch = false;
        bool powerDown = true, rejectClock = false, connected = false;
        Result sync = Result::Ok;
        Result closeResult = Result::Ok;
        SIM7080G *reenter = nullptr;

        void expect(const char *request, const char *reply = "", Result rc = Result::Ok,
                    const char *body = nullptr)
        {
            replies.push_back({request, reply, rc, body});
        }

        void model(const char *name = "SIMCOM_SIM7080G") { expect("AT+CGMM", name); }
    } f;

    void reset()
    {
        assert(f.replies.empty() && !f.key && !f.connected);
        f = Fixture{};
    }
}

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    Result prepare() { return Result::Ok; }
    void release() { assert(!f.key); }
    uint32_t nowMs() { return f.time; }
    void delayMs(uint32_t ms) { f.time += ms; }
    Result read(Pin pin, bool &value)
    {
        assert(pin == Pin::Status || pin == Pin::Ring);
        value = pin == Pin::Status && f.status;
        return Result::Ok;
    }

    Result write(Pin pin, bool high)
    {
        if (pin == Pin::Dtr) f.dtr = high;
        else if (pin == Pin::Key)
        {
            if (high)
            {
                assert(!f.key && f.time >= 350);
                ++f.keys;
                f.keySince = f.time;
            }
            else if (f.key && f.time - f.keySince >= 1000)
            {
                assert(!f.status && f.time - f.keySince < 1200);
                assert(!f.latch || f.keySince - f.boostSince >= 20);
                f.status = true;
            }
            f.key = high;
        }
        else
        {
            assert(pin == Pin::Clock);
            if (high)
            {
                if (f.rejectClock) return Result::Failure;
                ++f.clocks;
                assert(!f.status);
                f.latch = f.key;
                if (f.latch) f.boostSince = f.time;
            }
        }
        return Result::Ok;
    }

    Result open(uint32_t timeout)
    {
        assert(f.status && !f.dtr && timeout);
        return f.sync;
    }

    Result close() { ++f.closes; return f.closeResult; }

    Result command(const char *request, char *out, size_t size, uint32_t timeout, const char *body,
                   SmsList *list)
    {
        assert(!f.dtr && !f.connected && timeout && !f.replies.empty());
        if (f.reenter)
        {
            bool up;
            assert(f.reenter->isConnected(up) == Result::LockFailed);
        }
        Reply reply = f.replies.front();
        f.replies.pop_front();
        assert(!strcmp(request, reply.request));
        assert((!body && !reply.body) || (body && reply.body && !strcmp(body, reply.body)));
        if (!strcmp(request, "AT+CPOWD=1") && f.powerDown) f.status = false;
        if (list)
        {
            Response response(request, nullptr, 0, Phase::Command, list);
            std::string lines = std::string(reply.text) + "\r\nOK\r\n";
            return response.feed(reinterpret_cast<const uint8_t *>(lines.data()), lines.size());
        }
        if (out)
        {
            if (strlen(reply.text) >= size) return Result::Failure;
            strcpy(out, reply.text);
        }
        return reply.result;
    }

    Result connect(const char *apn, uint32_t timeout)
    {
        assert(!strcmp(apn, "my.apn") && timeout);
        ++f.dials;
        f.connected = true;
        return Result::Ok;
    }

    Result disconnect(uint32_t)
    {
        f.connected = false;
        return Result::Ok;
    }

    bool connected() { return f.connected; }
}
}
}

static void power()
{
    SIM7080G modem, other;
    using Start = SIM7080G::Startup;
    using Supply = SIM7080G::Supply;
    f.status = false;
    assert(modem.init() == Result::Timeout);
    assert(!f.keys && !f.clocks);
    f.rejectClock = true;
    assert(modem.init(Start::ColdStart) == Result::Failure);
    assert(!f.key && f.keys == 1 && !f.clocks);

    reset();
    f.status = false;
    f.sync = Result::Timeout;
    assert(modem.init(Start::ColdStart) == Result::Timeout);
    assert(f.keys == 2 && f.clocks == 1 && f.latch && f.status);
    f.sync = Result::Ok;
    f.model("SIM7070G");
    assert(modem.init() == Result::Failure);
    assert(f.closes == 1);
    f.model();
    f.reenter = &modem;
    assert(modem.init(Start::ColdStart) == Result::Ok); // STATUS now high
    assert(other.init() == Result::InvalidState);
    assert(other.shutdown() == Result::InvalidState);
    assert(f.keys == 2 && f.clocks == 1);
    assert(modem.deinit() == Result::Ok);
    assert(f.latch && f.status);

    f.model();
    assert(other.init() == Result::Ok);
    f.status = false; // Translator temporarily disabled.
    assert(other.shutdown() == Result::NotReady);
    f.status = true;
    f.expect("AT+CPOWD=1", "", Result::Timeout);
    assert(other.shutdown() == Result::Timeout);
    assert(!f.status && f.latch && f.clocks == 1);
    assert(other.deinit() == Result::Ok);

    f.status = true;
    f.powerDown = false;
    f.model();
    assert(other.init() == Result::Ok);
    f.expect("AT+CPOWD=1");
    assert(other.shutdown() == Result::Timeout);
    assert(f.status && f.latch && f.clocks == 1);
    assert(other.deinit() == Result::Ok);
    f.powerDown = true;
    f.model();
    assert(modem.init() == Result::Ok);
    f.expect("AT+CPOWD=1");
    uint32_t start = f.time;
    assert(modem.shutdown() == Result::Ok);
    assert(!f.status && !f.latch && f.clocks == 2 && f.time - start >= 2000);

    reset();
    f.status = false;
    f.model("SIM7080G");
    assert(modem.init(Start::ColdStart, Supply::Bypass) == Result::Ok);
    f.expect("AT+CPOWD=1");
    assert(modem.shutdown() == Result::Ok);
    assert(f.keys == 1 && !f.clocks);
    reset();
}

static void network()
{
    SIM7080G modem;
    f.model();
    assert(modem.init() == Result::Ok);
    f.closeResult = Result::Failure;
    assert(modem.deinit() == Result::Failure);
    f.closeResult = Result::Ok;
    {
        SIM7080G second;
        f.model();
        assert(second.init() == Result::Ok);
    }
    assert(f.closes == 2 && !f.keys);
    f.model();
    assert(modem.init() == Result::Ok);
    const char *bad[] = {nullptr, "", "quote\"", "bad\rAT", "bad apn", "bad..label",
                         ".start", "end-", "apn.-a", "12345678901234567890123456789012"};
    for (const char *apn : bad) assert(modem.connect(apn) == Result::InvalidArg);
    assert(modem.connect("my.apn", 0) == Result::InvalidArg);
    SIM7080G::SimState sim;
    for (const char *line : {"+CPIN: PH_SIM PIN", "+CPIN: PH_SIM PUK", "+CPIN: PH_NET PIN"})
    {
        f.expect("AT+CPIN?", line);
        assert(modem.getSimState(sim) == Result::Ok && sim == SIM7080G::SimState::Locked);
    }
    f.expect("AT+CPIN?", "+CPIN: READY\n+CPIN: SIM PIN");
    assert(modem.connect("my.apn") == Result::Failure && !f.dials);
    f.expect("AT+CPIN?", "+CPIN: SIM PIN");
    assert(modem.connect("my.apn") == Result::NotReady);
    f.expect("AT+CPIN?", "+CPIN: READY");
    f.expect("AT+CEREG?", "+CEREG: 0,3");
    assert(modem.connect("my.apn") == Result::Failure);

    f.time = UINT32_MAX - 500;
    f.expect("AT+CPIN?", "+CPIN: READY");
    f.expect("AT+CEREG?", "+CEREG: 0,2");
    f.expect("AT+CEREG?", "+CEREG: 0,4");
    assert(modem.connect("my.apn", 1500) == Result::Timeout);
    assert(f.time == 999 && !f.dials);
    f.expect("AT+CPIN?", "+CPIN: READY");
    f.expect("AT+CEREG?", "+CEREG: 2\n+CEREG: 4,5,\"0123\",,\"abcd\",7");
    assert(modem.connect("my.apn") == Result::Ok);
    bool up;
    assert(modem.isConnected(up) == Result::Ok && up && f.dials == 1);
    assert(modem.sleep() == Result::InvalidState && modem.shutdown() == Result::InvalidState);
    f.connected = false; // Carrier loss does not restore command mode.
    assert(modem.isConnected(up) == Result::Ok && !up);
    assert(modem.connect("my.apn") == Result::InvalidState);
    assert(modem.disconnect() == Result::Ok);
    f.expect("AT+CPIN?", "+CPIN: READY");
    f.expect("AT+CEREG?", "+CEREG: 0,1");
    assert(modem.connect("my.apn") == Result::Ok && f.dials == 2);
    assert(modem.deinit() == Result::Ok);
    reset();
}

static void lowPower()
{
    SIM7080G modem;
    f.model();
    assert(modem.init() == Result::Ok);
    f.expect("AT+CPSMS=0", "", Result::Failure);
    assert(modem.requestPsm("01000111", "00100100") == Result::Failure);
    f.expect("AT+CPSMS=0");
    f.expect("AT+CPSMS=1,,,\"01000111\",\"00100100\"");
    assert(modem.requestPsm("01000111", "00100100") == Result::Ok);
    SIM7080G::Psm psm;
    f.expect("AT+CPSMRDP", "+CPSMRDP: 1,240,252000,0,0,3600");
    assert(modem.getPsm(psm) == Result::Ok && psm.enabled && !psm.networkActiveSeconds);
    assert(psm.requestedTauSeconds == 252000 && psm.networkTauSeconds == 3600);
    for (const char *bad : {"+CPSMRDP: 2,1,2,3,4,5", "+CPSMRDP: 1,1,2,3,4",
                            "+CPSMRDP: 1,1,2,3,4,5,6", "+CPSMRDP: 1,0,4294967296,0,0,0"})
    {
        f.expect("AT+CPSMRDP", bad);
        assert(modem.getPsm(psm) == Result::Failure && psm.requestedTauSeconds == 252000);
    }
    f.expect("AT+CPSMRDP", "+CPSMRDP: 0");
    assert(modem.getPsm(psm) == Result::Ok && !psm.enabled);
    SIM7080G::Edrx edrx;
    f.expect("AT+CEDRXRDP", "+CEDRXRDP: 0");
    assert(modem.getEdrx(edrx) == Result::NotReady);
    f.expect("AT+CEDRXRDP", "+CEDRXRDP: 5,\"0000\",\"0010\",\"0100\"");
    assert(modem.getEdrx(edrx) == Result::Ok && edrx.radio == SIM7080G::Radio::NbIoT);
    assert(!strcmp(edrx.requestedCycle, "0000") && !strcmp(edrx.networkCycle, "0010") &&
           !strcmp(edrx.pagingWindow, "0100"));
    for (const char *bad : {"+CEDRXRDP: 1", "+CEDRXRDP: 4,\"101\"", "+CEDRXRDP: 5,\"0112\"",
                            "+CEDRXRDP: 4,\"0010\",", "+CEDRXRDP: 4,\"1000\"x"})
    {
        f.expect("AT+CEDRXRDP", bad);
        assert(modem.getEdrx(edrx) == Result::Failure && !strcmp(edrx.networkCycle, "0010"));
    }
    f.expect("AT+CEDRXRDP", "+CEDRXRDP: 4,\"0011\"");
    assert(modem.getEdrx(edrx) == Result::Ok && edrx.radio == SIM7080G::Radio::CatM);
    assert(!edrx.networkCycle[0] && !edrx.pagingWindow[0]);
    f.expect("AT+CEDRXS=0");
    assert(modem.disableEdrx() == Result::Ok);
    assert(modem.deinit() == Result::Ok);
    reset();
}

static void commands()
{
    SIM7080G modem;
    f.model();
    assert(modem.init() == Result::Ok);
    uint8_t rssi = 7, ber = 9;
    f.expect("AT+CSQ", "+CSQ: 32,3");
    assert(modem.getSignalQuality(rssi, ber) == Result::Failure && rssi == 7 && ber == 9);
    f.expect("AT+CSQ", "+CSQ: 0,99");
    assert(modem.getSignalQuality(rssi, ber) == Result::Ok && !rssi && ber == 99);
    SIM7080G::Registration state;
    f.expect("AT+CEREG?", "+CEREG: 5");
    assert(modem.getRegistration(state) == Result::Failure);
    assert(modem.requestPsm("00000000", nullptr) == Result::InvalidArg);
    assert(modem.requestPsm("0010101\"", "00110000") == Result::InvalidArg);
    using Radio = SIM7080G::Radio;
    assert(modem.requestEdrx(Radio::NbIoT, "1234") == Result::InvalidArg);
    f.expect("AT+CEDRXS=1,5,\"1010\"", "", Result::Failure);
    assert(modem.requestEdrx(Radio::NbIoT, "1010") == Result::Failure);
    f.expect("AT+CSCLK=1");
    assert(modem.sleep() == Result::Ok && f.dtr);
    bool ring;
    assert(modem.isRingActive(ring) == Result::Ok && ring);
    assert(modem.enableGnss(true) == Result::InvalidState);
    f.expect("AT");
    assert(modem.wake() == Result::Ok && !f.dtr);
    f.expect("AT+SGPIO=0,4,1,1");
    assert(modem.enableAntennaBias(true) == Result::Ok);

    SIM7080G::Fix fix = {};
    f.expect("AT+CGNSINF", "+CGNSINF: 1,,,0.000000,0.000000,-18.000,,,1,,");
    assert(modem.getFix(fix) == Result::NotReady);
    for (const char *line : {"+CGNSINF: 1,1,20261231000000.000,-91.1,2,1,3,",
                             "+CGNSINF: 1,1,20261231000000.000,1,2x,1,3,",
                             "+CGNSINF: 1,1,20260229000000.000,1,2,1,3,",
                             "+CGNSINF: 1,1,20261231000000.000,1,2,3,"})
    {
        f.expect("AT+CGNSINF", line);
        assert(modem.getFix(fix) == Result::Failure && fix.utc[0] == 0);
    }
    f.expect("AT+CGNSINF", "+CGNSINF: 1,1,20240229000000.000,-33.1,-180,-5.5,0.00,0,,,");
    assert(modem.getFix(fix) == Result::Ok && fix.longitude == -180 && fix.altitudeMeters == -5.5f);
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGS=10", "", Result::Ok, "0001000281240000029B32");
    assert(modem.sendSms("42", "€") == Result::Failure); // No message reference.
    char sender[22], text[321];
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGR=3,1", "+CMGR: 0,,18\n0004039121F30008622110000000000465E5672C");
    assert(modem.readSms(3, sender, sizeof(sender), text, sizeof(text)) == Result::Failure);
    uint16_t indices[2] = {42, 42};
    size_t count;
    bool more;
    assert(modem.listUnreadSms(nullptr, 1, count, more) == Result::InvalidArg);
    assert(modem.listUnreadSms(indices, 0, count, more) == Result::InvalidArg);
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGL=0,1", "+CMGL: 7,0,,19\n+CMGL: 0,0,,19");
    assert(modem.listUnreadSms(indices, 2, count, more) == Result::Ok);
    assert(indices[0] == 7 && indices[1] == 0 && count == 2 && !more);
    uint16_t index = indices[1];
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGR=0,1", "+CMGR: 0,,19\n0004039121F30008622110000000000465E5672C");
    assert(modem.readSms(index, sender, sizeof(sender), text, sizeof(text)) == Result::Ok);
    assert(!strcmp(sender, "+123") && !strcmp(text, "日本"));
    f.expect("AT+CMGD=0");
    assert(modem.deleteSms(index) == Result::Ok);
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGL=0,1");
    assert(modem.listUnreadSms(indices, 2, count, more) == Result::Ok && !count && !more);
    assert(modem.deinit() == Result::Ok);
    reset();
}

int main()
{
    power();
    network();
    lowPower();
    commands();
}
