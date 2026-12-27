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
#include <type_traits>

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080G;
using Supply = SIM7080G::Supply;
using Mode = SIM7080G::Mode;
using PowerDown = SIM7080G::PowerDown;
static_assert(!std::is_default_constructible<SIM7080G>::value, "JP1 is mandatory");
static_assert(!std::is_constructible<SIM7080G::Port, int, int, int, int, int, int, int>::value,
              "Never silently assign a missing RI to GPIO0");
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
        Result disconnectResult = Result::Ok;
        bool ready = true;
        int ifIndex = 21;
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
    struct Context { bool owned; };
    static Context port = {};
    SIM7080G::Port defaultPort() { return {1, 44, 42, 18, 45, 3, 2, 8}; }
    Result claim(const SIM7080G::Port &wiring, Context *&ctx)
    {
        assert(wiring.uart == 1);
        if (port.owned) return Result::InvalidState;
        port.owned = true;
        ctx = &port;
        return Result::Ok;
    }
    void unclaim(Context &ctx) { assert(ctx.owned); ctx.owned = false; }
    Result prepare(Context &) { return Result::Ok; }
    void release(Context &) { assert(!f.key); }
    uint32_t nowMs() { return f.time; }
    void delayMs(uint32_t ms) { f.time += ms; }
    Result read(Context &, Pin pin, bool &value)
    {
        assert(pin == Pin::Status || pin == Pin::Ring);
        value = pin == Pin::Status && f.status;
        return Result::Ok;
    }

    Result write(Context &, Pin pin, bool high)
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

    Result open(Context &, uint32_t timeout)
    {
        assert(f.status && !f.dtr && timeout);
        f.ready = f.sync == Result::Ok;
        return f.sync;
    }

    Result close(Context &) { ++f.closes; return f.closeResult; }

    Result command(Context &, const char *request, char *out, size_t size, uint32_t timeout, const char *body,
                   SmsList *list)
    {
        assert(!f.dtr && !f.connected && timeout && !f.replies.empty());
        if (f.reenter)
        {
            SIM7080G::Status state;
            assert(f.reenter->getStatus(state) == Result::LockFailed);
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
        if (reply.result == Result::Timeout) f.ready = false;
        return reply.result;
    }

    Result powerDown(Context &ctx, bool &sent)
    {
        sent = true;
        return command(ctx, "AT+CPOWD=1", nullptr, 0, 30000);
    }

    bool ready(Context &) { return f.ready; }
    int interfaceIndex(Context &) { return f.ifIndex; }
    Result connect(Context &, const char *apn, uint32_t timeout)
    {
        assert(!strcmp(apn, "my.apn") && timeout);
        ++f.dials;
        f.connected = true;
        return Result::Ok;
    }

    Result disconnect(Context &, uint32_t)
    {
        f.connected = false;
        return f.disconnectResult;
    }

    bool connected(Context &) { return f.connected; }
}
}
}

static void power()
{
    SIM7080G modem{Supply::Boost}, other{Supply::Boost};
    SIM7080G::Status status;
    SIM7080G::ShutdownReport report;
    assert(modem.getStatus(status) == Result::Ok && status.mode == Mode::Detached);
    f.status = false;
    assert(modem.attach() == Result::Timeout);
    assert(!f.keys && !f.clocks);
    f.rejectClock = true;
    assert(modem.startFromKnownOff() == Result::Failure);
    assert(!f.key && f.keys == 1 && !f.clocks);

    reset();
    f.status = false;
    f.sync = Result::Timeout;
    assert(modem.startFromKnownOff() == Result::Timeout);
    assert(f.keys == 2 && f.clocks == 1 && f.latch && f.status);
    f.sync = Result::Ok;
    f.model("SIM7070G");
    assert(modem.attach() == Result::Failure);
    assert(f.closes == 1);
    f.model();
    f.reenter = &modem;
    assert(modem.startFromKnownOff() == Result::Ok); // STATUS now high
    f.reenter = nullptr;
    assert(other.attach() == Result::InvalidState);
    assert(other.shutdown() == Result::InvalidState);
    assert(f.keys == 2 && f.clocks == 1);
    assert(modem.detach() == Result::Ok);
    assert(f.latch && f.status);

    f.model();
    assert(other.attach() == Result::Ok);
    f.status = false; // Translator temporarily disabled.
    assert(other.shutdown(&report) == Result::NotReady);
    assert(report.powerDown == PowerDown::NotAttempted && report.cleanup == Result::Ok);
    assert(other.getStatus(status) == Result::Ok && status.mode == Mode::Detached);
    f.status = true;
    f.model();
    assert(other.attach() == Result::Ok);
    f.expect("AT+CPOWD=1", "", Result::Timeout);
    assert(other.shutdown(&report) == Result::Timeout);
    assert(report.powerDown == PowerDown::Unconfirmed && report.latch == Result::NotReady);
    assert(!f.status && f.latch && f.clocks == 1);
    assert(other.detach() == Result::InvalidState);

    f.status = true;
    f.powerDown = false;
    f.model();
    assert(other.attach() == Result::Ok);
    f.expect("AT+CPOWD=1");
    assert(other.shutdown(&report) == Result::Timeout);
    assert(report.powerDown == PowerDown::Unconfirmed);
    assert(f.status && f.latch && f.clocks == 1);
    f.powerDown = true;
    f.model();
    assert(modem.attach() == Result::Ok);
    f.expect("AT+CPOWD=1");
    uint32_t start = f.time;
    assert(modem.shutdown(&report) == Result::Ok);
    assert(report.powerDown == PowerDown::Confirmed && report.latch == Result::Ok);
    assert(!f.status && !f.latch && f.clocks == 2 && f.time - start >= 2000);
    assert(modem.shutdown(&report) == Result::InvalidState);
    assert(report.powerDown == PowerDown::NotAttempted && report.latch == Result::NotReady &&
           report.cleanup == Result::NotReady);

    reset();
    SIM7080G bypass{Supply::Bypass};
    f.status = false;
    f.model("SIM7080G");
    assert(bypass.startFromKnownOff() == Result::Ok);
    f.expect("AT+CSCLK=1");
    assert(bypass.allowUartSleep() == Result::Ok);
    f.expect("AT");
    f.expect("AT+CPOWD=1");
    assert(bypass.shutdown(&report) == Result::Ok);
    assert(report.powerDown == PowerDown::Confirmed && report.latch == Result::NotReady);
    assert(f.keys == 1 && !f.clocks);
    reset();

    f.model();
    assert(modem.attach() == Result::Ok);
    f.rejectClock = true;
    f.closeResult = Result::Timeout;
    f.expect("AT+CPOWD=1");
    assert(modem.shutdown(&report) == Result::Failure);
    assert(report.powerDown == PowerDown::Confirmed && report.latch == Result::Failure &&
           report.cleanup == Result::Timeout);
    reset();
}

static void lostCommandChannel()
{
    for (bool sleeping : {false, true})
    {
        SIM7080G modem{Supply::Boost};
        f.model();
        assert(modem.attach() == Result::Ok);
        if (sleeping)
        {
            f.expect("AT+CSCLK=1");
            assert(modem.allowUartSleep() == Result::Ok);
        }
        f.ready = false; // The command pipe went away between calls.
        SIM7080G::Status state;
        assert(modem.getStatus(state) == Result::Ok);
        assert(state.mode == Mode::RecoveryRequired && !state.hasIpv4);
        assert(modem.wakeUart() == Result::InvalidState);
        SIM7080G::SimState sim;
        assert(modem.getSimState(sim) == Result::InvalidState);
        SIM7080G::ShutdownReport report;
        assert(modem.shutdown(&report) == Result::InvalidState);
        assert(report.powerDown == PowerDown::NotAttempted && report.cleanup == Result::Ok);
        assert(!f.keys && !f.clocks && f.status);
        reset();
    }
}

static void network()
{
    SIM7080G modem{Supply::Boost};
    f.model();
    assert(modem.attach() == Result::Ok);
    f.closeResult = Result::Failure;
    assert(modem.detach() == Result::Failure);
    f.closeResult = Result::Ok;
    {
        SIM7080G second{Supply::Boost};
        f.model();
        assert(second.attach() == Result::Ok);
    }
    assert(f.closes == 2 && !f.keys);
    f.model();
    assert(modem.attach() == Result::Ok);
    const char *bad[] = {nullptr, "", "quote\"", "bad\rAT", "bad apn", "bad..label",
                         ".start", "end-", "apn.-a", "12345678901234567890123456789012"};
    for (const char *apn : bad) assert(modem.connect(apn) == Result::InvalidArg);
    assert(modem.connect("my.apn", 0) == Result::InvalidArg);
    SIM7080G::SimState sim;
    f.expect("AT+CPIN?", "+CME ERROR: 10");
    assert(modem.getSimState(sim) == Result::Ok && sim == SIM7080G::SimState::Absent);
    f.expect("AT+CPIN?", "", Result::Failure);
    assert(modem.getSimState(sim) == Result::Failure);
    f.expect("AT+CPIN?", "+CME ERROR: 10");
    assert(modem.connect("my.apn") == Result::NotReady && !f.dials);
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
    SIM7080G::Status state;
    int index = -1;
    assert(modem.getInterfaceIndex(index) == Result::Ok && index == 21);
    {
        SIM7080G conflict{Supply::Bypass};
        assert(conflict.startFromKnownOff() == Result::InvalidState);
        assert(conflict.shutdown() == Result::InvalidState);
    }
    assert(!f.keys && !f.clocks && f.connected);
    f.ready = false; // PPP does not require an available AT channel.
    assert(modem.getStatus(state) == Result::Ok && state.mode == Mode::Data && state.hasIpv4 && f.dials == 1);
    assert(modem.allowUartSleep() == Result::InvalidState);
    f.connected = false; // Carrier loss does not restore command mode.
    assert(modem.getStatus(state) == Result::Ok && !state.hasIpv4 && state.mode == Mode::Data);
    assert(modem.getInterfaceIndex(index) == Result::Ok && index == 21);
    f.ifIndex = 0;
    assert(modem.getInterfaceIndex(index) == Result::NotReady && index == 21);
    assert(modem.connect("my.apn") == Result::InvalidState);
    f.ready = true;
    assert(modem.disconnect() == Result::Ok);
    f.expect("AT+CPIN?", "+CPIN: READY");
    f.expect("AT+CEREG?", "+CEREG: 0,1");
    assert(modem.connect("my.apn") == Result::Ok && f.dials == 2);
    f.expect("AT+CPOWD=1");
    SIM7080G::ShutdownReport report;
    assert(modem.shutdown(&report) == Result::Ok);
    assert(report.powerDown == PowerDown::Confirmed && report.cleanup == Result::Ok);
    assert(modem.getInterfaceIndex(index) == Result::InvalidState);
    reset();

    f.model();
    assert(modem.attach() == Result::Ok);
    f.expect("AT+CPIN?", "+CPIN: READY");
    f.expect("AT+CEREG?", "+CEREG: 0,1");
    assert(modem.connect("my.apn") == Result::Ok);
    f.disconnectResult = Result::Timeout;
    assert(modem.shutdown(&report) == Result::Timeout);
    assert(report.powerDown == PowerDown::NotAttempted && report.cleanup == Result::Timeout);
    assert(!f.keys && !f.clocks && f.status);
    reset();

    f.model();
    assert(modem.attach() == Result::Ok);
    f.expect("AT+CPIN?", "", Result::Timeout);
    assert(modem.getSimState(sim) == Result::Timeout);
    assert(modem.getStatus(state) == Result::Ok && state.mode == Mode::RecoveryRequired);
    assert(modem.getSimState(sim) == Result::InvalidState);
    assert(modem.shutdown(&report) == Result::InvalidState);
    assert(report.powerDown == PowerDown::NotAttempted && report.cleanup == Result::Ok);
    assert(modem.getStatus(state) == Result::Ok && state.mode == Mode::Detached);
    reset();
}

static void lowPower()
{
    SIM7080G modem{Supply::Boost};
    f.model();
    assert(modem.attach() == Result::Ok);
    f.expect("AT+CPSMS=0", "", Result::Failure);
    assert(modem.requestPsm({252000, 240}) == Result::Failure);
    f.expect("AT+CPSMS=0");
    f.expect("AT+CPSMS=1,,,\"01000111\",\"00100100\"");
    assert(modem.requestPsm({252000, 240}) == Result::Ok);
    SIM7080G::PsmStatus psm;
    f.expect("AT+CPSMRDP", "+CPSMRDP: 1,240,252000,0,0,3600");
    assert(modem.getPsm(psm) == Result::Ok && psm.enabled && !psm.networkActive.seconds);
    assert(psm.requestedTau.seconds == 252000 && psm.networkTau.seconds == 3600);
    for (const char *bad : {"+CPSMRDP: 2,1,2,3,4,5", "+CPSMRDP: 1,1,2,3,4",
                            "+CPSMRDP: 1,1,2,3,4,5,6", "+CPSMRDP: 1,0,4294967296,0,0,0"})
    {
        f.expect("AT+CPSMRDP", bad);
        assert(modem.getPsm(psm) == Result::Failure && psm.requestedTau.seconds == 252000);
    }
    f.expect("AT+CPSMRDP", "+CPSMRDP: 0");
    assert(modem.getPsm(psm) == Result::Ok && !psm.enabled);
    SIM7080G::EdrxStatus edrx;
    f.expect("AT+CEDRXRDP", "+CEDRXRDP: 0");
    assert(modem.getEdrx(edrx) == Result::NotReady);
    f.expect("AT+CEDRXRDP", "+CEDRXRDP: 5,\"0000\",\"0010\",\"0100\"");
    assert(modem.getEdrx(edrx) == Result::Ok && edrx.radio == SIM7080G::Radio::NbIoT);
    assert(edrx.requestedCycle.milliseconds == 5120 && edrx.networkCycle.milliseconds == 20480 &&
           edrx.pagingWindow.milliseconds == 12800);
    for (const char *bad : {"+CEDRXRDP: 1", "+CEDRXRDP: 4,\"101\"", "+CEDRXRDP: 5,\"0112\"",
                            "+CEDRXRDP: 4,\"0010\",", "+CEDRXRDP: 4,\"1000\"x"})
    {
        f.expect("AT+CEDRXRDP", bad);
        assert(modem.getEdrx(edrx) == Result::Failure && edrx.networkCycle.milliseconds == 20480);
    }
    f.expect("AT+CEDRXRDP", "+CEDRXRDP: 4,\"0011\"");
    assert(modem.getEdrx(edrx) == Result::Ok && edrx.radio == SIM7080G::Radio::CatM);
    assert(!edrx.networkCycle.present && !edrx.pagingWindow.present);
    f.expect("AT+CEDRXS=0");
    assert(modem.disableEdrx() == Result::Ok);
    assert(modem.detach() == Result::Ok);
    reset();
}

static void commands()
{
    SIM7080G modem{Supply::Boost};
    f.model();
    assert(modem.attach() == Result::Ok);
    SIM7080G::Identity identity = {};
    f.model();
    f.expect("AT+CGMR", "SIM7080G-test");
    assert(modem.getIdentity(identity) == Result::Ok && !strcmp(identity.firmware, "SIM7080G-test"));
    f.model("SIM7080");
    f.expect("AT+CGMR", "", Result::Failure);
    assert(modem.getIdentity(identity) == Result::Failure && !strcmp(identity.model, "SIMCOM_SIM7080G"));
    SIM7080G::SignalQuality signal = {7, 9};
    f.expect("AT+CSQ", "+CSQ: 32,3");
    assert(modem.getSignalQuality(signal) == Result::Failure && signal.rssi == 7 && signal.ber == 9);
    f.expect("AT+CSQ", "+CSQ: 0,99");
    assert(modem.getSignalQuality(signal) == Result::Ok && !signal.rssi && signal.ber == 99);
    SIM7080G::Registration state;
    f.expect("AT+CEREG?", "+CEREG: 5");
    assert(modem.getRegistration(state) == Result::Failure);
    assert(modem.requestPsm({1, 120}) == Result::InvalidArg);
    assert(modem.requestPsm({240, 7}) == Result::InvalidArg);
    using Radio = SIM7080G::Radio;
    assert(modem.requestEdrx(Radio::NbIoT, 1234) == Result::InvalidArg);
    f.expect("AT+CEDRXS=1,5,\"1010\"", "", Result::Failure);
    assert(modem.requestEdrx(Radio::NbIoT, 327680) == Result::Failure);
    f.expect("AT+CSCLK=1");
    assert(modem.allowUartSleep() == Result::Ok && f.dtr);
    bool ring;
    assert(modem.isRingActive(ring) == Result::Ok && ring);
    assert(modem.startGnss() == Result::InvalidState);
    f.expect("AT");
    assert(modem.wakeUart() == Result::Ok && !f.dtr);
    f.expect("AT+SGPIO=0,4,1,1");
    f.expect("AT+CGNSPWR=1", "", Result::Failure);
    f.expect("AT+SGPIO=0,4,1,0");
    assert(modem.startGnss(SIM7080G::Antenna::ActiveWithBias) == Result::Failure);
    f.expect("AT+SGPIO=0,4,1,0");
    f.expect("AT+CGNSPWR=1");
    assert(modem.startGnss() == Result::Ok);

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
    f.expect("AT+CGNSPWR=0", "", Result::Failure);
    f.expect("AT+SGPIO=0,4,1,0");
    assert(modem.stopGnss() == Result::Failure);

    SIM7080G::Sms sms = {};
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGR=3,1", "+CMGR: 0,,18\n0004039121F30008622110000000000465E5672C");
    assert(modem.readSms(3, sms) == Result::Failure);
    SIM7080G::Unread<2> page;
    const char *records = "+CMGL: 9,0,,19\n+CMGL: 2,0,,19\n+CMGL: 7,0,,19\n+CMGL: 0,0,,19";
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGL=0,1", records);
    assert(modem.listUnreadSms(page) == Result::Ok);
    assert(page.slots[0] == 0 && page.slots[1] == 2 && page.count == 2);
    assert(page.more && page.nextSlot == 7);
    uint16_t index = page.slots[0];
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGL=0,1", records);
    assert(modem.listUnreadSms(page, page.nextSlot) == Result::Ok);
    assert(page.slots[0] == 7 && page.slots[1] == 9 && page.count == 2 && !page.more);
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGR=0,1", "+CMGR: 0,,19\n0004039121F30008622110000000000465E5672C");
    assert(modem.readSms(index, sms) == Result::Ok);
    assert(!strcmp(sms.sender, "+123") && !strcmp(sms.text, "日本"));
    f.expect("AT+CMGD=0");
    assert(modem.deleteSms(index) == Result::Ok);
    f.expect("AT+CMGF=0");
    f.expect("AT+CMGL=0,1");
    assert(modem.listUnreadSms(page) == Result::Ok && !page.count && !page.more);
    assert(modem.detach() == Result::Ok);
    reset();
}

int main()
{
    power();
    lostCommandChannel();
    network();
    lowPower();
    commands();
}
