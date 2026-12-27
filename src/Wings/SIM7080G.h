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

#include <stddef.h>
#include <stdint.h>
#include "Utils/Result.h"

#ifdef __ZEPHYR__
struct device;
#endif

namespace PowerFeather
{
namespace Wings
{
    namespace SIM7080GPort { struct Context; }

    /**
     * @brief One physical SIM7080G Wing.
     *
     * The application supplies header 3V3, battery and host sleep policy.
     * Construction copies the wiring without touching hardware. Only one
     * instance may attach to a physical port. Calls block in task context.
     * Overlapping calls on this object return LockFailed. Coordinate entire
     * socket sessions in the application and finish calls before destruction.
     */
    class SIM7080G
    {
    public:
        enum class Supply { Boost, Bypass }; // JP1 pins 1-2 or 2-3
        enum class Mode { Detached, Command, Data, UartSleep, RecoveryRequired };
        enum class PowerDown { NotAttempted, Unconfirmed, Confirmed };
        enum class SimState { Ready, PinRequired, PukRequired, Locked, Absent };
        enum class Registration { Idle, Home, Searching, Denied, Unknown, Roaming };
        enum class Radio { CatM, NbIoT };
        enum class Antenna { Passive, ActiveWithBias };

        struct Port
        {
#ifdef __ZEPHYR__
            const ::device *device; // DEVICE_DT_GET for the Wing modem node
#else
            int uart;
            int tx, rx; // MCU pin numbers, named from the MCU's perspective
            int pwrKey, latchClock; // PWRKEY also supplies the latch data
            int dtr, status, ri;

            // Require every pin. An omitted aggregate field would select GPIO0.
            constexpr Port(int uart, int tx, int rx, int pwrKey, int latchClock,
                           int dtr, int status, int ri)
                : uart(uart), tx(tx), rx(rx), pwrKey(pwrKey), latchClock(latchClock),
                  dtr(dtr), status(status), ri(ri) {}
#endif
        };

        struct Status
        {
            Mode mode;
            bool hasIpv4; // Loss of the address does not restore command mode.
        };

        struct ShutdownReport
        {
            PowerDown powerDown;
            Result latch;   // NotReady when bypassed or left alone
            Result cleanup; // Host release, including any PPP teardown
        };

        struct Identity
        {
            char model[40];
            char firmware[96];
        };

        struct SignalQuality
        {
            uint8_t rssi; // Raw CSQ 0-31 or 99 if unknown
            uint8_t ber;  // Raw CSQ 0-7 or 99 if unknown
        };

        struct Fix
        {
            char utc[19]; // yyyyMMddhhmmss.sss
            double latitude;
            double longitude;
            float altitudeMeters;
            float speedKph;
        };

        struct Sms
        {
            char sender[22];
            char text[321]; // UTF-8, including a terminating NUL
        };

        template <size_t N>
        struct Unread
        {
            static_assert(N > 0 && N <= 65536, "Choose a nonempty SMS page");
            uint16_t slots[N];
            size_t count;
            bool more;
            uint16_t nextSlot; // Lowest omitted slot, valid only when more is true
        };

        struct PsmRequest
        {
            uint32_t periodicTauSeconds;
            uint32_t activeSeconds;
        };

        struct Timer { bool present; uint32_t seconds; };
        struct PsmStatus
        {
            bool enabled;
            Timer requestedActive, requestedTau;
            Timer networkActive, networkExtendedTau, networkTau;
        };

        struct Interval { bool present; uint32_t milliseconds; };
        struct EdrxStatus
        {
            Radio radio;
            Interval requestedCycle, networkCycle, pagingWindow;
        };

        /// Use the standard PowerFeather header or an explicit board mapping.
        explicit SIM7080G(Supply supply);
        SIM7080G(Port port, Supply supply);
        ~SIM7080G();
        SIM7080G(const SIM7080G &) = delete;
        SIM7080G &operator=(const SIM7080G &) = delete;

        /// Probe a powered modem. Never pulse PWRKEY or require a SIM.
        Result attach();
        /// Only after independently verifying power-off and the restart interval.
        Result startFromKnownOff();
        /// Sample local session state without transmitting an AT command.
        /// RecoveryRequired means detach and probe again before any commands.
        Result getStatus(Status &status);
        /// End the host session, leaving the power supply alone.
        Result detach();
        /// Close application sockets first. Always releases an accepted session.
        /// The optional report is filled even when shutdown or cleanup fails.
        Result shutdown(ShutdownReport *report = nullptr);

        Result getIdentity(Identity &identity);
        /// Absent requires explicit SIM-not-inserted evidence from the modem.
        Result getSimState(SimState &state);
        Result getRegistration(Registration &registration);
        Result getSignalQuality(SignalQuality &quality);

        /// Success requires an IPv4 address on this modem's PPP interface.
        Result connect(const char *apn, uint32_t timeoutMs = 90000);
        /// Copy the positive native index in Data mode, even during IP loss.
        /// Valid until teardown. NotReady leaves the output unchanged.
        Result getInterfaceIndex(int &index);
        /// Close application sockets first. Cleanup has separate platform waits.
        Result disconnect();

        /// Passive startup removes any retained antenna bias.
        Result startGnss(Antenna antenna = Antenna::Passive);
        /// Returns NotReady until the receiver has a fix.
        Result getFix(Fix &fix);
        Result stopGnss();

        /// One numeric destination and one UTF-8 message. Never retries submission.
        Result sendSms(const char *number, const char *text);
        /// Scan unread messages in ascending slot order, without marking them read.
        template <size_t N>
        Result listUnreadSms(Unread<N> &page, uint16_t firstSlot = 0)
        {
            return listSlots(page.slots, N, firstSlot, page.count, page.more, page.nextSlot);
        }
        /// Reading a message preserves its unread status.
        Result readSms(uint16_t slot, Sms &message);
        Result deleteSms(uint16_t slot);
        Result enableSmsNotifications(bool enable);
        /// Instantaneous active-low sample. The application owns host wake setup.
        Result isRingActive(bool &active);

        Result allowUartSleep();
        Result wakeUart();
        /// Exact timers only. A failed renegotiation can leave PSM disabled.
        Result requestPsm(const PsmRequest &request);
        Result getPsm(PsmStatus &status);
        Result disablePsm();
        Result requestEdrx(Radio radio, uint32_t cycleMs);
        Result getEdrx(EdrxStatus &status);
        Result disableEdrx();

    private:
        class Lock;
        Result begin(bool cold);
        Result finish(bool powerOff, ShutdownReport *report);
        Result powerOff(ShutdownReport &report);
        Result wake();
        Result endData();
        Result query(const char *request, char *out = nullptr, size_t capacity = 0,
                     uint32_t timeoutMs = 3000);
        Result listSlots(uint16_t *slots, size_t capacity, uint16_t firstSlot,
                         size_t &count, bool &more, uint16_t &nextSlot);

        const Port _port;
        const Supply _supply;
        SIM7080GPort::Context *_context = nullptr;
        Mode _mode = Mode::Detached;
        unsigned _busy = 0;
    };
}
}
