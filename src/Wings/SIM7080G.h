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

namespace PowerFeather
{
namespace Wings
{
    /**
     * @brief SIM7080G Wing on the PowerFeather header.
     *
     * The application owns the battery, header 3V3 and sleep policy. Keep the
     * header powered throughout initialization, communication and shutdown.
     * One instance can own the Wing at a time. Calls block in task context.
     * Overlapping calls return LockFailed. Finish calls before destroying
     * the instance. Close sockets before disconnecting.
     */
    class SIM7080G
    {
    public:
        enum class Startup { Resume, ColdStart };
        enum class Supply { Boost, Bypass }; // JP1 pins 1-2 or 2-3
        enum class SimState { Ready, PinRequired, PukRequired, Locked };
        enum class Registration { Idle, Home, Searching, Denied, Unknown, Roaming };
        enum class Radio { CatM, NbIoT };

        struct Fix
        {
            char utc[19]; // yyyyMMddhhmmss.sss
            double latitude;
            double longitude;
            float altitudeMeters;
            float speedKph;
        };

        struct Psm
        {
            bool enabled;
            uint32_t requestedActiveSeconds;
            uint32_t requestedTauSeconds;
            uint32_t networkActiveSeconds; // Zero if the carrier did not grant PSM.
            uint32_t networkExtendedTauSeconds;
            uint32_t networkTauSeconds;
        };

        struct Edrx
        {
            Radio radio;
            // Four-bit values, MSB first. Omitted optional fields are empty.
            char requestedCycle[5];
            char networkCycle[5];
            char pagingWindow[5];
        };

        SIM7080G() = default;
        ~SIM7080G();
        SIM7080G(const SIM7080G &) = delete;
        SIM7080G &operator=(const SIM7080G &) = delete;

        /**
         * @brief Attach in command mode without dialing or requiring a SIM.
         *
         * Resume leaves both power controls inactive. Use ColdStart only
         * after independently establishing that the modem is off and its
         * restart interval has elapsed. A failed probe or low STATUS alone
         * cannot establish that. Select the actual JP1 configuration.
         */
        Result init(Startup startup = Startup::Resume, Supply supply = Supply::Boost);
        /// Detach without cutting power. A cleanup failure ends ownership too.
        Result deinit();
        /// Request a normal power-down. Clear the boost latch only after confirmation.
        Result shutdown();

        Result getModel(char *model, size_t capacity);
        Result getFirmware(char *version, size_t capacity);
        Result getSimState(SimState &state);
        Result getRegistration(Registration &registration);
        /// Raw AT+CSQ values. RSSI is 0–31, BER is 0–7. 99 means unknown.
        Result getSignalQuality(uint8_t &rssi, uint8_t &ber);

        /// Connect IPv4 PPP using a carrier APN. Success requires an interface address.
        /// After a dial timeout, detach and probe with Resume before reuse.
        Result connect(const char *apn, uint32_t timeoutMs = 90000);
        Result isConnected(bool &up);
        /// End PPP and regain command access. Platform cleanup has its own waits.
        Result disconnect();

        Result enableGnss(bool enable);
        /// Enable SGPIO4 antenna bias only for a compatible active antenna.
        Result enableAntennaBias(bool enable);
        /// Returns NotReady until the GNSS receiver has a fix.
        Result getFix(Fix &fix);

        /// One numeric destination and one UTF-8 message. Success means modem acceptance.
        Result sendSms(const char *number, const char *text);
        /// List unread slots without marking messages read. Count is the number
        /// written, including any slot zero. More indicates additional records.
        Result listUnreadSms(uint16_t *indices, size_t capacity, size_t &count, bool &more);
        /// Read without marking or deleting. Allow 22 bytes for sender and 321 for text.
        Result readSms(uint16_t index, char *sender, size_t senderCapacity,
                       char *text, size_t textCapacity);
        Result deleteSms(uint16_t index);
        /// Store messages and enable new-message indications and RI pulses for URCs.
        Result enableSmsNotifications(bool enable);
        /// Sample active-low RI. The host configures its own wake source.
        Result isRingActive(bool &active);

        /// Allow UART sleep using CSCLK and DTR. Wake before issuing more commands.
        Result sleep();
        Result wake();
        /// Request PSM using T3412 extended and T3324 octets, MSB first.
        /// Disables PSM first to trigger negotiation. May leave it disabled on failure.
        Result requestPsm(const char *periodicTau, const char *activeTime);
        /// Read the requested and network-assigned timers in seconds.
        Result getPsm(Psm &parameters);
        Result disablePsm();
        /// Request an eDRX cycle using a four-bit 3GPP value, MSB first.
        Result requestEdrx(Radio radio, const char *cycle);
        /// Returns NotReady when the modem reports no radio using eDRX.
        Result getEdrx(Edrx &parameters);
        Result disableEdrx();

    private:
        bool canCommand() const;
        Result query(const char *request, char *out = nullptr, size_t capacity = 0,
                     uint32_t timeoutMs = 3000);
        Supply _supply = Supply::Boost;
        bool _data = false;
        bool _sleeping = false;
    };
}
}
