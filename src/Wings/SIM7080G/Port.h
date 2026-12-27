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

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    enum class Pin { Key, Clock, Dtr, Status, Ring };

    // Contexts survive the owning object so a failed release can be retried.
    // Reject conflicts with a live port before touching any GPIO or UART.
    SIM7080G::Port defaultPort();
    Result claim(const SIM7080G::Port &wiring, Context *&context);
    void unclaim(Context &context);

    // Leave PWRKEY and the latch clock low. Drive DTR low to request wake.
    Result prepare(Context &context);
    void release(Context &context);
    Result write(Context &context, Pin pin, bool high);
    Result read(Context &context, Pin pin, bool &high);
    void delayMs(uint32_t ms);
    uint32_t nowMs();

    Result open(Context &context, uint32_t timeoutMs);
    bool ready(Context &context);
    Result close(Context &context);
    // Only NORMAL POWER DOWN confirms the request. Track dispatch separately.
    Result powerDown(Context &context, bool &sent);

    struct SmsList
    {
        uint16_t *indices;
        size_t capacity;
        size_t count;
        bool more;
        uint16_t firstSlot;
        uint16_t nextSlot;

        // Keep the smallest distinct eligible indices and the first omitted
        // index, even if the modem returns an unsorted list with duplicates.
        void add(uint16_t slot)
        {
            if (slot < firstSlot) return;
            size_t pos = 0;
            while (pos < count && indices[pos] < slot) ++pos;
            if (pos < count && indices[pos] == slot) return;
            if (count == capacity)
            {
                uint16_t omitted = pos == count ? slot : indices[count - 1];
                if (!more || omitted < nextSlot) nextSlot = omitted;
                more = true;
                if (pos == count) return;
            }
            else ++count;
            for (size_t i = count - 1; i > pos; --i) indices[i] = indices[i - 1];
            indices[pos] = slot;
        }
    };

    // Request excludes CR. Output excludes echo and final status. An SMS body
    // needs a prompt and Ctrl-Z. A list drains all records through final OK.
    Result command(Context &context, const char *request, char *out, size_t size,
                   uint32_t timeoutMs, const char *smsBody = nullptr, SmsList *list = nullptr);

    Result connect(Context &context, const char *apn, uint32_t timeoutMs);
    Result disconnect(Context &context, uint32_t timeoutMs);
    bool connected(Context &context);
    int interfaceIndex(Context &context);
}
}
}
