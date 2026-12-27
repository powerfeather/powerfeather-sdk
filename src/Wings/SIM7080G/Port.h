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
namespace SIM7080GPort
{
    // Private platform interface. One fixed Wing socket, calls serialized by the SDK.
    enum class Pin { Key, Clock, Dtr, Status, Ring };

    // Leave D10/D11 low without a positive pulse. Drive DTR low to request wake.
    Result prepare();
    void release();
    Result write(Pin pin, bool high);
    Result read(Pin pin, bool &high);
    void delayMs(uint32_t ms);
    uint32_t nowMs();

    // Establish command access at 115200 8N1. Never dial or key the modem here.
    Result open(uint32_t timeoutMs);
    // Detach even on error. Finish any deferred cleanup on the next prepare().
    Result close();

    struct SmsList
    {
        uint16_t *indices;
        size_t capacity;
        size_t count;
        bool more;
    };

    // Request excludes the trailing CR. Return only response lines (LF separated),
    // NUL terminated, with echo and final status removed. Fail on truncation.
    // A null output with size 0 discards data. A non-null SMS body requires
    // waiting for the prompt and sending the text followed by Ctrl-Z. A
    // mailbox list collects only slot numbers from a streaming CMGL reply.
    Result command(const char *request, char *out, size_t size, uint32_t timeoutMs,
                   const char *smsBody = nullptr, SmsList *list = nullptr);

    // Success requires an IPv4 address on the modem interface itself.
    Result connect(const char *apn, uint32_t timeoutMs);
    Result disconnect(uint32_t timeoutMs);
    bool connected();
}
}
}
