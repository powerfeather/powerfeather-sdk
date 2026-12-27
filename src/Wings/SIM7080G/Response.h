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

#include <string.h>
#include "Port.h"

namespace PowerFeather
{
namespace Wings
{
namespace SIM7080GPort
{
    inline const char *after(const char *s, const char *prefix)
    {
        size_t n = strlen(prefix);
        if (strncmp(s, prefix, n)) return nullptr;
        s += n;
        while (*s == ' ') ++s;
        return s;
    }

    inline bool parseNumber(const char *&s, unsigned &value, unsigned maximum = 65535)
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

    enum class Phase { Command, SmsPrompt, SmsBody };

    // Each feed supplies new bytes. A response may span any number of reads.
    class Response
    {
    public:
        Response(const char *request, char *out, size_t size, Phase phase = Phase::Command,
                 SmsList *list = nullptr)
            : _request(request), _out(out), _size(size), _phase(phase), _list(list)
        {
            if (_out && _size)
            {
                _out[0] = '\0';
            }
        }

        bool inSmsEditor() const { return _phase == Phase::SmsBody; }
        const char *terminator() const { return inSmsEditor() ? "\x1a" : "\r"; }

        // The modem can still be in the SMS editor after an interrupted
        // request or partial body. Once Ctrl-Z is sent, submission is final.
        bool needsEscape(bool terminatorSent) const
        {
            return _phase == Phase::SmsPrompt || (inSmsEditor() && !terminatorSent);
        }

        Result feed(const uint8_t *data, size_t length)
        {
            for (size_t i = 0; i < length; ++i)
            {
                char c = static_cast<char>(data[i]);
                if (_discard)
                {
                    if (c == '\r' || c == '\n') _discard = false;
                    continue;
                }
                if (_phase == Phase::SmsPrompt && !_length && !_overflow && c == '>')
                {
                    return Result::Ok; // The SMS prompt has no line terminator.
                }
                if (c != '\r' && c != '\n')
                {
                    if (!c || _length == sizeof(_line) - 1)
                    {
                        // Consume the damaged line and the transaction's final
                        // status so a trailing OK cannot satisfy a later request.
                        _overflow = _discard = true;
                        _length = 0;
                        continue;
                    }
                    _line[_length++] = c;
                    continue;
                }
                if (_length)
                {
                    _line[_length] = '\0';
                    Result result = finishLine();
                    _length = 0;
                    if (result != Result::NotReady)
                    {
                        return result;
                    }
                }
            }
            return Result::NotReady;
        }

    private:
        bool is(const char *text) const { return strcmp(_line, text) == 0; }
        bool starts(const char *text) const { return strncmp(_line, text, strlen(text)) == 0; }

        bool unsolicited() const
        {
            return is("RDY") || is("SMS Ready") || is("Call Ready") || is("PB DONE") ||
                   starts("+CMTI:") || starts("+CFUN:") || starts("DST:") ||
                   starts("*PSUTTZ:") || starts("+CTZV:") ||
                   starts("+CPSMSTATUS:") || starts("+CEDRXP:") ||
                   (starts("+CPIN:") && strcmp(_request, "AT+CPIN?") != 0) ||
                   (starts("+CEREG:") && strcmp(_request, "AT+CEREG?") != 0) ||
                   (starts("+CREG:") && strcmp(_request, "AT+CREG?") != 0) ||
                   (starts("+CGREG:") && strcmp(_request, "AT+CGREG?") != 0);
        }

        Result finishLine()
        {
            // A split "> " prompt may leave its space in the next read.
            if (is(" ") || is(_request) || unsolicited())
            {
                return Result::NotReady;
            }
            // CPIN? has one error that unambiguously answers the SIM query.
            // Preserve it only for this command and a clean response.
            if (is("+CME ERROR: 10") && !strcmp(_request, "AT+CPIN?") &&
                !_used && !_overflow && _out && _size > _length)
            {
                memcpy(_out, _line, _length + 1);
                return Result::Ok;
            }
            if (is("ERROR") || starts("+CME ERROR") || starts("+CMS ERROR") ||
                is("NO CARRIER") || is("NO DIALTONE") || is("BUSY") || is("NO ANSWER"))
            {
                return Result::Failure;
            }
            bool shutdown = strcmp(_request, "AT+CPOWD=1") == 0;
            if (is("NORMAL POWER DOWN"))
            {
                return shutdown && !_overflow ? Result::Ok : Result::Failure;
            }
            bool dial = strncmp(_request, "ATD", 3) == 0;
            if (is("OK"))
            {
                if (shutdown)
                {
                    return Result::NotReady; // Wait for the actual power-down indication.
                }
                return _phase != Phase::SmsPrompt && !_overflow && !dial ? Result::Ok : Result::Failure;
            }
            if (is("CONNECT") || starts("CONNECT "))
            {
                return dial && !_overflow ? Result::Ok : Result::Failure;
            }

            if (_list && !_overflow)
            {
                // A mailbox can exceed the receive buffer. Ignore PDU bodies
                // and keep draining through OK even when the caller's list fills.
                const char *s = after(_line, "+CMGL:");
                if (s)
                {
                    unsigned index, state;
                    if (!parseNumber(s, index) || !(s = after(s, ",")) ||
                        !parseNumber(s, state) || state != 0 || *s != ',')
                        _overflow = true;
                    else
                        _list->add(static_cast<uint16_t>(index));
                }
                return Result::NotReady;
            }
            if (_out && _phase != Phase::SmsPrompt && !_overflow)
            {
                // The boot notification can coincide with a CPIN query.
                // Only merge identical states. A conflict must fail closed.
                if (starts("+CPIN:") && _used && is(_out)) return Result::NotReady;
                size_t needed = _length + (_used ? 1 : 0);
                if (needed >= _size - _used)
                {
                    // Consume the rest through the final status before the next command.
                    _overflow = true;
                    return Result::NotReady;
                }
                if (_used)
                {
                    _out[_used++] = '\n';
                }
                memcpy(_out + _used, _line, _length + 1);
                _used += _length;
            }
            return Result::NotReady;
        }

        const char *_request;
        char *_out;
        size_t _size;
        Phase _phase;
        SmsList *_list;
        bool _overflow = false;
        bool _discard = false;
        size_t _used = 0;
        size_t _length = 0;
        char _line[512];
    };
}
}
}
