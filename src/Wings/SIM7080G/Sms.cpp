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

#include <stdint.h>
#include <string.h>
#include "Sms.h"

namespace PowerFeather
{
namespace Wings
{
namespace Sms
{
    namespace
    {
        // 3GPP TS 23.038, sections 6.2.1 and 6.2.1.1. Index 0x1B is ESC.
        constexpr char16_t alphabet[] =
            u"@£$¥èéùìòÇ\nØø\rÅå"
            u"Δ_ΦΓΛΩΠΨΣΘΞ\0ÆæßÉ"
            u" !\"#¤%&'()*+,-./"
            u"0123456789:;<=>?"
            u"¡ABCDEFGHIJKLMNO"
            u"PQRSTUVWXYZÄÖÑÜ§"
            u"¿abcdefghijklmno"
            u"pqrstuvwxyzäöñüà";
        static_assert(sizeof(alphabet) / sizeof(*alphabet) == 129, "GSM alphabet size");

        struct Extension
        {
            uint8_t code;
            char16_t character;
        };
        constexpr Extension extensions[] = {
            {0x0A, '\f'}, {0x14, '^'}, {0x28, '{'}, {0x29, '}'}, {0x2F, '\\'},
            {0x3C, '['}, {0x3D, '~'}, {0x3E, ']'}, {0x40, '|'}, {0x65, u'€'},
        };

        bool surrogate(uint16_t c) { return c >= 0xD800 && c <= 0xDFFF; }

        // Return zero for ill-formed UTF-8 or characters outside UCS-2.
        uint16_t nextCharacter(const char *&s)
        {
            uint8_t first = *s++;
            if (first < 0x80) return first;
            if (first < 0xC2 || first >= 0xF0) return 0;
            uint8_t second = *s++;
            if ((second & 0xC0) != 0x80) return 0;
            if (first < 0xE0) return ((first & 31) << 6) | (second & 63);

            uint8_t third = *s++;
            if ((third & 0xC0) != 0x80) return 0;
            uint16_t c = ((first & 15) << 12) | ((second & 63) << 6) | (third & 63);
            return c < 0x800 || surrogate(c) ? 0 : c;
        }

        void appendCharacter(char *&out, uint16_t c)
        {
            if (c >= 0x800)
            {
                *out++ = 0xE0 | (c >> 12);
                *out++ = 0x80 | ((c >> 6) & 63);
            }
            else if (c >= 0x80)
            {
                *out++ = 0xC0 | (c >> 6);
            }
            *out++ = c < 0x80 ? c : 0x80 | (c & 63);
        }

        void putSeptet(uint8_t *data, size_t index, uint8_t code)
        {
            size_t bit = index * 7;
            data[bit / 8] |= code << (bit % 8);
            if (bit % 8 > 1) data[bit / 8 + 1] = code >> (8 - bit % 8);
        }

        uint8_t getSeptet(const uint8_t *data, size_t index)
        {
            size_t bit = index * 7;
            unsigned value = data[bit / 8] >> (bit % 8);
            if (bit % 8 > 1) value |= data[bit / 8 + 1] << (8 - bit % 8);
            return value & 127;
        }

        bool packGsm(const char *text, uint8_t *data, uint8_t &length)
        {
            while (*text)
            {
                uint16_t c = nextCharacter(text);
                if (!c || length == 160) return false;
                uint8_t code = 0;
                while (code < 128 && alphabet[code] != c) ++code;
                if (code == 128)
                {
                    for (const auto &ext : extensions)
                    {
                        if (ext.character == c) code = ext.code;
                    }
                    if (code == 128 || length == 159) return false;
                    putSeptet(data, length++, 0x1B);
                }
                putSeptet(data, length++, code);
            }
            return true;
        }

        int nibble(char c)
        {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'A' && c <= 'F') return c - 'A' + 10;
            if (c >= 'a' && c <= 'f') return c - 'a' + 10;
            return -1;
        }

        // Numeric addresses store the earlier digit in the low nibble.
        bool digits(const uint8_t *data, size_t count, char *out)
        {
            for (size_t i = 0; i < count; ++i)
            {
                unsigned digit = (data[i / 2] >> (4 * (i % 2))) & 15;
                if (digit > 9) return false;
                if (out) out[i] = '0' + digit;
            }
            return !(count % 2) || (data[count / 2] >> 4) == 15;
        }

        bool timestamp(const uint8_t *data)
        {
            uint8_t fields[7];
            for (size_t i = 0; i < 7; ++i)
            {
                // The low nibble of the last byte includes the timezone sign.
                unsigned tens = data[i] & (i == 6 ? 7 : 15);
                unsigned ones = data[i] >> 4;
                if (tens > 9 || ones > 9) return false;
                fields[i] = 10 * tens + ones;
            }
            return fields[1] >= 1 && fields[1] <= 12 && fields[2] >= 1 && fields[2] <= 31 &&
                   fields[3] < 24 && fields[4] < 60 && fields[5] < 60;
        }
    }

    Result encode(const char *number, const char *text, char *hex, size_t capacity,
                  size_t &tpduBytes)
    {
        tpduBytes = 0;
        if (!number || !text || !hex || !capacity) return Result::InvalidArg;
        bool international = *number == '+';
        if (international) ++number;
        size_t count = 0;
        while (number[count])
        {
            if (count == 20 || number[count] < '0' || number[count] > '9')
                return Result::InvalidArg;
            ++count;
        }
        if (!count) return Result::InvalidArg;

        // Default SMSC, SMS-SUBMIT without validity period, modem-assigned reference.
        uint8_t pdu[180] = {0, 1, 0};
        pdu[3] = count;
        pdu[4] = international ? 0x91 : 0x81;
        size_t used = 5;
        for (size_t i = 0; i < count; i += 2)
        {
            int high = i + 1 < count ? number[i + 1] - '0' : 15;
            pdu[used++] = (high << 4) | (number[i] - '0');
        }
        pdu[used++] = 0; // TP-PID
        uint8_t &coding = pdu[used++];
        uint8_t &length = pdu[used++];
        if (packGsm(text, pdu + used, length))
        {
            used += (length * 7 + 7) / 8;
        }
        else
        {
            coding = 8;
            length = 0;
            while (*text)
            {
                uint16_t c = nextCharacter(text);
                if (!c || length == 140) return Result::InvalidArg;
                pdu[used++] = c >> 8;
                pdu[used++] = c & 255;
                length += 2;
            }
        }
        if (capacity <= used * 2) return Result::InvalidArg;

        constexpr char hexDigits[] = "0123456789ABCDEF";
        for (size_t i = 0; i < used; ++i)
        {
            *hex++ = hexDigits[pdu[i] >> 4];
            *hex++ = hexDigits[pdu[i] & 15];
        }
        *hex = '\0';
        tpduBytes = used - 1;
        return Result::Ok;
    }

    Result decode(const char *hex, char *number, size_t numberCapacity,
                  char *text, size_t textCapacity, size_t tpduBytes)
    {
        if (!hex || !number || !numberCapacity || !text || !textCapacity)
            return Result::InvalidArg;

        uint8_t pdu[180];
        size_t size = 0;
        while (*hex)
        {
            int high = nibble(hex[0]);
            int low = nibble(hex[1]);
            if (size == sizeof(pdu) || high < 0 || low < 0) return Result::Failure;
            pdu[size++] = (high << 4) | low;
            hex += 2;
        }
        if (!size || pdu[0] > 11 || pdu[0] == 1 || size < size_t(pdu[0]) + 14)
            return Result::Failure;
        if (tpduBytes && size - 1 - pdu[0] != tpduBytes) return Result::Failure;
        if (pdu[0])
        {
            size_t n = 2 * (pdu[0] - 1);
            if ((pdu[pdu[0]] >> 4) == 15) --n;
            if (!(pdu[1] & 0x80) || !digits(pdu + 2, n, nullptr)) return Result::Failure;
        }

        const uint8_t *tp = pdu + 1 + pdu[0];
        size_t count = tp[1];
        size_t addressBytes = (count + 1) / 2;
        if ((tp[0] & 0x43) || !count || count > 20 || size_t(pdu + size - tp) < 13 + addressBytes)
            return Result::Failure; // Require SMS-DELIVER without TP-UDHI.
        if (tp[2] != 0x91 && tp[2] != 0x81 && tp[2] != 0xA1) return Result::Failure;
        bool international = tp[2] == 0x91;
        char sender[22] = {};
        if (international) sender[0] = '+';
        if (!digits(tp + 3, count, sender + international)) return Result::Failure;

        const uint8_t *pid = tp + 3 + addressBytes;
        uint8_t coding = pid[1];
        if (*pid || !timestamp(pid + 2)) return Result::Failure;
        // General uncompressed text coding, with or without a message class.
        bool ucs2 = coding == 8 || (coding & 0xFC) == 0x18;
        if (!ucs2 && coding != 0 && (coding & 0xFC) != 0x10 && (coding & 0xFC) != 0xF0)
            return Result::Failure;
        size_t length = pid[9];
        const uint8_t *data = pid + 10;
        size_t bytes = ucs2 ? length : (length * 7 + 7) / 8;
        if (bytes > 140 || (ucs2 && length % 2) || size_t(pdu + size - data) != bytes)
            return Result::Failure;

        // At most two UTF-8 bytes per septet (the euro takes two septets)
        // or three per UCS-2 character. Publish both outputs only on success.
        char decoded[321];
        char *out = decoded;
        for (size_t i = 0; i < length;)
        {
            uint16_t c = 0;
            if (ucs2)
            {
                c = (data[i] << 8) | data[i + 1];
                i += 2;
            }
            else
            {
                c = alphabet[getSeptet(data, i++)];
                if (!c && i < length)
                {
                    uint8_t code = getSeptet(data, i++);
                    for (const auto &ext : extensions)
                    {
                        if (code == ext.code) c = ext.character;
                    }
                }
            }
            if (!c || surrogate(c)) return Result::Failure;
            appendCharacter(out, c);
        }
        if (numberCapacity <= count + international || textCapacity <= size_t(out - decoded))
            return Result::InvalidArg;
        *out = '\0';
        memcpy(number, sender, count + international + 1);
        memcpy(text, decoded, out - decoded + 1);
        return Result::Ok;
    }
}
}
}
