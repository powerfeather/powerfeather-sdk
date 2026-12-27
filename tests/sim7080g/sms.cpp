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

#include <assert.h>
#include <string.h>
#include "Wings/SIM7080G/Sms.h"

using PowerFeather::Result;
using PowerFeather::Wings::Sms::decode;
using PowerFeather::Wings::Sms::encode;

int main()
{
    char pdu[361], sender[22], text[481];
    size_t length;

    // GSMFavorites' "hellohello" example without the optional validity period.
    // https://www.gsmfavorites.com/documents/sms/pdutext/
    assert(encode("+46708251358", "hellohello", pdu, sizeof(pdu), length) == Result::Ok);
    assert(strcmp(pdu, "0001000B916407281553F800000AE8329BFD4697D9EC37") == 0);
    assert(length == 22);
    assert(encode("+46708251358", "hellohello", pdu, 46, length) == Result::InvalidArg);

    // Nokia, Quick help guide to GSM 07.05 PDU mode structure, page 2.
    // https://jazi.staff.ugm.ac.id/Mobile%20and%20Wireless%20Documents/s_gsm0705pdu.pdf
    const char deliver[] =
        "0791535880770101200C915358508181420000691170413375081154747A0E4ACF41F4F29C9E769F4121";
    assert(decode(deliver, sender, sizeof(sender), text, sizeof(text)) == Result::Ok);
    assert(strcmp(sender, "+358505181824") == 0);
    assert(strcmp(text, "This is testing !") == 0);
    assert(decode(deliver, sender, 13, text, sizeof(text)) == Result::InvalidArg);
    assert(decode(deliver, sender, sizeof(sender), text, 17) == Result::InvalidArg);

    assert(encode("42", "€", pdu, sizeof(pdu), length) == Result::Ok);
    assert(strcmp(pdu, "0001000281240000029B32") == 0);
    assert(decode("0004028124000062211000000000029b32", sender, 3, text, 4) == Result::Ok);
    assert(strcmp(sender, "42") == 0 && strcmp(text, "€") == 0);
    assert(encode("42", "日本", pdu, sizeof(pdu), length) == Result::Ok);
    assert(strcmp(pdu, "00010002812400080465E5672C") == 0);
    assert(decode("0004039121F30008622110000000000465E5672C", sender, 5, text, 7) == Result::Ok);
    assert(strcmp(sender, "+123") == 0 && strcmp(text, "日本") == 0);

    // The 140-byte user data field holds 160 basic, 80 escaped or 70 UCS-2 characters.
    memset(text, 'A', 161);
    text[160] = '\0';
    assert(encode("42", text, pdu, sizeof(pdu), length) == Result::Ok && length == 148);
    text[160] = 'A';
    text[161] = '\0';
    assert(encode("42", text, pdu, sizeof(pdu), length) == Result::InvalidArg);
    memset(text, '^', 80);
    text[80] = '\0';
    assert(encode("42", text, pdu, sizeof(pdu), length) == Result::Ok && length == 148);
    text[80] = 'A';
    text[81] = '\0';
    assert(encode("42", text, pdu, sizeof(pdu), length) == Result::InvalidArg);
    memset(text, 'A', 69);
    strcpy(text + 69, "日");
    assert(encode("42", text, pdu, sizeof(pdu), length) == Result::Ok && length == 148);
    strcat(text, "B");
    assert(encode("42", text, pdu, sizeof(pdu), length) == Result::InvalidArg);

    const char *badNumbers[] = {nullptr, "", "+", "++1", "12A", "+123456789012345678901"};
    for (const char *number : badNumbers)
        assert(encode(number, "A", pdu, sizeof(pdu), length) == Result::InvalidArg);

    const char *badText[] = {nullptr, "\x80", "\xC0\x80", "\xE0\x80\xAF", "\xED\xA0\x80",
                             "\xE2\x82", "\xF0\x9F\x98\x80"};
    for (const char *body : badText)
        assert(encode("42", body, pdu, sizeof(pdu), length) == Result::InvalidArg);

    const char *badPdus[] = {
        "", "0", "00", "0011G0", "FF0001",
        "00440281240000622110000000000141", // UDH
        "00010281240000622110000000000141", // SMS-SUBMIT
        "000402D0240000622110000000000141", // alphanumeric originator
        "00040181240000622110000000000141", // missing filler
        "00040281240004622110000000000141", // binary data
        "0004028124000062FF10000000000141", // invalid timestamp
        "00040281240000622110000000000241", // truncated
        "0004028124000062211000000000014100", // trailing data
        "0004028124000062211000000000011B", // dangling escape
        "0004028124000062211000000000021B00", // unknown extension
        "00040281240008622110000000000141", // truncated UCS-2
        "000402812400086221100000000002D800", // surrogate
        "0004028124000862211000000000020000", // embedded NUL
    };
    for (const char *bad : badPdus)
        assert(decode(bad, sender, sizeof(sender), text, sizeof(text)) == Result::Failure);
}
