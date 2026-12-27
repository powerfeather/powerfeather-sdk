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
#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include "Wings/SIM7080G/Response.h"

using PowerFeather::Result;
using PowerFeather::Wings::SIM7080GPort::Phase;
using PowerFeather::Wings::SIM7080GPort::Response;
using PowerFeather::Wings::SIM7080GPort::SmsList;

static Result feed(Response &reply, const char *data)
{
    return reply.feed(reinterpret_cast<const uint8_t *>(data), strlen(data));
}

// Every prefix must still be incomplete, even if it contains other lines.
static void bytewise(Response &reply, const char *data, Result expected)
{
    while (*data)
    {
        uint8_t byte = *data++;
        assert(reply.feed(&byte, 1) == (*data ? Result::NotReady : expected));
    }
}

static void fragmentedLines()
{
    char out[64];
    Response model("AT+CGMM", out, sizeof(out));
    bytewise(model, "RDY\r\nAT+CGMM\r\r\n+CFUN: 1\r\n+CPIN: READY\r\n"
                    "SMS Ready\rCall Ready\nPB DONE\r\nDST: 0\r\n+CTZV: \"+08\"\r\n"
                    "+CMTI: \"SM\",9\r\nSIM7080G\n+CREG: 2\r+CGREG: 2\n+CEREG: 1\r\nOK\r",
             Result::Ok);
    assert(strcmp(out, "SIM7080G") == 0);

    Response sim("AT+CPIN?", out, sizeof(out));
    bytewise(sim, "+CPIN: READY\r\n+CPIN: READY\r\nOK\r", Result::Ok);
    assert(strcmp(out, "+CPIN: READY") == 0);

    Response absent("AT+CPIN?", out, sizeof(out));
    bytewise(absent, "+CME ERROR: 10\r", Result::Ok);
    assert(!strcmp(out, "+CME ERROR: 10"));
    Response other("AT+CSQ", out, sizeof(out));
    bytewise(other, "+CME ERROR: 10\r", Result::Failure);
    Response blocked("AT+CPIN?", out, sizeof(out));
    bytewise(blocked, "+CME ERROR: 11\r", Result::Failure);
    Response contradictory("AT+CPIN?", out, sizeof(out));
    bytewise(contradictory, "+CPIN: READY\r\n+CME ERROR: 10\r", Result::Failure);

    // The registration query parser needs the requested prefix, including
    // notifications with the same prefix that precede the solicited response.
    Response registration("AT+CEREG?", out, sizeof(out));
    bytewise(registration, "+CEREG: 2\r\n+CREG: 1\r\n+CEREG: 0,1\r\nOK\n", Result::Ok);
    assert(strcmp(out, "+CEREG: 2\n+CEREG: 0,1") == 0);

    Response text("ATI", out, sizeof(out));
    assert(feed(text, "\r\nNOT OK\r\nERROR RATE\r\nO") == Result::NotReady);
    assert(feed(text, "K\r\n") == Result::Ok);
    assert(strcmp(out, "NOT OK\nERROR RATE") == 0);
}

static void smsPrompt()
{
    char out[16];
    Response prompt("AT+CMGS=10", out, sizeof(out), Phase::SmsPrompt);
    assert(!strcmp(prompt.terminator(), "\r"));
    assert(prompt.needsEscape(false) && prompt.needsEscape(true));
    bytewise(prompt, "AT+CMGS=10\r\n+CMTI: \"SM\",2\r\n>", Result::Ok);
    assert(out[0] == '\0');

    // The prompt's space can arrive after the transaction changes phase.
    Response submitted("AT+CMGS=10", out, sizeof(out), Phase::SmsBody);
    assert(!strcmp(submitted.terminator(), "\x1a"));
    assert(submitted.needsEscape(false) && !submitted.needsEscape(true));
    bytewise(submitted, " \r\n+CMGS: 7\r\n\r\nOK\r", Result::Ok);
    assert(strcmp(out, "+CMGS: 7") == 0);

    Response rejected("AT+CMGS=10", out, sizeof(out), Phase::SmsPrompt);
    bytewise(rejected, "\r\n+CMS ERROR: 302\r", Result::Failure);
    Response noPrompt("AT+CMGS=10", out, sizeof(out), Phase::SmsPrompt);
    assert(feed(noPrompt, "OK\r\n") == Result::Failure);
}

static void bounds()
{
    char out[5] = {'?', '?', '?', '?', '!'};
    Response exact("ATI", out, 4);
    assert(feed(exact, "A\r\nB\r\nOK\r\n") == Result::Ok);
    assert(strcmp(out, "A\nB") == 0 && out[4] == '!');

    // The inter-line LF must fit too. Drain excess lines up to the terminal
    // status, then reuse the same output buffer for a fresh transaction.
    Response overflow("ATI", out, 4);
    bytewise(overflow, "A\r\nBC\r\nD\r\nOK\r", Result::Failure);
    assert(out[4] == '!');
    Response next("ATI", out, 4);
    assert(feed(next, "XYZ\r\nOK\r\n") == Result::Ok);
    assert(strcmp(out, "XYZ") == 0 && out[4] == '!');

    uint8_t line[512];
    memset(line, 'F', sizeof(line));
    char large[512];
    Response valid("AT+CGNSINF", large, sizeof(large));
    assert(valid.feed(line, sizeof(line) - 1) == Result::NotReady);
    assert(feed(valid, "\r\nOK\r\n") == Result::Ok);
    assert(memcmp(line, large, 511) == 0 && large[511] == '\0');

    Response overlong("ATI", nullptr, 0);
    assert(overlong.feed(line, sizeof(line)) == Result::NotReady);
    assert(feed(overlong, "\r\nOK\r\n") == Result::Failure);
    const uint8_t embeddedNul[] = {'O', 'K', 0, '\r'};
    Response malformed("AT", nullptr, 0);
    assert(malformed.feed(embeddedNul, sizeof(embeddedNul)) == Result::NotReady);
    assert(feed(malformed, "\nOK\r\n") == Result::Failure);
}

static void mailbox()
{
    uint16_t indices[4] = {0, 0, 0, 123};
    SmsList slots = {indices, 3, 0, false, 0, 0};
    Response list("AT+CMGL=0,1", nullptr, 0, Phase::Command, &slots);
    assert(!list.needsEscape(false) && !list.needsEscape(true));
    bytewise(list, "AT+CMGL=0,1\r\n+CMGL: 3,0,,19\r\n", Result::NotReady);
    // The complete mailbox is much larger than both the output and line buffers.
    for (int index = 4; index <= 35; ++index)
    {
        assert(feed(list, "0004039121F30008622110000000000465E5672C\r\n") == Result::NotReady);
        if (index == 10)
            assert(feed(list, "+CMTI: \"SM\",36\r\n") == Result::NotReady);
        char header[32];
        snprintf(header, sizeof(header), "+CMGL: %d,0,,19\r\n", index);
        assert(feed(list, header) == Result::NotReady);
    }
    assert(feed(list, "0004039121F30008622110000000000465E5672C\r\nOK\r\n") == Result::Ok);
    assert(indices[0] == 3 && indices[1] == 4 && indices[2] == 5 && indices[3] == 123);
    assert(slots.count == 3 && slots.more && slots.nextSlot == 6);

    slots = {indices, 2, 0, false, 0, 0};
    for (uint16_t slot : {9, 2, 7, 2, 65535, 9, 0, 5, 5})
        slots.add(slot);
    assert(slots.count == 2 && slots.more && slots.nextSlot == 5);
    assert(indices[0] == 0 && indices[1] == 2);
    slots = {indices, 2, 0, false, 7, 0};
    for (uint16_t slot : {65535, 9, 2, 0, 9, 7})
        slots.add(slot);
    assert(slots.count == 2 && slots.more && slots.nextSlot == 65535);
    assert(indices[0] == 7 && indices[1] == 9);
    slots = {indices, 1, 0, false, 65535, 0};
    slots.add(65535);
    slots.add(65535);
    assert(slots.count == 1 && !slots.more && indices[0] == 65535);

    slots = {indices, 3, 0, false, 0, 0};
    Response empty("AT+CMGL=0,1", nullptr, 0, Phase::Command, &slots);
    assert(feed(empty, "+CMTI: \"SM\",3\r\nOK\r\n") == Result::Ok);
    assert(slots.count == 0 && !slots.more);
    Response aborted("AT+CMGL=0,1", nullptr, 0, Phase::Command, &slots);
    assert(feed(aborted, "+CMGL: 3,0,,19\r\n+CMS ERROR: 500\r\n") == Result::Failure);
    Response invalid("AT+CMGL=0,1", nullptr, 0, Phase::Command, &slots);
    bytewise(invalid, "+CMGL: 65536,0,,19\r\nOK\r", Result::Failure);
    Response wrongState("AT+CMGL=0,1", nullptr, 0, Phase::Command, &slots);
    bytewise(wrongState, "+CMGL: 2,1,,19\r\nOK\r", Result::Failure);
}

static void terminalStatus()
{
    const char *errors[] = {"ERROR\r", "+CME ERROR: SIM not inserted\n", "+CMS ERROR: 500\r",
                            "NO CARRIER\r", "NO DIALTONE\r", "BUSY\n", "NO ANSWER\r"};
    for (const char *error : errors)
    {
        Response failed("ATD*99#", nullptr, 0);
        bytewise(failed, error, Result::Failure);
    }

    Response shutdown("AT+CPOWD=1", nullptr, 0);
    assert(feed(shutdown, "\r\nOK\r\n") == Result::NotReady);
    assert(feed(shutdown, "NORMAL POWER DOWN PENDING\r\n") == Result::NotReady);
    bytewise(shutdown, "NORMAL POWER DOWN\r", Result::Ok);
    Response direct("AT+CPOWD=1", nullptr, 0);
    assert(feed(direct, "NORMAL POWER DOWN\r\n") == Result::Ok);
    Response unexpected("AT", nullptr, 0);
    assert(feed(unexpected, "NORMAL POWER DOWN\r\n") == Result::Failure);

    Response dial("ATD*99#", nullptr, 0);
    bytewise(dial, "ATD*99#\r\nCONNECT 115200\r", Result::Ok);
    Response plain("ATD*99#", nullptr, 0);
    assert(feed(plain, "CONNECT\r\n") == Result::Ok);
    Response noData("ATD*99#", nullptr, 0);
    assert(feed(noData, "OK\r\n") == Result::Failure);
    Response wrongMode("AT", nullptr, 0);
    assert(feed(wrongMode, "CONNECT\r\n") == Result::Failure);
}

int main()
{
    fragmentedLines();
    smsPrompt();
    bounds();
    mailbox();
    terminalStatus();
}
