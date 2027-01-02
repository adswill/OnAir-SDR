// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The FUNcube Dongle's HID protocol against a pretend dongle: which commands can be sent at all, the reports and replies, the frequency
// and gain encoding of the Pro+ and the Pro, and which sound card belongs to which dongle. No hardware.
#include "../../core/src/source/funcube_proto.h"
#include <cstdio>
#include <set>

using namespace dect2::funcube;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static void testAllowlist() {
    const std::set<int> want = {1, 101, 102, 110, 113, 114, 117, 120, 121, 122, 123, 124, 125, 126,
                                150, 153, 154, 157, 160, 161, 162, 163, 164, 165, 166};
    for (int c = 0; c < 256; c++) CHECK(allowed((uint8_t)c) == (want.count(c) == 1));
    // the boot loader's commands and the reset into it never reach the dongle
    int sent = 0;
    const Exchange io = [&](const uint8_t* out, uint8_t* in) { sent++; in[0] = out[1]; in[1] = 1; return kReportBytes; };
    for (int c : {8, 24, 25, 26, 27, 28, 255}) {
        uint8_t out[kWireBytes];
        CHECK(!buildReport((uint8_t)c, nullptr, 0, out));
        CHECK(!transact(io, (uint8_t)c, nullptr, 0));
    }
    CHECK(sent == 0);
}

static void testReports() {
    uint8_t out[kWireBytes];
    for (int i = 0; i < kWireBytes; i++) out[i] = 0xAA;
    uint8_t f[4];
    put32(145800000.4, f);
    CHECK(get32(f) == 145800000u);
    CHECK(buildReport(kSetFreqHz, f, 4, out));
    CHECK(out[0] == 0 && out[1] == 101 && out[2] == 0x40 && out[3] == 0xBB && out[4] == 0xB0 && out[5] == 0x08);
    for (int i = 6; i < kWireBytes; i++) CHECK(out[i] == 0);
    uint8_t big[kReportBytes] = {0};
    CHECK(buildReport(kQuery, big, kReportBytes - 1, out) && !buildReport(kQuery, big, kReportBytes, out));

    // a pretend dongle: it echoes the command and gives the frequency back
    const Exchange io = [](const uint8_t* r, uint8_t* in) {
        in[0] = r[1]; in[1] = 1;
        for (int i = 0; i < 4; i++) in[2 + i] = r[2 + i];
        return kReportBytes;
    };
    uint8_t reply[kReportBytes];
    CHECK(transact(io, kSetFreqHz, f, 4, 4, reply) && get32(reply + 2) == 145800000u);
}

static void testBadReplies() {
    uint8_t r[kReportBytes] = {0};
    r[0] = kSetLna; r[1] = 1;
    CHECK(replyOk(kSetLna, r, 2));
    CHECK(!replyOk(kSetLna, r, 1));          // short
    CHECK(!replyOk(kSetLna, r, 0));
    CHECK(!replyOk(kSetLna, r, -1));         // an I/O error
    CHECK(!replyOk(kSetLna, r, 5, 4));       // the status is there, the value is not
    CHECK(replyOk(kSetLna, r, 6, 4));
    CHECK(!replyOk(kSetMixer, r, 64));       // the answer to another command
    r[1] = 0;
    CHECK(!replyOk(kSetLna, r, 64));         // refused
    uint8_t keep[kReportBytes] = {7};
    CHECK(!transact([](const uint8_t*, uint8_t*) { return -1; }, kQuery, nullptr, 0, 0, keep) && keep[0] == 7);
    CHECK(!transact(Exchange(), kQuery, nullptr, 0));
}

static void testQuery() {
    uint8_t r[kReportBytes] = {1, 1};
    const char* s = "FCDAPP 20.03 Brd 1.0 No blk";
    for (int i = 0; s[i]; i++) r[2 + i] = (uint8_t)s[i];
    CHECK(queryText(r) == s && isApplication(queryText(r)));
    CHECK(!isApplication("FCDBL 1.0") && !isApplication(""));
    for (int i = 2; i < kReportBytes; i++) r[i] = 'A';   // no terminator: the text stops at the report's end
    CHECK(queryText(r).size() == (size_t)kReportBytes - 2);
    CHECK(hasBiasTee(Model::ProPlus, "FCDAPP 20.03 Brd 1.0"));
    CHECK(!hasBiasTee(Model::Pro, "FCDAPP 18.08 Brd 1.0 No blk") && hasBiasTee(Model::Pro, "FCDAPP 18.08 Brd 1.1 No blk"));
    CHECK(!hasBiasTee(Model::Pro, "FCDAPP 18.08"));
}

static void testModelsAndFrequency() {
    Model m = Model::Pro;
    CHECK(modelOf(0x04D8, 0xFB31, m) && m == Model::ProPlus);
    CHECK(modelOf(0x04D8, 0xFB56, m) && m == Model::Pro);
    CHECK(!modelOf(0x04D8, 0xFB32, m) && !modelOf(0x1D50, 0xFB31, m));
    CHECK(sampleRateHz(Model::ProPlus) == 192000 && sampleRateHz(Model::Pro) == 96000);
    uint8_t b[4];
    put32(-5, b); CHECK(get32(b) == 0);
    put32(1e12, b); CHECK(get32(b) == 4294967295u);
    put32(1296000000.6, b); CHECK(get32(b) == 1296000001u);
    CHECK(inRange(Model::ProPlus, 150e3) && inRange(Model::ProPlus, 145e6) && inRange(Model::ProPlus, 1900e6));
    CHECK(!inRange(Model::ProPlus, 100e3) && !inRange(Model::ProPlus, 300e6) && !inRange(Model::ProPlus, 2e9));
    CHECK(inRange(Model::Pro, 145e6) && inRange(Model::Pro, 300e6) && !inRange(Model::Pro, 14e6) && !inRange(Model::Pro, 1.8e9));
}

static void testGain() {
    auto w = gainWrites(Model::ProPlus, 30.4, true, 20, false);
    CHECK(w.size() == 3);
    CHECK(w[0].cmd == 110 && w[0].value == 1 && w[1].cmd == 114 && w[1].value == 0 && w[2].cmd == 117 && w[2].value == 30);
    CHECK(gainWrites(Model::ProPlus, -10, false, 0, true)[2].value == 0);
    CHECK(gainWrites(Model::ProPlus, 200, false, 0, true)[2].value == 59);

    CHECK(proLnaCode(-5) == 0 && proLnaCode(0) == 4 && proLnaCode(20) == 12 && proLnaCode(30) == 14 && proLnaCode(100) == 14);
    // the Pro: the six stages add up to what was asked for, at every step of the slider
    const int cmds[6] = {117, 120, 121, 123, 124, 125};
    for (int g = 3; g <= 56; g++) {
        w = gainWrites(Model::Pro, g, true, 20, true);
        CHECK(w.size() == 8 && w[0].value == 12 && w[1].value == 1);
        for (int i = 0; i < 6; i++) CHECK(w[(size_t)i + 2].cmd == cmds[i]);
        const int v1 = w[2].value, v2 = w[3].value, v3 = w[4].value, v4 = w[5].value, v5 = w[6].value, v6 = w[7].value;
        CHECK(v1 <= 1 && v2 <= 3 && v3 <= 3 && v4 <= 2 && v5 <= 4 && v6 <= 4);
        CHECK((v1 ? 6 : -3) + 3 * v2 + 3 * v3 + v4 + (3 + 3 * v5) + (3 + 3 * v6) == g);
    }
    CHECK(gainWrites(Model::Pro, 0, true, 20, true)[7].value == 0);
}

static void testCard() {
    const std::vector<std::string> names = {"", "Built-in Microphone", "Line (FUNcube Dongle V1.0)", "FUNcube Dongle V2.0 Analog Stereo", "FUNcube Dongle V2.0 #2"};
    CHECK(pickCard(Model::ProPlus, names, 0) == 3 && pickCard(Model::ProPlus, names, 1) == 4 && pickCard(Model::ProPlus, names, 7) == 4);
    CHECK(pickCard(Model::Pro, names, 0) == 2);
    CHECK(pickCard(Model::ProPlus, {"FUNCUBE DONGLE"}, 0) == 0);              // no version in the name
    CHECK(pickCard(Model::ProPlus, {"FUNcube Dongle V1.0"}, 0) == -1);        // the other model's card
    CHECK(pickCard(Model::ProPlus, {"USB Audio CODEC"}, 0) == -1);
}

int main() {
    testAllowlist();
    testReports();
    testBadReplies();
    testQuery();
    testModelsAndFrequency();
    testGain();
    testCard();
    if (fails) { fprintf(stderr, "funcube: %d failures\n", fails); return 1; }
    printf("funcube: all passed\n");
    return 0;
}
