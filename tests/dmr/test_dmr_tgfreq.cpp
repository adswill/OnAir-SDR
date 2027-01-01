// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #892: the talkgroup / frequency / slot table counts each call once although every report repeats the call log, follows a call
// that is still going, keeps rows after the call has left the 100-call log, and writes a CSV.
#include "dect2/dmr/dmr_tgfreq.h"
#include <cstdio>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static dect2::DmrCall call(int carrier, double rel, int slot, double t0, double t1, uint32_t src, uint32_t tg, bool active = false) {
    dect2::DmrCall c; c.carrierId = carrier; c.carrierHz = rel; c.slot = slot; c.startSec = t0; c.endSec = t1; c.src = src; c.dst = tg; c.kind = 0; c.active = active;
    c.voiceFrames = (int)((t1 - t0) / 0.02);
    return c;
}

int main() {
    using namespace dect2;
    const double centre = 446.0e6;
    DmrTgFreqLog L;
    std::vector<DmrCall> log = {call(1, -12500, 1, 1.0, 3.0, 100, 9), call(2, 25000, 2, 1.5, 2.5, 200, 9), call(1, -12500, 2, 4.0, 5.0, 300, 77)};
    L.add(log, centre, 1000);
    L.add(log, centre, 1001);   // the same log again: nothing counted twice
    CHECK(L.size() == 3);
    auto r = L.rows();
    CHECK(r.size() == 3 && r[0]->tg == 9 && r[0]->slot == 1 && std::fabs(r[0]->freqHz - 445.9875e6) < 1 && r[0]->calls == 1 && std::fabs(r[0]->airtimeSec - 2.0) < 0.05);
    // a call still going grows, and is counted once
    std::vector<DmrCall> l2 = {call(1, -12500, 1, 10.0, 11.0, 101, 9, true)};
    L.add(l2, centre, 1010);
    l2[0].voiceFrames = 150;   // 3 s now
    L.add(l2, centre, 1012);
    r = L.rows();
    CHECK(r[0]->tg == 9 && r[0]->slot == 1 && r[0]->calls == 2 && std::fabs(r[0]->airtimeSec - 5.0) < 0.05 && r[0]->radios.size() == 2);
    // the first calls have left the log: their rows stay
    L.add({}, centre, 1100);
    CHECK(L.size() == 3);
    // one channel decoded (no carrier): the channel's frequency
    DmrTgFreqLog S;
    S.add({call(0, 0, 1, 0, 1, 5, 9)}, 439.5e6, 5);
    CHECK(S.size() == 1 && std::fabs(S.rows()[0]->freqHz - 439.5e6) < 1);
    const std::string csv = L.csv();
    CHECK(csv.rfind("talkgroup,private,frequency_mhz,slot", 0) == 0);
    CHECK(csv.find("\n9,0,445.98750,1,2,5.0,2,1000,1012\n") != std::string::npos);
    CHECK(csv.find("\n77,0,445.98750,2,1,1.0,1,1000,1001\n") != std::string::npos);
    // Clear: the calls still in the log do not return, a later one counts as usual
    L.clear();
    L.add(log, centre, 1200);
    L.add(l2, centre, 1200);
    CHECK(L.size() == 0);
    L.add({call(1, -12500, 1, 20.0, 21.0, 100, 9)}, centre, 1201);
    CHECK(L.size() == 1 && L.rows()[0]->calls == 1);
    if (fails) { printf("test_dmr_tgfreq: %d failure(s)\n", fails); return 1; }
    printf("test_dmr_tgfreq: all checks passed\n");
    return 0;
}
