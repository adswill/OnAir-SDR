// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HF ALE hardening: garbage bits and odd word orders through decodeBits and the Assembler (no crash, sane fields), the station and net
// lists staying capped under a stream of noise addresses, and the command letters shown as names.
#include "dect2/ale/ale_proto.h"
#include "dect2/ale/ale_tel.h"
#include <cstdio>
#include <random>
#include <string>
using namespace dect2;
using namespace dect2::ale;
#include "../common/test_util.h"

int main() {
    std::mt19937 rng(11);
    // decodeBits on random bits: never crashes, the type is 0..7, the error counts are in range
    for (int i = 0; i < 2000; i++) {
        uint8_t b[147];
        for (auto& x : b) x = rng() & 1;
        const Word w = decodeBits(b);
        CHECK(w.type >= 0 && w.type <= 7 && w.voteErrs >= 0 && w.voteErrs <= 49 && w.golayErrs >= 0 && w.golayErrs <= 8, "word fields out of range");
    }
    { uint8_t z[147] = {0}; Word w = decodeBits(z); CHECK(w.type >= 0 && w.type <= 7, "all-zero bits"); }
    // the Assembler on random and truncated word streams: finish() always returns, kind is a valid value
    for (int i = 0; i < 500; i++) {
        Assembler a;
        const int n = (int)(rng() % 12);
        for (int k = 0; k < n; k++) {
            Word w;
            w.ok = true; w.type = (int)(rng() % 8);
            for (auto& c : w.c) c = (char)(rng() & 0x7F);
            a.add(w);
        }
        const Call c = a.finish();
        CHECK(c.kind >= Call::Sounding && c.kind <= Call::Unknown, "kind");
        CHECK(a.empty(), "assembler restarts after finish");
    }
    { Assembler a; Call c = a.finish(); CHECK(c.kind == Call::Unknown && c.to.empty() && c.from.empty(), "empty call"); }
    { Assembler a; Word w; w.type = Cmd; w.c[0] = 0; w.c[1] = 0; w.c[2] = 0; a.add(w); Call c = a.finish(); CHECK(c.cmds.empty(), "a CMD with a NUL first char is not a command"); }

    // G7-1: noise addresses cannot grow the lists without limit; the newest stay, a repeat moves to the front
    std::vector<AleStation> st;
    for (int i = 0; i < 5000; i++) { AleStation& s = aleNoteStation(st, "N" + std::to_string(i)); s.count++; s.lastUtc = i; }
    CHECK(st.size() == kAleStationKeep, "stations capped: %zu", st.size());
    CHECK(st.front().address == "N4999" && st.back().address == "N" + std::to_string(5000 - (int)kAleStationKeep), "newest kept, oldest dropped");
    aleNoteStation(st, st.back().address);
    CHECK(st.front().address == "N" + std::to_string(5000 - (int)kAleStationKeep) && st.size() == kAleStationKeep, "a repeat goes to the front");
    std::vector<std::string> nets;
    for (int i = 0; i < 1000; i++) aleLearnNet(nets, "NET" + std::to_string(i % 500));
    CHECK(nets.size() == kAleNetKeep, "nets capped: %zu", nets.size());
    aleLearnNet(nets, nets.back()); CHECK(nets.size() == kAleNetKeep, "no duplicate net");

    // G7-8: command letters as names
    CHECK(std::string(cmdName('a')) == "LQA" && cmdName('d') && cmdName('t') && !cmdName('z'), "cmdName");
    {
        Assembler a;
        Word t; t.ok = true; t.type = Tis; t.c[0] = 'A'; t.c[1] = 'B'; t.c[2] = 'C'; a.add(t);
        Word d; d.type = Cmd; d.c[0] = 'd'; d.c[1] = 1; d.c[2] = 2; a.add(d);
        Call c = a.finish();
        CHECK(c.cmds.size() == 1 && c.cmds[0].find("DTM") != std::string::npos && c.cmds[0].find("0x0082") != std::string::npos, "DTM named: %s", c.cmds.empty() ? "-" : c.cmds[0].c_str());
        Assembler u; Word z; z.type = Cmd; z.c[0] = 'z'; z.c[1] = 0; z.c[2] = 0; u.add(z);
        Call cz = u.finish();
        CHECK(cz.cmds.size() == 1 && cz.cmds[0].rfind("CMD z", 0) == 0, "unknown command keeps CMD x");
    }
    return testSummary("ale_malformed");
}
