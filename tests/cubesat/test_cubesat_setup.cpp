// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Automatic settings from the transmitter table (cubesat_setup.h): well-known satellites get sensible ones, the framing is read from the entry
// text, and a satellite with no framing named (every framing tried) gives no frame from noise.
#include "dect2/cubesat/cubesat_setup.h"
#include "dect2/cubesat/cubesat_more.h"
#include "dect2/cubesat/cubesat_rx.h"
#include "dect2/cubesat/cubesat_tel.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/source/source.h"
#include <cstdio>
#include <set>
#include <vector>
using namespace dect2;
using namespace dect2::cubesat;
#include "../common/test_util.h"

static TxEntry entry(int mod, int baud, const char* mode, const char* desc, int hint = HintAuto) {
    TxEntry t;
    t.norad = 99001; t.name = "TEST-SAT"; t.hz = 437e6; t.mod = mod; t.baud = baud; t.mode = mode; t.desc = desc; t.hint = hint;
    return t;
}

int main() {
    CHECK(statedFraming(entry(ModFsk, 9600, "GMSK", "Mode U - GMSK9k6 - AX.25 G3RUH")) == Ax25G3ruh, "G3RUH");
    CHECK(statedFraming(entry(ModFsk, 2400, "FSK", "Mode U - FSK USP 2k4 TLM AX.25")) == Usp, "USP before AX.25");
    CHECK(statedFraming(entry(ModFsk, 4800, "GMSK", "TLM Mobitex GMSK")) == Mobitex, "Mobitex");
    CHECK(statedFraming(entry(ModFsk, 9600, "FSK AX.100 Mode 5", "TLM", HintAx100M5)) == Ax100Mode5, "AX100");
    CHECK(statedFraming(entry(ModFsk, 4800, "GFSK", "GFSK Telemetry")) < 0, "nothing named");
    CHECK(txFramings(entry(ModFsk, 4800, "GFSK", "GFSK Telemetry")).size() == 9, "every framing tried");
    CHECK(txFramings(entry(ModBpsk, 1200, "BPSK", "TLM")).empty(), "BPSK is not this receiver's");
    CHECK(mobitexVariantFor(entry(ModFsk, 4800, "GMSK", "")) == MobitexDefault, "plain Mobitex");
    TxEntry b9 = entry(ModFsk, 4800, "GMSK", ""); b9.name = "BEESAT-9";
    CHECK(mobitexVariantFor(b9) == MobitexBeesat9, "BEESAT-9");

    // well-known satellites of the table
    const TxEntry* t = chooseTx(39430, 0);   // GOMX-1
    CHECK(t && t->baud == 4800 && fieldDecoderFor(*t) == "GOMX-1", "GOMX-1");
    t = chooseTx(40908, 437.225e6);          // LilacSat-2
    CHECK(t && t->mod == ModFsk && t->baud == 4800, "LilacSat-2");
    t = chooseTx(44885, 145.9e6);            // FloripaSat-1
    CHECK(t && t->baud == 1200 && statedFraming(*t) == Ax25G3ruh && maybeUnscrambledAx25(*t), "FloripaSat-1");
    t = chooseTx(57172, 437.625e6);          // UmKA-1
    CHECK(t && statedFraming(*t) == Usp && describeTx(*t).find("USP, GMSK ") == 0, "UmKA-1: %s", t ? describeTx(*t).c_str() : "none");
    t = chooseTx(35933, 0);                  // BEESAT-1
    CHECK(t && statedFraming(*t) == Mobitex && mobitexVariantFor(*t) == MobitexBeesat1, "BEESAT-1");
    CHECK(chooseTx(99001, 0) == nullptr, "unknown satellite");

    int rows = 0, named = 0;
    std::set<int> sats;
    for (const TxEntry& e : txTable())
        if (receiverDecodes(e)) { rows++; sats.insert(e.norad); named += statedFraming(e) >= 0; }
    printf("automatic settings: %d transmitters of %zu satellites, %d with a framing named\n", rows, sats.size(), named);
    CHECK(rows > 300 && sats.size() > 250, "too few");

    // noise with satellites tracked that name no framing: no frame (2400 baud: own demodulator; 9600: the unscrambled AX.25 one)
    for (const int baud : {2400, 9600}) {
        const TxEntry* open = nullptr;
        for (const TxEntry& e : txTable())
            if (!open && e.mod == ModFsk && e.baud == baud && receiverDecodes(e) && statedFraming(e) < 0) open = &e;
        CHECK(open != nullptr, "no open entry at %d baud", baud);
        if (!open) continue;
        CubesatReceiver r;
        const double rate = cubesatTuning().sampleRate;
        r.setDialHz(open->hz);
        r.setTracked(open->norad, open->name);
        r.configure(rate);
        genutil::NoiseSource ns(7);
        std::vector<cf32> buf(16384);
        for (size_t done = 0; done < (size_t)(30 * rate); done += buf.size()) {
            for (auto& v : buf) v = 0;
            ns.add(buf.data(), buf.size(), 0.1f);
            r.feed(buf.data(), buf.size());
        }
        CubeTelemetry tel;
        CHECK(r.telemetry(tel, 0), "no telemetry");
        printf("noise, %s: %s, %zu frames\n", open->name.c_str(), tel.trackedSetup.c_str(), tel.frames.size());
        CHECK(tel.trackedSetup.find("own demodulators") != std::string::npos, "no demodulator added: %s", tel.trackedSetup.c_str());
        CHECK(tel.frames.empty(), "noise gave %zu frames", tel.frames.size());
    }
    return testSummary("cubesat_setup");
}
