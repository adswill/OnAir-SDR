// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T2-Lite in the transmit window (EN 302 755 annex I): the parameter rows and their blocking rules, the generators of every allowed
// combination, and round trips through the receiver.
#include "dect2/t2/t2gen.h"
#include "dect2/t2/t2rx.h"
#include "dect2/tx/tx_params.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

namespace {

using Values = std::map<std::string, double>;

// Pilot patterns T2-Lite allows, written here from tables I.5 (SISO) and I.6 (MISO). Rows 2K, 4K, 8K, 16K; columns in the order of the
// guard interval row: 1/32, 1/16, 1/8, 1/4, 1/128, 19/128, 19/256. Each digit is a pattern number.
const char* const kSiso[4][7] = {
    {"47", "45", "23", "1", "", "", ""},
    {"47", "45", "23", "1", "", "", ""},
    {"47", "45", "23", "1", "7", "23", "45"},
    {"67", "45", "23", "1", "7", "23", "245"},
};
const char* const kMiso[4][7] = {
    {"45", "3", "1", "", "", "", ""},
    {"45", "3", "1", "", "", "", ""},
    {"45", "3", "1", "", "45", "1", "3"},
    {"4", "3", "1", "", "45", "1", "3"},
};

bool pilotsAllowed(int miso, int fft, int gi, int pp) {
    if (fft < 1 || fft > 4) return false;
    for (const char* p = (miso ? kMiso : kSiso)[fft - 1][gi]; *p; p++)
        if (*p - '1' == pp) return true;
    return false;
}

struct Set { int profile, miso, fft, gi, pp, mod, cod, rot, shrt; };

Values valuesOf(const Set& s) {
    return {{"t2.profile", s.profile}, {"t2.miso", s.miso}, {"t2.fft", s.fft}, {"t2.gi", s.gi}, {"t2.pp", s.pp},
            {"t2.plpMod", s.mod}, {"t2.plpCod", s.cod}, {"t2.rot", s.rot}, {"t2.short", s.shrt}};
}

Set setOf(Values& v) {
    auto g = [&](const char* k) { return (int)std::lround(v[k]); };
    return {g("t2.profile"), g("t2.miso"), g("t2.fft"), g("t2.gi"), g("t2.pp"), g("t2.plpMod"), g("t2.plpCod"), g("t2.rot"), g("t2.short")};
}

bool allowed(const Set& s) {
    if (!s.profile) return s.cod < 6;
    if (!pilotsAllowed(s.miso, s.fft, s.gi, s.pp)) return false;
    if (s.cod == 4 || s.cod == 5) return false;
    if (s.mod == 3 && (s.cod == 2 || s.cod == 3 || s.rot)) return false;
    return s.shrt == 1;
}

TxRequest request(const std::vector<TxParamDef>& rows, const Values& v) {
    TxRequest r;
    r.modeId = "dvbt2";
    txParamsApplyNumbers(rows, v, r);
    r.synth.tx.payload = true;
    return r;
}

void checkRows(const std::vector<TxParamDef>& rows) {
    const TxParamDef* profile = txParamFind(rows, "t2.profile");
    CHECK(profile && profile->choices.size() == 2 && profile->level == TxPLevel::Simple, "profile row");
    CHECK(txParamFind(rows, "t2.miso") != nullptr, "miso row");
    const TxParamDef* bw = txParamFind(rows, "dvb.bw");
    CHECK(bw && bw->choices.size() == 5 && std::fabs(txParamValue(*bw, 4) - 1.7) < 1e-9, "DVB-T2 widths");
    const TxModeSpec* dvbt = txModeById("dvbt");
    const TxParamDef* bwT = dvbt ? txParamFind(txParams(*dvbt, TxParamCtx{}), "dvb.bw") : nullptr;
    CHECK(bwT && bwT->choices.size() == 4, "DVB-T widths");

    const TxParamDef* last = nullptr;
    for (const char* key : {"t2.profile", "t2.miso", "t2.fft", "t2.gi", "t2.pp", "t2.plpMod", "t2.plpCod", "t2.rot", "t2.short"}) {
        const TxParamDef* d = txParamFind(rows, key);
        CHECK(d && (!last || d > last), "row order at %s", key);
        last = d;
    }
    const int s1[2][2] = {{0, 1}, {3, 4}};
    for (int p = 0; p < 2; p++)
        for (int m = 0; m < 2; m++) {
            const TxRequest r = request(rows, {{"t2.profile", p}, {"t2.miso", m}});
            CHECK(r.synth.tx.s1 == s1[p][m], "S1 of profile %d miso %d is %d", p, m, r.synth.tx.s1);
        }
    const TxRequest lite = request(rows, {{"t2.profile", 1}});
    CHECK(lite.synth.tx.plpShort && lite.synth.tx.plpCod != 4 && lite.synth.tx.plpCod != 5, "Lite from the defaults");
}

void sweep(const std::vector<TxParamDef>& rows) {
    int broken = 0, moved = 0, held = 0;
    for (int profile = 0; profile < 2; profile++)
    for (int miso = 0; miso < 2; miso++)
    for (int fft = 0; fft < 6; fft++)
    for (int gi = 0; gi < 7; gi++)
    for (int pp = 0; pp < 8; pp++) {
        bool holds = false;
        for (int mod = 0; mod < 4; mod++)
        for (int cod = 0; cod < 8; cod++)
        for (int rot = 0; rot < 2; rot++)
        for (int shrt = 0; shrt < 2; shrt++) {
            const Set in{profile, miso, fft, gi, pp, mod, cod, rot, shrt};
            Values v = valuesOf(in);
            const bool changed = txParamsFix(rows, v);
            const Set out = setOf(v);
            if (!allowed(out) || out.profile != profile || out.miso != miso) broken++;
            if (allowed(in) && (changed || v != valuesOf(in))) moved++;
            if (profile && allowed(in)) holds = true;
        }
        if (holds) held++;
    }
    CHECK(broken == 0, "%d sets break annex I after the fix", broken);
    CHECK(moved == 0, "%d allowed sets were changed", moved);
    CHECK(held == 39 + 23, "%d FFT / guard / pilot combinations can be held", held);
}

void generators(const TxModeSpec& mode, const std::vector<TxParamDef>& rows) {
    int n = 0;
    for (int miso = 0; miso < 2; miso++)
    for (int fft = 1; fft <= 4; fft++)
    for (int gi = 0; gi < 7; gi++)
    for (int pp = 0; pp < 8; pp++) {
        if (!pilotsAllowed(miso, fft, gi, pp)) continue;
        for (int ext = 0; ext < (fft >= 3 ? 2 : 1); ext++) {
            const bool narrow = n++ & 1;
            Values v = valuesOf({1, miso, fft, gi, pp, 1, 0, 1, 1});
            v["t2.ext"] = ext;
            v["dvb.bw"] = narrow ? 4 : 0;
            const TxRequest r = request(rows, v);
            const double bw = narrow ? 1.7 : 8;
            std::string err;
            CHECK(makeTxGenerator(mode, r, nativeRateHz(bw), err) != nullptr, "miso %d fft %d gi %d pp %d ext %d: %s", miso, fft, gi, pp, ext, err.c_str());
            const T2TxPlan p = t2TxPlan(r.synth.tx, bw);
            const int cells = 16200 / (2 * (p.params.plpMod + 1));
            const int ti = p.params.plpTi;
            CHECK(p.frameSec <= 0.25 + 1e-9 && p.blocks > 0, "frame %.3f s, %d blocks", p.frameSec, p.blocks);
            CHECK(p.plpBps <= 4e6 && p.tsBps <= 4e6, "rate %.0f / %.0f", p.plpBps, p.tsBps);
            CHECK(ti == 0 || (long)((p.blocks + ti - 1) / ti) * cells <= (1L << 18), "TI block of %d blocks", p.blocks);
            CHECK(!p.baseLite && !p.params.baseLite, "T2_BASE_LITE in a T2-Lite signal");
        }
    }
}

void limits(const TxModeSpec& mode, const std::vector<TxParamDef>& rows) {
    TxRequest r = request(rows, valuesOf({1, 0, 4, 4, 6, 0, 7, 1, 1}));
    T2TxPlan p = t2TxPlan(r.synth.tx, 8);
    CHECK(p.capped && p.fitBps > 4e6 && p.plpBps >= 3.8e6 && p.plpBps <= 4e6, "cap: fit %.0f sent %.0f", p.fitBps, p.plpBps);
    bool warned = false;
    for (const auto& w : txParamWarnings(mode, r)) warned |= w.find("at most 4 Mbit/s") != std::string::npos;
    CHECK(warned, "no warning about the cap");
    Values v = valuesOf({1, 0, 3, 4, 6, 0, 0, 1, 1});
    v["t2.frameSyms"] = 200;
    v["dvb.bw"] = 4;
    r = request(rows, v);
    p = t2TxPlan(r.synth.tx, 1.7);
    CHECK(p.shortened && p.frameSec <= 0.25 + 1e-9, "long frame not shortened (%.3f s)", p.frameSec);
}

void roundTrip(const std::vector<TxParamDef>& rows, const char* name, const Set& s, int ti, double bw, int baseLite) {
    Values v = valuesOf(s);
    txParamsFix(rows, v);
    v["t2.ti"] = ti;
    v["dvb.bw"] = bw < 2 ? 4 : 0;
    const TxRequest r = request(rows, v);
    const T2TxPlan plan = t2TxPlan(r.synth.tx, bw);
    T2Generator gen(plan.params);
    const double rate = nativeRateHz(bw);
    std::mutex mu;
    std::vector<PlpResult> res;
    T2Receiver rx;
    rx.configure(rate, bw);
    rx.setPlpCallback([&](const PlpResult& x) { std::lock_guard<std::mutex> k(mu); res.push_back(x); });
    std::map<int, std::vector<std::vector<uint8_t>>> sent;
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> noise(-0.003f, 0.003f);
    std::vector<cf32> f;
    for (int i = 0; i < 10; i++) {
        gen.nextFrame(f);
        sent[i & 0xff] = gen.lastBbFrames();
        for (auto& x : f) x += cf32{noise(rng), noise(rng)};
        for (size_t o = 0; o < f.size(); o += 1 << 16) rx.feed(f.data() + o, std::min<size_t>(1 << 16, f.size() - o));
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    RxTelemetry t;
    size_t seen = 0;
    for (int i = 0, still = 0; i < 800 && still < 150; i++) {
        rx.telemetry(t, 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        std::lock_guard<std::mutex> k(mu);
        still = res.size() == seen ? still + 1 : 0;
        seen = res.size();
    }
    int same = 0, bad = 0;
    std::lock_guard<std::mutex> k(mu);
    for (const auto& x : res) {
        const auto it = sent.find(x.t2Frame);
        if (it == sent.end()) continue;
        for (size_t b = 0; b < x.frames.size() && b < it->second.size(); b++) {
            if (x.frames[b].bits.empty()) continue;
            (x.frames[b].bits == it->second[b] ? same : bad)++;
        }
    }
    printf("%-34s S1 %d lite %d, %d blocks identical, %d wrong\n", name, t.l1pre.s1, t.l1pre.lite, same, bad);
    CHECK(t.l1preOk && t.l1pre.s1 == r.synth.tx.s1, "%s: L1-pre", name);
    CHECK(t.l1pre.lite == baseLite, "%s: T2_BASE_LITE is %d", name, t.l1pre.lite);
    CHECK(same >= 4 && bad == 0, "%s: %d identical, %d wrong", name, same, bad);
}

// 1.7 MHz into a radio that cannot go below 2 Msps
void resampled(const TxModeSpec& mode, const std::vector<TxParamDef>& rows) {
    Values v = valuesOf({1, 0, 3, 0, 3, 0, 0, 1, 1});
    v["t2.ti"] = 1;
    v["dvb.bw"] = 4;
    const TxRequest r = request(rows, v);
    std::string err;
    auto gen = makeTxGenerator(mode, r, 2e6, err);
    CHECK(gen != nullptr, "2 Msps: %s", err.c_str());
    if (!gen) return;
    CHECK(r.fileNote.find("held to") == std::string::npos, "cap note on an uncapped signal: %s", r.fileNote.c_str());
    std::mutex mu;
    int ok = 0, bad = 0;
    T2Receiver rx;
    rx.configure(2e6, 1.7);
    rx.setPlpCallback([&](const PlpResult& x) { std::lock_guard<std::mutex> k(mu); ok += x.blocksOk; bad += x.blocks - x.blocksOk; });
    std::vector<cf32> buf(1 << 16);
    for (int i = 0; i < 60; i++) {   // about 2 s
        gen->generate(buf.data(), buf.size());
        rx.feed(buf.data(), buf.size());
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    RxTelemetry t;
    rx.telemetry(t, 0);
    std::lock_guard<std::mutex> k(mu);
    CHECK(t.l1preOk && t.l1pre.s1 == 3, "2 Msps: S1 %d", t.l1pre.s1);
    CHECK(ok > 0 && bad == 0, "2 Msps: %d good, %d bad blocks", ok, bad);
}

} // namespace

int main() {
    const TxModeSpec* mode = txModeById("dvbt2");
    if (!mode) { printf("no dvbt2 mode\n"); return 1; }
    const auto& rows = txParams(*mode, TxParamCtx{});
    checkRows(rows);
    sweep(rows);
    generators(*mode, rows);
    limits(*mode, rows);
    // sets: profile, miso, fft, gi, pp, mod, cod, rot, short
    roundTrip(rows, "Lite 8 MHz 2K QPSK 1/3", {1, 0, 1, 2, 1, 0, 6, 1, 1}, 1, 8, 0);
    roundTrip(rows, "Lite MISO 8 MHz 4K 16-QAM 2/5", {1, 1, 2, 2, 0, 1, 7, 1, 1}, 0, 8, 0);
    roundTrip(rows, "Lite 1.7 MHz 8K 64-QAM 3/5", {1, 0, 3, 0, 3, 2, 1, 1, 1}, 1, 1.7, 0);
    roundTrip(rows, "Lite MISO 8 MHz 16K 256-QAM 3/5", {1, 1, 4, 1, 2, 3, 1, 0, 1}, 1, 8, 0);
    roundTrip(rows, "Base 1.7 MHz 8K QPSK 1/2 short", {0, 0, 3, 4, 6, 0, 0, 1, 1}, 2, 1.7, 1);
    roundTrip(rows, "Base 8 MHz 8K 64-QAM 2/3", {0, 0, 3, 4, 6, 2, 2, 1, 0}, 3, 8, 0);
    resampled(*mode, rows);
    printf(fails ? "%d failures\n" : "all passed\n", fails);
    return fails != 0;
}
