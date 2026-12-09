// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M width variants (profile.h: widthProfileId, 72 .. 1 kbit/s, strong / weak signal, 1..8 stations).
// 1. Always: the table (ids, widths, cap, sample rates) and a noiseless loopback decode of one variant per OFDM sample rate
//    (48, 96 and 192 kHz).
// 2. KAALM_WIDTHS=1: the threshold measurement behind core/src/kaalm/profile_measured.inc. Per profile it bisects (1 dB grid) the lowest
//    band SNR at which the single level converges in >= 95% of the superframes, in AWGN and in moderate fading (Watterson, fs = the
//    profile's own sample rate), and prints the thresholds in the SNR the receiver reports plus the .inc rows {id, base, full, fading}.
//    There is one level, so base and full are the same number. Filters: KAALM_W_N (stations, default 1,2), KAALM_W_RATE (kbit/s, default
//    all), KAALM_W_VARIANT (0 strong / 1 weak, default both), KAALM_SF (superframes per point, default 10), KAALM_W_FADING=0 (AWGN only),
//    KAALM_WIDTHS_ONLY=1 (measure only; KAALM_WIDTHS is then not needed). The filters are a cross product: N 1..8 covers every width.
#include "dect2/kaalm/generator.h"
#include "dect2/kaalm/receiver.h"
#include "hf_channel.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>

using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

static std::vector<float> tone(double seconds, int ch, uint64_t seed) {
    const size_t n = (size_t)(seconds * 48000);
    std::vector<float> x(n * ch);
    kaalmtest::Rng rng(seed);
    double lp = 0;
    for (size_t i = 0; i < n; i++) {
        const double t = i / 48000.0;
        lp = 0.9 * lp + 0.1 * rng.gauss();
        const double v = 0.2 * std::sin(2 * M_PI * 330 * t) + 0.1 * std::sin(2 * M_PI * 663 * t) + 0.12 * lp;
        for (int c = 0; c < ch; c++) x[i * ch + c] = (float)v;
    }
    return x;
}

static void setupGenerator(Generator& g, ProfileId id, int sf) {
    g.setProfile(id);
    const BroadcastProfile& p = g.profile();
    for (int s = 0; s < p.slots; s++) {
        SlotInput in;
        in.channels = p.stereo ? 2 : 1;
        in.pcm = tone(2.4 * sf, in.channels, 1 + (uint64_t)s);
        in.name = "S" + std::to_string(s); in.callsign = "ABC12" + std::to_string(s);
        g.setSlot(s, in);
    }
}

static void table() {
    int avail = 0, off = 0;
    for (int n = 1; n <= kMaxVariantStations; n++) {
        const auto& l = profileList(n);
        CHECK(!l.empty(), "list for %d stations", n);
        int rows = 0;
        for (ProfileId id : l) {
            const BroadcastProfile& p = profileById(id);
            CHECK(p.variantProfile && p.slots == n && p.id == id, "%s: list %d", p.name, n);
            rows++;
            if (p.available) avail++; else off++;
        }
        CHECK(rows == (n == 1 ? 16 : 14), "%d stations: %d rows", n, rows);   // 72 kbit/s is for one station only
    }
    // width spec: a single station is as narrow as the planner needs for the target SNR (strong 18 dB, weak 10 dB), N stations are N times as wide
    for (int ri = 0; ri < kNumWidthRates; ri++) {
        const double sw = variantCarriers(ri, SignalVariant::Strong) * 23.4375, ww = variantCarriers(ri, SignalVariant::Weak) * 23.4375;
        CHECK(sw < ww, "rate %d: strong %.0f Hz not narrower than weak %.0f Hz", kWidthRates[ri], sw, ww);
        for (int n = 1; n <= kMaxVariantStations; n++) {
            if (n > 1 && ri == 0) continue;
            for (int v = 0; v < 2; v++) {
                const BroadcastProfile& p = profileById(widthProfileId(n, ri, (SignalVariant)v));
                const double want = n * (v ? ww : sw);
                CHECK(std::fabs(p.widthHz() - want) < 1, "%s width %.1f vs %.1f", p.name, p.widthHz(), want);
                CHECK(p.available && !p.unavailableReason[0], "%s is available (no width cap)", p.name);
                const double t = plannedThresholdDb(ri, (SignalVariant)v, 1, variantCarriers(ri, (SignalVariant)v));
                CHECK(t <= (v ? kWeakTargetDb : kStrongTargetDb) + 0.5 + 1e-9, "%s planned %.1f dB over the target", p.name, t);
                // sample rate class: the smallest of 48 / 96 / 192 / 384 / 768 / 1536 kHz that holds the upper band edge
                const double edge = (13 + p.numCarriers) * 23.4375;
                CHECK(p.sampleRate == variantSampleRate(p.numCarriers), "%s sample rate %d", p.name, p.sampleRate);
                CHECK(edge < p.sampleRate * 0.48 || (p.sampleRate <= 96000 && edge < (p.sampleRate == 48000 ? 20000.0 : 46000.0)), "%s edge %.0f Hz fits %d", p.name, edge, p.sampleRate);
                if (p.sampleRate > 48000) CHECK(edge >= (p.sampleRate == 96000 ? 20000.0 : 0.48 * p.sampleRate / 2), "%s edge %.0f Hz would fit %d", p.name, edge, p.sampleRate / 2);
            }
        }
    }
    CHECK(widthProfileId(1, 0, SignalVariant::Strong) == (ProfileId)12 && widthProfileId(8, 7, SignalVariant::Weak) == (ProfileId)125, "id range");
    CHECK(migrateProfileId(4) == widthProfileId(1, 3, SignalVariant::Weak) && migrateProfileId(1) == widthProfileId(2, 2, SignalVariant::Strong), "legacy ids migrate");
    // no width cap: the widest rows are listed, available and accepted by the generator and the receiver
    const BroadcastProfile& wide = profileById(widthProfileId(8, 1, SignalVariant::Weak));   // 8 x 32 kbit/s weak, ~146 kHz
    CHECK(wide.available && wide.widthHz() > 100000 && wide.sampleRate >= 384000, "8 x 32 weak is available, %.0f Hz at %d", wide.widthHz(), wide.sampleRate);
    try { Generator g; g.setProfile(wide.id); KaalmReceiver rx(wide.id); } catch (const std::exception& e) { CHECK(false, "wide profile refused: %s", e.what()); }
    CHECK(variantSampleRate(100) == 48000 && variantSampleRate(840) == 48000 && variantSampleRate(900) == 96000 && variantSampleRate(1900) == 96000 &&
          variantSampleRate(2000) == 192000 && variantSampleRate(3900) == 192000 && variantSampleRate(3950) == 384000 &&
          variantSampleRate(7800) == 384000 && variantSampleRate(7900) == 768000 && variantSampleRate(15700) == 768000 && variantSampleRate(15750) == 1536000 &&
          variantSampleRate(31000) == 1536000 && variantSampleRate(31500) == 3072000, "sample rate classes");
    printf("variant table: %d rows available, %d unavailable\n", avail, off);
}

// Noiseless loopback of one variant: every superframe after the lock decodes and audio comes out.
static void loopback(ProfileId id, int wantRate) {
    const int SF = 6;
    Generator g;
    setupGenerator(g, id, SF);
    const BroadcastProfile& p = g.profile();
    CHECK(p.sampleRate == wantRate, "%s sample rate %d vs %d", p.name, p.sampleRate, wantRate);
    const std::vector<float> tx = g.render();
    const OfdmLayout lay(ofdmConfigFor(p));
    CHECK(tx.size() == (size_t)SF * lay.frameSamples(), "%s render length %zu", p.name, tx.size());
    std::vector<float> in(4000 * (size_t)p.sampleRate / 48000, 0.f);
    in.insert(in.end(), tx.begin(), tx.end());
    in.insert(in.end(), (size_t)lay.frameSamples(), 0.f);
    KaalmReceiver rx(id);
    rx.selectSlot(0);
    for (size_t i = 0; i < in.size(); i += 4800) rx.feed(in.data() + i, std::min<size_t>(4800, in.size() - i));
    const KaalmSlotStatus& s = rx.status().slots[0];
    CHECK(rx.status().locked && s.controlOk, "%s locked", p.name);
    CHECK(s.superframesDecoded >= (uint64_t)SF - 2, "%s decoded %llu of %d superframes", p.name, (unsigned long long)s.superframesDecoded, SF);
    CHECK(s.levelOkCount[0] >= (uint64_t)SF - 2 && s.audioLayersOk == p.audioLayers, "%s level ok %llu, layers %d of %d", p.name, (unsigned long long)s.levelOkCount[0], s.audioLayersOk, p.audioLayers);
    const std::vector<float> au = rx.takeAudio(0);
    double e = 0;
    for (float v : au) e += (double)v * v;
    CHECK(au.size() > 48000 && e > 1.0, "%s audio %zu samples, energy %.2f", p.name, au.size(), e);
    printf("loopback %-28s fs %6d Hz, %6.1f kHz wide, %llu/%d superframes\n", p.name, p.sampleRate, p.widthHz() / 1000, (unsigned long long)s.superframesDecoded, SF);
}

// ---- measurement ----------------------------------------------------------------------------------------------------------------
struct Probe {
    std::vector<float> tx;
    const BroadcastProfile* p = nullptr;
    int sf = 10;
    double bandHz = 0, sigP = 0;
    size_t frame = 0;
    double reported = 0;   // receiver SNR at the last passing run
    bool pass(double snr, bool fading) {
        std::vector<float> in(4000 * (size_t)p->sampleRate / 48000, 0.f);
        in.insert(in.end(), tx.begin(), tx.end());
        in.insert(in.end(), frame, 0.f);
        kaalmtest::Watterson w;
        w.fs = p->sampleRate; w.fading = fading; w.dopplerHz = 0.5; w.delayMs = 1.0;
        kaalmtest::Rng rng(500 + (uint64_t)std::lround(snr * 4));
        const std::vector<float> y = kaalmtest::applyChannel(in, w, snr, bandHz, rng, sigP);
        KaalmReceiver rx(p->id);
        rx.selectSlot(0);
        for (size_t i = 0; i < y.size(); i += 4800) rx.feed(y.data() + i, std::min<size_t>(4800, y.size() - i));
        const KaalmSlotStatus& s = rx.status().slots[0];
        const bool ok = s.levelOkCount[0] >= (uint64_t)std::ceil(0.95 * (sf - 1));
        if (ok) reported = rx.status().snrDb;
        return ok;
    }
    // lowest integer band SNR that passes (bisection over [lo, hi]); NAN when even hi fails
    double threshold(bool fading, double lo, double hi, double* rep) {
        if (!pass(hi, fading)) return NAN;
        if (rep) *rep = reported;
        while (hi - lo > 1) {
            const double mid = std::floor((lo + hi) / 2);
            if (pass(mid, fading)) { hi = mid; if (rep) *rep = reported; } else lo = mid;
        }
        return hi;
    }
};

static void initProbe(Probe& pr, Generator& g, int sf) {
    pr.p = &g.profile(); pr.sf = sf;
    pr.tx = g.render();
    const OfdmConfig oc = ofdmConfigFor(*pr.p);
    const OfdmLayout lay(oc);
    pr.bandHz = lay.bandwidthHz(); pr.sigP = (double)oc.outRms * oc.outRms; pr.frame = (size_t)lay.frameSamples();
}

// Wide channel at threshold + 4 dB: AWGN, the measured threshold of the profile (the band SNR at which the measurement passed, which is also
// what the receiver reports for the rows measured so far: the inSNR and AWGN columns of the KAALM_WIDTHS=1 table agree) plus 4 dB: the
// single level must converge in >= 95% of the superframes.
static void awgnWide(ProfileId id, int wantRate) {
    const int SF = 8;
    Generator g;
    setupGenerator(g, id, SF);
    Probe pr;
    initProbe(pr, g, SF);
    const BroadcastProfile& p = *pr.p;
    CHECK(p.sampleRate == wantRate && p.fullThresholdDb > 0, "%s: rate %d (want %d), measured threshold %d dB", p.name, p.sampleRate, wantRate, p.fullThresholdDb);
    const double snr = p.fullThresholdDb + 4.0;
    const bool ok = pr.pass(snr, false);
    CHECK(ok, "%s (%.1f kHz at %d Hz) does not decode at threshold %d dB + 4 dB (band SNR %.1f dB)", p.name, p.widthHz() / 1000, p.sampleRate, p.fullThresholdDb, snr);
    printf("awgn %-26s fs %7d Hz, %6.1f kHz wide, band SNR %.1f dB (threshold %d + 4): %s\n", p.name, p.sampleRate, p.widthHz() / 1000, snr, p.fullThresholdDb, ok ? "decodes" : "FAILS");
}

static std::vector<int> envList(const char* name, std::vector<int> def) {
    const char* e = std::getenv(name);
    if (!e) return def;
    std::vector<int> v;
    for (const char* c = e; *c;) { v.push_back(std::atoi(c)); while (*c && *c != ',') c++; if (*c == ',') c++; }
    return v;
}

static void measure() {
    int sf = 10;
    if (const char* e = std::getenv("KAALM_SF")) sf = std::max(6, std::atoi(e));
    const bool fadingToo = !(std::getenv("KAALM_W_FADING") && std::atoi(std::getenv("KAALM_W_FADING")) == 0);
    const std::vector<int> ns = envList("KAALM_W_N", {1, 2});   // all of 1..8 is the full table (the wide ones take a while)
    const std::vector<int> rates = envList("KAALM_W_RATE", {72, 32, 24, 16, 8, 4, 2, 1});
    const std::vector<int> variants = envList("KAALM_W_VARIANT", {0, 1});
    printf("width variant thresholds (dB, receiver-reported SNR, >=95%% of %d superframes; one level: base == full)\n", sf);
    printf("%-30s %5s %7s %6s | %6s %6s %7s %6s\n", "profile", "N", "kHz", "fs", "AWGN", "fading", "extra", "inSNR");
    std::string inc;
    for (int n : ns)
        for (int ri = 0; ri < kNumWidthRates; ri++) {
            if (std::find(rates.begin(), rates.end(), kWidthRates[ri]) == rates.end() || (n > 1 && ri == 0)) continue;
            for (int v : variants) {
                const ProfileId id = widthProfileId(n, ri, (SignalVariant)v);
                Generator g;
                setupGenerator(g, id, sf);
                Probe pr;
                initProbe(pr, g, sf);
                double repA = NAN, repF = NAN;
                const double a = pr.threshold(false, -4, 34, &repA);
                double f = NAN;
                if (fadingToo && !std::isnan(a)) f = pr.threshold(true, a, 44, &repF);
                const int base = std::isnan(a) ? 99 : (int)std::lround(repA);
                const int extra = std::isnan(f) ? 0 : (int)std::lround(f - a);
                printf("%-30s %5d %7.1f %6d | %6.0f %6.0f %7d %6.0f\n", pr.p->name, n, pr.p->widthHz() / 1000, pr.p->sampleRate, std::isnan(a) ? 99 : repA, std::isnan(repF) ? 0 : repF, extra, a);
                fflush(stdout);
                char row[160];
                std::snprintf(row, sizeof row, "{%d, %d, %d, %d},   // %s, N=%d\n", (int)id, base, base, extra, pr.p->name, n);
                inc += row;
            }
        }
    printf("\n--- profile_measured.inc rows ---\n%s", inc.c_str());
}

// KAALM_PLAN=1: planner table (derived widths and the planner's estimate); KAALM_PLAN=2 adds the estimate at the previous fixed widths.
static void planDump(int mode) {
    const double oldS[8] = {30, 15, 15, 8, 4.5, 2.7, 1.5, 1}, oldW[8] = {40, 25, 25, 16, 9, 5, 3, 2};
    printf("%5s %7s %6s %8s %7s\n", "kbps", "variant", "K", "kHz", "est dB");
    for (int ri = 0; ri < kNumWidthRates; ri++)
        for (int v = 0; v < 2; v++) {
            const int K = variantCarriers(ri, (SignalVariant)v);
            LevelSpec pk; const double est = plannedThresholdDb(ri, (SignalVariant)v, 1, K, &pk); printf("%5d %7s %6d %8.2f %7.2f a=%d kb=%2d", kWidthRates[ri], v ? "weak" : "strong", K, K * 23.4375 / 1000, est, pk.axisBits, pk.kb);
            if (mode == 2) { LevelSpec ls; const double e = plannedThresholdDb(ri, (SignalVariant)v, 1, (int)std::lround((v ? oldW[ri] : oldS[ri]) * 1000 / 23.4375), &ls); printf("   at old %.1f kHz: %.2f (a=%d kb=%d)", v ? oldW[ri] : oldS[ri], e, ls.axisBits, ls.kb); }
            printf("\n");
        }
}

int main() {
    if (const char* e = std::getenv("KAALM_PLAN")) { planDump(std::atoi(e)); return 0; }
    if (std::getenv("KAALM_WIDTHS_ONLY")) { measure(); return 0; }   // the measurement without the table and loopback checks
    table();
    loopback(widthProfileId(1, 2, SignalVariant::Strong), 48000);   // 16 kbit/s, 8 kHz
    loopback(widthProfileId(1, 0, SignalVariant::Strong), 96000);   // 72 kbit/s stereo, 30 kHz
    loopback(widthProfileId(5, 3, SignalVariant::Weak), 192000);    // 5 x 16 kbit/s, ~54 kHz
    loopback(widthProfileId(6, 1, SignalVariant::Weak), 384000);    // 6 x 32 kbit/s, ~109 kHz
    awgnWide(widthProfileId(1, 0, SignalVariant::Weak), 192000);    // 72 kbit/s, 63.4 kHz
    awgnWide(widthProfileId(8, 3, SignalVariant::Weak), 192000);    // 8 x 16 kbit/s, 86.4 kHz (upper edge 86.7 kHz < 0.48 x 192 kHz)
    awgnWide(widthProfileId(6, 1, SignalVariant::Weak), 384000);    // 6 x 32 kbit/s, ~110 kHz
    awgnWide(widthProfileId(8, 1, SignalVariant::Weak), 384000);    // 8 x 32 kbit/s, ~146 kHz
    if (std::getenv("KAALM_WIDTHS")) measure();
    printf(g_fail ? "FAILED (%d)\n" : "ok\n", g_fail);
    return g_fail ? 1 : 0;
}
