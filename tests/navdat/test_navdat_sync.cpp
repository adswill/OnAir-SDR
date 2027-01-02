// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT front end and detector: every mode and width in noise, off in frequency and in the middle of a frame; two paths; block sizes; input rates;
// and signals that are none: noise, carriers, AM, DRM.
#include "dect2/common/mathconst.h"
#include "dect2/common/stable_random.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/navdat/navdat_gen.h"
#include "dect2/navdat/navdat_sync.h"
#include <algorithm>
#include <cmath>
#include <random>
using namespace dect2;
using namespace dect2::navdat;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

static std::mt19937 rng(5);
static dect2::normal_distribution<float> gauss;
using Iq = std::vector<cf32>;

static Iq signal(Mode m, Width w, int frames, double rate = kRate, int superFrame = 5) {
    GenConfig c;
    c.mis.mode = m; c.mis.width = w; c.superFrame = superFrame; c.rate = rate;
    int bytes = 0;
    NavdatGenerator g(c, [&] { std::vector<uint8_t> p((size_t)bytes); for (auto& b : p) b = (uint8_t)(rng() >> 24); return p; });
    bytes = g.coding().packetBytes;
    Iq x((size_t)(frames * kFrameLen * (rate / kRate)));
    g.generate(x.data(), x.size());
    return x;
}
static double power(const Iq& x) { double p = 0; for (cf32 v : x) p += std::norm(v); return p / (double)x.size(); }
static void addNoise(Iq& x, double p) { const float s = (float)std::sqrt(p / 2); for (cf32& v : x) { const float a = gauss(rng), b = gauss(rng); v += cf32(a * s, b * s); } }
static void turn(Iq& x, double hz, double rate) { dsp::BlockMixer m; m.set(2 * math::kPi * hz / rate); m.mix(x.data(), x.size(), x.data()); }
static bool right(const Hit& h, Mode m, Width w, double start, double hz, int period, double late = 0) {
    const double e = std::remainder(h.start - start, (double)(period * kFrameLen));
    return h.mode == m && h.width == w && e > -4 && e < 4 + late && std::abs(h.freqHz - hz) < 2;
}
static std::vector<Hit> detect(const Iq& x, size_t block = 4800, bool* hint = nullptr, const Assumptions& a = {}) {
    Detector d(a);
    std::vector<Hit> all;
    for (size_t i = 0; i < x.size(); i += block) {
        const auto& h = d.push(&x[i], std::min(block, x.size() - i));
        all.insert(all.end(), h.begin(), h.end());
    }
    if (hint) *hint = d.syncButNoPilots();
    return all;
}

static void inNoise() {
    // dB in the signal's width at which 19 of 20 must be found within 10 s
    static const double snr[3][4] = {{-1, -5, -7.5, -9}, {-1, -5, -7.5, -9}, {1, -5, -6.5, -9}};
    static const double off[5] = {0, 100, -100, 380, -380};
    for (int m = 0; m < 3; m++) for (int w = 0; w < 4; w++) {
        const Iq all = signal((Mode)m, (Width)w, 36);
        const double noise = power(all) * 12 / widthKhz((Width)w) / std::pow(10, snr[m][w] / 10);
        int found = 0, wrong = 0;
        std::vector<double> secs;
        double cpu = 0, heard = 0;
        for (int t = 0; t < 20; t++) {
            const size_t from = rng() % (size_t)(5 * kFrameLen);
            Iq x(all.begin() + (ptrdiff_t)from, all.begin() + (ptrdiff_t)from + 25 * kFrameLen);
            turn(x, off[t % 5], kRate);
            addNoise(x, noise);
            Detector d;
            bool ok = false;
            const double c0 = threadCpuSecs();
            for (size_t i = 0; i < x.size() && !ok; i += kFrameLen) {
                for (const Hit& h : d.push(&x[i], kFrameLen)) if (right(h, (Mode)m, (Width)w, -(double)from, off[t % 5], 5)) ok = true; else wrong++;
                heard += 0.4;
                if (ok) secs.push_back((double)(i + kFrameLen) / kRate);
            }
            cpu += threadCpuSecs() - c0;
            found += ok;
        }
        std::sort(secs.begin(), secs.end());
        printf("mode %c %2d kHz at %5.1f dB: %d of 20, %d wrong, half of them in %.1f s, 18 in %.1f s, %.2f ms CPU per second\n", modeParams((Mode)m).name,
               widthKhz((Width)w), snr[m][w], found, wrong, secs.empty() ? 0 : secs[secs.size() / 2], secs.size() < 18 ? 0 : secs[17], 1e3 * cpu / heard);
        CHECK(found >= 19 && wrong <= 1, "mode %d width %d", m, w);
    }
}

static void clean() {   // every head frame once and nothing else; other lengths of the super-frame; two paths, of the same strength where the signal is wide enough to tell them apart
    for (int m = 0; m < 3; m++) for (int w = 0; w < 4; w++) for (int kind = 0; kind < 4; kind++) {
        const int period = kind == 1 ? 3 : kind == 2 ? 1 : 5, delay = kind == 3 ? (m == 0 ? 18 : 40) : 0;
        const Iq s = signal((Mode)m, (Width)w, 25, kRate, period);
        const double hz = kind == 0 ? 380 : -100;
        const cf32 second = (w == 0 ? 0.5f : 1.f) * cf32(0.6f, 0.8f);
        Iq x(s.size() - 1000);
        for (size_t i = 0; i < x.size(); i++) x[i] = s[i + 1000] + (delay && i + 1000 >= (size_t)delay ? s[i + 1000 - (size_t)delay] * second : cf32(0, 0));
        turn(x, hz, kRate);
        addNoise(x, power(x) * 12 / widthKhz((Width)w) / 30);     // 15 dB
        const auto hits = detect(x);
        int good = 0;
        for (const Hit& h : hits) good += right(h, (Mode)m, (Width)w, -1000, hz, period, delay);
        const int want = (25 - 1) / period;                       // the first head frame is cut; the last frame is not complete
        // with 1 kHz a later symbol of the cut frame may pass for a head
        CHECK(good + (w == 0) >= (int)hits.size() && good <= want + 1 && good >= (kind == 3 ? 1 : want - 1), "mode %d width %d kind %d: %d right of %d, sent %d", m, w, kind, good, (int)hits.size(), want);
    }
}

static void blocks() {
    Iq s = signal(Mode::B, Width::k5, 14, 48000);
    turn(s, 7000, 48000);
    Iq ref;
    std::vector<Hit> refHits;
    for (size_t block : {(size_t)65536, (size_t)1, (size_t)7, (size_t)479, (size_t)480, (size_t)4801}) {
        FrontEnd f;
        f.configure(48000);
        f.setSignalOffset(7000);
        Iq y;
        for (size_t i = 0; i < s.size(); i += block) f.feed(&s[i], std::min(block, s.size() - i), y);
        const auto hits = detect(y, block);
        if (ref.empty()) { ref = y; refHits = hits; CHECK(hits.size() >= 2, "blocks: %d hits", (int)hits.size()); continue; }
        bool same = hits.size() == refHits.size();
        for (size_t i = 0; same && i < hits.size(); i++) same = hits[i].start == refHits[i].start && hits[i].freqHz == refHits[i].freqHz && hits[i].pilotScore == refHits[i].pilotScore;
        CHECK(same && y == ref, "block size %d", (int)block);
    }
}

static void rates() {
    for (double rate : {12000.0, 48000.0, 250000.0, 2.4e6}) {
        const double at = rate > 20000 ? 0.21 * rate : 50;
        Iq s = signal(Mode::A, Width::k10, 9, rate);
        turn(s, at + 30, rate);
        FrontEnd f;
        f.configure(rate);
        f.setSignalOffset(at);
        Iq y;
        Iq first((size_t)rate / 50), none;      // the filter of the resampler is worked out once
        f.feed(first.data(), first.size(), none);
        f.configure(rate);
        const double c0 = threadCpuSecs();
        f.feed(s.data(), s.size(), y);
        const double ms = 1e3 * (threadCpuSecs() - c0) / 3.6;
        CHECK(std::abs((double)y.size() - 9 * kFrameLen) < 200, "rate %g: %d samples", rate, (int)y.size());
        const auto hits = detect(y);
        bool ok = !hits.empty();
        for (const Hit& h : hits) ok = ok && h.mode == Mode::A && h.width == Width::k10 && std::abs(h.freqHz - 30) < 1;
        CHECK(ok, "rate %g: %d hits", rate, (int)hits.size());
        // steady tones: in the middle, at the edge, and where others would fold in
        auto tone = [&](double hz) {
            Iq t((size_t)(rate * 0.3), cf32(1, 0)), o;
            turn(t, hz, rate);
            FrontEnd g;
            g.configure(rate);
            g.feed(t.data(), t.size(), o);
            return 10 * std::log10(power(Iq(o.end() - 1200, o.end())) + 1e-20);
        };
        const double mid = tone(0), edge = tone(5300);
        double fold = -200;
        if (rate > 20000) for (double hz = 8000; hz < rate / 2; hz += std::max(1000.0, rate / 400)) fold = std::max(fold, tone(hz));
        printf("rate %7.0f: %.3f ms CPU per second, %.2f dB at 5.3 kHz, other signals %.0f dB\n", rate, ms, edge - mid, fold - mid);
        CHECK(std::abs(mid) < 0.1 && std::abs(edge - mid) < 1 && fold - mid < -60, "rate %g: filter", rate);
    }
}

static void nothing(const char* name, const Iq& x) {
    const double c0 = threadCpuSecs();
    const auto hits = detect(x);
    printf("%s: %d hits, %.2f ms CPU per second\n", name, (int)hits.size(), 1e3 * (threadCpuSecs() - c0) / ((double)x.size() / kRate));
    CHECK(hits.empty(), "%s: mode %d width %d, %.1f + %.1f nats", name, (int)hits[0].mode, (int)hits[0].width, hits[0].syncScore, hits[0].pilotScore);
}
static void otherSignals() {
    const size_t n = 60 * (size_t)kRate;
    auto carrier = [&](double hz, float a) { Iq x(n, cf32(a, 0)); turn(x, hz, kRate); return x; };
    auto plus = [](Iq a, const Iq& b) { for (size_t i = 0; i < a.size(); i++) a[i] += b[i]; return a; };
    Iq noise(n, cf32(0, 0));
    addNoise(noise, 0.01);
    nothing("noise", noise);
    nothing("carrier", plus(carrier(123.4, 1), noise));
    nothing("carrier without noise", carrier(0, 1));
    nothing("two carriers", plus(plus(carrier(-170, 1), carrier(205, 0.8f)), noise));
    nothing("two carriers a symbol rate apart", plus(plus(carrier(-150, 1), carrier(225, 0.8f)), noise));
    Iq am(n);
    float lp = 0;
    for (size_t i = 0; i < n; i++) { lp += 0.3f * (gauss(rng) - lp); am[i] = cf32(1 + 0.6f * lp * (i / 3000 % 3 ? 1.f : 0.1f), 0); }   // syllables of noise
    turn(am, 40, kRate);
    nothing("AM", plus(am, noise));
    for (int mode = 0; mode < 4; mode++) for (int occ : {0, 3}) {
        if (mode > 1 && occ == 0) continue;
        DrmTxConfig c;
        c.mode = mode; c.occupancy = occ;
        DrmTransmitter t(c, std::make_unique<DrmPatternSource>(1));
        CHECK(t.ok(), "DRM mode %d", mode);
        Iq s, y;
        while (s.size() < 60 * 48000) t.superFrame(s);
        FrontEnd f;
        f.configure(48000);
        f.feed(s.data(), s.size(), y);
        nothing(("DRM mode " + std::string(1, (char)('A' + mode)) + (occ ? ", 10 kHz" : ", 4.5 kHz")).c_str(), y);
    }
}

static void hint() {
    Iq x = signal(Mode::A, Width::k5, 12);
    addNoise(x, power(x) / 30);
    Assumptions other;
    other.pilotsDescending = true;
    bool h = false;
    CHECK(detect(x, 4800, &h, other).empty() && h, "other pilots: no hint");
    CHECK(!detect(x, 4800, &h).empty() && !h, "right pilots: a hint");
    for (int m = 0; m < 3; m++) for (int w = 1; w < 4; w++) {   // (1 kHz has too few pilots for the order to matter)
        Iq y = signal((Mode)m, (Width)w, 12);
        addNoise(y, power(y) / 30);
        CHECK(detect(y, 4800, &h, other).empty() && h, "other pilots, mode %d width %d", m, w);
    }
    Detector d(other);
    d.push(x.data(), x.size());
    CHECK(d.syncButNoPilots(), "hint before reset");
    d.reset();
    CHECK(!d.syncButNoPilots(), "hint after reset");
}

int main() {
    inNoise();
    clean();
    blocks();
    rates();
    otherSignals();
    hint();
    printf("%.1f s CPU\n", processCpuSecs());
    return testSummary("navdat sync");
}
