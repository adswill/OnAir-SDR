// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT tracker and equaliser: cells against the sent ones in every mode and width, loss against the true noise, honest noise values, echoes,
// fading, frequency and clock errors, a fade, the end of the signal, and hits that are some symbols off.
#include "dect2/common/mathconst.h"
#include "dect2/common/stable_random.h"
#include "dect2/drm/drm_fft.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/navdat/navdat_gen.h"
#include "dect2/navdat/navdat_track.h"
#include <algorithm>
#include <cmath>
#include <random>
using namespace dect2;
using namespace dect2::navdat;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

static std::mt19937 rng(7);
static dect2::normal_distribution<float> gauss;
using Iq = std::vector<cf32>;
static double db(double x) { return 10 * std::log10(x); }

struct Sent {
    Mode mode; Width width; Assumptions assume;
    int superFrame = 5;
    std::shared_ptr<const Layout> lay;
    Iq iq;
    double gain = 0;
    Sent(Mode m, Width w, int frames, int qam = 2, double rate = kRate, const Assumptions& a = {}, int super = 5) : mode(m), width(w), assume(a), superFrame(super) {
        GenConfig c;
        c.mis.mode = m; c.mis.width = w; c.mis.qam = qam; c.rate = rate; c.assume = a; c.superFrame = super;
        int bytes = 0;
        NavdatGenerator g(c, [&] { std::vector<uint8_t> p((size_t)bytes); for (auto& b : p) b = (uint8_t)(rng() >> 24); return p; });
        bytes = g.coding().packetBytes;
        lay = makeLayout(m, w, a);
        gain = g.cellGain();
        iq.resize((size_t)frames * kFrameLen);
        if (rate == kRate) for (int f = 0; f < frames; f++) g.frame(&iq[(size_t)f * kFrameLen]);
        else g.generate(iq.data(), iq.size());
    }
    // The cells of a frame as sent (kRate only)
    std::vector<cf32> grid(int f) const {
        const ModeParams& p = modeParams(mode);
        drm::DrmFft fft(p.nu);
        Iq x((size_t)p.nu), out;
        for (int s = 0; s < p.ns; s++) {
            const cf32* q = &iq[(size_t)(f * kFrameLen + s * p.symLen() + p.ng)];
            std::copy(q, q + p.nu, x.begin());
            fft.forward(x.data());
            for (int k = -lay->K; k <= lay->K; k++) out.push_back(x[(size_t)(k < 0 ? k + p.nu : k)] * (float)(1 / (p.nu * gain)));
        }
        return out;
    }
    // Noise for a cell of power 1 at this Es/N0
    double noise(double snr) const { return modeParams(mode).nu * gain * gain / std::pow(10, snr / 10); }
};
static void addNoise(Iq& x, double p) { const float s = (float)std::sqrt(p / 2); for (cf32& v : x) { const float a = gauss(rng), b = gauss(rng); v += cf32(a * s, b * s); } }
static void turn(Iq& x, double hz) { dsp::BlockMixer m; m.set(2 * math::kPi * hz / kRate); m.mix(x.data(), x.size(), x.data()); }
static std::string name(Mode m, Width w) { return std::string(1, modeParams(m).name) + " " + std::to_string(widthKhz(w)) + " kHz"; }
static Hit hitAt(const Sent& s, double start, double hz) { Hit h; h.mode = s.mode; h.width = s.width; h.start = start; h.freqHz = hz; return h; }

struct Run { std::vector<TrackedFrame> f; bool lost = false, locked = false; int64_t missing = 0; double cpu = 0; };
static Run track(const Iq& x, const Hit& h, size_t block = 4800, const Assumptions& a = {}) {
    Tracker t(a);
    Run r;
    t.start(h);
    const double c = threadCpuSecs();
    for (size_t i = 0; i < x.size(); i += block) for (const auto& f : t.push(&x[i], std::min(block, x.size() - i))) r.f.push_back(f);
    r.cpu = threadCpuSecs() - c;
    r.lost = t.lost(); r.locked = t.locked(); r.missing = t.missing();
    return r;
}

// Data cells against the sent ones. weighted: error over the noise it was given (1 = honest)
struct Quality { double error = 0, weighted = 0; size_t cells = 0, bits = 0, wrong = 0, heads = 0, frames = 0; };
static Quality compare(const Run& r, const Sent& s, int first = 0, int offset = 0) {
    Quality q;
    for (const auto& f : r.f) {
        const int n = (int)f.number + offset;
        if (n < first) continue;
        const auto g = s.grid(n);
        const bool head = n % s.superFrame == 0;
        q.frames++;
        if (head != f.head) q.heads++;
        auto one = [&](const std::vector<Cell>& cells, const std::vector<EqCell>& got) {
            CHECK(cells.size() == got.size(), "cells");
            for (size_t i = 0; i < cells.size() && i < got.size(); i++) {
                const cf32 want = g[(size_t)((cells[i].sym - 1) * (2 * s.lay->K + 1) + cells[i].k + s.lay->K)], z = got[i].z;
                const double e = std::norm(z - want);
                q.error += e; q.weighted += e / got[i].noise; q.cells++;
                if (std::norm(want) < 0.05) continue;    // not used
                q.bits += 2; q.wrong += ((z.real() > 0) != (want.real() > 0)) + ((z.imag() > 0) != (want.imag() > 0));
            }
        };
        one(head ? s.lay->data : s.lay->dataStd, f.data);
        if (head) { one(s.lay->mis, f.mis); one(s.lay->tis, f.tis); }
    }
    q.error /= (double)std::max<size_t>(q.cells, 1); q.weighted /= (double)std::max<size_t>(q.cells, 1);
    return q;
}
static double ber(const Quality& q) { return (double)q.wrong / (double)std::max<size_t>(q.bits, 1); }

static void everyMode() {
    for (int m = 0; m < 3; m++) for (int w = 0; w < 4; w++) {
        const Sent s((Mode)m, (Width)w, 42, 2 + 2 * (w % 3));
        const std::string nm = name((Mode)m, (Width)w);
        const Run clean = track(s.iq, hitAt(s, 2, 0.5), 1000);
        const Quality c = compare(clean, s);
        CHECK(clean.f.size() == 41 && !c.heads && db(c.error) < -30, "%s clean: %zu frames, %zu heads wrong, %.1f dB", nm.c_str(), clean.f.size(), c.heads, db(c.error));
        printf("%s: clean %.1f dB;", nm.c_str(), db(c.error));
        for (double snr : {5., 15., 25.}) {
            Iq x = s.iq;
            turn(x, 1.3);
            addNoise(x, s.noise(snr));
            const Run r = track(x, hitAt(s, -3, 0));
            const Quality q = compare(r, s);
            double mer = 0, sn = 0;
            for (const auto& f : r.f) { mer += std::pow(10, -f.merDb / 10); sn += f.snrDb; }
            mer = -db(mer / (double)r.f.size()); sn /= (double)r.f.size();
            const double loss = snr + db(q.error);
            printf(" %g dB: loss %.2f, honest %+.2f, MER %.1f, SNR %.1f;", snr, loss, db(q.weighted), mer, sn);
            CHECK(r.f.size() == 41 && !q.heads, "%s %g dB: %zu frames, %zu heads wrong", nm.c_str(), snr, r.f.size(), q.heads);
            CHECK(loss < (snr == 15 ? 0.5 : 1), "%s %g dB: loss %.2f dB", nm.c_str(), snr, loss);
            CHECK(std::abs(db(q.weighted)) < 1, "%s %g dB: noise off by %.2f dB", nm.c_str(), snr, db(q.weighted));
            CHECK(std::abs(mer + db(q.error)) < 1, "%s %g dB: MER %.1f, true %.1f", nm.c_str(), snr, mer, -db(q.error));
            CHECK(std::abs(r.f.back().freqHz - 1.3) < 0.2, "%s %g dB: %.2f Hz", nm.c_str(), snr, r.f.back().freqHz);
        }
        printf(" %.2f ms CPU per s\n", 1000 * clean.cpu / (42 * 0.4));
    }
}

// A path that fades: complex Gaussian with a Gaussian Doppler spectrum (spread: twice its standard deviation), mean power 1
static Iq fading(size_t n, double spreadHz) {
    constexpr int step = 240;                        // 50 values a second, straight lines between them
    const double sigmaT = kRate / step / (2 * math::kPi * spreadHz / 2) / std::sqrt(2.0);   // of the smoothing filter, in values
    const int half = (int)(4 * sigmaT) + 1;
    std::vector<double> h;
    double e = 0;
    for (int i = -half; i <= half; i++) { h.push_back(std::exp(-0.5 * (i / sigmaT) * (i / sigmaT))); e += h.back() * h.back(); }
    Iq white(n / step + 2 + h.size()), slow(n / step + 2), out(n);
    for (cf32& v : white) { const float a = gauss(rng), b = gauss(rng); v = cf32(a, b); }
    for (size_t i = 0; i < slow.size(); i++) for (size_t j = 0; j < h.size(); j++) slow[i] += white[i + j] * (float)(h[j] / std::sqrt(2 * e));
    for (size_t i = 0; i < n; i++) { const float f = (float)(i % step) / step; out[i] = slow[i / step] * (1 - f) + slow[i / step + 1] * f; }
    return out;
}

static void echoes() {
    struct Case { Mode m; Width w; int delay; } cases[] = {{Mode::A, Width::k10, 12}, {Mode::A, Width::k1, 12}, {Mode::B, Width::k10, 40}, {Mode::B, Width::k3, 40}, {Mode::C, Width::k10, 40}, {Mode::C, Width::k1, 40}};
    const double snr = 15;
    for (const Case& c : cases) {
        // two equal paths that stand still; the ideal is a receiver that knows the channel
        const Sent s(c.m, c.w, 50);
        const double lin = std::pow(10, snr / 10);
        Iq x = s.iq;
        for (size_t i = (size_t)c.delay; i < x.size(); i++) x[i] = (s.iq[i] + s.iq[i - (size_t)c.delay] * cf32(0.f, 1.f)) * (float)std::sqrt(0.5);
        addNoise(x, s.noise(snr));
        double ideal = 0;
        for (const Cell& d : s.lay->data) ideal += 0.5 * std::erfc(std::sqrt(0.5 * lin * (1 + std::cos(2 * math::kPi * d.k * c.delay / modeParams(c.m).nu - math::kPi / 2))));
        ideal /= (double)s.lay->data.size();
        const Quality q = compare(track(x, hitAt(s, 0, 0)), s);
        printf("%s, echo after %d: %.2e (ideal %.2e), honest %+.2f dB;", name(c.m, c.w).c_str(), c.delay, ber(q), ideal, db(q.weighted));
        CHECK(q.frames == 49 && !q.heads, "echo: %zu frames, %zu heads wrong", q.frames, q.heads);
        CHECK(ber(q) < 1.3 * ideal + 1e-3 && std::abs(db(q.weighted)) < 1.5, "echo %s: %.2e, ideal %.2e, honest %+.2f", name(c.m, c.w).c_str(), ber(q), ideal, db(q.weighted));
        if (c.m == Mode::A) { printf("\n"); continue; }
        // two fading ones, 1 Hz; over two minutes
        const Sent l(c.m, c.w, 300);
        const Iq f1 = fading(l.iq.size(), 1), f2 = fading(l.iq.size(), 1);
        Iq y = l.iq;
        for (size_t i = (size_t)c.delay; i < y.size(); i++) y[i] = (l.iq[i] * f1[i] + l.iq[i - (size_t)c.delay] * f2[i]) * (float)std::sqrt(0.5);
        addNoise(y, l.noise(snr));
        const Run r = track(y, hitAt(l, 0, 0));
        const Quality p = compare(r, l);
        double ray = 0;                                  // a receiver that knows these two paths
        size_t cells = 0;
        for (size_t i = 2400; i < y.size(); i += kFrameLen / 2) for (int k = -l.lay->K; k <= l.lay->K; k += 3, cells++) {
            const double a = -2 * math::kPi * k * c.delay / modeParams(c.m).nu;
            ray += 0.5 * std::erfc(std::sqrt(0.25 * lin * std::norm(f1[i] + f2[i] * cf32((float)std::cos(a), (float)std::sin(a)))));
        }
        ray /= (double)cells;
        printf(" fading: %.2e (ideal %.2e), honest %+.2f dB, %zu frames, %zu heads wrong\n", ber(p), ray, db(p.weighted), p.frames, p.heads);
        CHECK(p.frames >= 285 && p.heads <= 12, "fading: %zu frames, %zu heads wrong", p.frames, p.heads);
        CHECK(ber(p) < 1.6 * ray && std::abs(db(p.weighted)) < 2, "fading %s: %.2e, honest %+.2f", name(c.m, c.w).c_str(), ber(p), db(p.weighted));
    }
}

static void frequency() {
    for (int m = 0; m < 3; m++) for (double hz : {100., -100.}) {
        const Sent s((Mode)m, m == 1 ? Width::k1 : Width::k10, 60);
        Iq x = s.iq;
        turn(x, hz);
        // ... and 1 Hz/s from there
        double ph = 0;
        for (size_t i = 0; i < x.size(); i += 12) {
            const cf32 w((float)std::cos(ph), (float)std::sin(ph));
            for (size_t j = i; j < i + 12; j++) x[j] *= w;
            ph += 2 * math::kPi * 12 / kRate * (double)i / kRate;
        }
        addNoise(x, s.noise(20));
        const Run r = track(x, hitAt(s, 0, hz + 2));
        const Quality q = compare(r, s);
        const double want = hz + (59 * kFrameLen - 2400) / kRate;    // the middle of the last one out
        printf("%s, %g Hz and 1 Hz/s: loss %.2f dB, last %.2f Hz (%.2f)\n", name(s.mode, s.width).c_str(), hz, 20 + db(q.error), r.f.empty() ? 0 : r.f.back().freqHz, want);
        CHECK(q.frames == 59 && !q.heads && 20 + db(q.error) < 1, "drift: %zu frames, loss %.2f", q.frames, 20 + db(q.error));
        CHECK(!r.f.empty() && std::abs(r.f.back().freqHz - want) < 0.3, "drift: %.2f Hz", r.f.back().freqHz);
    }
}

static void clockError() {
    for (int i = 0; i < 4; i++) {
        const double ppm = i & 1 ? -30 : 30;
        const Sent s(i < 2 ? Mode::A : Mode::C, i < 2 ? Width::k10 : Width::k1, 300, 2, kRate * (1 + ppm * 1e-6));
        Iq x = s.iq;
        addNoise(x, s.noise(15));
        const Run r = track(x, hitAt(s, 0, 0));
        double err = 0, worst = 0;
        size_t n = 0, heads = 0;
        for (const auto& f : r.f) {
            heads += f.head != (f.number % 5 == 0);
            worst = std::max(worst, std::abs(f.start - (double)f.number * kFrameLen * (1 + ppm * 1e-6) - r.f.back().start + (double)r.f.back().number * kFrameLen * (1 + ppm * 1e-6)));
            if (f.head) for (const auto& c : f.mis) { const float a = std::sqrt(0.5f); err += std::norm(c.z - cf32(std::copysign(a, c.z.real()), std::copysign(a, c.z.imag()))); n++; }
        }
        const double mer = -db(err / (double)std::max<size_t>(n, 1)), got = r.f.empty() ? 0 : r.f.back().clockPpm;
        printf("%s, clock %+g ppm: %zu frames, %.1f ppm at the end, timing within %.2f samples, MER %.1f dB\n", name(s.mode, s.width).c_str(), ppm, r.f.size(), got, worst, mer);
        CHECK(r.f.size() == 299 && !r.missing && !heads && r.f.back().number == 298, "clock: %zu frames, %zu heads wrong", r.f.size(), heads);
        CHECK(std::abs(got - ppm) < 5 && worst < 4 && mer > 14, "clock: %.1f ppm, %.2f samples, MER %.1f", got, worst, mer);
    }
}

static void fadeAndEnd() {
    for (int m = 0; m < 3; m++) for (Width w : {Width::k1, Width::k10}) {
        const Sent s((Mode)m, w, 60);
        const std::string nm = name((Mode)m, w);
        const double n0 = s.noise(15);
        Iq x = s.iq;
        for (size_t i = 20 * kFrameLen + 1000; i < 20 * kFrameLen + 37000; i++) x[i] *= 0.03f;
        turn(x, 5);
        x.resize(x.size() + 40 * kFrameLen);
        addNoise(x, n0);
        const Run r = track(x, hitAt(s, 0, 5));
        size_t before = 0, after = 0;
        for (const auto& f : r.f) { before += f.number < 20; after += f.number >= 28; }
        const Quality q = compare(r, s, 28);
        printf("%s, 3 s fade: %zu and %zu frames around it, loss behind it %.2f dB; end: %s\n", nm.c_str(), before, after, 15 + db(q.error), r.lost ? "lost" : "still running");
        CHECK(before == 20 && after == 32 && !q.heads && 15 + db(q.error) < 0.7, "%s fade: %zu, %zu, loss %.2f", nm.c_str(), before, after, 15 + db(q.error));
        CHECK(r.lost && !r.locked, "%s: end not noticed", nm.c_str());
        Iq cut(x.begin(), x.end() - 20 * kFrameLen);     // 8 s behind the end
        CHECK(!track(cut, hitAt(s, 0, 5)).lost, "%s: lost too early", nm.c_str());
    }
}

// The Detector can be some symbols off where the pilots look the same
static void wrongStart() {
    Assumptions every; every.syncInEveryFrame = true;
    int kinds = 0;
    for (int m = 0; m < 3; m++) for (Width w : {Width::k1, Width::k3, Width::k10}) for (int a = 0; a < 3; a++) {
        const Assumptions as = a == 1 ? every : Assumptions();
        const Sent s((Mode)m, w, 30, 2, kRate, as, a == 2 ? 1 : 5);
        Iq x = s.iq;
        addNoise(x, s.noise(6));
        const ModeParams& p = modeParams((Mode)m);
        for (int off = -(p.ns / p.pilotRows / 2); off <= p.ns / p.pilotRows / 2; off++, kinds++) {
            const double at = 6 * kFrameLen + off * p.pilotRows * p.symLen();
            const Run r = track(x, hitAt(s, at, 0), 4800, as);
            double e = 1e9;
            if (!r.f.empty()) e = std::remainder(r.f[0].start, kFrameLen);
            CHECK(r.locked && std::abs(e) < 3, "%s, %d symbols off, kind %d: start %.1f off", name((Mode)m, w).c_str(), off * p.pilotRows, a, e);
            if (r.f.empty()) continue;
            const Quality q = compare(r, s, 0, (int)std::lround(r.f[0].start / kFrameLen) - (int)r.f[0].number);
            CHECK(q.frames >= 22 && ber(q) < 0.04 && (a == 1 || !q.heads), "%s, %d off, kind %d: %zu frames, %zu heads wrong, %.1e", name((Mode)m, w).c_str(), off * p.pilotRows, a, q.frames, q.heads, ber(q));
        }
    }
    printf("%d wrong starts\n", kinds);
    // nothing there
    Iq x(30 * kFrameLen);
    addNoise(x, 1);
    const Sent s(Mode::B, Width::k5, 1);
    const Run r = track(x, hitAt(s, 0, 0));
    CHECK(r.lost && r.f.empty(), "noise: %zu frames", r.f.size());
}

// Behind the Detector, which reports a signal up to 7 frames late; the block size does not matter
static void withDetector() {
    const Sent s(Mode::B, Width::k10, 40);
    Iq x(3000);
    x.insert(x.end(), s.iq.begin(), s.iq.end());
    turn(x, -37);
    addNoise(x, s.noise(10));
    std::vector<TrackedFrame> first;
    for (size_t block : {97, 4800, 50000}) {
        Detector d;
        Tracker t;
        std::vector<TrackedFrame> all;
        for (size_t i = 0; i < x.size(); i += block) {
            const size_t n = std::min(block, x.size() - i);
            const auto& hits = d.push(&x[i], n);
            if (!t.running() && !hits.empty()) t.start(hits.back());
            const auto& f = t.push(&x[i], n);
            all.insert(all.end(), f.begin(), f.end());
        }
        CHECK(all.size() >= 33 && std::abs(std::remainder(all[0].start - 3000, kFrameLen)) < 2, "behind the Detector: %zu frames", all.size());
        if (block == 97) { first = all; printf("behind the Detector: %zu frames\n", all.size()); continue; }
        if (block > 4800) continue;      // the Detector may report another frame first
        bool same = first.size() == all.size();
        for (size_t i = 0; same && i < all.size(); i++) same = first[i].start == all[i].start && first[i].data[5].z == all[i].data[5].z;
        CHECK(same, "another block size changes the result");
    }
}

int main() {
    everyMode();
    echoes();
    frequency();
    clockError();
    fadeAndEnd();
    wrongStart();
    withDetector();
    printf("%.1f s CPU\n", processCpuSecs());
    return testSummary("navdat_track");
}
