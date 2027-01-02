// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// The receiver of WID 0 (wbhf/wbhf_walsh.h) with known timing: the modulator, a channel (noise, paths, fading, carrier, clock), the matched filter at
// the instants the receiver asks for, and the blocks decoded.
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/wbhf/wbhf_gen.h"
#include "dect2/wbhf/wbhf_walsh.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <ctime>
#include <optional>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/test_util.h"

namespace {

constexpr int kOver = 4;   // samples a chip on the channel

struct Channel {
    std::vector<double> delayMs = {0};
    double spreadHz = 0;            // Watterson: every path fades on its own with a Gaussian Doppler spectrum of this width (two standard deviations)
    double snrDb = 20;              // in the bandwidth of the waveform
    double hz = 0, hzPerSec = 0, ppm = 0, late = 0;   // late: chips by which the assumed start is wrong
    double startMs = 0;             // the start is taken at this delay instead of the first path
    double signal = 1;              // 0: noise alone
    double after = 0;               // seconds of noise behind the signal
    bool shortFixed = false;
    std::optional<Intl> told;       // the interleaver length the receiver is told, when it is not the right one
};

struct Result {
    int blocks = 0, badBits = 0, badBlocks = 0;
    double cpu = 0;                 // seconds of the receiver for a second of signal
    double worstHz = 0, ppm = 0, snrDb = 0, fadingHz = 0, spanMs = 0;
    double least = 1e9, end = 1e9, notEnd = -1e9;   // smallest presence during the signal; symbols at the block ends and elsewhere, mean of Unit::end
    double goneAfter = -1;          // seconds from the end of the signal (from the start when there is none)
    bool goneEarly = false;
};

// Gaussian noise through a Gaussian filter, 100 values a second
std::vector<cf32> fading(size_t n, double spread, std::mt19937& rng) {
    std::normal_distribution<float> g(0, std::sqrt(0.5f));
    const double a = 2 * 3.14159265 * spread / 2 / 100;
    const int half = (int)std::ceil(3 / a);
    std::vector<double> h;
    double e = 0;
    for (int i = -half; i <= half; i++) { h.push_back(std::exp(-a * a * i * i)); e += h.back() * h.back(); }
    std::vector<cf32> w(n + h.size()), out(n);
    for (auto& x : w) x = cf32(g(rng), g(rng));
    for (size_t i = 0; i < n; i++) { std::complex<double> s = 0; for (size_t k = 0; k < h.size(); k++) s += h[k] * std::complex<double>(w[i + k]); out[i] = cf32(s / std::sqrt(e)); }
    return out;
}

Result run(const Mode& mode, int blocks, const Channel& ch, uint32_t seed) {
    Result r;
    std::mt19937 rng(seed);
    BlockCodec codec;
    WalshReceiver rx;
    Mode told = mode;
    told.len = ch.told.value_or(mode.len);
    if (!codec.configure(mode) || !rx.configure(told)) { r.badBits = 1 << 30; return r; }
    GenConfig g;
    g.mode = mode; g.superFrames = 1; g.shortFixed = ch.shortFixed; g.eom = false;
    std::vector<uint8_t> msg(codec.inputBytes() * (size_t)blocks);
    for (auto& b : msg) b = (uint8_t)(rng() >> 24);
    const auto sym = symbols(g, msg);
    const int N = rx.groupChips(), groups = blocks * codec.units() * codec.unitSymbols() / N;
    const double rs = codec.bandwidthRow().symbolRate, fs = rs * kOver;
    const int more = (int)std::ceil(ch.after * rs / N);
    const size_t pre = preambleSymbols(g);
    std::vector<cf32> x, y;
    Modulator m;
    m.configure(mode.kHz, fs, 0.0);
    m.process(sym.data(), sym.size(), x);
    m.flush(x);
    x.resize(x.size() + (size_t)((more + 1) * N * kOver) + (size_t)(0.02 * fs) + 400);

    y.assign(x.size(), cf32());
    const float share = (float)std::sqrt(ch.signal / (double)ch.delayMs.size());
    for (double ms : ch.delayMs) {
        const size_t d = (size_t)std::lround(ms * 1e-3 * fs);
        const auto fade = ch.spreadHz > 0 ? fading((size_t)((double)x.size() / fs * 100) + 3, ch.spreadHz, rng) : std::vector<cf32>();
        for (size_t i = d; i < x.size(); i++) {
            cf32 a(share, 0);
            if (!fade.empty()) { const double t = (double)i / fs * 100; const size_t k = (size_t)t; a = (fade[k] + (fade[k + 1] - fade[k]) * (float)(t - (double)k)) * share; }
            y[i] += a * x[i - d];
        }
    }
    std::normal_distribution<float> gauss(0, (float)std::sqrt(0.5 * kOver * 0.8 * std::pow(10, -ch.snrDb / 10)));
    double ph = 0, hz = ch.hz;
    for (auto& v : y) { v = v * cf32((float)std::cos(ph), (float)std::sin(ph)) + cf32(gauss(rng), gauss(rng)); ph = std::remainder(ph + 2 * 3.141592653589793 * hz / fs, 2 * 3.141592653589793); hz += ch.hzPerSec / fs; }

    dsp::StrobeBank bank;
    bank.design(12 * kOver, [](double t) { return std::fabs(t) < 12 * kOver ? dsp::rrc(t / kOver, 0.35) : 0.0; });
    const double stretch = 1 + ch.ppm * 1e-6;
    const int lead = rx.startChips(ch.shortFixed);
    double at = ((double)pre - lead + Modulator::kDelay + ch.late + ch.startMs * 1e-3 * rs) * kOver;
    std::vector<cf32> in((size_t)(2 * std::max(N, lead)));
    const auto sample = [&](int n, double step) {
        for (int i = 0; i < 2 * n; i++) { const int64_t q = (int64_t)std::floor((at + i * 0.5 * step * kOver) * 128 + 0.5); float a, b; bank.at(y.data(), q, a, b); in[(size_t)i] = cf32(a, b); }
        at += n * step * kOver;
    };
    std::vector<float> soft;
    std::vector<uint8_t> got;
    double cpu = 0, ends = 0, others = 0;
    int nEnds = 0, nOthers = 0;
    const auto take = [&] {
        WalshReceiver::Unit u;
        for (;;) {
            const clock_t t0 = clock();
            const bool any = rx.next(u);
            cpu += (double)(clock() - t0);
            if (!any) return;
            if (r.blocks == blocks) continue;
            soft.insert(soft.end(), u.soft.begin(), u.soft.end());
            if (u.last) { ends += u.end; nEnds++; } else { others += u.end; nOthers++; }
            if (!u.last) continue;
            if (soft.size() != codec.codedBits() || u.block != r.blocks || u.len != mode.len) { r.badBits += 1 << 20; r.blocks++; soft.clear(); continue; }
            codec.decode(soft.data(), got);
            soft.clear();
            int bad = 0;
            for (size_t i = 0; i < got.size(); i++) bad += std::popcount((unsigned)(got[i] ^ msg[(size_t)r.blocks * codec.inputBytes() + i]));
            r.blocks++; r.badBits += bad; r.badBlocks += bad > 0;
        }
    };
    sample(lead, stretch);
    rx.start(in.data(), ch.shortFixed);
    for (int f = 0; f < groups + more; f++) {
        sample(N, stretch + rx.tracking().advance / N);
        const clock_t t0 = clock();
        rx.push(in.data());
        cpu += (double)(clock() - t0);
        take();
        const double sec = (double)(f + 1) * N / rs;
        if (f < groups) {
            r.least = std::min(r.least, rx.presence());
            r.goneEarly |= rx.gone();
            if (f > groups / 2) r.worstHz = std::max(r.worstHz, std::fabs(rx.tracking().frequency - ch.hz - ch.hzPerSec * ((double)pre / rs + sec)));
            r.ppm = -rx.tracking().advance / N * 1e6; r.snrDb = rx.tracking().snrDb; r.fadingHz = rx.tracking().fadingHz;
        }
        if (rx.gone() && r.goneAfter < 0) r.goneAfter = ch.signal > 0 ? sec - groups * N / rs : sec;
    }
    rx.finish();
    take();
    if (r.blocks != blocks) r.badBits += 1 << 20;
    if (nEnds) r.end = ends / nEnds;
    if (nOthers) r.notEnd = others / nOthers;
    r.cpu = cpu / CLOCKS_PER_SEC / ((groups + more) * N / rs);
    return r;
}

void print(const char* what, const Mode& m, const Channel& c, const Result& r) {
    printf("%-9s %2d kHz K%d %-5s at %5.1f dB: %4d wrong bits, %d of %d blocks; SNR seen %5.1f, fading %.2f Hz, %.2f Hz off, %5.1f ppm; least presence %.1f; block end %+.0f, elsewhere %+.0f; CPU %.4f\n", what, m.kHz, m.k,
           m.len == Intl::Long ? "long" : "short", c.snrDb, r.badBits, r.badBlocks, r.blocks, r.snrDb, r.fadingHz, r.worstHz, r.ppm, r.least, r.end, r.notEnd, r.cpu);
}

// Noise at the target + 1 dB with a start that is 0.2 chips and 2 Hz wrong.
void noise() {
    int blocks = 0;
    for (const auto& b : bandwidths()) for (int k : {7, 9}) for (Intl len : {Intl::Short, Intl::Long}) {
        const Mode m{b.kHz, 0, len, k};
        Channel c;
        c.snrDb = snrTarget(b.kHz, 0).awgnDb + 1; c.hz = k == 7 ? 2 : -2; c.late = len == Intl::Short ? 0.2 : -0.2;
        const Result r = run(m, len == Intl::Short ? 8 : 1, c, (uint32_t)(b.kHz * 100 + k));
        if (b.kHz == 3 || b.kHz == 24 || b.kHz == 48) print("noise", m, c, r);
        CHECK(r.badBits == 0, "noise: %d kHz K%d: %d wrong bits", b.kHz, k, r.badBits);
        CHECK(std::fabs(r.snrDb - c.snrDb) < 1.5, "noise: %d kHz: SNR %.1f seen as %.1f", b.kHz, c.snrDb, r.snrDb);
        CHECK(!r.goneEarly, "noise: %d kHz: the signal is called gone", b.kHz);
        CHECK(r.end > 10 && r.notEnd < -10, "noise: %d kHz: block ends %+.1f, elsewhere %+.1f", b.kHz, r.end, r.notEnd);
        CHECK(r.cpu < 0.1, "CPU %.3f at %d kHz", r.cpu, b.kHz);
        blocks += r.blocks;
    }
    printf("noise: %d blocks\n", blocks);
}

// Two equal paths that stand still; the start is on the first or on the second; then the same 5 ms apart.
void twoPaths() {
    for (const auto& b : bandwidths()) for (int k : {7, 9}) for (Intl len : {Intl::Short, Intl::Long}) for (double ms : {2.0, 5.0}) {
        if (ms == 5 && len == Intl::Long) continue;
        Channel c;
        c.snrDb = snrTarget(b.kHz, 0).awgnDb + 1; c.delayMs = {0, ms}; c.hz = 1; c.startMs = k == 9 ? ms : 0;
        const Result r = run({b.kHz, 0, len, k}, len == Intl::Short ? 4 : 1, c, (uint32_t)(b.kHz + k));
        CHECK(r.badBits == 0, "two paths %.0f ms: %d kHz K%d: %d wrong bits", ms, b.kHz, k, r.badBits);
    }
}

// Two fading paths, 2 ms and 1 Hz, long interleaver (the one the target is for).
void fadingPaths() {
    for (const auto& b : bandwidths()) for (int k : {7, 9}) {
        const Mode m{b.kHz, 0, Intl::Long, k};
        Channel c;
        c.snrDb = snrTarget(b.kHz, 0).poorDb + 2; c.delayMs = {0, 2}; c.spreadHz = 1; c.hz = 1;
        const Result r = run(m, 2, c, (uint32_t)(7 + k));
        if (b.kHz == 3 || b.kHz == 24 || b.kHz == 48) print("fading", m, c, r);
        CHECK(r.badBits == 0, "fading: %d kHz K%d: %d wrong bits", b.kHz, k, r.badBits);
        CHECK(!r.goneEarly, "fading: %d kHz: the signal is called gone", b.kHz);
    }
}

// Sampling clock 20 ppm off and a carrier that moves by 3.5 Hz a second.
void clockAndCarrier() {
    for (int kHz : {3, 12, 24, 48}) for (Intl len : {Intl::Short, Intl::Long}) {
        const Mode m{kHz, 0, len, 7};
        Channel c;
        c.snrDb = snrTarget(kHz, 0).awgnDb + 1; c.hz = 1; c.hzPerSec = 3.5; c.ppm = len == Intl::Short ? 20 : -20;
        const Result r = run(m, len == Intl::Short ? 20 : 2, c, 3);
        print("clock", m, c, r);
        CHECK(r.badBits == 0, "clock and carrier: %d kHz: %d wrong bits", kHz, r.badBits);
        CHECK(r.worstHz < 1, "carrier: %d kHz: %.2f Hz off", kHz, r.worstHz);
        if (kHz > 12) CHECK(std::fabs(r.ppm - c.ppm) < 8, "clock: %d kHz: %.1f ppm seen", kHz, r.ppm);
    }
}

void gone() {
    for (int kHz : {3, 24, 48}) {
        const Mode m{kHz, 0, Intl::Short, 7};
        for (uint32_t seed = 1; seed <= 3; seed++) {
            Channel c;
            c.signal = 0; c.snrDb = 0;
            const Result none = run(m, 8, c, seed);
            c.signal = 1; c.snrDb = seed == 1 ? 20 : -5; c.after = 4;
            const Result cut = run(m, 4, c, seed);
            printf("gone, %2d kHz: noise alone after %.2f s; %.0f dB signal %.2f s after its end\n", kHz, none.goneAfter, c.snrDb, cut.goneAfter);
            CHECK(none.goneAfter > 0 && none.goneAfter < 2.5, "gone: noise alone at %d kHz: %.2f s", kHz, none.goneAfter);
            CHECK(!cut.goneEarly && cut.goneAfter > 0 && cut.goneAfter < 2.5, "gone: after the signal at %d kHz: %.2f s", kHz, cut.goneAfter);
            CHECK(cut.badBits == 0, "gone: %d kHz: %d wrong bits", kHz, cut.badBits);
        }
    }
}

// The short fixed section, and an interleaver length that was misread: the alternate sequences show where the blocks end.
void starts() {
    for (int kHz : {3, 24, 48}) {
        Channel c;
        c.snrDb = -4; c.shortFixed = true; c.hz = 1.5;
        Result r = run({kHz, 0, Intl::Short, 7}, 6, c, 5);
        CHECK(r.badBits == 0, "short preamble: %d kHz: %d wrong bits", kHz, r.badBits);
        c.shortFixed = false; c.snrDb = 0;
        for (Intl is : {Intl::Short, Intl::Medium, Intl::Long}) for (Intl told : {Intl::Short, Intl::Medium, Intl::Long}) {
            c.told = told;
            r = run({kHz, 0, is, 7}, 2, c, 5);
            CHECK(r.badBits == 0, "interleaver %d told as %d: %d kHz: %d wrong bits", (int)is, (int)told, kHz, r.badBits);
        }
    }
}

// The smallest margin over the target, in whole dB, without a wrong bit.
void needed() {
    for (int kHz : {3, 24, 48}) for (bool fade : {false, true}) {
        const SnrTarget t = snrTarget(kHz, 0);
        Channel c;
        if (fade) { c.delayMs = {0, 2}; c.spreadHz = 1; }
        int margin = 2;
        for (; margin > -9; margin--) {
            c.snrDb = (fade ? t.poorDb : t.awgnDb) + margin - 1;
            if (run({kHz, 0, Intl::Long, 7}, 2, c, 11).badBits) break;
        }
        printf("needed at %2d kHz, %s: target %+d dB\n", kHz, fade ? "2 ms 1 Hz" : "noise", margin);
        CHECK(margin <= 1, "needed: %d kHz: target %+d dB", kHz, margin);
    }
}

}   // namespace

int main() {
    noise();
    twoPaths();
    fadingPaths();
    clockAndCarrier();
    gone();
    starts();
    needed();
    return testSummary("wbhf_walsh");
}
