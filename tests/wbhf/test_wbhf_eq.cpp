// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The equaliser of wideband HF data (wbhf/wbhf_eq.h) with known timing: the modulator, a channel (noise, paths, fading, carrier, clock), the matched
// filter at the instants the equaliser asks for, and the blocks decoded. Without arguments the test; "needed" prints the SNR each mode needs.
#include "dect2/dsp/rrc.h"
#include "dect2/wbhf/wbhf_eq.h"
#include "dect2/wbhf/wbhf_gen.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstring>
#include <ctime>
#include <random>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/test_util.h"

namespace {

constexpr int kOver = 4;   // samples a symbol on the channel

struct Channel {
    std::vector<double> delayMs = {0};
    double spreadHz = 0;            // Watterson: every path fades on its own with a Gaussian Doppler spectrum of this width (two standard deviations)
    double snrDb = 20;              // in the bandwidth of the waveform
    double hz = 0, hzPerSec = 0, ppm = 0, late = 0;   // late: symbols by which the assumed start is wrong
    int emptyFrame = -1;            // this data frame holds noise only
    bool follow = true;             // the sampling follows Tracking::advance
};

struct Result {
    int blocks = 0, badBits = 0, badBlocks = 0;
    double cpu = 0;                 // seconds of the equaliser for a second of signal
    double wrong = 0, expected = 0; // soft bits with the wrong sign, and how many their sizes promise
    double emptySoft = 0, worstHz = 0, ppm = 0, snrDb = 0;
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
    Equalizer eq;
    if (!codec.configure(mode) || !eq.configure(mode)) { r.badBits = 1 << 30; return r; }
    GenConfig g;
    g.mode = mode; g.superFrames = 1; g.shortFixed = true; g.eom = false;
    std::vector<uint8_t> msg(codec.inputBytes() * (size_t)blocks);
    for (auto& b : msg) b = (uint8_t)(rng() >> 24);
    auto sym = symbols(g, msg);
    const int U = eq.dataSymbols(), K = eq.probeSymbols(), F = U + K, frames = blocks * codec.units();
    const size_t pre = preambleSymbols(g);
    if (ch.emptyFrame >= 0) std::fill_n(sym.begin() + (std::ptrdiff_t)(pre + (size_t)(K + ch.emptyFrame * F)), U, cf32());
    const double rs = codec.bandwidthRow().symbolRate, fs = rs * kOver;
    std::vector<cf32> x, y;
    Modulator m;
    m.configure(mode.kHz, fs, 0.0);
    m.process(sym.data(), sym.size(), x);
    m.flush(x);
    x.resize(x.size() + (size_t)(0.02 * fs) + 400);

    y.assign(x.size(), cf32());
    const float share = (float)std::sqrt(1.0 / (double)ch.delayMs.size());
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
    // symbol s as the receiver's clock counts it
    double at = ((double)pre + Modulator::kDelay + ch.late) * kOver;
    const double stretch = 1 + ch.ppm * 1e-6;
    std::vector<cf32> in((size_t)(2 * F));
    const auto sample = [&](int n, double step) {
        for (int i = 0; i < 2 * n; i++) { const int64_t q = (int64_t)std::floor((at + i * 0.5 * step * kOver) * 128 + 0.5); float a, b; bank.at(y.data(), q, a, b); in[(size_t)i] = cf32(a, b); }
        at += n * step * kOver;
    };
    std::vector<uint8_t> coded, sent, got;
    for (int b = 0; b < blocks; b++) { codec.encodeBits(&msg[(size_t)b * codec.inputBytes()], coded); sent.insert(sent.end(), coded.begin(), coded.end()); }
    std::vector<float> soft(codec.codedBits());
    const int period = interleaver(mode.kHz, mode.wid, Intl::Long)->frames;
    int given = 0;
    double cpu = 0;
    const auto take = [&] {
        Equalizer::Frame f;
        for (;;) {
            const clock_t t0 = clock();
            const bool more = eq.next(f);
            cpu += (double)(clock() - t0);
            if (!more) return;
            const int unit = given % codec.units(), bits = codec.unitBits() / U;
            float* s = &soft[(size_t)(unit * codec.unitBits())];
            for (size_t p = 0; p < f.noise.size(); p++) { const int first = (int)p * f.piece; codec.demap(&f.symbols[(size_t)first], first, std::min(f.piece, U - first), f.noise[p], s + first * bits); }
            if (given == ch.emptyFrame) { for (int i = 0; i < codec.unitBits(); i++) r.emptySoft += std::min(std::fabs(s[i]), 50.f) / codec.unitBits(); }
            else for (int i = 0; i < codec.unitBits(); i++) { r.wrong += (s[i] > 0) != (sent[(size_t)(given * codec.unitBits() + i)] != 0); r.expected += 1 / (1 + std::exp(std::min(std::fabs(s[i]), 60.f))); }
            given++;
            if (unit == codec.units() - 1) {
                codec.decode(soft.data(), got);
                int bad = 0;
                for (size_t i = 0; i < got.size(); i++) bad += std::popcount((unsigned)(got[i] ^ msg[(size_t)r.blocks * codec.inputBytes() + i]));
                r.blocks++; r.badBits += bad; r.badBlocks += bad > 0;
            }
        }
    };
    sample(K, stretch);
    eq.start(in.data());
    for (int f = 0; f < frames; f++) {
        sample(F, stretch + (ch.follow ? eq.tracking().advance / F : 0));
        const clock_t t0 = clock();
        eq.push(in.data(), f % period == period - 2);
        cpu += (double)(clock() - t0);
        take();
        if (f > frames / 2) r.worstHz = std::max(r.worstHz, std::fabs(eq.tracking().frequency - ch.hz - ch.hzPerSec * (double)(pre + (size_t)(K + (f + 1) * F)) / rs));
    }
    eq.finish();
    take();
    if (given != frames) r.badBits += 1 << 20;
    r.cpu = cpu / CLOCKS_PER_SEC / (frames * F / rs);
    r.ppm = -eq.tracking().advance / F * 1e6;
    r.snrDb = eq.tracking().snrDb;
    return r;
}

void print(const char* what, const Mode& m, const Channel& c, const Result& r) {
    printf("%-9s %2d kHz WID %2d at %5.1f dB (target %+5.1f): %4d wrong bits, %d of %d blocks; soft bits wrong %.4f expected %.4f; SNR seen %5.1f; CPU %.3f\n", what, m.kHz, m.wid, c.snrDb,
           c.snrDb - snrTarget(m.kHz, m.wid).awgnDb, r.badBits, r.badBlocks, r.blocks, r.wrong, r.expected, r.snrDb, r.cpu);
}

int blocksFor(const Mode& m, double seconds) {
    const auto* w = waveform(m.kHz, m.wid);
    const auto* il = interleaver(m.kHz, m.wid, m.len);
    return std::max(1, (int)std::ceil(seconds * m.kHz * 800 / (il->frames * (w->u + w->k))));
}

const int kWids[] = {1, 6, 7, 8, 9, 10, 12, 13};
bool exists(const Mode& m) { return waveform(m.kHz, m.wid) && interleaver(m.kHz, m.wid, m.len); }

// Noise at the target + 1 dB with a start that is 0.2 symbols and 2 Hz wrong: no wrong bit, and soft bits as good as they say.
void noise() {
    double wrong = 0, expected = 0;
    int blocks = 0;
    for (const auto& b : bandwidths()) for (int wid : kWids) {
        const Mode m{b.kHz, wid, Intl::Short, wid % 2 ? 7 : 9};
        if (!exists(m)) continue;
        Channel c;
        c.snrDb = snrTarget(b.kHz, wid).awgnDb + 1; c.hz = 2; c.late = wid % 2 ? 0.2 : -0.2;
        const Result r = run(m, blocksFor(m, 2.5), c, (uint32_t)(b.kHz * 100 + wid));
        if (b.kHz == 3 || b.kHz == 24 || b.kHz == 48) print("noise", m, c, r);
        CHECK(r.badBits == 0, "noise: %d kHz WID %d: %d wrong bits", b.kHz, wid, r.badBits);
        CHECK(std::fabs(r.snrDb - c.snrDb) < 1, "noise: %d kHz WID %d: SNR %.1f seen as %.1f", b.kHz, wid, c.snrDb, r.snrDb);
        wrong += r.wrong; expected += r.expected; blocks += r.blocks;
    }
    printf("noise: %d blocks, soft bits wrong %.0f, expected %.0f\n", blocks, wrong, expected);
    CHECK(std::fabs(wrong / expected - 1) < 0.1, "noise: %.0f soft bits wrong, %.0f expected", wrong, expected);
}

// Two equal paths that stand still: the notches are as deep as they can be.
void twoPaths() {
    for (const auto& b : bandwidths()) for (int wid : kWids) {
        const Mode m{b.kHz, wid, Intl::Short, 7};
        if (!exists(m)) continue;
        Channel c;
        c.snrDb = snrTarget(b.kHz, wid).awgnDb + 7;
        c.delayMs = {0, b.kHz >= 42 && wid == 12 ? 1.5 : 2.0};   // 2.4 ms is all that the short probe of WID 12 sees there
        const Result r = run(m, blocksFor(m, 1.5), c, (uint32_t)(b.kHz + wid));
        CHECK(r.badBits == 0, "two paths: %d kHz WID %d: %d wrong bits", b.kHz, wid, r.badBits);
    }
}

// Two fading paths, 2 ms and 1 Hz, long interleaver.
void fadingPaths() {
    for (int kHz : {3, 12, 24, 48}) for (int wid : {1, 6, 8, 10}) {
        const Mode m{kHz, wid, Intl::Long, 7};
        Channel c;
        c.snrDb = snrTarget(kHz, wid).poorDb + 2; c.delayMs = {0, 2}; c.spreadHz = 1;
        const Result r = run(m, 2, c, 7);
        print("fading", m, c, r);
        CHECK(r.badBits == 0, "fading: %d kHz WID %d: %d wrong bits", kHz, wid, r.badBits);
        // above one: a wrong decision fed back spoils its neighbours, which their noise cannot know
        CHECK(r.wrong < 1.6 * r.expected + 40, "fading: %d kHz WID %d: %.0f soft bits wrong, %.0f expected", kHz, wid, r.wrong, r.expected);
        CHECK(r.cpu < 0.3, "CPU %.3f at %d kHz", r.cpu, kHz);
    }
}

// Sampling clock 20 ppm off and a carrier that moves by 3.5 Hz a second, 3 Hz off at the preamble.
void clockAndCarrier() {
    for (int kHz : {3, 24, 48}) for (int wid : {1, 7, 10, 12}) {
        const Mode m{kHz, wid, Intl::Short, 7};
        Channel c;
        c.snrDb = snrTarget(kHz, wid).awgnDb + 1.5; c.hz = 2.5; c.hzPerSec = 3.5; c.ppm = 20;
        const Result r = run(m, blocksFor(m, 6), c, 3);
        CHECK(r.badBits == 0, "clock and carrier: %d kHz WID %d: %d wrong bits", kHz, wid, r.badBits);
        CHECK(r.worstHz < 0.5, "carrier: %d kHz WID %d: %.2f Hz off", kHz, wid, r.worstHz);
        if (kHz > 3) CHECK(std::fabs(r.ppm - 20) < 6, "clock: %d kHz WID %d: %.1f ppm seen", kHz, wid, r.ppm);
    }
}

// A data frame with noise only inside a good signal: soft bits near zero, and the frames around it unharmed.
void emptyFrame() {
    for (int wid : {6, 8, 10}) {
        const Mode m{12, wid, Intl::Short, 7};
        Channel c;
        c.snrDb = snrTarget(12, wid).awgnDb + 8; c.emptyFrame = 21;
        const Result r = run(m, 10, c, 5);
        printf("empty frame, WID %d: mean size of a soft bit %.2f; %.0f wrong in the other frames\n", wid, r.emptySoft, r.wrong);
        CHECK(r.emptySoft < 2, "empty frame, WID %d: soft bits of %.2f", wid, r.emptySoft);
        CHECK(r.badBlocks <= 1, "empty frame, WID %d: %d blocks lost", wid, r.badBlocks);
    }
}

// The smallest margin over the target, in steps of half a dB, without a wrong bit.
void needed() {
    for (int kHz : {3, 48}) for (int wid : {1, 6, 7, 8, 9, 10, 12}) for (bool fade : {false, true}) {
        const Mode m{kHz, wid, Intl::Long, 7};
        const SnrTarget t = snrTarget(kHz, wid);
        if (fade && std::isnan(t.poorDb)) continue;
        Channel c;
        if (fade) { c.delayMs = {0, 2}; c.spreadHz = 1; }
        double margin = 3;
        for (; margin > -6; margin -= 0.5) {
            c.snrDb = (fade ? t.poorDb : t.awgnDb) + margin - 0.5;
            if (run(m, 2, c, 11).badBits) break;
        }
        printf("%2d kHz WID %2d %s: target %+.1f dB\n", kHz, wid, fade ? "2 ms 1 Hz" : "noise    ", margin);
    }
}

}   // namespace

int main(int argc, char** argv) {
    if (argc > 1 && !strcmp(argv[1], "needed")) { needed(); return 0; }
    noise();
    twoPaths();
    fadingPaths();
    clockAndCarrier();
    emptyFrame();
    return testSummary("wbhf_eq");
}
