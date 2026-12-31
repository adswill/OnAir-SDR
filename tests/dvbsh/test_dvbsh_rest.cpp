// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DVB-SH receivers rest without a signal: noise costs a fraction of the processor time a signal does (a ratio inside this program, so that a
// slow machine does not matter), and nothing is lost by it: a weak signal that begins after noise, one beside the centre and one that fades are
// received, whatever the size of the blocks. Simulated signals only.
#include "dect2/common/stable_random.h"
#include "dect2/dvbsh/dvbsh_engine.h"
#include "dect2/dvbsh/dvbsh_tdm.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/source/source.h"
#include "dect2/tv/demo_ts.h"
#include <cmath>
#include <cstdio>
#include <ctime>
#include <limits>
#include <random>

using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct Heard { long good = 0, bad = 0; double first = -1, cpu = 0; uint64_t hash = 1469598103934665603ull; DvbshTelemetry t; };

static Heard hear(const std::vector<cf32>& x, double fs, size_t block = 65536, double from = 0) {
    Heard h; DvbshEngineReceiver rx; rx.configure(fs);
    size_t at = 0;
    rx.setPacketCallback([&](const uint8_t* p, size_t n, double) {
        for (size_t i = 0; i < n; i++) {
            const bool good = p[188 * i] == 0x47 && !(p[188 * i + 1] & 0x80); (good ? h.good : h.bad)++;
            if (good && h.first < 0 && (double)at / fs > from) h.first = (double)at / fs;
            for (int j = 0; j < 188; j++) h.hash = (h.hash ^ p[188 * i + (size_t)j]) * 1099511628211ull;
        }
    });
    const std::clock_t t0 = std::clock();
    while (at < x.size()) { const size_t n = std::min(block, x.size() - at); const cf32* p = &x[at]; at += n; rx.feed(p, n); }
    rx.flush();
    h.cpu = (double)(std::clock() - t0) / CLOCKS_PER_SEC;
    rx.telemetry(h.t, 0);
    return h;
}
static void addNoise(std::vector<cf32>& x, float sigma, unsigned seed) {
    std::mt19937 g(seed); normal_distribution<float> d(0.f, sigma);
    for (cf32& v : x) { const float r = d(g), q = d(g); v += cf32(r, q); }
}
// 5 microseconds of noise `db` dB over the test signal, every `every` seconds
static void addImpulses(std::vector<cf32>& x, double fs, double every, double db) {
    std::mt19937 g(5); normal_distribution<float> d(0.f, (float)(0.22 * std::sqrt(0.5) * std::pow(10.0, db / 20)));
    for (double t = 0.003; t * fs + 5e-6 * fs < (double)x.size(); t += every) for (int i = 0; i < (int)(5e-6 * fs); i++) { const float r = d(g), q = d(g); x[(size_t)(t * fs) + (size_t)i] += cf32(r, q); }
}
// The test signal (5 MHz; form 0 OFDM 2K, 1 TDM QPSK) after `lead` seconds, `snr` dB over the noise of its own bandwidth of 5.7 MHz
static std::vector<cf32> scene(double fs, double lead, double seconds, double snr, double cfo, int form, unsigned seed, double fadeAt = 0, double fade = 0) {
    SynthConfig c; c.snrDb = 100; c.cfoHz = cfo; c.modeOpt[5] = form; c.modeOpt[3] = 1;   // rate 1/5
    auto s = makeDvbshSynth(c, fs);
    std::vector<cf32> y((size_t)(seconds * fs)), x((size_t)(lead * fs), cf32(0, 0));
    s->generate(y.data(), y.size());
    for (size_t i = (size_t)(fadeAt * fs); i < (size_t)((fadeAt + fade) * fs); i++) y[i] = cf32(0, 0);
    x.insert(x.end(), y.begin(), y.end());
    addNoise(x, (float)(0.22 * std::sqrt(std::pow(10.0, -snr / 10) * fs / 5.714e6 / 2)), seed);
    return x;
}

// A TDM signal (QPSK 1/5, 5 MHz, 12 dB) from `skip` seconds into it on
static std::vector<cf32> tdm(double fs, double seconds, double skip, const dvbsh::TiConfig& ti, int guard, int roll, int gold) {
    dvbsh::TdmSignalConfig c; c.p.pat = 0; c.p.bwMhz = 5; c.p.ofdmGuard = guard; c.p.rollIdx = roll; c.p.ti = ti; c.p.goldN = gold; c.sampleRate = fs; c.level = 0.22;
    dvbsh::TdmSignal s(c, demoTsSource(1e6)); std::vector<cf32> x((size_t)((skip + seconds) * fs)); s.generate(x.data(), x.size());
    x.erase(x.begin(), x.begin() + (long)(skip * fs));
    return x;
}

int main() {
    const double fs = 8e6;
    // noise alone, against a signal in the same program
    {
        std::vector<cf32> n((size_t)(2 * fs), cf32(0, 0)); addNoise(n, 0.1f, 3);
        const Heard noise = hear(n, fs), sig = hear(scene(fs, 0, 2, 12, 0, 0, 4), fs);
        std::printf("noise costs %.2f of a signal (%ld packets)\n", noise.cpu / sig.cpu, sig.good);
        CHECK(sig.good > 1000 && sig.bad == 0, "clean signal: %ld good, %ld bad", sig.good, sig.bad);
        CHECK(noise.good + noise.bad == 0 && noise.t.state == 1, "noise: state %d", noise.t.state);
        CHECK(noise.cpu < 0.5 * sig.cpu, "noise costs %.2f of a signal", noise.cpu / sig.cpu);   // 0.16; before the rest 1.5
    }
    // a weak signal after noise, on the centre and 60 kHz beside it, both waveforms
    for (int form = 0; form < 2; form++) for (double cfo : {0.0, 60e3}) {
        const double lead = 0.47, snr = form ? -1.5 : -0.5;
        const Heard h = hear(scene(fs, lead, 1.6, snr, cfo, form, 11), fs, 65536, lead);
        std::printf("%s %+.0f kHz after noise: %ld good, %ld bad, first after %.2f s\n", form ? "TDM" : "OFDM", cfo / 1e3, h.good, h.bad, h.first - lead);
        CHECK(h.good > 600 && h.bad == 0 && h.t.tdm == (form == 1) && h.t.state == 4, "weak signal, form %d at %+.0f Hz: %ld good, %ld bad, state %d", form, cfo, h.good, h.bad, h.t.state);
        CHECK(h.first > 0 && h.first - lead < 0.75, "form %d at %+.0f Hz: first packet after %.2f s", form, cfo, h.first - lead);
    }
    // short impulses far above the signal, one or more in every look: they carry nearly all the power, and the signal is received all the same
    // (before, the receiver rested on it for good); alone they do not wake it
    for (int form = 0; form < 2; form++) {
        const double every = form ? 0.010 : 0.014, db = form ? 50 : 45;
        std::vector<cf32> x = scene(fs, 0, 1.6, 12, 0, form, 41), n((size_t)(1.6 * fs), cf32(0, 0));
        addImpulses(x, fs, every, db); addNoise(n, 0.05f, 42); addImpulses(n, fs, every, db);
        const Heard h = hear(x, fs), q = hear(n, fs);
        std::printf("%s, impulses at %+.0f dB every %.0f ms: %ld good, state %d; alone: state %d\n", form ? "TDM" : "OFDM", db, every * 1e3, h.good, h.t.state, q.t.state);
        CHECK(h.good > 400 && h.t.state == 4 && h.t.tdm == (form == 1), "impulses, form %d: %ld good, state %d", form, h.good, h.t.state);
        CHECK(q.good + q.bad == 0 && q.t.state == 1, "impulses alone, form %d: state %d", form, q.t.state);
    }
    // a fade of one second: received again soon after
    {
        const Heard h = hear(scene(fs, 0, 3.2, 3, 0, 0, 21, 1.0, 1.0), fs, 65536, 2.02);
        std::printf("fade: %ld good, back after %.2f s\n", h.good, h.first - 2);
        CHECK(h.first > 0 && h.first - 2 < 0.8 && h.t.state == 4, "back %.2f s after the fade, state %d", h.first - 2, h.t.state);
    }
    // the same for TDM, short and long, strong and near the threshold: the symbol clock and the slots are kept, so that packets are back once the
    // interleaver (0.15 s here) has mostly signal in it. Before, the clock ran away on the noise and nothing came for two seconds or more
    for (double fade : {0.1, 1.0}) for (double snr : {-1.5, 3.0}) {
        const double end = 0.7 + fade;
        const Heard h = hear(scene(fs, 0, end + 0.6, snr, 20e3, 1, 22, 0.7, fade), fs, 65536, end + 0.02);
        std::printf("TDM, fade of %.1f s at %.1f dB: %ld good, back after %.2f s\n", fade, snr, h.good, h.first - end);
        CHECK(h.first > 0 && h.first - end < 0.3 && h.t.state == 4 && h.t.tdm, "TDM back %.2f s after a fade of %.1f s at %.1f dB, state %d", h.first - end, fade, snr, h.t.state);
    }
    // the carrier first taken for one that is a whole turn between two pilot fields away: found and put right (before, no signalling field was
    // ever read; which noise does this differs between processors)
    {
        const double lead = 0.4885;
        const Heard h = hear(scene(fs, lead, 1.6, -1.5, 0, 1, 16), fs, 65536, lead);
        std::printf("TDM, wrong carrier at first: %ld good, %ld bad, first after %.2f s\n", h.good, h.bad, h.first - lead);
        CHECK(h.good > 600 && h.bad == 0 && h.t.state == 4, "wrong carrier at first: %ld good, %ld bad, state %d", h.good, h.bad, h.t.state);
    }
    // while the slots are held for a long interleaver (5 s here), a signal with its slots in another place is received at once (before, only when
    // the hold was over), and a signal that is gone is shown as locked for no longer than two seconds
    {
        const dvbsh::TiConfig deep{2, 0, 12, 4, 20}, brief{4, 48, 1, 0, 0}; const double end = 0.6;
        std::vector<cf32> a = tdm(fs, end, 0, deep, 3, 1, 0), b = a; const std::vector<cf32> next = tdm(fs, 1.2, 0.1237, brief, 3, 1, 0);   // (0.4 of a slot beside the first)
        a.insert(a.end(), next.begin(), next.end()); b.resize((size_t)(2.9 * fs), cf32(0, 0));
        addNoise(a, 0.04f, 51); addNoise(b, 0.04f, 52);
        const Heard h = hear(a, fs), g = hear(b, fs);
        std::printf("TDM, another one within the hold: %ld good, first after %.2f s; gone: state %d\n", h.good, h.first - end, g.t.state);
        CHECK(h.first >= end && h.first - end < 0.8 && h.t.state == 4, "another signal within the hold: first packet after %.2f s, state %d", h.first - end, h.t.state);
        CHECK(g.t.state == 1 && !g.t.locked && !g.t.dataValid, "a signal gone for 2.3 s: state %d, locked %d", g.t.state, g.t.locked);
    }
    // an input rate at which a single TDM symbol rate is left: slots of another scrambling code do not hold the receiver on TDM for good
    {
        const double rate = 5.06e6, end = 0.4;
        std::vector<cf32> x = tdm(rate, end, 0, {4, 48, 1, 0, 0}, 2, 2, 3); const std::vector<cf32> y = scene(rate, 0, 1.6, 40, 0, 0, 61);
        x.insert(x.end(), y.begin(), y.end()); addNoise(x, 0.04f, 62);
        DvbshEngineReceiver r; r.configure(rate); r.setBandwidth(5);
        long good = 0; r.setPacketCallback([&](const uint8_t* p, size_t n, double) { for (size_t i = 0; i < n; i++) good += !(p[188 * i + 1] & 0x80); });
        bool slots = false; DvbshTelemetry t;
        for (size_t i = 0; i < x.size(); i += 16384) { r.feed(&x[i], std::min<size_t>(16384, x.size() - i)); r.telemetry(t, 0); slots |= t.tdm; }
        std::printf("OFDM after TDM of another code, one symbol rate: %ld good, state %d\n", good, t.state);
        CHECK(slots, "the TDM signal of another code was not looked at");
        CHECK(good > 200 && !t.tdm && t.state == 4, "OFDM after TDM of another code: %ld good, state %d", good, t.state);
    }
    // the size of the blocks does not matter, and samples that are not numbers do no lasting harm
    {
        std::vector<cf32> x = scene(6e6, 0.13, 0.8, 6, 5e3, 0, 31);
        const Heard a = hear(x, 6e6), b = hear(x, 6e6, 1), c = hear(x, 6e6, 1000000);
        CHECK(a.good > 200 && a.good == b.good && a.good == c.good && a.hash == b.hash && a.hash == c.hash, "blocks: %ld %ld %ld packets", a.good, b.good, c.good);
        for (size_t i = 1000; i < x.size(); i += 600000) x[i] = cf32(std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
        const Heard d = hear(x, 6e6);
        CHECK(d.good >= a.good - 16, "with NaN samples %ld of %ld packets", d.good, a.good);
    }
    std::printf(fails ? "dvbsh_rest: %d failures\n" : "dvbsh_rest: all passed\n", fails);
    return fails ? 1 : 0;
}
