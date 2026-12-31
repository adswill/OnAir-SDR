// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GK-2A CDAS, GOES SD, GVAR, MDL and the S-band links rest while there is only noise, and a signal that begins later is received from its start. Simulated only.
#include "dect2/common/stable_random.h"
#include "dect2/sd3/sd3_gen.h"
#include "dect2/sd3/sd3_rx.h"
#include "../common/cpu_time.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <limits>
#include <random>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

constexpr size_t kBlock = 1 << 14;
constexpr double kPi = 3.14159265358979323846;

struct Bench {
    int p, link;
    double rate;
    Sd3Receiver rx;
    struct Noise {   // the same for every Bench, and made once
        std::mt19937 rng{5};
        std::vector<cf32> pool = std::vector<cf32>((size_t)1 << 21);
        Noise() {
            dect2::normal_distribution<float> nd(0.f, 1.f);
            for (auto& v : pool) v = cf32(nd(rng), nd(rng));
        }
    };
    static const Noise& made() { static const Noise n; return n; }
    const std::vector<cf32>& pool = made().pool;
    std::vector<cf32> b;
    std::mt19937 rng = made().rng;
    int64_t at = 0;
    explicit Bench(int profile, int l = 0, double sampleRate = 0) : p(profile), link(l), rate(sampleRate > 0 ? sampleRate : sd3Profile(profile).sampleRate), rx(profile), b(kBlock) {
        rx.setLink(link);
        rx.configure(rate);
    }
    // the noise of the generator at this Es/N0, a dimension
    double sigma(double snr) const { return 0.4 * std::sqrt(rate / sd3LinkAt(p, link).sym / 2 / std::pow(10.0, snr / 10)); }
    // slope: a first-order filter's (0.17: 3 dB from end to end); tone: a steady carrier's amplitude
    void noise(double sec, double sg, double slope = 0, double tone = 0) {
        cf32 y(0, 0);
        for (double done = 0; done < sec * rate; done += (double)kBlock) {
            const cf32* s = &pool[rng() % (pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++, at++) {
                y = (float)slope * y * cf32(0.6f, 0.8f) + (float)sg * s[i];
                b[i] = y;
                if (tone > 0) b[i] += std::polar((float)tone, (float)(2 * kPi * (double)(at % 32) / 32));
            }
            rx.feed(b.data(), kBlock);
        }
    }
    void signal(Sd3Generator& g, double sec) { for (double done = 0; done < sec * rate; done += (double)kBlock) { g.generate(b.data(), kBlock); rx.feed(b.data(), kBlock); } }
    // a generator without noise, and the bench's (its own takes most of the time of a long signal)
    void signalIn(Sd3Generator& g, double sec, double sg) {
        for (double done = 0; done < sec * rate; done += (double)kBlock) {
            g.generate(b.data(), kBlock);
            const cf32* s = &pool[rng() % (pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++) b[i] += (float)sg * s[i];
            rx.feed(b.data(), kBlock);
        }
    }
    Sd3GenConfig gen(double snr, double cfo) const {
        Sd3GenConfig g; g.profile = p; g.link = link; g.rate = rate; g.snrDb = snr; g.cfoHz = cfo; g.clockPpm = 10; g.seed = 3; g.phaseDeg = 50;
        return g;
    }
    Sd3Telemetry now() { rx.flush(); Sd3Telemetry t; rx.telemetry(t, 0); return t; }
};

// the generator's signal with noise before and after it, as one recording
static std::vector<cf32> recording(Bench& r, double before, double snr, double sec, double after) {
    std::vector<cf32> x((size_t)((before + sec + after) * r.rate));
    const float sg = (float)r.sigma(snr);
    for (size_t i = 0; i < x.size(); i++) x[i] = sg * r.pool[i % r.pool.size()];
    Sd3Generator g(r.gen(snr, 30000));
    g.generate(x.data() + (size_t)(before * r.rate), (size_t)(sec * r.rate));
    return x;
}

static void feedAll(Sd3Receiver& rx, const std::vector<cf32>& x, size_t block) {
    for (size_t at = 0; at < x.size(); at += block) rx.feed(x.data() + at, std::min(block, x.size() - at));
}

// the state after a reset: nothing is left of the signal in the modes that rest, the others go on showing it for three seconds
static void afterReset() {
    for (int p : {(int)kSd3Geoscan, (int)kSd3GoesSd}) {
        Bench r(p);
        Sd3Generator g(r.gen(18, 0));
        r.signal(g, p == kSd3Geoscan ? 1.5 : 0.3);
        const int before = r.now().state;
        r.rx.reset();
        r.noise(0.05, 0.01);
        const int after = r.now().state;
        printf("  %-9s state %d, after reset() %d\n", sd3Profile(p).id, before, after);
        CHECK(before == 3 && after == (p == kSd3Geoscan ? 3 : 0), "%s: state %d, after reset() %d", sd3Profile(p).id, before, after);
    }
}

// the size of the caller's blocks makes no difference, also when one block holds a signal, its end and the next one
static void blockSizes() {
    for (int p : {(int)kSd3Cdas, (int)kSd3GoesSd}) {
        Bench r(p);
        const double snr = p == kSd3Cdas ? 10 : 0;
        std::vector<cf32> x = recording(r, 0.2, snr, 0.15, 1.6);
        const std::vector<cf32> y = recording(r, 0.03, snr, 0.1, 0.03);
        x.insert(x.end(), y.begin(), y.end());
        uint64_t frames = 0, used = 0;
        for (size_t block : {(size_t)4096, (size_t)1, (size_t)8000000}) {
            Sd3Receiver rx(p);
            rx.configure(r.rate);
            feedAll(rx, x, block);
            rx.flush();
            Sd3Telemetry t; rx.telemetry(t, 0);
            printf("  %-9s blocks of %zu: %llu frames, %llu samples demodulated\n", sd3Profile(p).id, block, (unsigned long long)t.blocksOk, (unsigned long long)rx.demodulated());
            if (block == 4096) { frames = t.blocksOk; used = rx.demodulated(); CHECK(frames > (p == kSd3Cdas ? 130u : 1200u), "%s: only %llu frames", sd3Profile(p).id, (unsigned long long)frames); }
            CHECK(t.blocksOk == frames && rx.demodulated() == used, "%s: blocks of %zu give another result", sd3Profile(p).id, block);
        }
    }
}

// flush() at the end of a recording: a signal still among the kept samples is received, noise is not demodulated
static void recordingEnds() {
    Bench r(kSd3Cdas);
    uint64_t used = 0;
    const auto run = [&](const std::vector<cf32>& x) {
        Sd3Receiver rx(kSd3Cdas);
        rx.configure(r.rate); feedAll(rx, x, kBlock); rx.flush();
        used = rx.demodulated();
        Sd3Telemetry t; rx.telemetry(t, 0);
        return t;
    };
    const double look = 4 * 32768 / r.rate;
    // shorter than one look, down to less than one transform
    for (double sec : {0.9 * look, 0.2 * look}) {
        std::vector<cf32> x = recording(r, 0, 15, sec, 0);
        const Sd3Telemetry t = run(x);
        printf("  recording of %.1f ms: %llu frames, %.0f %% demodulated\n", 1e3 * sec, (unsigned long long)t.blocksOk, 100 * (double)used / (double)x.size());
        CHECK(used == x.size(), "a recording of %.1f ms was not demodulated", 1e3 * sec);
        CHECK(sec < 0.5 * look || t.blocksOk >= 5, "a recording of %.1f ms: %llu frames", 1e3 * sec, (unsigned long long)t.blocksOk);
    }
    // the signal begins after the last look
    {
        const Sd3Telemetry t = run(recording(r, look + 0.01, 10, 0.035, 0));
        printf("  signal in the last 35 ms: %llu frames\n", (unsigned long long)t.blocksOk);
        CHECK(t.blocksOk >= 15, "a signal in the last 35 ms: %llu frames", (unsigned long long)t.blocksOk);
    }
    // a wake has just ended, less than a look is kept: with a signal in it and without
    for (bool signal : {true, false}) {
        Bench w(kSd3Cdas);
        Sd3Generator g(w.gen(10, 0));
        w.signal(g, 0.1);
        const uint64_t had = w.now().blocksOk;
        uint64_t was = 0;   // noise until the demodulator rests
        for (int i = 0; i < 2000 && w.rx.demodulated() != was; i++) { was = w.rx.demodulated(); w.noise(1e-9, w.sigma(10)); }
        const double sec = 0.6 * look;
        if (signal) { Sd3Generator h(w.gen(15, 0)); w.signal(h, sec); } else w.noise(sec, w.sigma(10));
        const uint64_t more = w.now().blocksOk - had;
        printf("  %.1f ms of %s after a wake: %llu samples demodulated, %llu frames\n", 1e3 * sec, signal ? "signal" : "noise", (unsigned long long)(w.rx.demodulated() - was), (unsigned long long)more);
        CHECK(signal ? more >= 3 : w.rx.demodulated() == was, "%s after a wake: %llu frames", signal ? "signal" : "noise", (unsigned long long)more);
    }
    // in noise flush() changes nothing, however often it is called
    {
        Bench n(kSd3GoesSd);
        for (int i = 0; i < 40; i++) { n.noise(0.03, 0.2); n.now(); }
        CHECK(n.rx.demodulated() == 0, "flush() in noise: %llu samples demodulated", (unsigned long long)n.rx.demodulated());
    }
}

// a NaN or an infinite sample counts as zero: at rest it does not hide a signal, in the loops it does not stay
static void nonFinite() {
    const float bad[] = {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()};
    for (int p : {(int)kSd3Cdas, (int)kSd3GoesSd}) {
        Bench r(p);
        const double snr = p == kSd3Cdas ? 10 : 0;
        const auto frames = [&](const std::vector<cf32>& x) {
            Sd3Receiver rx(p);
            rx.configure(r.rate); feedAll(rx, x, kBlock); rx.flush();
            Sd3Telemetry t; rx.telemetry(t, 0);
            CHECK(std::isfinite(t.levelDb) && std::isfinite(t.cfoHz) && std::isfinite(t.snrDb), "%s: the telemetry is not finite", sd3Profile(p).id);
            return t.blocksOk;
        };
        std::vector<cf32> x = recording(r, 0.12, snr, 0.2, 0.05);
        const uint64_t clean = frames(x);
        std::vector<cf32> rest = x, awake = x;
        for (size_t i = 0; i < (size_t)(0.13 * r.rate); i += 30011) rest[i] = cf32(bad[i % 3], 0);          // in every look before the signal is found
        for (size_t i = (size_t)(0.25 * r.rate); i < x.size(); i += 100003) awake[i] = cf32(0, bad[i % 3]);   // and then in the loops
        const uint64_t a = frames(rest), b = frames(awake);
        printf("  %-9s not finite: %llu frames, at rest %llu, in the loops %llu\n", sd3Profile(p).id, (unsigned long long)clean, (unsigned long long)a, (unsigned long long)b);
        CHECK(clean > 100 && a + a / 50 >= clean, "%s: %llu of %llu frames after samples that are not finite", sd3Profile(p).id, (unsigned long long)a, (unsigned long long)clean);
        CHECK(b + b / 10 >= clean, "%s: %llu of %llu frames with samples that are not finite", sd3Profile(p).id, (unsigned long long)b, (unsigned long long)clean);
    }
    // awake without frames: the looks that keep a weak signal awake have such samples in them
    Bench r(kSd3GoesSd);
    std::vector<cf32> x = recording(r, 0.1, -4.5, 1.6, 0);
    for (size_t i = (size_t)(0.3 * r.rate); i < x.size(); i += 30011) x[i] = cf32(bad[i % 3], bad[i % 2]);
    feedAll(r.rx, x, kBlock);
    const double used = (double)r.rx.demodulated() / (1.6 * r.rate);
    printf("  goessd -4.5 dB, not finite: %.0f %% demodulated\n", 100 * used);
    CHECK(used > 0.95, "weak signal with samples that are not finite: %.0f %% demodulated", 100 * used);
}

// A strong signal whose frames cannot be read for a while (the data are inverted every 0.5 ms) is not taken for a foreign carrier: its first frames count.
// The signal of another satellite is tried and left alone.
static void unframedFirst() {
    Bench r(kSd3Cdas);
    Sd3Generator g(r.gen(99, 30000));
    const float sg = (float)r.sigma(20);
    const auto run = [&](double sec, bool broken) {
        for (double done = 0; done < sec * r.rate; done += (double)kBlock) {
            g.generate(r.b.data(), kBlock);
            const cf32* s = &r.pool[r.rng() % (r.pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++, r.at++) r.b[i] = (broken && (r.at / 4000) % 2 ? -r.b[i] : r.b[i]) + sg * s[i];
            r.rx.feed(r.b.data(), kBlock);
        }
    };
    run(1.5, true);
    const uint64_t before = r.now().blocksOk;
    run(0.5, false);
    const uint64_t got = r.now().blocksOk - before;
    printf("  strong, unreadable for 1.5 s: %llu frames, then %llu in 0.5 s\n", (unsigned long long)before, (unsigned long long)got);
    CHECK(before == 0 && got >= 290, "strong, unreadable for 1.5 s: %llu frames, then %llu in 0.5 s (of 305)", (unsigned long long)before, (unsigned long long)got);

    Bench c(kSd3GoesSd);
    Sd3GenConfig other = c.gen(99, 30000);
    other.profile = 1; other.seed = 91; other.clockPpm = 0; other.phaseDeg = 0;
    Sd3Generator o(other);
    c.signalIn(o, 4, c.sigma(1));
    const double used = (double)c.rx.demodulated() / (4 * c.rate);
    printf("  goessd    a signal of %s: %.0f %% demodulated\n", sd3Profile(1).id, 100 * used);
    CHECK(used > 0.1 && used < 0.65, "goessd: a signal of %s: %.0f %% demodulated", sd3Profile(1).id, 100 * used);   // tried for a second, left alone for two
}

// S-band CCSDS, a link of each modulation and code near its threshold: noise costs a fraction of a signal, also with a steady carrier in it or a slope,
// and a signal after it, 0.2 of its symbol rate off, gives the frames it gives without the noise. Then it fades for longer than a wake lasts.
static void sbandLinks() {
    const struct { const char* id; double snr, sec, part; } links[] = {   // part: of the cost of a signal, measured for one link of each modulation
        {"uvsqsatng_s_dump_5", 2, 0.3, 0.35}, {"aim_dump", 8, 0.3, 0}, {"jason3_link", 9, 0.5, 0}, {"timed_dump", 9, 0.3, 0.35}, {"mats_dump", 11, 0.4, 0.35},
        {"uvsqsatng_s_dump_oqpsk3125", 8, 0.4, 0}, {"cosmos_2558_dump", 11, 0.5, 0.6}, {"xmm_newton_s_link", 5, 1.2, 0}};
    for (const auto& k : links) {
        int at = -1;
        for (int i = 0; i < sd3LinkCount(kSd3Sband); i++) if (std::string(sd3LinkAt(kSd3Sband, i).id) == k.id) at = i;
        CHECK(at >= 0, "no link %s", k.id);
        const Sd3Link& l = sd3LinkAt(kSd3Sband, at);
        const int rails = l.mod == kSd3Qpsk || l.mod == kSd3Oqpsk ? 2 : 1;
        const double frames = k.sec * l.sym * rails / (l.conv ? 2 : 1) / l.frameBits;
        Bench r(kSd3Sband, at);
        const double sg = r.sigma(k.snr);
        r.noise(0.6, sg); r.noise(0.6, sg, 0.17); r.noise(0.6, sg, 0, 0.2);
        const Sd3Telemetry q = r.now();
        const double used = (double)r.rx.demodulated() / (1.8 * r.rate);
        CHECK(used == 0 && q.blocksOk == 0 && q.state == 0, "%s: %.0f %% of the noise demodulated, state %d", k.id, 100 * used, q.state);
        Sd3Generator g(r.gen(99, 0.2 * l.sym));
        r.signalIn(g, k.sec, sg);
        const uint64_t first = r.now().blocksOk;
        r.noise(2.5, sg);
        const uint64_t d = r.rx.demodulated();
        r.noise(0.5, sg);
        CHECK(r.rx.demodulated() == d, "%s: awake 2.5 s after the signal", k.id);
        r.signalIn(g, k.sec, sg);
        const uint64_t again = r.now().blocksOk - first;
        printf("  %-26s after noise %llu, after a gap %llu of %.0f frames\n", k.id, (unsigned long long)first, (unsigned long long)again, frames);
        CHECK((double)first >= frames - std::max(4.0, 0.1 * frames), "%s: %llu frames of %.0f after noise", k.id, (unsigned long long)first, frames);
        CHECK((double)again >= frames - std::max(4.0, 0.1 * frames), "%s: %llu frames of %.0f after a gap", k.id, (unsigned long long)again, frames);
        if (k.part == 0) continue;
        // the loops alone, on a signal that is already found: the same samples with and without them
        std::vector<cf32> x = recording(r, 0, k.snr, 0.4, 0), z(x.size());
        for (size_t i = 0; i < z.size(); i++) z[i] = (float)sg * r.pool[i % r.pool.size()];
        Sd3Receiver on(kSd3Sband), off(kSd3Sband);
        for (Sd3Receiver* v : {&on, &off}) { v->setLink(at); v->configure(r.rate); }
        const auto cost = [](Sd3Receiver& rx, const std::vector<cf32>& w) {   // of one time through, three at least; long enough for a coarse clock
            const double c0 = threadCpuSecs();
            double c = 0;
            int n = 0;
            while (n < 3 || (cpuClockCoarse() && c < 1)) { feedAll(rx, w, kBlock); n++; c = threadCpuSecs() - c0; }
            return c / n;
        };
        const double whole = cost(on, x), part = cost(off, z) / std::max(1e-9, whole);
        printf("  %-26s noise costs %.2f of a signal\n", k.id, part);
        CHECK(part < k.part, "%s: noise costs %.2f of a signal", k.id, part);
    }
}

// The same for blocks of any size, samples that are not finite and a recording that ends 60 ms into the signal, on a link that is decimated (PM)
static void sbandRecordings() {
    int at = 0;
    while (std::string(sd3LinkAt(kSd3Sband, at).id) != "cosmos_2558_dump") at++;
    Bench r(kSd3Sband, at);
    uint64_t used = 0;
    const auto frames = [&](const std::vector<cf32>& x, size_t block) {
        Sd3Receiver rx(kSd3Sband);
        rx.setLink(at); rx.configure(r.rate); feedAll(rx, x, block); rx.flush();
        used = rx.demodulated();
        Sd3Telemetry t; rx.telemetry(t, 0);
        return t.blocksOk;
    };
    std::vector<cf32> x = recording(r, 0.3, 12, 0.4, 0.2);
    const uint64_t want = frames(x, kBlock), samples = used;
    CHECK(want >= 20, "PM recording: %llu frames", (unsigned long long)want);
    for (size_t block : {(size_t)777, (size_t)1000000}) {
        const uint64_t got = frames(x, block);
        CHECK(got == want && used == samples, "PM, blocks of %zu: %llu frames, not %llu", block, (unsigned long long)got, (unsigned long long)want);
    }
    for (size_t i = 5000; i < x.size(); i += 300007) x[i] = cf32(std::numeric_limits<float>::quiet_NaN(), 0);
    const uint64_t holes = frames(x, kBlock);
    const uint64_t last = frames(recording(r, 0.3, 12, 0.06, 0), kBlock);
    printf("  PM recording: %llu frames, with NaN %llu, in the last 60 ms %llu\n", (unsigned long long)want, (unsigned long long)holes, (unsigned long long)last);
    CHECK(holes + 3 >= want, "PM with samples that are not finite: %llu frames of %llu", (unsigned long long)holes, (unsigned long long)want);
    CHECK(last >= 1, "PM signal in the last 60 ms: no frame");
}

static int sbandLink(const char* id) {
    for (int i = 0; i < sd3LinkCount(kSd3Sband); i++) if (std::string(sd3LinkAt(kSd3Sband, i).id) == id) return i;
    CHECK(false, "no link %s", id);
    return 0;
}

// Links whose frames have no check: while they come, a stronger signal that begins next to them does not take the loops away
static void sbandNeighbour() {
    const struct { const char* id; double offset; } links[] = {{"paz_s_tlm", 900000}, {"ops_sat_s_link", 1100000}};
    for (const auto& k : links) {
        const int at = sbandLink(k.id), other = sbandLink("wsf_m_db");
        const Sd3Link& l = sd3LinkAt(kSd3Sband, at);
        Bench r(kSd3Sband, at);
        const float sg = (float)r.sigma(14);
        Sd3Generator g(r.gen(99, 20000));
        Sd3GenConfig c = r.gen(99, k.offset); c.link = other; c.seed = 77;
        Sd3Generator o(c);
        r.signalIn(g, 0.8, sg);
        std::vector<cf32> n(kBlock);
        for (double done = 0; done < 2 * r.rate; done += (double)kBlock) {
            g.generate(r.b.data(), kBlock); o.generate(n.data(), kBlock);
            const cf32* s = &r.pool[r.rng() % (r.pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++) r.b[i] += 1.5f * n[i] + sg * s[i];
            r.rx.feed(r.b.data(), kBlock);
        }
        const double frames = 2.8 * l.sym * (l.mod == kSd3Qpsk ? 2 : 1) / (l.conv ? 2 : 1) / l.frameBits;
        const uint64_t got = r.now().blocksOk;
        printf("  %-26s next to a stronger signal: %llu of %.0f frames\n", k.id, (unsigned long long)got, frames);
        CHECK((double)got > 0.96 * frames, "%s next to a stronger signal: %llu of %.0f frames", k.id, (unsigned long long)got, frames);
    }
}

// Impulses of 20 us every 10 ms, 40 dB above the signal, also while it rests: OQPSK is found by lines in a square, where they weigh most
static void sbandImpulses() {
    for (const char* id : {"swot_tlm", "uvsqsatng_s_dump_oqpsk3125"}) {
        const int at = sbandLink(id);
        const Sd3Link& l = sd3LinkAt(kSd3Sband, at);
        Bench r(kSd3Sband, at);
        const double sec = 0.6, frames = sec * l.sym * 2 / (l.conv ? 2 : 1) / l.frameBits;
        std::vector<cf32> x = recording(r, 0.4, 9, sec, 0);
        const size_t every = (size_t)(0.01 * r.rate), len = (size_t)(20e-6 * r.rate);
        for (size_t i = every / 2, k = 0; i + len <= x.size(); i += every, k++)
            for (size_t j = 0; j < len; j++) x[i + j] += std::polar(40.f, (float)k);
        feedAll(r.rx, x, kBlock);
        const uint64_t got = r.now().blocksOk;
        printf("  %-26s with impulses: %llu of %.0f frames\n", id, (unsigned long long)got, frames);
        CHECK((double)got > 0.9 * frames - 4, "%s with impulses: %llu of %.0f frames", id, (unsigned long long)got, frames);
    }
}

// Two samples a symbol, where the two lines of OQPSK are one: noise does not wake the demodulator, a signal does, whatever its timing. While
// it rests the offset is changed, and another link is chosen and this one again.
static void sbandTwoSamples() {
    const struct { const char* id; double snr; } links[] = {{"prefire_s_dump", 9}, {"starship_tlm", 12}, {"saocom_1ab_tlm_dump", 9}};
    for (const auto& k : links) {
        const int at = sbandLink(k.id);
        const Sd3Link& l = sd3LinkAt(kSd3Sband, at);
        Bench r(kSd3Sband, at, 2 * l.sym);
        const double sg = r.sigma(k.snr), frames = 0.5 * l.sym * 2 / (l.conv ? 2 : 1) / l.frameBits;
        r.noise(3, sg);
        const uint64_t used = r.rx.demodulated();
        CHECK(used == 0, "%s, two samples a symbol: %.0f %% of the noise demodulated", k.id, 100 * (double)used / (3 * r.rate));
        r.rx.setSignalOffset(1000); r.noise(0.1, sg);        // a small step: what is kept is turned
        r.rx.setSignalOffset(0.15 * l.sym); r.noise(0.1, sg);
        r.rx.setLink(sbandLink("aim_dump")); r.noise(0.1, sg);
        r.rx.setLink(at); r.noise(0.03, sg);
        Sd3Generator g(r.gen(99, 0.15 * l.sym + 3000));
        r.signalIn(g, 0.5, sg);
        const uint64_t got = r.now().blocksOk;
        printf("  %-26s two samples a symbol: %llu of %.0f frames after noise\n", k.id, (unsigned long long)got, frames);
        CHECK((double)got >= frames - std::max(4.0, 0.1 * frames), "%s, two samples a symbol: %llu of %.0f frames", k.id, (unsigned long long)got, frames);
    }
}

// A signal and a stronger one of the same modulation next to it: seconds of both, with the first one at this level
struct Two {
    Bench r;
    Sd3Generator g, o;
    double sg;
    std::vector<cf32> n;
    static Sd3GenConfig with(Bench& b, int link, double cfo, unsigned seed) { Sd3GenConfig c = b.gen(99, cfo); c.link = link; c.seed = seed; return c; }
    Two(const char* id, double rate, double snr, double cfo, const char* other, double offset)
        : r(kSd3Sband, sbandLink(id), rate), g(with(r, r.link, cfo, 3)), o(with(r, sbandLink(other), offset, 77)), sg(r.sigma(snr)), n(kBlock) {}
    double fps() const { const Sd3Link& l = sd3LinkAt(kSd3Sband, r.link); return l.sym * (l.mod == kSd3Qpsk || l.mod == kSd3Oqpsk ? 2 : 1) / (l.conv ? 2 : 1) / l.frameBits; }
    void add(std::vector<cf32>& x, double sec, float level, float next, Sd3Generator* from = nullptr) {
        for (double done = 0; done < sec * r.rate; done += (double)kBlock) {
            (from ? from : &g)->generate(r.b.data(), kBlock); o.generate(n.data(), kBlock);
            const cf32* s = &r.pool[r.rng() % (r.pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++) x.push_back(level * r.b[i] + next * n[i] + (float)sg * s[i]);
        }
    }
    uint64_t frames(double sec, float level, float next, Sd3Generator* from = nullptr) {
        const uint64_t was = r.now().blocksOk;
        for (double done = 0; done < sec; done += 0.1) { std::vector<cf32> x; add(x, 0.1, level, next, from); feedAll(r.rx, x, kBlock); }
        return r.now().blocksOk - was;
    }
};

// A signal fades by 30 dB next to a stronger one: it is received again as soon as it is back. The stronger one is there first: it gives no frames
// and the other is tried. Another signal of the link, elsewhere: found too, with the stronger one still there.
static void sbandFades() {
    const struct { const char* id; double rate, snr, cfo; const char* other; double offset, sec; } fades[] = {
        {"paz_s_tlm", 10e6, 14, 20000, "wsf_m_db", 900000, 0.7}, {"ops_sat_s_link", 10e6, 12, -300000, "angels_l_band", 540000, 0.7},
        {"smap_s_link", 10e6, 14, 20000, "wsf_m_db", 700000, 2}, {"cosmos_2558_dump", 4.7e6, 16, 20000, "xmm_newton_s_link", 900000, 2}};
    for (const auto& k : fades) {
        Two t(k.id, k.rate, k.snr, k.cfo, k.other, k.offset);
        t.frames(0.5, 1, 0); t.frames(0.3, 1, 1.5f);
        t.frames(k.sec, 0.0316f, 1.5f);
        const uint64_t got = t.frames(1, 1, 1.5f);
        printf("  %-26s after a fade of %.1f s next to a stronger signal: %llu of %.0f frames in a second\n", k.id, k.sec, (unsigned long long)got, t.fps());
        CHECK((double)got > 0.6 * t.fps(), "%s after a fade: %llu of %.0f frames", k.id, (unsigned long long)got, t.fps());
    }
    Two t("paz_s_tlm", 10e6, 14, 20000, "wsf_m_db", 900000);
    t.frames(1.5, 1, 1.5f);
    const uint64_t first = t.frames(0.5, 1, 1.5f);
    Sd3Generator other(Two::with(t.r, t.r.link, -400000, 55));
    t.frames(2, 1, 1.5f, &other);
    const uint64_t moved = t.frames(0.5, 1, 1.5f, &other);
    printf("  paz_s_tlm, the stronger signal there first: %llu frames in half a second, of another signal %llu\n", (unsigned long long)first, (unsigned long long)moved);
    CHECK((double)first > 0.4 * t.fps() && (double)moved > 0.4 * t.fps(), "paz_s_tlm next to a stronger signal: %llu frames, of another signal %llu", (unsigned long long)first, (unsigned long long)moved);
}

// Blocks of any size on links of each modulation, also through a fade next to a stronger signal; reset() and another sample rate at rest
static void sbandBlocks() {
    const auto run = [](int link, double rate, const std::vector<cf32>& x, size_t block, uint64_t& used) {
        Sd3Receiver rx(kSd3Sband);
        rx.setLink(link); rx.configure(rate); feedAll(rx, x, block); rx.flush();
        used = rx.demodulated();
        Sd3Telemetry t; rx.telemetry(t, 0);
        return t;
    };
    const auto count = [&run](int link, double rate, const std::vector<cf32>& x, size_t block, uint64_t& used) { return run(link, rate, x, block, used).blocksOk; };
    for (const char* id : {"cloudsat_link", "timed_dump", "mats_dump", "paz_s_tlm"}) {
        const int at = sbandLink(id);
        Bench r(kSd3Sband, at);
        std::vector<cf32> x;
        if (std::string(id) == "paz_s_tlm") {   // alone first: with the stronger one there from the start the last digits choose which of the two gets the first turn
            Two t(id, r.rate, 14, 20000, "wsf_m_db", 900000);
            t.add(x, 0.3, 1, 0); t.add(x, 0.1, 1, 1.5f); t.add(x, 0.6, 0.03f, 1.5f); t.add(x, 0.2, 1, 1.5f);
        }
        else x = recording(r, 0.3, 14, 0.3, 0.1);
        uint64_t used = 0, samples = 0;
        const uint64_t want = count(at, r.rate, x, kBlock, samples);
        CHECK(want >= 20, "%s recording: %llu frames", id, (unsigned long long)want);
        for (size_t block : {(size_t)777, (size_t)1000000}) {
            const uint64_t got = count(at, r.rate, x, block, used);
            CHECK(got == want && used == samples, "%s, blocks of %zu: %llu frames, not %llu", id, block, (unsigned long long)got, (unsigned long long)want);
        }
        const bool resets = std::string(id) == "cloudsat_link" || std::string(id) == "mats_dump";   // two of the four are enough for these
        if (resets) for (double rate : {r.rate, 0.8 * r.rate}) {
            Bench q(kSd3Sband, at, rate);
            const double sg = q.sigma(14), f = 0.2;
            q.noise(0.33, sg);
            if (rate == r.rate) q.rx.reset(); else { q.rx.configure(r.rate); q.noise(0.21, sg); q.rx.configure(rate); }
            q.noise(0.21, sg);
            Sd3Generator g(q.gen(99, 30000));
            q.signalIn(g, f, sg);
            const Sd3Link& l = sd3LinkAt(kSd3Sband, at);
            const double full = f * l.sym * (l.mod == kSd3Qpsk || l.mod == kSd3Oqpsk ? 2 : 1) / (l.conv ? 2 : 1) / l.frameBits;
            const uint64_t got = q.now().blocksOk;
            CHECK((double)got >= full - 4, "%s after %s at rest: %llu of %.0f frames", id, rate == r.rate ? "reset()" : "a change of rate", (unsigned long long)got, full);
        }
        printf("  %-26s blocks of any size: %llu frames%s\n", id, (unsigned long long)want, resets ? "; reset() and another rate at rest" : "");
    }
    // too weak for good frames: how often the coded sync is searched for again is not a matter of the blocks
    const int at = sbandLink("swot_tlm");
    Bench r(kSd3Sband, at);
    const std::vector<cf32> x = recording(r, 0, 2.5, 1.2, 0);
    uint64_t used = 0;
    const uint64_t want = run(at, r.rate, x, kBlock, used).asmHits;
    CHECK(want >= 3, "swot_tlm at 2.5 dB: %llu sync words", (unsigned long long)want);
    for (size_t block : {(size_t)777, (size_t)1000000, x.size()}) {
        const uint64_t got = run(at, r.rate, x, block, used).asmHits;
        CHECK(got == want, "swot_tlm at 2.5 dB, blocks of %zu: %llu sync words, not %llu", block, (unsigned long long)got, (unsigned long long)want);
    }
    printf("  %-26s blocks of any size at 2.5 dB: %llu sync words\n", "swot_tlm", (unsigned long long)want);
}

// GVAR and MDL: noise is not demodulated, a signal after it comes from its first frames on, and after a gap it is received again
static void goesLinks() {
    const struct { int p; double snr, sec; uint64_t want; } links[] = {{kSd3Gvar, 0, 1.5, 9}, {kSd3Mdl, 8, 0.5, 48}};   // of 12 and 53 frames
    for (const auto& l : links) {
        const char* id = sd3Profile(l.p).id;
        Bench r(l.p);
        const double sg = r.sigma(l.snr);
        r.noise(3, sg);
        const double used = (double)r.rx.demodulated() / (3 * r.rate);
        const Sd3Telemetry q = r.now();
        CHECK(used < 0.05 && q.state == 0 && q.blocksOk == 0, "%s: %.0f %% of the noise demodulated, %llu frames", id, 100 * used, (unsigned long long)q.blocksOk);
        Sd3Generator g(r.gen(99, 20000));
        r.signalIn(g, l.sec, sg);
        const uint64_t first = r.now().blocksOk, d0 = r.rx.demodulated();
        r.noise(3, sg);
        const double after = (double)(r.rx.demodulated() - d0) / r.rate;
        const uint64_t was = r.now().blocksOk;
        r.signalIn(g, l.sec, sg);
        const uint64_t again = r.now().blocksOk - was;
        printf("  %-9s %.1f %% of the noise demodulated, %llu frames, %.2f s of the gap, %llu frames after it\n", id, 100 * used, (unsigned long long)first, after, (unsigned long long)again);
        CHECK(first >= l.want && again >= l.want, "%s: %llu frames after the noise, %llu after a gap", id, (unsigned long long)first, (unsigned long long)again);
        CHECK(after < 1.5, "%s: %.2f s of noise demodulated after the signal", id, after);
    }
}

// Impulses take so much of the line of MDL that only its clock is seen at first: the loops start at what is left of the line.
// The impulses have a line too, at 0 Hz: a recording now and then starts there. Of these 120, 116 were received, and 101 when the loops start
// at 0 Hz; which ones is a matter of rounding.
static void mdlImpulses() {
    int good = 0;
    constexpr int kRuns = 120;
    printf("  goesmdl with impulses, under 15 frames of 43:");
    for (int k = 1; k <= kRuns; k++) {
        Bench r(kSd3Mdl);
        std::vector<cf32> x((size_t)(0.4 * r.rate));
        Sd3GenConfig c = r.gen(99, 2110);
        c.seed = (unsigned)k; c.phaseDeg = 50 * k;
        Sd3Generator g(c);
        g.generate(x.data(), x.size());
        const float sg = (float)r.sigma(7);
        for (size_t i = 0; i < x.size(); i++) x[i] += sg * r.pool[((size_t)k * 77777 + i) % r.pool.size()];
        const size_t every = (size_t)(0.01 * r.rate), len = (size_t)(200e-6 * r.rate);
        for (size_t i = every / 2, n = 0; i + len <= x.size(); i += every, n++)
            for (size_t j = 0; j < len; j++) x[i + j] += std::polar(40.f, (float)n);
        feedAll(r.rx, x, kBlock);
        const uint64_t got = r.now().blocksOk;
        if (got < 15) printf(" %llu", (unsigned long long)got);
        good += got >= 15;
    }
    printf("\n");
    CHECK(good >= 107, "goesmdl with impulses: %d of %d recordings received", good, kRuns);
}

int main() {
    afterReset();
    goesLinks();
    mdlImpulses();
    sbandFades();
    sbandBlocks();
    sbandNeighbour();
    sbandImpulses();
    sbandTwoSamples();
    sbandRecordings();
    sbandLinks();
    unframedFirst();
    blockSizes();
    recordingEnds();
    nonFinite();
    for (int p : {(int)kSd3Cdas, (int)kSd3GoesSd}) {
        const char* id = sd3Profile(p).id;
        const double weak = p == kSd3Cdas ? 10 : 0;
        const uint64_t want = p == kSd3Cdas ? 114 : 1040;   // of 122 and 1092 in 0.2 s: the loops may take a few frames

        // noise, also with a slope and with a steady carrier, does not reach the demodulator
        const struct { double slope, tone; } kinds[] = {{0, 0}, {0.17, 0}, {0, 0.2}, {0, 0.01}};
        for (auto& k : kinds) {
            Bench n(p);
            n.noise(2, 0.2, k.slope, k.tone);
            const Sd3Telemetry t = n.now();
            const double used = (double)n.rx.demodulated() / (2 * n.rate);
            printf("  %-9s noise, slope %.2f, carrier %.2f: %.1f %% demodulated, state %d\n", id, k.slope, k.tone, 100 * used, t.state);
            CHECK(used < 0.05 && t.state == 0 && t.blocksOk == 0, "%s: %.0f %% of the noise demodulated, %llu frames", id, 100 * used, (unsigned long long)t.blocksOk);
        }

        // a weak signal after noise, on frequency and far off it, comes from its first frame on
        for (double start : {1.05, 3.3}) for (double cfo : {0.0, 890000.0}) {
            Bench r(p);
            r.noise(start, r.sigma(weak));
            Sd3Generator g(r.gen(weak, cfo));
            r.signal(g, 0.2);
            const Sd3Telemetry t = r.now();
            printf("  %-9s %.0f dB %+.0f kHz after %.2f s: %llu frames, offset %.0f Hz\n", id, weak, cfo / 1e3, start, (unsigned long long)t.blocksOk, t.cfoHz);
            CHECK(t.blocksOk >= want, "%s: %llu frames after the noise", id, (unsigned long long)t.blocksOk);
            // the signal ends: rest again after a second; reset() leaves nothing of it, a signal at another offset is found
            const uint64_t d0 = r.rx.demodulated();
            r.noise(3, r.sigma(weak));
            CHECK((double)(r.rx.demodulated() - d0) < 1.2 * r.rate, "%s: still demodulating noise after the signal", id);
            r.rx.reset();
            r.noise(0.3, r.sigma(weak));
            CHECK(r.rx.demodulated() == 0 && r.now().state == 0, "%s: awake after reset()", id);
            Sd3Generator h(r.gen(weak, -300000));
            r.signal(h, 0.2);
            const Sd3Telemetry u = r.now();
            CHECK(u.blocksOk >= want && std::fabs(u.cfoHz + 300000) < 500, "%s: %llu frames after reset(), offset %.0f", id, (unsigned long long)u.blocksOk, u.cfoHz);
        }
    }

    // GOES SD near its threshold gives no frames for seconds, but its carrier line is there: the demodulator keeps running, however the signal
    // begins, and rests once the line is gone. The frames themselves come by chance here, so the samples demodulated are counted.
    for (double lead : {0.0, 2.0}) for (double snr : {-3.5, -4.5}) {
        Bench r(kSd3GoesSd);
        const double sg = r.sigma(snr);
        r.noise(lead, sg);
        Sd3Generator g(r.gen(99, 30000));
        const uint64_t d0 = r.rx.demodulated();
        r.signalIn(g, 3, sg);
        const uint64_t d1 = r.rx.demodulated();
        r.noise(2.5, sg);
        const double used = (double)(d1 - d0) / (3 * r.rate), after = (double)(r.rx.demodulated() - d1) / r.rate;
        printf("  goessd %.1f dB after %.0f s: %.0f %% demodulated, %.2f s of the noise after it, %llu frames\n", snr, lead, 100 * used, after, (unsigned long long)r.now().blocksOk);
        CHECK(used > 0.98, "weak signal at %.1f dB: only %.0f %% demodulated", snr, 100 * used);
        CHECK(after < 1.5, "%.2f s of noise demodulated after the weak signal", after);
    }

    // a signal that gave frames, then fades so far that it gives none: not taken for a foreign one when it is strong again
    {
        Bench r(kSd3GoesSd);
        Sd3Generator g(r.gen(0, 30000)), w(r.gen(99, 30000));
        r.signal(g, 0.5);
        const uint64_t d0 = r.rx.demodulated();
        r.signalIn(w, 3, r.sigma(-5));
        const double used = (double)(r.rx.demodulated() - d0) / (3 * r.rate);
        const uint64_t was = r.now().blocksOk;
        Sd3Generator h(r.gen(0, 30000));
        r.signal(h, 0.2);
        const uint64_t more = r.now().blocksOk - was;
        printf("  goessd faded for 3 s: %.0f %% demodulated, then %llu frames in 0.2 s\n", 100 * used, (unsigned long long)more);
        CHECK(used > 0.98 && more > 800, "after a fade: %.0f %% demodulated, %llu frames", 100 * used, (unsigned long long)more);
    }

    // another signal in the channel: its line wakes the demodulator, but not all the time
    {
        Bench r(kSd3Cdas);
        Sd3GenConfig c; c.profile = kSd3Mdl; c.rate = r.rate; c.snrDb = 15;
        Sd3Generator g(c);
        r.signal(g, 6);
        const double used = (double)r.rx.demodulated() / (6 * r.rate);
        printf("  another signal: %.0f %% demodulated\n", 100 * used);
        CHECK(used > 0.05 && used < 0.6, "another signal: %.0f %% demodulated", 100 * used);
    }

    // a signal that rises 1 dB every 0.1 s out of the noise, from 9 dB below the first frame: found when it is strong enough, not seconds later
    {
        Bench r(kSd3Cdas);
        Sd3Generator g(r.gen(99, 50000));
        std::vector<cf32> s(kBlock);
        const float sg = (float)r.sigma(0);
        double t = 0, first = -1;
        for (; t < 2.6 && first < 0; t += (double)kBlock / r.rate) {
            const float a = (float)std::pow(10.0, t * 10 / 20);
            g.generate(s.data(), kBlock);
            const cf32* n = &r.pool[r.rng() % (r.pool.size() - kBlock)];
            for (size_t i = 0; i < kBlock; i++) r.b[i] = a * s[i] + sg * n[i];
            r.rx.feed(r.b.data(), kBlock);
            Sd3Telemetry q;   // as it is shown, every 0.1 s: flush() would look at every block
            if (r.rx.telemetry(q, 0) && q.blocksOk) first = t;
        }
        printf("  rising signal: the first frame at %.2f s, %.1f dB\n", first, 10 * first);
        CHECK(first > 0 && first < 1.3, "rising signal: first frame at %.2f s", first);
    }
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
