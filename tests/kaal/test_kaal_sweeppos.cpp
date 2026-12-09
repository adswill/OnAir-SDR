// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL sweep start-position ID (modes 1 and 2, docs/KAAL-NEXT.md section 8): a 12-character callsign and a 16-character station name
// round-trip in AWGN at the experiment thresholds + 3 dB (-30.3 dB mode 1, -29.1 dB mode 2, dB per 48 kHz sample, signal power 1) with a carrier
// offset and a clock error, a table of measured bit/s and time to decode; the classic (mode-0) scanner finds no ID in such a signal; and the
// transmitter's mode 0 output is the same as without the mode call.
#include "dect2/kaal/kaal_rx.h"
#include "dect2/kaal/kaal_sweeppos.h"
#include "dect2/kaal/kaal_tx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
using namespace dect2;
using namespace dect2::kaal;
#include "../common/test_util.h"
#include "../common/test_long.h"

typedef std::complex<float> cf;

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull) { for (int i = 0; i < 4; i++) next(); }
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }
};

// seconds of the ID signal with a random start phase, clock error ppm, carrier offset cfo and noise at snrDb
static std::vector<cf> makeSignal(const std::string& text, int mode, double seconds, double snrDb, double cfo, double ppm, uint64_t seed) {
    std::vector<int> syms;
    sweepPosSymbols(text, mode, syms);
    Rng rng(seed);
    const size_t N = (size_t)(seconds * 48000), off = (size_t)(rng.next() % (uint64_t)(syms.size() * kSwL));
    std::vector<cf> x(N);
    const double sd = std::sqrt(std::pow(10.0, -snrDb / 10.0) / 2);
    for (size_t i = 0; i < N; i++) {
        const double t = (double)i * (1.0 + ppm * 1e-6) + (double)off;   // the receiver clock runs ppm fast/slow against the transmitter
        const uint64_t k = (uint64_t)t, per = k / (uint64_t)kSwL;
        const std::complex<double> z = sweepPosSampleAt(syms[(size_t)(per % syms.size())], mode, (int)(k % (uint64_t)kSwL));
        const double ph = 2 * 3.141592653589793 * std::fmod(cfo * (double)i / 48000.0, 1.0);
        std::complex<double> v = z * std::complex<double>(std::cos(ph), std::sin(ph));
        double u1 = std::max(rng.uni(), 1e-300), u2 = rng.uni(), r = std::sqrt(-2 * std::log(u1));
        v += std::complex<double>(sd * r * std::cos(2 * 3.141592653589793 * u2), sd * r * std::sin(2 * 3.141592653589793 * u2));
        x[i] = cf((float)v.real(), (float)v.imag());
    }
    return x;
}

// time (s of signal) at which the text first decodes, stepping the window by one cycle; -1 when not within maxS
static double decodeTime(const std::vector<cf>& x, int mode, const std::string& want, double maxS, double& wall) {
    const double cyc = sweepPosCycle(mode) * kSwL / 48000.0;
    const auto t0 = std::chrono::steady_clock::now();
    for (double t = std::max(2 * cyc, 3.0); t <= maxS + 1e-9; t += cyc) {
        SweepPosResult r;
        if (sweepPosDecode(x.data(), std::min(x.size(), (size_t)(t * 48000)), r) && r.text == want && r.mode == mode) {
            wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            return t;
        }
    }
    wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return -1;
}

int main() {
    const bool full = testLong();
    {   // the symbol layout and the clean round trip
        std::vector<int> s1, s2;
        CHECK(sweepPosSymbols("LY2ABC", 1, s1) && (int)s1.size() == sweepPosCycle(1) && s1[0] == kSwFast2 && s1[1] == kSwFast1 && s1[2] == 100, "mode 1 layout");
        CHECK(sweepPosSymbols("LY2ABC", 2, s2) && (int)s2.size() == sweepPosCycle(2), "mode 2 layout");
        CHECK(!sweepPosSymbols("", 1, s1) && !sweepPosSymbols("12345678901234567", 1, s1) && !sweepPosSymbols("AB#", 2, s2) && !sweepPosSymbols("AB", 0, s2), "unusable text refused");
    }
    printf("%-5s %-18s %7s %6s %7s %9s %8s %8s\n", "mode", "text", "SNR dB", "ppm", "cfo Hz", "bit/s", "decode s", "wall s");
    struct Case { int mode; const char* text; double cfo, ppm; };
    const std::vector<Case> cases = full ? std::vector<Case>{{1, "LY2ABCDEF/QR", 0, 0}, {1, "ONAIR DUBAI 93.9", 100, 50}, {1, "LY2ABCDEF/QR", -100, -50}, {2, "LY2ABCDEF/QR", 0, 0}, {2, "ONAIR DUBAI 93.9", 100, 50}, {2, "LY2ABCDEF/QR", -100, -50}}
                                                       : std::vector<Case>{{1, "LY2ABCDEF/QR", 100, 50}, {2, "ONAIR DUBAI 93.9", -100, -50}};
    for (const Case& c : cases) {
        const double snr = c.mode == 1 ? -30.3 : -29.1;
        const double maxS = c.mode == 1 ? 120 : 90;
        const auto x = makeSignal(c.text, c.mode, maxS, snr, c.cfo, c.ppm, 7 + (uint64_t)c.mode * 13 + (uint64_t)std::strlen(c.text));
        double wall = 0;
        const double t = decodeTime(x, c.mode, c.text, maxS, wall);
        const double bps = sweepPosBits(c.mode) / (kSwL / 48000.0);
        printf("%-5d %-18s %7.1f %6.0f %7.0f %9.2f %8.1f %8.1f\n", c.mode, c.text, snr, c.ppm, c.cfo, bps, t, wall);
        CHECK(t > 0, "mode %d '%s' not decoded within %.0f s at %.1f dB", c.mode, c.text, maxS, snr);
    }
    {   // the scanner reports the ID and the mode of a mode 1 / 2 signal; a classic ID keeps mode 0
        for (int mode = 1; mode <= 2; mode++) {
            const auto x = makeSignal("LY2ABC/P", mode, 60, 0.0, 50, 20, 90 + (uint64_t)mode);
            SweepIdScanner sc;
            sc.setSynchronous(true);
            sc.configure(48000.0);
            SweepIdResult r;
            bool got = false;
            for (size_t i = 0; i < x.size() && !got; i += 4800) { sc.feed(&x[i], std::min<size_t>(4800, x.size() - i)); got |= sc.poll(r); }
            printf("scanner on a mode %d signal: %s mode %d\n", mode, got ? r.callsign.c_str() : "no ID", r.mode);
            CHECK(got && r.callsign == "LY2ABC/P" && r.mode == mode, "scanner did not report the mode %d ID", mode);
        }
        const auto n = makeSignal("LY2ABC/P", 1, 40, -200.0, 0, 0, 5);
        std::vector<cf> noise(n.size());
        Rng rng(77);
        for (cf& v : noise) v = cf((float)(rng.uni() - 0.5), (float)(rng.uni() - 0.5));
        SweepPosResult r;
        CHECK(!sweepPosDecode(noise.data(), noise.size(), r), "an ID from noise");
    }
    {   // transmitter: mode 0 is the classic stream, modes 1 / 2 differ from it
        std::vector<int16_t> pcm(16000 * 3);
        for (size_t i = 0; i < pcm.size(); i++) pcm[i] = (int16_t)(3000 * std::sin(0.05 * (double)i));
        auto gen = [&](int setMode) {
            VoiceTx tx;
            tx.configure(48000.0);
            tx.setBitrate(16);
            if (setMode >= 0) tx.setSweepMode(setMode);
            tx.setSweepCallsign("LY2ABC/P");
            tx.pushAudio(pcm.data(), pcm.size());
            tx.flush();
            std::vector<cf> out(tx.available());
            out.resize(tx.popIq(out.data(), out.size()));
            return out;
        };
        const auto a = gen(-1), b = gen(0), m1 = gen(1), m2 = gen(2);
        CHECK(!a.empty() && a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(cf)) == 0, "mode 0 output differs from the unchanged stream");
        CHECK(m1.size() == a.size() && std::memcmp(a.data(), m1.data(), a.size() * sizeof(cf)) != 0, "mode 1 output equals mode 0");
        CHECK(m2.size() == a.size() && std::memcmp(m1.data(), m2.data(), a.size() * sizeof(cf)) != 0, "mode 2 output equals mode 1");
    }
    return testSummary("kaal_sweeppos");
}
