// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KV1 speech coder: pitch accuracy and spectral envelope distortion on synthetic vowels, a mixed voiced / noise signal,
// stability over 60 s of noise and music-like input, frame loss, bit errors, and speed.
#include "dect2/kaalm/kv1.h"
#include "dect2/kaalm/kv1_dsp.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2::kaalm;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)
static const double kPi = 3.14159265358979323846;
static unsigned rs = 777;
static double urand() { rs = rs * 1664525u + 1013904223u; return (double)(rs >> 8) / 16777216.0 - 0.5; }
static double gauss() { return (urand() + urand() + urand() + urand()) * std::sqrt(3.0); }

struct Res { double a1, a2, y1 = 0, y2 = 0; };
static Res res(double f, double bw) { const double r = std::exp(-kPi * bw / 8000.0); Res q; q.a1 = 2 * r * std::cos(2 * kPi * f / 8000.0); q.a2 = -r * r; return q; }
// a vowel: pulse train (f0 from f0a to f0b) through four formant resonators; voicedMask < 1 mixes in noise
static std::vector<int16_t> vowel(const double F[4], double f0a, double f0b, int n, double amp, double noiseMix) {
    Res q[4] = {res(F[0], 80), res(F[1], 110), res(F[2], 160), res(F[3], 250)};
    std::vector<int16_t> o((size_t)n);
    double ph = 0, lp = 0;
    for (int i = 0; i < n; i++) {
        const double f0 = f0a + (f0b - f0a) * i / n;
        ph += f0 / 8000.0;
        double e = 0;
        if (ph >= 1) { ph -= 1; e = 8.0; }
        e = (1 - noiseMix) * e + noiseMix * gauss();
        lp = e + 0.9 * lp;
        double y = lp;
        for (auto& r : q) { const double v = y + r.a1 * r.y1 + r.a2 * r.y2; r.y2 = r.y1; r.y1 = v; y = v; }
        o[(size_t)i] = (int16_t)std::max(-30000.0, std::min(30000.0, y * amp));
    }
    return o;
}
static const double kA[4] = {700, 1200, 2600, 3300};
static void normalise(std::vector<int16_t>& v, double rms) {
    double e = 0; for (auto s : v) e += (double)s * s;
    const double g = rms / std::sqrt(e / v.size() + 1e-9);
    for (auto& s : v) s = (int16_t)std::max(-32000.0, std::min(32000.0, s * g));
}
static double pitchOf(const int16_t* x, int n) {   // normalised autocorrelation, lags 20..160
    double best = -1; int bl = 20;
    std::vector<double> r(170, 0.0);
    for (int l = 20; l <= 160; l++) {
        double num = 0, a = 0, b = 0;
        for (int i = l; i < n; i++) { num += (double)x[i] * x[i - l]; a += (double)x[i] * x[i]; b += (double)x[i - l] * x[i - l]; }
        r[(size_t)l] = num / std::sqrt(a * b + 1e-9);
        if (r[(size_t)l] > best) { best = r[(size_t)l]; bl = l; }
    }
    for (int d = 3; d >= 2; d--) { const int c = (int)std::lround((double)bl / d); if (c >= 20 && r[(size_t)c] > 0.9 * best) { bl = c; break; } }
    return 8000.0 / bl;
}
// envelope (dB) of a LPC fit at 40 frequencies 200..3800 Hz
static void envelope(const int16_t* x, double* env) {
    float f[256], a[kv1::kOrder + 1];
    for (int i = 0; i < 256; i++) f[i] = x[i];
    kv1::lpcFromFrame(f, 256, a);
    for (int k = 0; k < 40; k++) {
        const double w = 2 * kPi * (200.0 + 90.0 * k) / 8000.0;
        double re = 0, im = 0;
        for (int j = 0; j <= kv1::kOrder; j++) { re += a[j] * std::cos(j * w); im -= a[j] * std::sin(j * w); }
        env[k] = -10.0 * std::log10(re * re + im * im);
    }
}

struct Result { std::vector<int16_t> dec; };
static std::vector<int16_t> codec(Kv1Rate r, const std::vector<int16_t>& in, double lossP = 0, double berP = 0) {
    Kv1Encoder e(r); Kv1Decoder d(r);
    const int nb = kv1FrameBytes(r);
    std::vector<int16_t> out(in.size());
    std::vector<uint8_t> b((size_t)nb);
    for (size_t p = 0; p + 320 <= in.size(); p += 320) {
        e.encode(&in[p], b.data());
        for (int i = 0; i < nb * 8; i++) if (berP > 0 && urand() + 0.5 < berP) b[(size_t)(i >> 3)] ^= (uint8_t)(0x80u >> (i & 7));
        const bool lost = lossP > 0 && urand() + 0.5 < lossP;
        d.decode(lost ? nullptr : b.data(), &out[p]);
    }
    return out;
}

int main() {
    const struct { Kv1Rate r; const char* name; double lsdMax, pitchMax; } rates[3] = {{Kv1Rate::R2000, "2.0k", 3.5, 0.02}, {Kv1Rate::R1200, "1.2k", 3.5, 0.02}, {Kv1Rate::R1000, "1.0k", 3.8, 0.025}};
    CHECK(kv1FrameBytes(Kv1Rate::R1000) == 5 && kv1FrameBytes(Kv1Rate::R1200) == 6 && kv1FrameBytes(Kv1Rate::R2000) == 10, "frame sizes");

    // line spectral frequency round trip
    {
        float a[kv1::kOrder + 1], l[kv1::kOrder], b[kv1::kOrder + 1];
        std::vector<int16_t> v = vowel(kA, 130, 130, 800, 1.0, 0.0);
        float f[256]; for (int i = 0; i < 256; i++) f[i] = v[(size_t)(300 + i)];
        kv1::lpcFromFrame(f, 256, a);
        CHECK(kv1::lpcToLsf(a, l), "lsf found");
        kv1::lsfToLpc(l, b);
        double d = 0; for (int i = 0; i <= kv1::kOrder; i++) d = std::max(d, (double)std::fabs(a[i] - b[i]));
        CHECK(d < 1e-3, "lsf round trip %.2g", d);
    }

    // vowels and a gliding vowel: pitch and envelope
    const double vowels[3][4] = {{700, 1200, 2600, 3300}, {300, 2300, 3000, 3600}, {320, 800, 2500, 3400}};
    for (const auto& R : rates) {
        std::vector<double> perr, lsd;
        for (int v = 0; v < 3; v++) {
            const double f0a = v == 0 ? 120 : v == 1 ? 200 : 100, f0b = v == 0 ? 120 : v == 1 ? 200 : 160;
            std::vector<int16_t> x = vowel(vowels[v], f0a, f0b, 16000, 1.0, 0.0);
            normalise(x, 3000);
            const std::vector<int16_t> y = codec(R.r, x);
            for (int m = 2400; m + 400 < 16000; m += 320) {
                const double f0 = f0a + (f0b - f0a) * (m + 128 + 100.0) / 16000.0;   // true pitch near the window centre
                const double fy = pitchOf(&y[(size_t)(m + 128)], 400), fx = pitchOf(&x[(size_t)m + 128], 400);
                (void)fx;
                perr.push_back(std::fabs(fy - f0) / f0);
                double ex[40], ey[40];
                envelope(&x[(size_t)m], ex); envelope(&y[(size_t)m + 128], ey);
                double mx = 0, my = 0; for (int k = 0; k < 40; k++) { mx += ex[k]; my += ey[k]; }
                mx /= 40; my /= 40;
                double s = 0; for (int k = 0; k < 40; k++) { const double d = (ex[k] - mx) - (ey[k] - my); s += d * d; }
                lsd.push_back(std::sqrt(s / 40));
            }
        }
        std::sort(perr.begin(), perr.end()); std::sort(lsd.begin(), lsd.end());
        const double pm = perr[perr.size() / 2], lm = lsd[lsd.size() / 2];
        std::printf("kv1 %s: vowels median pitch error %.2f %%, median envelope distortion %.2f dB\n", R.name, pm * 100, lm);
        CHECK(pm < R.pitchMax, "%s pitch error %.3f", R.name, pm);
        CHECK(lm < R.lsdMax, "%s envelope distortion %.2f dB", R.name, lm);

        // mixed: voiced vowel, then half noise, then pure noise; decoded power follows the input power
        std::vector<int16_t> a = vowel(vowels[0], 130, 130, 4800, 1.0, 0.0), b = vowel(vowels[1], 140, 140, 4800, 1.0, 0.6), c = vowel(vowels[2], 100, 100, 4800, 1.0, 1.0);
        normalise(a, 3000); normalise(b, 2000); normalise(c, 800);
        std::vector<int16_t> x(a); x.insert(x.end(), b.begin(), b.end()); x.insert(x.end(), c.begin(), c.end());
        const std::vector<int16_t> y = codec(R.r, x);
        for (int seg = 0; seg < 3; seg++) {
            double ex = 0, ey = 0;
            for (int i = 800; i < 4000; i++) { const double u = x[(size_t)(seg * 4800 + i)], w = y[(size_t)(seg * 4800 + i + 128)]; ex += u * u; ey += w * w; }
            const double dB = 10 * std::log10((ey + 1) / (ex + 1));
            CHECK(std::fabs(dB) < 3.5, "%s segment %d level error %.1f dB", R.name, seg, dB);
        }
    }

    // stability: 60 s of white noise + tone sweeps + bursts, then silence and full-scale square
    for (const auto& R : rates) {
        std::vector<int16_t> x(8000 * 60);
        double ph = 0;
        for (size_t i = 0; i < x.size(); i++) {
            const size_t sec = i / 8000;
            double v;
            if (sec % 4 == 0) v = 8000 * gauss();
            else if (sec % 4 == 1) { ph += 2 * kPi * (150 + 3000.0 * ((i % 8000) / 8000.0)) / 8000.0; v = 9000 * std::sin(ph) * (0.5 + 0.5 * std::sin(i * 0.001)); }
            else if (sec % 4 == 2) v = (i / 40 % 2 ? 32000 : -32000);
            else v = (i % 4000 < 200) ? 20000 * gauss() : 0.0;
            x[i] = (int16_t)std::max(-32768.0, std::min(32767.0, v));
        }
        const auto t0 = std::chrono::steady_clock::now();
        const std::vector<int16_t> y = codec(R.r, x);
        const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        double mx = 0; int nz = 0;
        for (size_t s = 0; s < 60; s++) {
            double e = 0, ei = 0;
            for (int i = 0; i < 8000; i++) { const double v = y[s * 8000 + i]; e += v * v; ei += (double)x[s * 8000 + i] * x[s * 8000 + i]; mx = std::max(mx, std::fabs(v)); }
            if (e > 0) nz++;
            if (s % 4 == 0 && s > 0) CHECK(e / (ei + 1) < 10.0 && e / (ei + 1) > 0.01, "%s noise second %zu power ratio %.3f", R.name, s, e / (ei + 1));
        }
        CHECK(nz > 40, "%s decoder output mostly silent", R.name);
        std::printf("kv1 %s: 60 s stress, speed %.0fx real time\n", R.name, 60.0 / secs);
#ifdef NDEBUG
        CHECK(60.0 / secs > 100.0, "%s speed %.0fx", R.name, 60.0 / secs);
#endif
        // frame loss and bit errors: bounded, no run-away
        for (int mode = 0; mode < 2; mode++) {
            const std::vector<int16_t> z = codec(R.r, std::vector<int16_t>(x.begin(), x.begin() + 8000 * 24), mode == 0 ? 0.2 : 0.0, mode == 1 ? 0.02 : 0.0);
            double e = 0, ei = 0; for (size_t i = 0; i < z.size(); i++) { e += (double)z[i] * z[i]; ei += (double)x[i] * x[i]; }
            CHECK(e / ei < 8.0, "%s %s power ratio %.2f", R.name, mode ? "bit errors" : "frame loss", e / ei);
        }
    }
    std::printf(fails ? "kv1: FAILED\n" : "kv1: OK\n");
    return fails ? 1 : 0;
}
