// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Experiment: can the KAAL sweep carry more data by overlaying 2 or 3 sweeps? Standalone, complex baseband at 48 kHz, not part of the build.
// Build/run: see README.md. SNR is signal power over noise power per 48 kHz complex sample (the figure KAAL-NEXT.md uses).
// Coding: each sweep carries one symbol per period = a cyclic start position (m * L / M); the receiver correlates against the M positions
// (non-coherent, sync known). Variant E is the existing 4-variant ID alphabet (up, down, fast1, fast2) from kaal_sweepid.
#include "dect2/kaal/kaal_sweepid.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <thread>
#include <vector>
using namespace dect2::kaal;
typedef std::complex<float> cf;
static const int L = kSwL;
static const double PI = 3.14159265358979323846;
static const double FS = 48000.0;
static const int NTH = 3;

struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed * 0x9E3779B97F4A7C15ull + 0x2545F4914F6CDD1Dull) { for (int i = 0; i < 4; i++) next(); }
    uint64_t next() { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return s; }
    double uni() { return (double)(next() >> 11) * (1.0 / 9007199254740992.0); }
    cf cgauss() {   // unit-variance complex Gaussian
        double u1 = uni(), u2 = uni(); if (u1 < 1e-300) u1 = 1e-300;
        double r = std::sqrt(-std::log(u1));
        return cf((float)(r * std::cos(2 * PI * u2)), (float)(r * std::sin(2 * PI * u2)));
    }
};

// ---- templates ----
static std::vector<cf> chirpBase(double q) {   // wrapped linear chirp, slope q * (10 kHz / period), unit amplitude
    std::vector<cf> t(L); double ph = 0;
    for (int n = 0; n < L; n++) {
        t[n] = cf((float)std::cos(ph), (float)std::sin(ph));
        double f = -5000.0 + q * 10000.0 * n / L; f = std::fmod(f + 5000.0, 10000.0); if (f < 0) f += 10000.0; f -= 5000.0;
        ph += 2 * PI * f / FS;
    }
    return t;
}
static const double kSlopes[3] = {1.0, -1.0, 1.5};   // up, down, a third slope (2.0 would repeat inside the period and make shifts ambiguous)
static std::vector<cf> shifted(const std::vector<cf>& b, int m, int M) {
    std::vector<cf> t(L); int sh = (int)((long)m * L / M);
    for (int n = 0; n < L; n++) t[n] = b[(n + sh) % L];
    return t;
}

struct Variant { const char* name; int k, M; bool existing; };
struct Tmpl { std::vector<std::vector<std::vector<cf>>> t; };   // [sweep][symbol][L]
static Tmpl buildTmpl(const Variant& v) {
    Tmpl T; T.t.resize(v.k);
    for (int j = 0; j < v.k; j++) {
        if (v.existing) {
            for (int m = 0; m < 4; m++) {
                std::vector<cf> x = sweepVariantTemplate(m); double e = 0; for (cf c : x) e += std::norm(c);
                float s = (float)std::sqrt((double)L / e); for (cf& c : x) c *= s;
                T.t[j].push_back(x);
            }
        } else {
            std::vector<cf> b = chirpBase(kSlopes[j]);
            for (int m = 0; m < v.M; m++) T.t[j].push_back(shifted(b, m, v.M));
        }
    }
    return T;
}
static int symCount(const Variant& v) { return v.existing ? 4 : v.M; }
static int bitsPer(const Variant& v) { int M = symCount(v); int b = 0; while ((1 << b) < M) b++; return b * v.k; }

// ---- channel ----
struct FadingTap {
    double f[32], ph[32];
    FadingTap(Rng& r, double dop) {
        for (int i = 0; i < 32; i++) {
            double u1 = r.uni(); if (u1 < 1e-300) u1 = 1e-300;
            f[i] = std::sqrt(-2 * std::log(u1)) * std::cos(2 * PI * r.uni()) * dop / 2.0; ph[i] = r.uni() * 2 * PI;
        }
    }
    cf at(double t) const {
        std::complex<double> g = 0;
        for (int i = 0; i < 32; i++) g += std::polar(1.0, 2 * PI * f[i] * t + ph[i]);
        return cf(g / std::sqrt(32.0));
    }
};
// Watterson moderate (same model as tests/kaalm/hf_channel.h): two equal paths 1 ms apart, 1 Hz Doppler spread (2 sigma), done at baseband.
// AWGN otherwise. Noise power per complex sample = 10^(-snr/10) with signal power 1.
static void channel(const std::vector<cf>& x, std::vector<cf>& y, bool fading, double snrDb, Rng& rng) {
    const int N = (int)x.size(); y.assign(N, cf(0, 0));
    if (fading) {
        FadingTap t1(rng, 1.0), t2(rng, 1.0); const int D = 48, step = 64;
        cf g1, g2, g1n, g2n;
        for (int i = 0; i < N; i++) {
            if (i % step == 0) { const double a = (double)i / FS, b = (double)(i + step) / FS; g1 = i == 0 ? t1.at(a) : g1n; g2 = i == 0 ? t2.at(a) : g2n; g1n = t1.at(b); g2n = t2.at(b); }
            float u = (float)(i % step) / step;
            y[i] = ((g1 * (1 - u) + g1n * u) * x[i] + (g2 * (1 - u) + g2n * u) * x[(i - D + N) % N]) * 0.70710678f;
        }
    } else y = x;
    const float sd = (float)std::sqrt(std::pow(10.0, -snrDb / 10.0));
    for (int i = 0; i < N; i++) y[i] += sd * rng.cgauss();
}

static float corr2(const cf* y, const cf* t) {
    float re = 0, im = 0;
    for (int n = 0; n < L; n++) { re += y[n].real() * t[n].real() + y[n].imag() * t[n].imag(); im += y[n].imag() * t[n].real() - y[n].real() * t[n].imag(); }
    return re * re + im * im;
}

// ---- BER ----
struct Cnt { long err = 0, tot = 0; };
static double berAt(const Variant& v, const Tmpl& T, double snrDb, bool fading, int trials, uint64_t seed) {
    Cnt c[NTH]; std::vector<std::thread> th;
    const int M = symCount(v), bits = bitsPer(v) / v.k;
    for (int w = 0; w < NTH; w++) th.emplace_back([&, w] {
        Rng rng(seed * 131 + w + 1); std::vector<cf> x(L), y; std::vector<int> m(v.k);
        const float amp = (float)std::sqrt(1.0 / v.k);
        for (int i = w; i < trials; i += NTH) {
            std::fill(x.begin(), x.end(), cf(0, 0));
            for (int j = 0; j < v.k; j++) { m[j] = (int)(rng.next() % M); const auto& t = T.t[j][m[j]]; for (int n = 0; n < L; n++) x[n] += amp * t[n]; }
            channel(x, y, fading, snrDb, rng);
            for (int j = 0; j < v.k; j++) {
                int best = 0; float be = -1;
                for (int s = 0; s < M; s++) { float e = corr2(y.data(), T.t[j][s].data()); if (e > be) { be = e; best = s; } }
                c[w].err += __builtin_popcount((unsigned)(best ^ m[j])); c[w].tot += bits;
            }
        }
    });
    for (auto& t : th) t.join();
    long e = 0, n = 0; for (auto& x : c) { e += x.err; n += x.tot; }
    return (double)e / (double)n;
}
// SNR (dB) at which BER crosses 1 %, scanning up in 1 dB steps, log-interpolated. NaN when not reached.
static double snr1pct(const Variant& v, const Tmpl& T, bool fading, int trials, double lo, double hi) {
    double pS = 0, pB = 1;
    for (double s = lo; s <= hi; s += 1.0) {
        double b = berAt(v, T, s, fading, trials, 7 + (uint64_t)(s + 100));
        if (b < 0.01) {
            if (s == lo) return lo;
            double l0 = std::log10(std::max(pB, 1e-6)), l1 = std::log10(std::max(b, 1e-6));
            return pS + (-2.0 - l0) / (l1 - l0) * (s - pS);
        }
        pS = s; pB = b;
    }
    return NAN;
}

// ---- sync detection: FFT cross-correlation of 2 periods against each sweep template, lags 0..L-1 ----
static void fft(std::vector<cf>& a, bool inv) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) { size_t bit = n >> 1; for (; j & bit; bit >>= 1) j ^= bit; j ^= bit; if (i < j) std::swap(a[i], a[j]); }
    for (size_t len = 2; len <= n; len <<= 1) {
        double ang = 2 * PI / (double)len * (inv ? 1 : -1);
        std::vector<cf> w(len / 2); for (size_t k = 0; k < len / 2; k++) w[k] = cf((float)std::cos(ang * k), (float)std::sin(ang * k));
        for (size_t i = 0; i < n; i += len) for (size_t k = 0; k < len / 2; k++) { cf u = a[i + k], v2 = a[i + k + len / 2] * w[k]; a[i + k] = u + v2; a[i + k + len / 2] = u - v2; }
    }
    if (inv) for (cf& c : a) c /= (float)n;
}
static const int NF = 65536;
struct Det { int k; std::vector<std::vector<cf>> base, CF; };   // CF = conj(FFT(zero padded template))
static Det buildDet(int k) {
    Det D; D.k = k;
    for (int j = 0; j < k; j++) {
        std::vector<cf> b = chirpBase(kSlopes[j]); D.base.push_back(b);
        std::vector<cf> a(NF, cf(0, 0)); for (int n = 0; n < L; n++) a[n] = b[n];
        fft(a, false); for (cf& c : a) c = std::conj(c); D.CF.push_back(a);
    }
    return D;
}
struct DetOut { double stat; int lag[3]; };
static DetOut detectOnce(const Det& D, bool noSignal, bool fading, double snrDb, int tau0, double cfo, Rng& rng) {
    const int k = D.k; std::vector<cf> x(2 * L, cf(0, 0)), y; const float amp = noSignal ? 0.f : (float)std::sqrt(1.0 / k);
    for (int j = 0; j < k; j++) for (int n = 0; n < 2 * L; n++) x[n] += amp * D.base[j][((n - tau0) % L + L) % L];
    channel(x, y, fading, snrDb, rng);
    std::vector<cf> r(NF, cf(0, 0));
    for (int n = 0; n < 2 * L; n++) r[n] = y[n] * std::polar(1.0f, (float)(2 * PI * cfo * n / FS));
    fft(r, false);
    DetOut o; o.stat = 1e30; o.lag[0] = o.lag[1] = o.lag[2] = 0;
    for (int j = 0; j < k; j++) {
        std::vector<cf> p(NF); for (int i = 0; i < NF; i++) p[i] = r[i] * D.CF[j][i];
        fft(p, true);
        int pk = 0; double pv = -1;
        for (int i = 0; i < L; i++) { double e = std::norm(p[i]); if (e > pv) { pv = e; pk = i; } }
        double fl = 0; int cnt = 0;
        for (int i = 0; i < L; i++) { int d = std::min(std::abs(i - pk), L - std::abs(i - pk)); if (d > 200) { fl += std::norm(p[i]); cnt++; } }
        o.stat = std::min(o.stat, pv / (fl / cnt)); o.lag[j] = pk;
    }
    return o;
}
static int cdiff(int a, int b) { int d = ((a - b) % L + L) % L; return d > L / 2 ? d - L : d; }

int main(int argc, char** argv) {
    const bool quick = argc > 1 && argv[1][0] == 'q';
    const int berTrials = quick ? 150 : 700, detTrials = quick ? 60 : 300;
    const Variant vars[] = {{"E   single, existing 4-variant ID", 1, 4, true}, {"S4  single, 4 positions", 1, 4, false},
                            {"S16 single, 16 positions", 1, 16, false}, {"S64 single, 64 positions", 1, 64, false}, {"S256 single, 256 positions", 1, 256, false},
                            {"D4  two sweeps, 4 positions each", 2, 4, false}, {"D16 two sweeps, 16 positions each", 2, 16, false},
                            {"T4  three sweeps, 4 positions each", 3, 4, false}, {"T16 three sweeps, 16 positions each", 3, 16, false}};
    const int NV = 9; double awgn[NV], fad[NV];
    for (int i = 0; i < NV; i++) {
        Tmpl T = buildTmpl(vars[i]);
        awgn[i] = snr1pct(vars[i], T, false, berTrials, -36, 0);
        fad[i] = snr1pct(vars[i], T, true, berTrials, -30, 10);
        fprintf(stderr, "ber %s done\n", vars[i].name);
    }
    // Detection for k = 1, 2, 3 overlaid unshifted sweeps: threshold at 1 % false alarm on noise only, then Pd vs SNR.
    const double snrs[] = {-36, -34, -32, -30, -28, -26, -24, -22, -20};
    const int NS = 9;
    static double pd[3][2][9], cfoRms[3][2][9], tsRms[3][2][9];
    for (int k = 1; k <= 3; k++) {
        Det D = buildDet(k);
        double a = 0;   // peak shift of the up sweep in samples per Hz of carrier offset, measured with a clean signal
        { Rng r(5); DetOut o = detectOnce(D, false, false, 40, 3000, 20.0, r); a = cdiff(o.lag[0], 3000) / 20.0; }
        for (int f = 0; f < 2; f++) {
            std::vector<double> ns; { Rng r(11 + k); for (int i = 0; i < detTrials; i++) ns.push_back(detectOnce(D, true, f == 1, -30, 0, 0, r).stat); }
            std::sort(ns.begin(), ns.end()); const double thr = ns[(size_t)(0.99 * (ns.size() - 1))];
            for (int si = 0; si < NS; si++) {
                int okc[NTH] = {0}, nc[NTH] = {0}; double ce[NTH] = {0}, te[NTH] = {0}; std::vector<std::thread> th;
                for (int w = 0; w < NTH; w++) th.emplace_back([&, w] {
                    Rng r(1000 + 37 * k + 7 * f + si * 101 + w);
                    for (int i = w; i < detTrials; i += NTH) {
                        int tau0 = (int)(r.next() % L); double cfo = (r.uni() * 2 - 1) * 50.0;
                        DetOut o = detectOnce(D, false, f == 1, snrs[si], tau0, cfo, r);
                        bool ok;
                        if (k == 1) ok = o.stat > thr && std::abs(cdiff(o.lag[0], tau0 + (int)std::lround(a * cfo))) <= (f ? 60 : 3);   // single sweep: peak = timing + a*CFO, the two cannot be separated, so only "a sweep is present" is tested
                        else {
                            double fe = cdiff(o.lag[0], o.lag[1]) / (2 * a);
                            int dt = (int)std::lround(0.5 * (cdiff(o.lag[0], tau0) + cdiff(o.lag[1], tau0)));
                            ok = o.stat > thr && std::abs(fe - cfo) < (f ? 25.0 : 4.0) && std::abs(dt) <= (f ? 60 : 3);   // fading: the second path (48 samples) may win the peak, so the tolerance is wider
                            if (ok) { ce[w] += (fe - cfo) * (fe - cfo); te[w] += (double)dt * dt; nc[w]++; }
                        }
                        if (ok) okc[w]++;
                    }
                });
                for (auto& t : th) t.join();
                int ok = 0, n2 = 0; double c2 = 0, t2 = 0; for (int w = 0; w < NTH; w++) { ok += okc[w]; c2 += ce[w]; t2 += te[w]; n2 += nc[w]; }
                pd[k - 1][f][si] = (double)ok / detTrials; cfoRms[k - 1][f][si] = n2 ? std::sqrt(c2 / n2) : NAN; tsRms[k - 1][f][si] = n2 ? std::sqrt(t2 / n2) : NAN;
            }
            fprintf(stderr, "det k=%d %s thr=%.1f a=%.3f done\n", k, f ? "fading" : "awgn", thr, a);
        }
    }
    const double per = L / FS;
    printf("Period %.3f s. SNR = dB per 48 kHz sample, total power; 1%% raw BER, sync known.\n", per);
    printf("%-36s %5s %6s | %7s %7s %7s %7s | %6s %6s\n", "variant", "b/per", "bit/s", "AWGN", "d.sameM", "xtalk", "fading", "bio*", "bio**");
    for (int i = 0; i < NV; i++) {
        const int bits = bitsPer(vars[i]); const int ref = vars[i].k == 1 ? i : (vars[i].M == 16 ? 2 : 1);
        const double d = awgn[i] - awgn[ref], xt = d - 10 * std::log10((double)vars[i].k);
        printf("%-36s %5d %6.2f | %7.1f %7.1f %7.1f %7.1f | %6.0f %6.0f\n", vars[i].name, bits, bits / per, awgn[i], d, xt, fad[i], std::ceil(16016.0 / bits) * per, std::ceil(8000.0 / bits) * per);
    }
    printf("d.sameM: AWGN SNR minus the single sweep with the same alphabet; xtalk = d.sameM - 10 log10(k) (loss beyond the power split)\n");
    printf("bio* seconds for 1000 characters at rate 1/2 + CRC-16 (16016 channel bits); bio** raw 8000 bits; neither includes sync periods\n");
    printf("Sync detection Pd (k=1 only detects presence; k>=2 also gives timing + CFO; 1 period window, random delay, +-50 Hz carrier offset, 1%% false alarm), awgn/fading\n%6s", "SNR");
    for (int k = 1; k <= 3; k++) printf(" |  k=%d awgn fade", k);
    printf("\n");
    for (int si = 0; si < NS; si++) { printf("%6.0f", snrs[si]); for (int k = 0; k < 3; k++) printf(" | %9.2f %4.2f", pd[k][0][si], pd[k][1][si]); printf("\n"); }
    printf("k=2 awgn detections: CFO rms Hz / timing rms samples:");
    for (int si = 0; si < NS; si++) printf(" %.1f/%.1f", cfoRms[1][0][si], tsRms[1][0][si]);
    printf("\n");
    return 0;
}
