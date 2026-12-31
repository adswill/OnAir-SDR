// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The two tests for a DVB-SH signal in a short window. See dvbsh_look.h.
#include "dvbsh_look.h"
#include "dect2/dvbsh/dvbsh.h"
#include "dect2/dvbsh/dvbsh_tdm.h"
#include "dect2/common/window.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>

namespace dect2 {
namespace dvbsh {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kLanes = 8;
// The correlation at the peak has to stand this far above its mean over the symbol: a steady carrier correlates everywhere. (Two equal paths at
// the ends of the longest guard interval leave six tenths of the peak.)
constexpr double kGuardContrast = 0.12;
constexpr int kBins = kSlotSymbols / 2 / 16;             // half a slot in bins of 16 symbols; both halves begin with a pilot field
constexpr int kFieldBins = kPilotField / 16;
constexpr int kLookSlots = 16;                           // slots compared with the next one
constexpr double kSlotLeast = 0.06, kSlotOver = 22;      // the correlation of the fields, and its power over that of the data symbols
constexpr int kPowerRun = 64;                            // samples in a run whose mean power is taken for the median
constexpr float kLimit = 8;                              // a sample's power over the median: one sample of noise in 3000 reaches it

float sumOf(const float* v, int n) {
    float a[kLanes] = {}; int i = 0;
    for (; i + kLanes <= n; i += kLanes) for (int j = 0; j < kLanes; j++) a[j] += v[i + j];
    float s = 0; for (; i < n; i++) s += v[i];
    for (float q : a) s += q;
    return s;
}
// v[i] added up over the periods of s samples; the first gl again behind the last, for a window that runs over the end
void fold(const float* v, int n, int s, int gl, std::vector<float>& out) {
    out.assign((size_t)(s + gl), 0.f);
    for (int at = 0; at < n; at += s) { const int m = std::min(s, n - at); float* o = out.data(); const float* p = v + at; for (int i = 0; i < m; i++) o[i] += p[i]; }
    std::copy_n(out.begin(), gl, out.begin() + s);
}
}

void halve(const cf32* x, size_t n, std::vector<cf32>& out) {
    constexpr int kSide = (int)(kHalveReach + 1) / 2;
    static const auto taps = [] {
        std::array<float, kSide + 1> h{}; double v[kSide], sum = 0.5;
        for (int j = 0; j < kSide; j++) { const double o = 2 * j + 1, a = o / (kHalveReach + 1.0); v[j] = std::sin(o * kPi / 2) / (o * kPi) * window::besselI0(5.65 * std::sqrt(1 - a * a)) / window::besselI0(5.65); sum += 2 * v[j]; }
        for (int j = 0; j < kSide; j++) h[(size_t)j] = (float)(v[j] / sum);
        h[kSide] = (float)(0.5 / sum);
        return h;
    }();
    out.clear();
    if (n <= 2 * kHalveReach) return;
    out.resize((n - 2 * kHalveReach + 1) / 2);
    // The sample in the middle is an odd one of x and all the others are even ones: in runs, with real and imaginary parts apart
    constexpr int kRun = 512;
    float er[kRun + 2 * kSide], ei[kRun + 2 * kSide], cr[kRun], ci[kRun];
    const float* p = reinterpret_cast<const float*>(x); float* o = reinterpret_cast<float*>(out.data());
    for (size_t at = 0; at < out.size(); at += kRun) {
        const int m = (int)std::min<size_t>(kRun, out.size() - at); const float* q = p + 4 * at;
        for (int i = 0; i < m + 2 * kSide - 1; i++) { er[i] = q[4 * i]; ei[i] = q[4 * i + 1]; }
        for (int i = 0; i < m; i++) { cr[i] = taps[kSide] * q[4 * i + 2 * kHalveReach]; ci[i] = taps[kSide] * q[4 * i + 2 * kHalveReach + 1]; }
        for (int j = 0; j < kSide; j++) {
            const float h = taps[(size_t)j]; const float *a = er + kSide - 1 - j, *b = er + kSide + j, *c = ei + kSide - 1 - j, *d = ei + kSide + j;
            for (int i = 0; i < m; i++) { cr[i] += h * (a[i] + b[i]); ci[i] += h * (c[i] + d[i]); }
        }
        for (int i = 0; i < m; i++) { o[2 * (at + (size_t)i)] = cr[i]; o[2 * (at + (size_t)i) + 1] = ci[i]; }
    }
}

void centre(const cf32* x, size_t n, double turns, std::vector<cf32>& out, double phase) {
    constexpr size_t kRun = 64;   // a table of the turns within a run, and the start of every run
    float tr[kRun], ti[kRun];
    for (size_t j = 0; j < kRun; j++) { const double a = -2 * kPi * turns * (double)j; tr[j] = (float)std::cos(a); ti[j] = (float)std::sin(a); }
    out.resize(n);
    const float* p = reinterpret_cast<const float*>(x); float* o = reinterpret_cast<float*>(out.data());
    for (size_t at = 0; at < n; at += kRun) {
        const double t = phase + turns * (double)at, a = -2 * kPi * (t - std::floor(t)); const float cr = (float)std::cos(a), ci = (float)std::sin(a);
        const size_t m = std::min(kRun, n - at);
        for (size_t j = 0; j < m; j++) {
            const float r = tr[j] * cr - ti[j] * ci, q = tr[j] * ci + ti[j] * cr, u = p[2 * (at + j)], v = p[2 * (at + j) + 1];
            o[2 * (at + j)] = u * r - v * q; o[2 * (at + j) + 1] = u * q + v * r;
        }
    }
}

void SignalLook::load(const cf32* x, size_t n) {
    n_ = n; xr_.resize(n); xi_.resize(n); pw_.resize(n);
    for (size_t i = 0; i < n; i++) { const float r = x[i].real(), q = x[i].imag(); xr_[i] = r; xi_[i] = q; pw_[i] = r * r + q * q; }
    // Impulses (ignition, a radar) far above everything else would be most of the window's power, and what all of it is compared with. So samples
    // are limited against the median of short runs. Limited and not blanked: a strong signal that began late in the window is above the median, too
    const size_t runs = n / kPowerRun;
    if (runs > 0) {
        run_.resize(runs);
        for (size_t k = 0; k < runs; k++) run_[k] = sumOf(&pw_[k * kPowerRun], kPowerRun) / kPowerRun;
        std::nth_element(run_.begin(), run_.begin() + (long)(runs / 2), run_.end());
        const float most = kLimit * run_[runs / 2];
        for (size_t at = 0; at < n; at += kPowerRun) {
            const size_t end = std::min(n, at + kPowerRun); int over = 0;
            for (size_t i = at; i < end; i++) over += pw_[i] > most;
            if (over) for (size_t i = at; i < end; i++) if (pw_[i] > most) { const float g = std::sqrt(most / pw_[i]); xr_[i] *= g; xi_[i] *= g; pw_[i] = most; }
        }
    }
    power_ = n ? (double)sumOf(pw_.data(), (int)n) / (double)n : 0;
}

void SignalLook::lagProduct(int lag, int count) {
    cr_.resize((size_t)count); ci_.resize((size_t)count);
    const float *a = xr_.data(), *b = xi_.data(), *c = a + lag, *d = b + lag; float *r = cr_.data(), *q = ci_.data();
    for (int i = 0; i < count; i++) { r[i] = a[i] * c[i] + b[i] * d[i]; q[i] = b[i] * c[i] - a[i] * d[i]; }
}

GuardFind SignalLook::guards(double least) {
    GuardFind f; double best = 0;
    if (!(power_ > 0)) return f;
    for (int m : {k1K, k2K, k4K, k8K}) {
        const int n = fftN(m), count = (int)n_ - n;
        if (count <= 0) continue;
        lagProduct(n, count);
        for (int g = 0; g < 4; g++) {
            const int gl = guardSamples(m, g), s = n + gl;
            if (count - gl < 3 * s) continue;
            fold(cr_.data(), count, s, gl, fr_); fold(ci_.data(), count, s, gl, fi_);
            const std::complex<double> mean = std::complex<double>(sumOf(fr_.data(), s), sumOf(fi_.data(), s)) * ((double)gl / s);
            // in steps of an eighth of the guard interval, against the mean power: noise ends here
            const int step = gl / 8, blocks = s / step; const double expect = power_ * gl * count / s;
            br_.resize((size_t)blocks + 8); bi_.resize((size_t)blocks + 8);
            for (int b = 0; b < blocks + 8; b++) { br_[(size_t)b] = sumOf(&fr_[(size_t)(b * step)], step); bi_[(size_t)b] = sumOf(&fi_[(size_t)(b * step)], step); }
            double top = 0;
            for (int b = 0; b < blocks; b++) { const double r = sumOf(&br_[(size_t)b], 8), q = sumOf(&bi_[(size_t)b], 8); top = std::max(top, r * r + q * q); }
            if (!(top >= 0.64 * least * least * expect * expect)) continue;
            // every sample, against the power of the same samples
            fold(pw_.data(), count, s, gl, fe_);
            fold(pw_.data() + n, count, s, gl, fe2_);
            double r = 0, q = 0, e = 0;
            for (int i = 0; i < gl; i++) { r += fr_[(size_t)i]; q += fi_[(size_t)i]; e += 0.5 * (fe_[(size_t)i] + fe2_[(size_t)i]); }
            for (int t = 0; t < s; t++) {
                const double v = std::sqrt(r * r + q * q) / (e + 1e-30);
                // Eight symbols of 1K with a guard interval of 1/32 last as long as one of 8K, and their pilots correlate over it (0.7): when two equal
                // paths halve the peak of the 1K signal that would win, so a larger size has to be clearly better than a smaller one
                if (v >= least && v > (f.mode >= 0 && m != f.mode ? 1.5 * best : best) && std::abs(std::complex<double>(r, q) - mean) >= kGuardContrast * e) {
                    best = v; f.mode = m; f.guard = g; f.start = t; f.metric = v; f.phase = std::atan2(q, r);
                }
                const size_t o = (size_t)t, w = (size_t)(t + gl);
                if (t + 1 < s) { r += (double)fr_[w] - fr_[o]; q += (double)fi_[w] - fi_[o]; e += 0.5 * ((double)fe_[w] - fe_[o] + fe2_[w] - fe2_[o]); }
            }
        }
    }
    return f;
}

SlotFind SignalLook::slots(const std::vector<double>& periods) {
    SlotFind f; double best = 0;
    if (!(power_ > 0)) return f;
    for (size_t row = 0; row < periods.size(); row++) {
        const double slot = periods[row], bin = slot / (2 * kBins);
        const int lag = (int)std::lround(slot), halves = 2 * std::min(kLookSlots, (int)(((double)n_ - 1) / slot) - 1);
        if (halves < 8 || bin < 1) continue;
        const int count = (int)(slot * halves / 2);
        lagProduct(lag, count);
        double br[kBins] = {}, bi[kBins] = {};
        int at = 0;
        for (int k = 0; k < halves * kBins; k++) {
            const int end = std::min(count, (int)((k + 1) * bin)); const int b = k % kBins;
            br[b] += sumOf(&cr_[(size_t)at], end - at); bi[b] += sumOf(&ci_[(size_t)at], end - at);
            at = end;
        }
        // what does not depend on the place in the slot is a steady carrier, not a pilot field
        double mr = 0, mi = 0, all = 0;
        for (int b = 0; b < kBins; b++) { mr += br[b] / kBins; mi += bi[b] / kBins; }
        for (int b = 0; b < kBins; b++) { br[b] -= mr; bi[b] -= mi; all += br[b] * br[b] + bi[b] * bi[b]; }
        double top = 0, topBins = 0;
        for (int b = 0; b < kBins; b++) {
            double r = 0, q = 0, own = 0;
            for (int j = -1; j <= kFieldBins; j++) {
                const int c = (b + j + kBins) % kBins; own += br[c] * br[c] + bi[c] * bi[c];
                if (j >= 0 && j < kFieldBins) { r += br[c]; q += bi[c]; }
            }
            if (r * r + q * q > top) { top = r * r + q * q; topBins = own; }
        }
        const double rest = (all - topBins) / (kBins - kFieldBins - 2) * kFieldBins, expect = power_ * count * kFieldBins / kBins;
        const double metric = std::sqrt(top) / (expect + 1e-30);
        if (metric >= kSlotLeast && top >= kSlotOver * rest && metric > best) { best = metric; f.row = (int)row; f.metric = metric; }
    }
    return f;
}

} // namespace dvbsh
} // namespace dect2
