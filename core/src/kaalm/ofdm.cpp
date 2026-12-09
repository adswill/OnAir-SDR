// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/kaalm/ofdm.h"
#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>
#include <stdexcept>

namespace dect2::kaalm {

namespace {

constexpr double kPi = 3.14159265358979323846;

uint32_t hash32(uint32_t a, uint32_t b, uint32_t c) {
    uint64_t x = ((uint64_t)a << 32) ^ ((uint64_t)b * 0x9E3779B97F4A7C15ull) ^ ((uint64_t)c * 0xBF58476D1CE4E5B9ull);
    x ^= x >> 30; x *= 0xBF58476D1CE4E5B9ull;
    x ^= x >> 27; x *= 0x94D049BB133111EBull;
    x ^= x >> 31;
    return (uint32_t)(x >> 16);
}

// Per size: the bit reversal table and the twiddles of every stage stored contiguously (stage with block length len = 2h: exp(-j 2 pi k / len), k < h,
// at index h + k), so the butterfly loops read them in order.
struct FftPlan {
    std::vector<uint32_t> rev;
    std::vector<float> twr, twi;
};

const FftPlan& fftPlan(size_t n) {
    thread_local std::map<size_t, FftPlan> cache;
    auto it = cache.find(n);
    if (it != cache.end()) return it->second;
    FftPlan p;
    p.rev.resize(n);
    for (size_t i = 1, j = 0; i < n; i++) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        p.rev[i] = (uint32_t)j;
    }
    p.rev[0] = 0;
    p.twr.assign(n, 0.f);
    p.twi.assign(n, 0.f);
    for (size_t h = 1; h < n; h <<= 1)
        for (size_t k = 0; k < h; k++) {
            p.twr[h + k] = (float)std::cos(kPi * (double)k / (double)h);
            p.twi[h + k] = (float)-std::sin(kPi * (double)k / (double)h);
        }
    return cache.emplace(n, std::move(p)).first->second;
}

}  // namespace

void fft(std::vector<cf>& a, bool inverse) {
    const size_t n = a.size();
    if (n < 2) return;
    if (n & (n - 1)) throw std::invalid_argument("kaalm::fft: size must be a power of two");
    const FftPlan& pl = fftPlan(n);
    for (size_t i = 1; i < n; i++) {
        const size_t j = pl.rev[i];
        if (i < j) std::swap(a[i], a[j]);
    }
    float* d = reinterpret_cast<float*>(a.data());   // std::complex<float> is two floats; real arithmetic avoids the NaN fix-up path of complex multiplication
    const float sgn = inverse ? -1.f : 1.f;
    for (size_t h = 1; h < n; h <<= 1) {
        const float* wr = pl.twr.data() + h;
        const float* wi = pl.twi.data() + h;
        for (size_t i = 0; i < n; i += 2 * h) {
            float* p = d + 2 * i;
            float* q = d + 2 * (i + h);
            for (size_t k = 0; k < h; k++) {
                const float cr = wr[k], ci = sgn * wi[k];
                const float vr = q[2 * k] * cr - q[2 * k + 1] * ci, vi = q[2 * k] * ci + q[2 * k + 1] * cr;
                const float ur = p[2 * k], ui = p[2 * k + 1];
                p[2 * k] = ur + vr; p[2 * k + 1] = ui + vi;
                q[2 * k] = ur - vr; q[2 * k + 1] = ui - vi;
            }
        }
    }
}

std::vector<cf> analyticSignal(const float* x, size_t n) {
    size_t m = 2;
    while (m < n) m <<= 1;
    std::vector<cf> a(m, cf(0, 0));
    for (size_t i = 0; i < n; i++) a[i] = cf(x[i], 0);
    fft(a, false);
    for (size_t k = 1; k < m / 2; k++) a[k] *= 2.f;
    for (size_t k = m / 2 + 1; k < m; k++) a[k] = cf(0, 0);
    fft(a, true);
    const float s = 1.f / (float)m;
    std::vector<cf> z(n);
    for (size_t i = 0; i < n; i++) z[i] = a[i] * s;
    return z;
}

// ---- QAM ------------------------------------------------------------------------------------------------------------

namespace {
float axisLevel(const uint8_t* bits, int m) {
    unsigned g = 0;
    for (int b = 0; b < m; b++) g = (g << 1) | (bits[b] & 1);
    unsigned i = g;
    for (unsigned sh = 1; sh < (unsigned)m; sh <<= 1) i ^= i >> sh;   // Gray -> binary
    return (float)(2 * (int)i - ((1 << m) - 1));
}
float qamNorm(int m) { const float M = (float)(1 << m); return 1.f / std::sqrt(2.f * (M * M - 1.f) / 3.f); }
}  // namespace

cf qamMap(const uint8_t* bits, int bitsPerCell) {
    const int m = bitsPerCell / 2;
    const float nrm = qamNorm(m);
    return cf(axisLevel(bits, m) * nrm, axisLevel(bits + m, m) * nrm);
}

void qamDemap(cf y, float noiseVar, int bitsPerCell, float* llr) {
    const int m = bitsPerCell / 2, M = 1 << m;
    const float nrm = qamNorm(m);
    const float nv = std::max(noiseVar, 1e-9f);
    for (int axis = 0; axis < 2; axis++) {
        const float v = axis ? y.imag() : y.real();
        float d0[3], d1[3];
        for (int b = 0; b < m; b++) d0[b] = d1[b] = 1e30f;
        for (int i = 0; i < M; i++) {
            const float lev = (float)(2 * i - (M - 1)) * nrm;
            const float d = (v - lev) * (v - lev);
            const unsigned g = (unsigned)i ^ ((unsigned)i >> 1);
            for (int b = 0; b < m; b++) {
                if ((g >> (m - 1 - b)) & 1) d1[b] = std::min(d1[b], d);
                else d0[b] = std::min(d0[b], d);
            }
        }
        for (int b = 0; b < m; b++) llr[axis * m + b] = std::clamp((d1[b] - d0[b]) / nv, -50.f, 50.f);
    }
}

// ---- configuration and layout -----------------------------------------------------------------------------------------

OfdmConfig ofdmPreset(double bandwidthHz, int bitsPerCell, int nSymbols) {
    OfdmConfig c;
    c.fftSize = 512;
    c.cpLen = 96;
    const double df = c.fs / c.fftSize;
    c.numCarriers = (int)std::lround(bandwidthHz / df);
    c.centerHz = 300 + 0.5 * c.numCarriers * df;
    c.bitsPerCell = bitsPerCell;
    c.nSymbols = nSymbols;
    return c;
}

OfdmLayout::OfdmLayout(const OfdmConfig& c) : c_(c) {
    if (c_.bitsPerCell != 2 && c_.bitsPerCell != 4 && c_.bitsPerCell != 6) throw std::invalid_argument("bitsPerCell");
    if (c_.pilotDy < 1 || c_.pilotDx % c_.pilotDy) throw std::invalid_argument("pilot grid");
    const double df = spacingHz();
    firstBin_ = (int)std::lround((c_.centerHz - 0.5 * c_.numCarriers * df) / df);
    if (firstBin_ < 1 || firstBin_ + c_.numCarriers >= c_.fftSize / 2) throw std::invalid_argument("band outside 0..fs/2");
    const int K = c_.numCarriers;
    contMask_.assign(K, 0);
    contMask_[0] = contMask_[K - 1] = 1;
    if (c_.contSpacing > 0)
        for (int k = 0; k < K; k += c_.contSpacing) contMask_[k] = 1;
    dataCarriers_.resize(c_.nSymbols);
    std::vector<std::vector<int>> perm(c_.nSymbols);
    size_t maxD = 0;
    for (int s = 0; s < c_.nSymbols; s++) {
        for (int k = 0; k < K; k++)
            if (!isPilot(s, k)) dataCarriers_[s].push_back(k);
        const int D = (int)dataCarriers_[s].size();
        maxD = std::max<size_t>(maxD, D);
        int a = (int)std::lround(D * 0.6180339887) + (s % 7);
        while (std::gcd(a, D) != 1) a++;
        perm[s].resize(D);
        for (int r = 0; r < D; r++) perm[s][r] = (int)(((long long)r * a) % D);
    }
    for (size_t r = 0; r < maxD; r++)   // time interleaver: round robin over symbols
        for (int s = 0; s < c_.nSymbols; s++)
            if (r < dataCarriers_[s].size()) cells_.push_back({(uint16_t)s, (uint16_t)dataCarriers_[s][perm[s][r]]});
}

bool OfdmLayout::isPilot(int s, int k) const {
    if (contMask_[k]) return true;
    return k % c_.pilotDx == (s % c_.pilotDy) * (c_.pilotDx / c_.pilotDy);
}

cf OfdmLayout::pilotValue(int s, int k) const {
    const bool cont = contMask_[k];
    const uint32_t h = cont ? hash32(c_.seed ^ 1u, (uint32_t)k, 7u) : hash32(c_.seed, (uint32_t)s, (uint32_t)k);
    return cf((h & 1) ? -c_.pilotBoost : c_.pilotBoost, 0.f);
}

cf OfdmLayout::preambleValue(int k) const {
    return cf((hash32(c_.seed ^ 2u, (uint32_t)k, 3u) & 1) ? -1.f : 1.f, 0.f);
}

// ---- modulator --------------------------------------------------------------------------------------------------------

float OfdmModulator::paprDb(const std::vector<float>& x) {
    double pk = 0, e = 0;
    for (float v : x) { pk = std::max(pk, (double)v * v); e += (double)v * v; }
    if (e <= 0) return 0;
    return (float)(10 * std::log10(pk / (e / x.size())));
}

namespace {
float taperGain(float x) { const float s = std::sin(0.5f * 3.14159265f * x); return s * s; }   // raised cosine, 0 .. 1
}  // namespace

std::vector<float> OfdmModulator::modulateFrame(const std::vector<uint8_t>& bitsIn) const {
    const OfdmConfig& c = L_.cfg();
    const int N = c.fftSize, K = c.numCarriers, P = L_.symbolLen(), bps = c.bitsPerCell;
    std::vector<uint8_t> bits = bitsIn;
    bits.resize(L_.bitsPerFrame(), 0);
    // carrier values per frame symbol
    std::vector<std::vector<cf>> X(c.nSymbols + 1, std::vector<cf>(K));
    for (int k = 0; k < K; k++) X[0][k] = L_.preambleValue(k);
    for (int s = 0; s < c.nSymbols; s++)
        for (int k = 0; k < K; k++)
            if (L_.isPilot(s, k)) X[s + 1][k] = L_.pilotValue(s, k);
    const auto& cells = L_.cells();
    for (size_t j = 0; j < cells.size(); j++) X[cells[j].sym + 1][cells[j].car] = qamMap(&bits[j * bps], bps);

    const float scale = c.outRms / std::sqrt(0.5f * (float)K);
    std::vector<float> out((size_t)(c.nSymbols + 1) * P);
    std::vector<cf> body(N);
    for (int t = 0; t <= c.nSymbols; t++) {
        std::fill(body.begin(), body.end(), cf(0, 0));
        for (int k = 0; k < K; k++) body[L_.firstBin() + k] = X[t][k];
        fft(body, true);   // z[n] = sum X_k exp(+j 2 pi bin n / N)
        if (c.clipRatioDb > 0) {
            for (int it = 0; it < c.clipIterations; it++) {
                double e = 0;
                for (const cf& v : body) e += std::norm(v);
                const float amp = (float)std::sqrt(e / N) * std::pow(10.f, c.clipRatioDb / 20.f);
                for (cf& v : body) {
                    const float m = std::abs(v);
                    if (m > amp) v *= amp / m;
                }
                fft(body, false);
                for (int b = 0; b < N; b++)
                    if (b < L_.firstBin() || b >= L_.firstBin() + K) body[b] = cf(0, 0); else body[b] /= (float)N;
                fft(body, true);
            }
        }
        float* o = &out[(size_t)t * P];
        for (int i = 0; i < c.cpLen; i++) o[i] = body[N - c.cpLen + i].real() * scale;
        for (int i = 0; i < N; i++) o[c.cpLen + i] = body[i].real() * scale;
        for (int i = 0; i < c.taperHead; i++) o[i] *= taperGain((i + 0.5f) / (float)c.taperHead);
        for (int i = 0; i < c.taperTail; i++) o[P - 1 - i] *= taperGain((i + 0.5f) / (float)c.taperTail);
    }
    return out;
}

// ---- receiver ---------------------------------------------------------------------------------------------------------

std::vector<cf> OfdmReceiver::symbolBins(const std::vector<cf>& z, int symStart, double cfoHz, int margin) const {
    const OfdmConfig& c = L_.cfg();
    const int N = c.fftSize, K = c.numCarriers;
    const int w0 = symStart + c.cpLen / 4;   // FFT window: inside the cyclic prefix, a quarter in (the middle position cost AWGN base-layer margin at 14 dB)
    std::vector<cf> a(N, cf(0, 0));
    const double dphi = -2 * kPi * cfoHz / c.fs;
    {   // rotate by exp(j dphi idx) with a phasor recurrence (a sin and cos per sample cost more than the FFT)
        const std::complex<double> step = std::polar(1.0, dphi);
        std::complex<double> ph = std::polar(1.0, dphi * (double)w0);
        for (int i = 0; i < N; i++) {
            const size_t idx = (size_t)(w0 + i);
            if (idx >= z.size()) break;
            a[i] = z[idx] * cf((float)ph.real(), (float)ph.imag());
            ph *= step;
            if ((i & 255) == 255) ph /= std::abs(ph);
        }
    }
    fft(a, false);
    std::vector<cf> y((size_t)(K + 2 * margin));
    const float s = 1.f / (float)N;
    for (int i = 0; i < K + 2 * margin; i++) y[(size_t)i] = a[(size_t)(((L_.firstBin() + i - margin) % N + N) % N)] * s;
    return y;
}

OfdmAcq OfdmReceiver::acquire(const std::vector<cf>& z) const {
    const OfdmConfig& c = L_.cfg();
    const int N = c.fftSize, cp = c.cpLen, P = L_.symbolLen(), K = c.numCarriers;
    OfdmAcq acq;
    const long n = (long)z.size();
    const long lastD = n - N - cp - 1;   // last usable CP start for the correlation
    if (lastD < 2L * P) return acq;
    // sliding cyclic-prefix correlation
    std::vector<std::complex<double>> pc(n - N + 1);
    std::vector<double> pe(n - N + 1);
    pc[0] = 0; pe[0] = 0;
    for (long i = 0; i < n - N; i++) {
        pc[i + 1] = pc[i] + std::complex<double>(z[i]) * std::conj(std::complex<double>(z[i + N]));
        pe[i + 1] = pe[i] + 0.5 * (std::norm(z[i]) + std::norm(z[i + N]));
    }
    const long M0 = (lastD + 1) / P;
    std::vector<std::complex<double>> S(P, 0);
    std::vector<double> E(P, 0);
    for (int phi = 0; phi < P; phi++)
        for (long m = 0; m < M0; m++) {
            const long d = phi + m * P;
            S[phi] += pc[d + cp] - pc[d];
            E[phi] += pe[d + cp] - pe[d];
        }
    int best = 0;
    double bm = -1;
    for (int phi = 0; phi < P; phi++) {
        const double mt = std::abs(S[phi]) / (E[phi] + 1e-20);
        if (mt > bm) { bm = mt; best = phi; }
    }
    const double fFrac = -std::arg(S[best]) * c.fs / (2 * kPi * N);

    // frame start (which symbol slot is the preamble) and integer offset from the preamble
    const int Smax = (int)std::ceil(c.maxCfoHz / L_.spacingHz());
    double bestMetric = -1, bestRank = -1, bestCfo = 0;
    long bestStart = 0;
    // The integer carrier offset: the known preamble is compared with the bins shifted by sh, over ALL K carriers (the margin of the bins
    // reaches past the band on both sides). A narrow band (a few dozen carriers) then still finds an offset of several kHz; with only the
    // band's own bins the overlap shrank with the shift and a 1 kHz band could not be found 1.2 kHz off.
    // The preamble is real +-1, so acc(sh) = sum_k s_k s_{k+1} u(k + sh) with u(m) = Y(m) conj(Y(m+1)) is a signed sum of the adjacent bin products, and
    // nrm(sh) = sum_k |Y(k+sh)| |Y(k+1+sh)| a window sum of the same products' magnitudes (prefix sums). The signs come from one table, not a hash per pair.
    std::vector<float> ws((size_t)std::max(0, K - 1));
    {
        std::vector<float> sg((size_t)K);
        for (int k = 0; k < K; k++) sg[(size_t)k] = L_.preambleValue(k).real();
        for (int k = 0; k + 1 < K; k++) ws[(size_t)k] = sg[(size_t)k] * sg[(size_t)k + 1];
    }
    const int nsh = 2 * Smax + 1, nb = K + 2 * Smax;
    std::vector<double> ur((size_t)nb), ui((size_t)nb), pa((size_t)nb + 1), ar((size_t)nsh), ai((size_t)nsh);
    for (int j = 0; j <= c.nSymbols; j++) {
        const long d = best + (long)j * P;
        if (d + P > n) break;   // the preamble symbol must be there; the frame after it may still be arriving
        const std::vector<cf> Y = symbolBins(z, (int)d, fFrac, Smax);
        std::vector<double> mag((size_t)nb);
        for (int m = 0; m < nb; m++) mag[(size_t)m] = std::abs(Y[(size_t)m]);
        pa[0] = 0;
        for (int m = 0; m + 1 < nb; m++) {
            const std::complex<double> u = std::complex<double>(Y[(size_t)m]) * std::conj(std::complex<double>(Y[(size_t)m + 1]));
            ur[(size_t)m] = u.real(); ui[(size_t)m] = u.imag();
            pa[(size_t)m + 1] = pa[(size_t)m] + mag[(size_t)m] * mag[(size_t)m + 1];
        }
        std::fill(ar.begin(), ar.end(), 0.0);
        std::fill(ai.begin(), ai.end(), 0.0);
        for (int k = 0; k + 1 < K; k++) {
            const double w = ws[(size_t)k];
            const double* pr = ur.data() + k;
            const double* pi = ui.data() + k;
            double* xr = ar.data();
            double* xi = ai.data();
            for (int i = 0; i < nsh; i++) { xr[i] += w * pr[i]; xi[i] += w * pi[i]; }
        }
        for (int sh = -Smax; sh <= Smax; sh++) {
            const int i = sh + Smax;
            const double nrm = (pa[(size_t)(i + K - 1)] - pa[(size_t)i]) + 1e-20;
            const double mt = std::hypot(ar[(size_t)i], ai[(size_t)i]) / nrm;
            // pairs is always K - 1 here, so the rank is the metric itself
            if (mt > bestRank) { bestRank = mt; bestMetric = mt; bestStart = d; bestCfo = fFrac + sh * L_.spacingHz(); }
        }
    }
    acq.metric = (float)bestMetric;
    acq.found = bestMetric > 0.3;
    acq.frameStart = (int)bestStart;
    acq.cfoHz = bestCfo;
    return acq;
}

OfdmFrame OfdmReceiver::demodulateFrame(const std::vector<cf>& z, int start, double cfoHz) const { return demod(z, start, cfoHz, nullptr); }
OfdmFrame OfdmReceiver::demodulateFrameAided(const std::vector<cf>& z, int start, double cfoHz, const OfdmAid& aid) const { return demod(z, start, cfoHz, &aid); }

OfdmFrame OfdmReceiver::demod(const std::vector<cf>& z, int start, double cfoHz, const OfdmAid* aid) const {
    const OfdmConfig& c = L_.cfg();
    const int K = c.numCarriers, T = c.nSymbols, P = L_.symbolLen(), bps = c.bitsPerCell;
    OfdmFrame fr;
    double resid = 0;
    std::vector<std::vector<cf>> Y;
    std::vector<std::vector<cf>> Hk;   // time interpolated estimate per symbol at knot carriers (valid where known)
    std::vector<std::vector<uint8_t>> known;
    double sigma2 = 1e-6;
    double theta = 0, omega = 0, rho = 0;
    const double kc = 0.5 * (K - 1);

    for (int pass = 0; pass < 2; pass++) {
        Y.assign(T + 1, {});
        for (int t = 0; t <= T; t++) Y[t] = symbolBins(z, start + t * P, cfoHz);
        // pilot estimates
        std::vector<cf> pre(K);
        for (int k = 0; k < K; k++) pre[k] = Y[0][k] / L_.preambleValue(k);
        std::complex<double> sl = 0;
        for (int k = 0; k + 1 < K; k++) sl += std::complex<double>(pre[k + 1]) * std::conj(std::complex<double>(pre[k]));
        theta = std::arg(sl);
        auto unslope = [&](cf h, int k) { return h * cf((float)std::cos(-theta * k), (float)std::sin(-theta * k)); };
        // knots per carrier in time: (t, value, boost)
        struct Knot { int t; cf h; float b; };
        std::vector<std::vector<Knot>> kn(K);
        for (int k = 0; k < K; k++) kn[k].push_back({0, unslope(pre[k], k), 1.f});
        for (int s = 0; s < T; s++)
            for (int k = 0; k < K; k++)
                if (L_.isPilot(s, k)) {
                    const cf p = L_.pilotValue(s, k);
                    kn[k].push_back({s + 1, unslope(Y[s + 1][k] / p, k), std::abs(p)});
                }
        // Phase of the knots over time, phi(t, k) = omega t + rho t (k - kc): omega is the carrier offset left (radians per symbol, at the
        // band centre), rho the change of the timing slope per symbol, which is the sampling clock error of the tuner (a few ppm to 50 ppm
        // moves the symbol start by 0.07 samples per symbol and so tilts the phase across the band by an amount that grows with time).
        // Least squares over the phase rate of every pair of neighbouring knots of a carrier, weighted by their magnitude.

        double sw = 0, swx = 0, swxx = 0, swr = 0, swxr = 0, nsum = 0, ncount = 0;
        for (int k = 0; k < K; k++)
            for (size_t i = 1; i < kn[k].size(); i++) {
                const Knot &a = kn[k][i - 1], &b = kn[k][i];
                const cf d = b.h * std::conj(a.h);
                const double w = std::abs(d), x = k - kc, r = std::arg(d) / (b.t - a.t);
                sw += w; swx += w * x; swxx += w * x * x; swr += w * r; swxr += w * x * r;
            }
        const double det = sw * swxx - swx * swx;
        rho = det > 1e-12 ? (sw * swxr - swx * swr) / det : 0;
        omega = sw > 0 ? (swr - rho * swx) / sw : 0;   // radians per symbol
        resid = omega * c.fs / (2 * kPi * P);
        auto derot = [&](const Knot& kt, int k) { const double a = -(omega + rho * (k - kc)) * kt.t; return kt.h * cf((float)std::cos(a), (float)std::sin(a)); };
        for (int k = 0; k < K; k++)
            for (size_t i = 1; i < kn[k].size(); i++) {
                const Knot &a = kn[k][i - 1], &b = kn[k][i];
                const cf dh = derot(b, k) - derot(a, k);
                nsum += std::norm(dh) / (1.0 / (a.b * a.b) + 1.0 / (b.b * b.b));
                ncount += 1;
            }
        sigma2 = std::max(ncount > 0 ? nsum / ncount : 1e-3, 1e-9);

        // time interpolation to every symbol at carriers with data-symbol pilots
        Hk.assign(T + 1, std::vector<cf>(K));
        known.assign(T + 1, std::vector<uint8_t>(K, 0));
        for (int k = 0; k < K; k++) {
            if (kn[k].size() < 2) continue;
            size_t seg = 0;
            for (int t = 1; t <= T; t++) {
                while (seg + 2 < kn[k].size() && kn[k][seg + 1].t < t) seg++;
                const Knot &a = kn[k][seg], &b = kn[k][seg + 1];
                const cf ha = derot(a, k), hb = derot(b, k);
                cf h;
                if (t <= a.t) h = ha;
                else if (t >= b.t) h = hb;
                else { const float u = (float)(t - a.t) / (float)(b.t - a.t); h = ha * (1.f - u) + hb * u; }
                // use the preamble knot only as an anchor when it is the sole neighbour on one side
                const double rot = (omega + rho * (k - kc)) * t;
                Hk[t][k] = h * cf((float)std::cos(rot), (float)std::sin(rot));
                known[t][k] = 1;
            }
        }
        if (std::abs(resid) < 0.4 || pass == 1) break;
        cfoHz += resid;   // second pass with the corrected offset
    }
    fr.residualCfoHz = resid;
    // The window starts cpLen - cpLen / 4 samples before the useful part, which shows up as a constant slope: not a timing error.
    fr.timingSamples = -theta * c.fftSize / (2 * kPi) - (double)(c.cpLen - c.cpLen / 4);

    // frequency interpolation and equalisation
    std::vector<std::vector<cf>> H(T + 1, std::vector<cf>(K));
    for (int t = 1; t <= T; t++) {
        std::vector<int> kt;
        for (int k = 0; k < K; k++) if (known[t][k]) kt.push_back(k);
        if (kt.empty()) continue;
        size_t seg = 0;
        for (int k = 0; k < K; k++) {
            cf h;
            if (k <= kt.front()) h = Hk[t][kt.front()];
            else if (k >= kt.back()) h = Hk[t][kt.back()];
            else {
                while (seg + 1 < kt.size() && kt[seg + 1] < k) seg++;
                const int k0 = kt[seg], k1 = kt[seg + 1];
                const float u = (float)(k - k0) / (float)(k1 - k0);
                h = Hk[t][k0] * (1.f - u) + Hk[t][k1] * u;
            }
            H[t][k] = h * cf((float)std::cos(theta * k), (float)std::sin(theta * k));
        }
    }
    const auto& cells = L_.cells();
    if (aid && aid->cells && aid->known) {
        // raw estimates at pilots and known data cells, with the slope and the per symbol rotation removed so they are smooth
        std::vector<std::vector<cf>> D(T + 1, std::vector<cf>(K, cf(0, 0)));
        std::vector<std::vector<float>> W(T + 1, std::vector<float>(K, 0.f));
        auto put = [&](int t, int k, cf x, float w) {
            const double a = -(theta * k + (omega + rho * (k - kc)) * t);
            D[t][k] = Y[t][k] / x * cf((float)std::cos(a), (float)std::sin(a));
            W[t][k] = w;
        };
        for (int s = 0; s < T; s++)
            for (int k = 0; k < K; k++)
                if (L_.isPilot(s, k)) { const cf p = L_.pilotValue(s, k); put(s + 1, k, p, std::norm(p)); }
        for (size_t j = 0; j < cells.size(); j++)
            if ((*aid->known)[j]) put(cells[j].sym + 1, cells[j].car, (*aid->cells)[j], 1.f);
        const int th = aid->timeHalf, fh = aid->freqHalf;
        std::vector<std::vector<cf>> H2(T + 1, std::vector<cf>(K));
        for (int t = 1; t <= T; t++)
            for (int k = 0; k < K; k++) {
                cf acc(0, 0);
                float ws = 0;
                for (int dt = -th; dt <= th; dt++) {
                    const int tt = t + dt;
                    if (tt < 1 || tt > T) continue;
                    for (int dk = -fh; dk <= fh; dk++) {
                        const int kk = k + dk;
                        if (kk < 0 || kk >= K || W[tt][kk] <= 0) continue;
                        const float w = W[tt][kk] * (float)((th + 1 - std::abs(dt)) * (fh + 1 - std::abs(dk)));
                        acc += D[tt][kk] * w;
                        ws += w;
                    }
                }
                if (ws > 0) {
                    const double a = theta * k + (omega + rho * (k - kc)) * t;
                    H2[t][k] = acc / ws * cf((float)std::cos(a), (float)std::sin(a));
                } else H2[t][k] = H[t][k];
            }
        H = H2;
        // noise of the refined estimate: residual of the raw estimates against the smooth ones
        double ns = 0, nc = 0;
        for (size_t j = 0; j < cells.size(); j++)
            if ((*aid->known)[j]) {
                const int t = cells[j].sym + 1, k = cells[j].car;
                ns += std::norm(Y[t][k] - H[t][k] * (*aid->cells)[j]);
                nc += 1;
            }
        if (nc > 20 && !aid->keepNoise) sigma2 = std::max(ns / nc * 1.1, 1e-9);
    }
    fr.llr.assign(cells.size() * bps, 0.f);
    fr.eqCells.resize(cells.size());
    fr.cellNoiseVar.resize(cells.size());
    double pw = 0;
    for (size_t j = 0; j < cells.size(); j++) {
        const int t = cells[j].sym + 1, k = cells[j].car;
        const cf h = H[t][k];
        const float h2 = std::max(std::norm(h), 1e-12f);
        const cf x = Y[t][k] / h;
        fr.eqCells[j] = x;
        fr.cellNoiseVar[j] = (float)(sigma2 * 1.25) / h2;
        qamDemap(x, fr.cellNoiseVar[j], bps, &fr.llr[j * bps]);
        pw += h2;
    }
    fr.snrDb = (float)(10 * std::log10(std::max(pw / std::max<size_t>(cells.size(), 1), 1e-20) / sigma2));
    return fr;
}

}  // namespace dect2::kaalm
