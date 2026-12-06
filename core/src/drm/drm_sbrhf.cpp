// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "drm_sbrhf.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 { namespace drm { namespace sbr {
namespace {
typedef std::complex<float> cf;

struct Patches { int n = 0, num[6] = {0}, start[6] = {0}; };

Patches makePatches(int sbrRate, const Tables& t) {
    Patches p;
    const int nMaster = (int)t.master.size() - 1;
    if (nMaster < 1) return p;
    int msb = t.k0, usb = t.kx, k, sb = 0;
    const int goal = (2048000 + sbrRate / 2) / sbrRate;
    if (goal < t.kx + t.M) { k = 0; while (k < nMaster && t.master[(size_t)k] < goal) k++; } else k = nMaster;
    int guard = 0;
    do {
        int j = k + 1, odd;
        do { j--; sb = t.master[(size_t)j]; odd = (sb + t.k0) & 1; } while (sb > t.k0 - 1 + msb - odd && j > 0);
        const int num = std::max(sb - usb, 0);
        if (p.n < 6) { p.num[p.n] = num; p.start[p.n] = t.k0 - odd - num; }
        if (num > 0) { usb = sb; msb = sb; if (p.n < 6) p.n++; } else msb = t.kx;
        if (t.master[(size_t)k] - sb < 3) k = nMaster;
    } while (sb != t.kx + t.M && ++guard < 16);
    if (p.n > 1 && p.num[p.n - 1] < 3) p.n--;
    if (p.n > 5) p.n = 5;
    return p;
}

// limiter band borders (absolute QMF band numbers)
std::vector<int> limiterTable(const Header& h, const Tables& t, const Patches& p) {
    std::vector<int> f;
    if (h.limiterBands == 0) { f.push_back(t.low.front()); f.push_back(t.low.back()); return f; }
    const double lpo = h.limiterBands == 1 ? 1.2 : h.limiterBands == 2 ? 2.0 : 3.0;
    std::vector<int> borders; int s = t.kx; borders.push_back(s);
    for (int i = 0; i < p.n; i++) { s += p.num[i]; borders.push_back(s); }
    f = t.low;
    for (int i = 1; i < p.n; i++) f.push_back(borders[(size_t)i]);
    std::sort(f.begin(), f.end());
    auto isBorder = [&](int v) { for (size_t i = 1; i + 1 < borders.size(); i++) if (borders[i] == v) return true; return false; };
    size_t k = 1;
    while (k < f.size()) {
        const double oct = f[k - 1] > 0 && f[k] > 0 ? std::log2((double)f[k] / (double)f[k - 1]) : 0.0;
        if (oct * lpo < 0.49) {
            if (f[k] == f[k - 1]) f.erase(f.begin() + (long)k);
            else if (!isBorder(f[k])) f.erase(f.begin() + (long)k);
            else if (!isBorder(f[k - 1])) f.erase(f.begin() + (long)(k - 1));
            else k++;
        } else k++;
    }
    return f;
}
}

Chain::Chain() { reset(); }

void Chain::reset() {
    ana_ = QmfAnalysis32(); syn_ = QmfSynthesis64(); synR_ = QmfSynthesis64(); ps_.reset();
    std::memset(xl_, 0, sizeof xl_); std::memset(y_, 0, sizeof y_); std::memset(yValid_, 0, sizeof yValid_);
    std::memset(bwOld_, 0, sizeof bwOld_); std::memset(gHist_, 0, sizeof gHist_); std::memset(qHist_, 0, sizeof qHist_);
    std::memset(prevSinus_, 0, sizeof prevSinus_);
    histValid_ = false; noiseBase_ = 0; sineBase_ = 0;
}

void Chain::prepare(const float* core, const Tables* tp, const Header* hp, const Channel* chp, const float (*envLin)[kMaxBands], const float (*noiseLin)[kMaxNoise]) {
    for (int i = 0; i < 8; i++) std::memcpy(xl_[i], xl_[i + 30], sizeof xl_[i]);
    for (int s = 0; s < kQmfSlots; s++) {
        float in[32];
        for (int i = 0; i < 32; i++) in[i] = core[s * 32 + i] * 32768.0f;
        ana_.slot(in, xl_[8 + s]);
    }
    static thread_local cf yy[36][64];
    bool yv[36];
    for (int i = 0; i < 36; i++) { yv[i] = false; for (int k = 0; k < 64; k++) yy[i][k] = cf(0, 0); }
    for (int i = 0; i < 6; i++) { yv[i] = yValid_[30 + i]; if (yv[i]) std::memcpy(yy[i], y_[30 + i], sizeof yy[i]); }
    for (int i = 0; i < 36; i++) yValid_[i] = false;
    int kLow = 32;

    const bool valid = tp && hp && chp && envLin && noiseLin && tp->M > 0 && tp->nHigh > 0 && tp->nLow > 0 && tp->nNoise > 0 && chp->numEnv > 0 &&
                       2 * chp->tEnv[chp->numEnv] <= 36 && 2 * chp->tEnv[chp->numEnv] >= 30 && 2 * chp->tEnv[0] >= 0 && tp->kx + tp->M <= 64 && tp->kx <= 32;
    if (tp && tp->kx > 0 && tp->kx <= 32) kLow = tp->kx;
    if (valid) {
        const Tables& t = *tp; const Header& h = *hp; const Channel& c = *chp;
        const int M = t.M, kx = t.kx, i0 = 2 * c.tEnv[0], i1 = 2 * c.tEnv[c.numEnv];
        const Patches pat = makePatches(rate_, t);
        const std::vector<int> lim = limiterTable(h, t, pat);
        // chirp factors
        float bw[kMaxNoise];
        for (int g = 0; g < t.nNoise && g < kMaxNoise; g++) {
            const int cur = c.invf[g] & 3, prev = c.invfPrev[g] & 3;
            float v = (cur + prev == 1) ? 0.6f : (cur == 0 ? 0.0f : cur == 1 ? 0.75f : cur == 2 ? 0.9f : 0.98f);
            v = v < bwOld_[g] ? 0.75f * v + 0.25f * bwOld_[g] : 0.90625f * v + 0.09375f * bwOld_[g];
            if (v < 0.015625f) v = 0;
            bw[g] = std::min(v, 0.99609375f);
        }
        // HF generation
        static thread_local cf xh[64][36];
        for (int k = 0; k < 64; k++) for (int i = 0; i < 36; i++) xh[k][i] = cf(0, 0);
        int off = 0;
        for (int pi = 0; pi < pat.n; pi++) {
            for (int q = 0; q < pat.num[pi]; q++) {
                const int k = kx + off + q, src = pat.start[pi] + q;
                if (k >= kx + M || src < 0 || src > 31) continue;
                cf p01(0, 0), p02(0, 0), p12(0, 0); float p11 = 0, p22 = 0;
                for (int n = 2; n < 38; n++) {
                    const cf x0 = xl_[n][src], x1 = xl_[n - 1][src], x2 = xl_[n - 2][src];
                    p01 += x0 * std::conj(x1); p02 += x0 * std::conj(x2); p12 += x1 * std::conj(x2);
                    p11 += std::norm(x1); p22 += std::norm(x2);
                }
                const float d = p11 * p22 - std::norm(p12) / (1.0f + 1e-6f);
                cf a1 = d == 0 ? cf(0, 0) : (p01 * p12 - p02 * p11) / d;
                cf a0 = p11 == 0 ? cf(0, 0) : -(p01 + a1 * std::conj(p12)) / p11;
                if (std::norm(a0) >= 16 || std::norm(a1) >= 16) a0 = a1 = cf(0, 0);
                int g = 0;
                while (g + 1 < t.nNoise && k >= t.noise[(size_t)g + 1]) g++;
                const float b = bw[std::min(g, kMaxNoise - 1)];
                const cf c0 = a0 * b, c1 = a1 * b * b;
                for (int i = i0; i < i1; i++) xh[k][i] = xl_[i + 2][src] + c0 * xl_[i + 1][src] + c1 * xl_[i][src];
            }
            off += pat.num[pi];
        }
        for (int g = 0; g < t.nNoise && g < kMaxNoise; g++) bwOld_[g] = bw[g];

        // HF adjustment
        static const float kLimG[4] = {0.70795f, 1.0f, 1.41254f, 1e10f};
        static const float hs[5] = {0.33333f, 0.30150f, 0.21817f, 0.11516f, 0.03183f};
        static thread_local float gt[40][kMaxBands], qt[40][kMaxBands];
        for (int j = 0; j < 4; j++) for (int m = 0; m < kMaxBands; m++) { gt[j][m] = gHist_[j][m]; qt[j][m] = qHist_[j][m]; }
        bool sLast[kMaxBands] = {false};
        for (int e = 1; e <= c.numEnv; e++) {
            const int s0 = 2 * c.tEnv[e - 1], s1 = 2 * c.tEnv[e], ns = s1 - s0;
            const std::vector<int>& tab = c.freqRes[e] ? t.high : t.low;
            const int nb = c.freqRes[e] ? t.nHigh : t.nLow;
            const int nq = (c.numNoise == 2 && c.tEnv[e - 1] >= c.tNoise[1]) ? 2 : 1;
            float eo[kMaxBands], ec[kMaxBands], qo[kMaxBands], G[kMaxBands], qM[kMaxBands], sM[kMaxBands];
            bool sf[kMaxBands] = {false};
            for (int m = 0; m < M; m++) {
                const int k = kx + m;
                int b = 0; while (b + 1 < nb && k >= tab[(size_t)b + 1]) b++;
                int g = 0; while (g + 1 < t.nNoise && k >= t.noise[(size_t)g + 1]) g++;
                eo[m] = envLin[e][b]; qo[m] = noiseLin[nq][std::min(g, kMaxNoise - 1)];
                float s = 0; for (int i = s0; i < s1; i++) s += std::norm(xh[k][i]);
                ec[m] = s / (float)ns;
            }
            if (!h.interpolFreq)                                       // average over each band of the table
                for (int b = 0; b < nb; b++) {
                    float s = 0; int cnt = 0;
                    for (int k = tab[(size_t)b]; k < tab[(size_t)b + 1]; k++) if (k - kx >= 0 && k - kx < M) { s += ec[k - kx]; cnt++; }
                    if (cnt) for (int k = tab[(size_t)b]; k < tab[(size_t)b + 1]; k++) if (k - kx >= 0 && k - kx < M) ec[k - kx] = s / (float)cnt;
                }
            if (c.addHarmonicFlag)
                for (int b = 0; b < t.nHigh; b++) if (c.addHarmonic[b]) {
                    const int m = (t.high[(size_t)b] + t.high[(size_t)b + 1]) / 2 - kx;
                    if (m >= 0 && m < M && ((e - 1) >= c.lA || prevSinus_[m])) sf[m] = true;
                }
            for (int m = 0; m < M; m++) {
                G[m] = std::sqrt(sf[m] ? eo[m] / (1 + ec[m]) * qo[m] / (1 + qo[m]) : eo[m] / ((1 + ec[m]) * (1 + qo[m])));
                qM[m] = std::sqrt(eo[m] * qo[m] / (1 + qo[m]));
                sM[m] = sf[m] ? std::sqrt(eo[m] / (1 + qo[m])) : 0.f;
            }
            for (size_t b = 0; b + 1 < lim.size(); b++) {
                const int m0 = std::max(lim[b] - kx, 0), m1 = std::min(lim[b + 1] - kx, M);
                if (m0 >= m1) continue;
                float se = 0, sc = 0;
                for (int m = m0; m < m1; m++) { se += eo[m]; sc += ec[m]; }
                const float gmax = std::min(std::sqrt((1e-12f + se) / (1e-12f + sc)) * kLimG[h.limiterGains & 3], 1e5f);
                float den = 1e-12f;
                for (int m = m0; m < m1; m++) {
                    if (G[m] > gmax) { qM[m] = qM[m] * gmax / G[m]; G[m] = gmax; }
                    den += ec[m] * G[m] * G[m] + sM[m] * sM[m] + (sf[m] ? 0.f : qM[m] * qM[m]);
                }
                const float gb = std::min(std::sqrt(se / den), 1.584893192f);
                for (int m = m0; m < m1; m++) { G[m] *= gb; qM[m] *= gb; sM[m] *= gb; }
            }
            const bool trans = (e - 1) == c.lA || (e - 1) == c.lAPrev;
            const bool smooth = h.smoothingMode == 0 && !trans;
            for (int i = s0; i < s1; i++) {
                for (int m = 0; m < M; m++) { gt[i + 4][m] = G[m]; qt[i + 4][m] = qM[m]; }
                if (!histValid_ && i == s0 && e == 1) { for (int j = 0; j < 4; j++) for (int m = 0; m < M; m++) { gt[j][m] = G[m]; qt[j][m] = qM[m]; } }
                const int sineIdx = (sineBase_ + (i - i0) + 1) & 3;
                static const float pr[4] = {1, 0, -1, 0}, pim[4] = {0, 1, 0, -1};
                for (int m = 0; m < M; m++) {
                    const int k = kx + m;
                    float gf, qf;
                    if (smooth) { gf = qf = 0; for (int n = 0; n < 5; n++) { gf += hs[n] * gt[i + 4 - n][m]; qf += hs[n] * qt[i + 4 - n][m]; } }
                    else { gf = G[m]; qf = qM[m]; }
                    cf y = gf * xh[k][i];
                    if (sf[m]) y += sM[m] * cf(pr[sineIdx], pim[sineIdx] * ((k & 1) ? -1.f : 1.f));
                    else { const int ni = (noiseBase_ + (i - i0) * M + m + 1) & 511; y += qf * cf(kNoiseTab[ni][0], kNoiseTab[ni][1]); }
                    yy[i][k] = y;
                }
                yv[i] = true;
            }
            if (e == c.numEnv) for (int m = 0; m < M; m++) sLast[m] = sf[m];
        }
        for (int j = 0; j < 4; j++) for (int m = 0; m < kMaxBands; m++) { gHist_[j][m] = gt[30 + j][m]; qHist_[j][m] = qt[30 + j][m]; }
        histValid_ = true;
        for (int m = 0; m < kMaxBands; m++) prevSinus_[m] = m < M && sLast[m];
        noiseBase_ = (noiseBase_ + (i1 - i0) * M) & 511;
        sineBase_ = (sineBase_ + (i1 - i0)) & 3;
        for (int i = 0; i < 36; i++) yValid_[i] = yv[i] && i >= 30;
        std::memcpy(y_, yy, sizeof y_);
    } else {
        std::memset(y_, 0, sizeof y_);
    }
    for (int s = 0; s < kQmfSlots; s++)
        for (int k = 0; k < 64; k++) qm_[s][k] = k < kLow ? xl_[s + 2][k] : (yv[s] ? yy[s][k] : cf(0, 0));
}

void Chain::process(const float* core, const Tables* tp, const Header* hp, const Channel* chp, const float (*envLin)[kMaxBands], const float (*noiseLin)[kMaxNoise],
                    float* out) {
    prepare(core, tp, hp, chp, envLin, noiseLin);
    for (int s = 0; s < kQmfSlots; s++) {
        float o[64];
        syn_.slot(qm_[s], o);
        for (int i = 0; i < 64; i++) out[s * 64 + i] = o[i] / 32768.0f;
    }
}

void Chain::processPs(const float* core, const Tables* tp, const Header* hp, const Channel* chp, const float (*envLin)[kMaxBands], const float (*noiseLin)[kMaxNoise],
                      const PsData* ps, float* outL, float* outR) {
    prepare(core, tp, hp, chp, envLin, noiseLin);
    static thread_local cf l[30][64], r[30][64];
    ps_.process(qm_, ps, l, r);
    for (int s = 0; s < kQmfSlots; s++) {
        float o[64];
        syn_.slot(l[s], o);
        for (int i = 0; i < 64; i++) outL[s * 64 + i] = o[i] / 32768.0f;
        synR_.slot(r[s], o);
        for (int i = 0; i < 64; i++) outR[s * 64 + i] = o[i] / 32768.0f;
    }
}

}}} // namespace
