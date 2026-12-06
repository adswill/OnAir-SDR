// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "drm_sbrps.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace dect2 { namespace drm { namespace sbr {
namespace {
typedef std::complex<float> cf;
constexpr int N = kQmfSlots;             // 30 slots
constexpr int kBands = 71, kAp = 30, kShort = 42, kPar = 20;
const double kPi = 3.14159265358979323846;

const int8_t kKToI[kBands] = {           // hybrid sub-subband -> parameter band (ISO 14496-3 table 8.48)
     1,  0,  0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10, 11, 12, 13, 14, 14, 15,
    15, 15, 16, 16, 16, 16, 17, 17, 17, 17, 17, 18, 18, 18, 18, 18, 18, 18, 18,
    18, 18, 18, 18, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19,
    19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19, 19};

struct Tab {
    cf f8[8][13];                        // QMF band 0: 8 complex filters of 13 taps (tap j is the slot offset j - 6)
    float w[7];                          // bands 1 and 2: real filter by |offset|
    cf phi[kAp], q[kAp][3];
    float ha[46][8][4], hb[46][8][4];
    Tab() {
        static const double g0[7] = {0.00746082949812, 0.02270420949825, 0.04546865930473, 0.07266113929591, 0.09885108575264, 0.11793710567217, 0.125};
        for (int q8 = 0; q8 < 8; q8++) for (int j = 0; j < 13; j++) {
            const int m = j - 6; const double th = 2 * kPi * (q8 + 0.5) * m / 8.0, g = g0[6 - std::abs(m)];
            f8[q8][j] = cf((float)(g * std::cos(th)), (float)(-g * std::sin(th)));
        }
        w[0] = 0.5f; w[1] = 0.30596630545168f; w[2] = 0; w[3] = -0.07293139167538f; w[4] = 0; w[5] = 0.01899487526049f; w[6] = 0;
        static const int fc[10] = {-3, -1, 1, 3, 5, 7, 10, 14, 18, 22};
        static const double links[3] = {0.43, 0.75, 0.347};
        for (int k = 0; k < kAp; k++) {
            const double f = k < 10 ? fc[k] * 0.125 : k - 6.5;
            for (int m = 0; m < 3; m++) q[k][m] = cf((float)std::cos(-kPi * links[m] * f), (float)std::sin(-kPi * links[m] * f));
            phi[k] = cf((float)std::cos(-kPi * 0.39 * f), (float)std::sin(-kPi * 0.39 * f));
        }
        static const double iidDq[46] = {
            0.05623413251903, 0.12589254117942, 0.19952623149689, 0.31622776601684, 0.44668359215096, 0.63095734448019, 0.79432823472428, 1,
            1.25892541179417, 1.58489319246111, 2.23872113856834, 3.16227766016838, 5.01187233627272, 7.94328234724282, 17.7827941003892,
            0.00316227766017, 0.00562341325190, 0.01, 0.01778279410039, 0.03162277660168, 0.05623413251903, 0.07943282347243, 0.11220184543020,
            0.15848931924611, 0.22387211385683, 0.31622776601684, 0.39810717055350, 0.50118723362727, 0.63095734448019, 0.79432823472428, 1,
            1.25892541179417, 1.58489319246111, 1.99526231496888, 2.51188643150958, 3.16227766016838, 4.46683592150963, 6.30957344480193,
            8.91250938133745, 12.5892541179417, 17.7827941003892, 31.6227766016838, 56.2341325190349, 100, 177.827941003892, 316.227766016837};
        static const double iccInv[8] = {1, 0.937, 0.84118, 0.60092, 0.36764, 0, -0.589, -1};
        static const double acosInv[8] = {0, 0.35685527, 0.57133466, 0.92614472, 1.1943263, kPi / 2, 2.2006171, kPi};
        for (int i = 0; i < 46; i++) {
            const double c = iidDq[i], c1 = std::sqrt(2.0) / std::sqrt(1 + c * c), c2 = c * c1;
            for (int j = 0; j < 8; j++) {
                double al = 0.5 * acosInv[j], be = al * (c1 - c2) / std::sqrt(2.0);
                ha[i][j][0] = (float)(c2 * std::cos(be + al)); ha[i][j][1] = (float)(c1 * std::cos(be - al));
                ha[i][j][2] = (float)(c2 * std::sin(be + al)); ha[i][j][3] = (float)(c1 * std::sin(be - al));
                const double rho = std::max(iccInv[j], 0.05);
                double alpha = 0.5 * std::atan2(2 * c * rho, c * c - 1);
                double mu = c + 1 / c; mu = std::sqrt(1 + (4 * rho * rho - 4) / (mu * mu));
                const double gamma = std::atan(std::sqrt((1 - mu) / (1 + mu)));
                if (alpha < 0) alpha += kPi / 2;
                hb[i][j][0] = (float)(std::sqrt(2.0) * std::cos(alpha) * std::cos(gamma)); hb[i][j][1] = (float)(std::sqrt(2.0) * std::sin(alpha) * std::cos(gamma));
                hb[i][j][2] = (float)(-std::sqrt(2.0) * std::sin(alpha) * std::sin(gamma)); hb[i][j][3] = (float)(std::sqrt(2.0) * std::cos(alpha) * std::sin(gamma));
            }
        }
    }
};
const Tab& tab() { static const Tab t; return t; }

// parameters of one frame mapped to the 20 band layout
void map20(const int8_t* par, int nr, int8_t* o) {
    if (nr == 20) { std::memcpy(o, par, 20); return; }
    if (nr == 10) { for (int b = 0; b < 10; b++) o[2 * b] = o[2 * b + 1] = par[b]; return; }
    o[0] = (int8_t)((2 * par[0] + par[1]) / 3);  o[1] = (int8_t)((par[1] + 2 * par[2]) / 3);
    o[2] = (int8_t)((2 * par[3] + par[4]) / 3);  o[3] = (int8_t)((par[4] + 2 * par[5]) / 3);
    o[4] = (int8_t)((par[6] + par[7]) / 2);      o[5] = (int8_t)((par[8] + par[9]) / 2);
    o[6] = par[10]; o[7] = par[11];
    o[8] = (int8_t)((par[12] + par[13]) / 2);    o[9] = (int8_t)((par[14] + par[15]) / 2);
    o[10] = par[16]; o[11] = par[17]; o[12] = par[18]; o[13] = par[19];
    o[14] = (int8_t)((par[20] + par[21]) / 2);   o[15] = (int8_t)((par[22] + par[23]) / 2);
    o[16] = (int8_t)((par[24] + par[25]) / 2);   o[17] = (int8_t)((par[26] + par[27]) / 2);
    o[18] = (int8_t)((par[28] + par[29] + par[30] + par[31]) / 4); o[19] = (int8_t)((par[32] + par[33]) / 2);
}
}

Ps::Ps() { reset(); }

void Ps::reset() {
    std::memset(hist_, 0, sizeof hist_); std::memset(sHist_, 0, sizeof sHist_); std::memset(ap_, 0, sizeof ap_);
    std::memset(peak_, 0, sizeof peak_); std::memset(smooth_, 0, sizeof smooth_); std::memset(diffSmooth_, 0, sizeof diffSmooth_);
    std::memset(hPrev_, 0, sizeof hPrev_); hasPrev_ = false; t_ = 0;
}

void Ps::process(const cf (*q)[64], const PsData* ps, cf (*l)[64], cf (*r)[64]) {
    const Tab& T = tab();
    static thread_local cf seq[N + 12][64];
    static thread_local cf s[kBands][N], d[kBands][N];
    std::memcpy(seq, hist_, sizeof hist_);
    std::memcpy(seq[12], q, sizeof(cf) * 64 * N);
    std::memcpy(hist_, seq[N], sizeof hist_);
    // hybrid analysis: output slot i is the input slot i - 6
    for (int i = 0; i < N; i++) {
        cf tmp[8];
        for (int b = 0; b < 8; b++) { cf a(0, 0); for (int j = 0; j < 13; j++) a += T.f8[b][j] * seq[i + j][0]; tmp[b] = a; }
        s[0][i] = tmp[6]; s[1][i] = tmp[7]; s[2][i] = tmp[0]; s[3][i] = tmp[1]; s[4][i] = tmp[2] + tmp[5]; s[5][i] = tmp[3] + tmp[4];
        for (int band = 1; band <= 2; band++) {
            cf in = T.w[0] * seq[i + 6][band], op(0, 0);
            for (int m = 1; m <= 5; m += 2) op += T.w[m] * (seq[i + 6 + m][band] + seq[i + 6 - m][band]);
            if (band == 1) { s[7][i] = in + op; s[6][i] = in - op; } else { s[8][i] = in + op; s[9][i] = in - op; }
        }
        for (int k = 3; k < 64; k++) s[k + 7][i] = seq[i + 6][k];
    }
    // parameters of this frame
    int numEnv = 1, border[kMaxPsEnv + 1] = {-1, N - 1, 0, 0, 0, 0}, quant = 0, iccMode = 0;
    int8_t iid[kMaxPsEnv][kPar] = {{0}}, icc[kMaxPsEnv][kPar] = {{0}};
    if (ps && ps->start) {
        quant = ps->iidQuant; iccMode = ps->iccMode;
        if (ps->present) {
            numEnv = std::min(ps->numEnv, (int)kMaxPsEnv);
            for (int e = 0; e <= numEnv; e++) border[e] = ps->border[e];
            for (int e = 0; e < numEnv; e++) { map20(ps->iid[e], ps->nrIid, iid[e]); map20(ps->icc[e], ps->nrIcc, icc[e]); }
        } else {                                              // no payload: keep the last envelope
            const int last = std::max(std::min(ps->numEnv, (int)kMaxPsEnv) - 1, 0);
            map20(ps->iid[last], ps->nrIid, iid[0]); map20(ps->icc[last], ps->nrIcc, icc[0]);
        }
    }
    // decorrelator
    float gain[kPar][N];
    {
        float pw[kPar][N] = {{0}};
        for (int k = 0; k < kBands; k++) for (int n = 0; n < N; n++) pw[kKToI[k]][n] += std::norm(s[k][n]);
        for (int i = 0; i < kPar; i++) for (int n = 0; n < N; n++) {
            peak_[i] = std::max(0.76592833836465f * peak_[i], pw[i][n]);
            smooth_[i] += 0.25f * (pw[i][n] - smooth_[i]);
            diffSmooth_[i] += 0.25f * (peak_[i] - pw[i][n] - diffSmooth_[i]);
            const float den = 1.5f * diffSmooth_[i];
            gain[i][n] = den > smooth_[i] ? smooth_[i] / den : 1.0f;
        }
    }
    static const float a[3] = {0.65143905753106f, 0.56471812200776f, 0.48954165955695f};
    for (int k = 0; k < kBands; k++) {
        cf ext[14 + N];
        std::memcpy(ext, sHist_[k], sizeof sHist_[k]); std::memcpy(ext + 14, s[k], sizeof(cf) * N);
        const int b = kKToI[k];
        if (k < kAp) {
            const float slope = std::min(std::max(1.0f - 0.05f * (float)(k - 10), 0.0f), 1.0f);
            for (int n = 0; n < N; n++) {
                cf in = ext[14 + n - 2] * T.phi[k];
                const unsigned t = t_ + (unsigned)n;
                for (int m = 0; m < 3; m++) {
                    const float ag = a[m] * slope;
                    const cf ld = ap_[k][m][(t - 3 - (unsigned)m) & 7], old = in;
                    in = ld * T.q[k][m] - ag * old;
                    ap_[k][m][t & 7] = old + ag * in;
                }
                d[k][n] = gain[b][n] * in;
            }
        } else {
            const int dl = k < kShort ? 14 : 1;
            for (int n = 0; n < N; n++) d[k][n] = gain[b][n] * ext[14 + n - dl];
        }
        std::memcpy(sHist_[k], ext + N, sizeof sHist_[k]);
    }
    t_ += N;
    // stereo mixing: s and d are overwritten by the left and right hybrid signals
    float H[kMaxPsEnv + 1][kPar][4];
    for (int e = 0; e < numEnv; e++)
        for (int b = 0; b < kPar; b++) {
            const int ii = std::min(std::max(iid[e][b] + 7 + 23 * quant, 0), 45), ic = std::min(std::max((int)icc[e][b], 0), 7);
            const float* h = iccMode < 3 ? T.ha[ii][ic] : T.hb[ii][ic];
            for (int j = 0; j < 4; j++) H[e + 1][b][j] = h[j];
        }
    if (!hasPrev_) for (int b = 0; b < kPar; b++) for (int j = 0; j < 4; j++) hPrev_[b][j] = H[1][b][j];
    for (int b = 0; b < kPar; b++) for (int j = 0; j < 4; j++) H[0][b][j] = hPrev_[b][j];
    for (int e = 0; e < numEnv; e++) {
        const int start = border[e], stop = border[e + 1];
        if (stop <= start) continue;
        for (int k = 0; k < kBands; k++) {
            const int b = kKToI[k];
            float h[4], st[4];
            for (int j = 0; j < 4; j++) { h[j] = H[e][b][j]; st[j] = (H[e + 1][b][j] - h[j]) / (float)(stop - start); }
            for (int n = start + 1; n <= stop && n < N; n++) {
                for (int j = 0; j < 4; j++) h[j] += st[j];
                const cf sv = s[k][n], dv = d[k][n];
                s[k][n] = h[0] * sv + h[2] * dv;             // left
                d[k][n] = h[1] * sv + h[3] * dv;             // right
            }
        }
    }
    for (int b = 0; b < kPar; b++) for (int j = 0; j < 4; j++) hPrev_[b][j] = H[numEnv][b][j];
    hasPrev_ = true;
    // hybrid synthesis
    for (int n = 0; n < N; n++) {
        cf sl[3] = {{0, 0}, {0, 0}, {0, 0}}, sr[3] = {{0, 0}, {0, 0}, {0, 0}};
        for (int k = 0; k < 6; k++) { sl[0] += s[k][n]; sr[0] += d[k][n]; }
        sl[1] = s[6][n] + s[7][n]; sr[1] = d[6][n] + d[7][n];
        sl[2] = s[8][n] + s[9][n]; sr[2] = d[8][n] + d[9][n];
        for (int k = 0; k < 3; k++) { l[n][k] = sl[k]; r[n][k] = sr[k]; }
        for (int k = 3; k < 64; k++) { l[n][k] = s[k + 7][n]; r[n][k] = d[k + 7][n]; }
    }
}

}}} // namespace
