// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "drm_sbrdsp.h"
#include <cmath>
#include <cstring>

namespace dect2 { namespace drm { namespace sbr {
namespace {
constexpr double kPi = 3.14159265358979323846;
struct Trig {
    float ar[32][64], ai[32][64];        // analysis: 2 exp(j pi/64 (k+1/2)(2n-1/2))
    float sr[64][128], si[64][128];      // synthesis: exp(j pi/128 (k+1/2)(2n-255)) / 64 (indexed [k][n])
    Trig() {
        for (int k = 0; k < 32; k++) for (int n = 0; n < 64; n++) {
            double p = kPi / 64.0 * (k + 0.5) * (2 * n - 0.5);
            ar[k][n] = (float)(2.0 * std::cos(p)); ai[k][n] = (float)(2.0 * std::sin(p));
        }
        for (int k = 0; k < 64; k++) for (int n = 0; n < 128; n++) {
            double p = kPi / 128.0 * (k + 0.5) * (2 * n - 255);
            sr[k][n] = (float)(std::cos(p) / 64.0); si[k][n] = (float)(std::sin(p) / 64.0);
        }
    }
};
const Trig& trig() { static const Trig t; return t; }
}

QmfAnalysis32::QmfAnalysis32() { std::memset(x_, 0, sizeof x_); }

void QmfAnalysis32::slot(const float* in32, std::complex<float> out[32]) {
    std::memmove(x_ + 32, x_, sizeof(float) * 288);
    for (int i = 0; i < 32; i++) x_[i] = in32[31 - i];
    float u[64];
    for (int n = 0; n < 64; n++) {
        float s = 0;
        for (int j = 0; j < 5; j++) s += kQmfWindow[2 * (n + 64 * j)] * x_[n + 64 * j];
        u[n] = s;
    }
    const Trig& T = trig();
    for (int k = 0; k < 32; k++) {
        float re = 0, im = 0;
        for (int n = 0; n < 64; n++) { re += u[n] * T.ar[k][n]; im += u[n] * T.ai[k][n]; }
        out[k] = std::complex<float>(re, im);
    }
}

QmfSynthesis64::QmfSynthesis64() { std::memset(v_, 0, sizeof v_); }

void QmfSynthesis64::slot(const std::complex<float> in[64], float out64[64]) {
    std::memmove(v_ + 128, v_, sizeof(float) * 1152);
    const Trig& T = trig();
    for (int n = 0; n < 128; n++) {
        float s = 0;
        for (int k = 0; k < 64; k++) s += in[k].real() * T.sr[k][n] - in[k].imag() * T.si[k][n];
        v_[n] = s;
    }
    for (int k = 0; k < 64; k++) {
        float y = 0;
        for (int n = 0; n < 10; n++) {
            int q = n >> 1, r = k;               // w index 64n+k: g(128q+r) = v(256q+r) for the even n, g(128q+64+r) = v(256q+192+r) for the odd n
            int gi = 64 * n + k;
            float g = (n & 1) ? v_[256 * q + 192 + r] : v_[256 * q + r];
            y += g * kQmfWindow[gi];
        }
        out64[k] = y;
    }
}

Dequant::Dequant() { std::memset(env, 0, sizeof env); std::memset(noise, 0, sizeof noise); }

namespace {
float ex2(double e) { return (float)std::exp2(e); }
}

void dequant(const Data& d, const Tables& t, Dequant& out) {
    out = Dequant();
    const int nch = d.pair ? 2 : 1;
    if (d.pair && d.coupling) {
        const Channel& a = d.ch[0]; const Channel& b = d.ch[1];
        const double amp = a.ampRes ? 1.0 : 0.5, pan = a.ampRes ? 12 : 24;
        for (int e = 1; e <= a.numEnv; e++) {
            int n = a.freqRes[e] ? t.nHigh : t.nLow;
            for (int k = 0; k < n; k++) {
                float t1 = ex2(a.env[e][k] * amp + 7), t2 = ex2((pan - b.env[e][k]) * amp);
                if (t1 > 1e20f) t1 = 1;
                float fac = t1 / (1.0f + t2);
                out.env[0][e][k] = fac; out.env[1][e][k] = fac * t2;
            }
        }
        for (int e = 1; e <= a.numNoise; e++)
            for (int k = 0; k < t.nNoise; k++) {
                float t1 = ex2(7 - a.noise[e][k]), t2 = ex2(12 - b.noise[e][k]);
                float fac = t1 / (1.0f + t2);
                out.noise[0][e][k] = fac; out.noise[1][e][k] = fac * t2;
            }
        return;
    }
    for (int c = 0; c < nch; c++) {
        const Channel& a = d.ch[c];
        const double amp = a.ampRes ? 1.0 : 0.5;
        for (int e = 1; e <= a.numEnv; e++) {
            int n = a.freqRes[e] ? t.nHigh : t.nLow;
            for (int k = 0; k < n; k++) {
                float v = ex2(a.env[e][k] * amp + 6);
                out.env[c][e][k] = v > 1e20f ? 1.0f : v;
            }
        }
        for (int e = 1; e <= a.numNoise; e++)
            for (int k = 0; k < t.nNoise; k++) out.noise[c][e][k] = ex2(6 - a.noise[e][k]);
    }
}

}}} // namespace dect2::drm::sbr
