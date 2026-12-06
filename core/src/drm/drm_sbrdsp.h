// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR, step 3a: the QMF analysis (32 bands) and synthesis (64 bands) filter banks of ISO/IEC 14496-3 4.6.18.4 and the dequantisation of the envelope and noise
// floor values. Our own code, written from the standard's formulas; only the two tables (drm_sbrdsp_tab.cpp) come from FFmpeg. Private.
// Scale: the filter banks are linear; callers feed the core output times 32768 (int16 scale) so the envelope values (which assume that scale) match.
#pragma once
#include "drm_sbr.h"
#include <complex>

namespace dect2 { namespace drm { namespace sbr {

extern const float kQmfWindow[640];      // the QMF prototype filter c(n)
extern const float kNoiseTab[512][2];    // the noise floor table (re, im), used by the HF adjustment later

// Analysis: 32 new core samples (oldest first) give one slot of 32 complex sub-band samples.
class QmfAnalysis32 {
public:
    QmfAnalysis32();
    void slot(const float* in32, std::complex<float> out[32]);
private:
    float x_[320];                       // newest first
};

// Synthesis: one slot of 64 complex sub-band samples gives 64 output samples (twice the core rate).
class QmfSynthesis64 {
public:
    QmfSynthesis64();
    void slot(const std::complex<float> in[64], float out64[64]);
private:
    float v_[1280];
};

// Linear values of one frame, indexed like Channel: env[ch][e][k] (e = 1..numEnv, k below nHigh or nLow by freqRes[e]), noise[ch][e][k] (e = 1..numNoise, k < nNoise).
// With coupling, channel 0 is the level and channel 1 the balance-split second channel: both are real scale factors of the left and right channels.
struct Dequant {
    float env[2][kMaxEnv + 1][kMaxBands];
    float noise[2][3][kMaxNoise];
    Dequant();
};
void dequant(const Data& d, const Tables& t, Dequant& out);

}}} // namespace dect2::drm::sbr
