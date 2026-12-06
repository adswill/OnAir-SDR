// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR, step 3b: one channel's chain core -> QMF analysis -> HF generation -> HF adjustment -> QMF synthesis, per 960 sample frame.
// Our own code, written from the formulas of MPEG-4 Audio 4.6.18. Private.
#pragma once
#include "drm_sbrdsp.h"
#include "drm_sbrps.h"

namespace dect2 { namespace drm { namespace sbr {

class Chain {
public:
    Chain();
    void reset();
    void setRate(int sbrRateHz) { rate_ = sbrRateHz; }       // twice the core rate (for the patch construction)
    // core960: 960 core samples (float, +-1 scale); out1920: 1920 samples at twice the rate. With ch == nullptr (no valid SBR data this frame) the core goes through
    // the filter banks with no HF, so the chain stays continuous. dq/c select the channel of the dequantised data.
    void process(const float* core960, const Tables* t, const Header* h, const Channel* ch, const float (*envLin)[kMaxBands], const float (*noiseLin)[kMaxNoise],
                 float* out1920);
    // The same with parametric stereo: the mono QMF matrix goes through Ps (6 slots of delay) and both channels are synthesised. ps may be null (then left = right).
    void processPs(const float* core960, const Tables* t, const Header* h, const Channel* ch, const float (*envLin)[kMaxBands], const float (*noiseLin)[kMaxNoise],
                   const PsData* ps, float* outL1920, float* outR1920);
private:
    typedef std::complex<float> cf;
    void prepare(const float* core960, const Tables* t, const Header* h, const Channel* ch, const float (*envLin)[kMaxBands], const float (*noiseLin)[kMaxNoise]);
    QmfAnalysis32 ana_; QmfSynthesis64 syn_, synR_;
    Ps ps_;
    cf qm_[30][64];                      // the mono QMF matrix of the frame, before synthesis
    cf xl_[38][32];                      // low band: 8 carried slots + 30 new
    cf y_[36][64];                       // adjusted HF by output slot (slots 30..35 carry over as 0..5)
    bool yValid_[36];
    float bwOld_[kMaxNoise];
    float gHist_[4][kMaxBands], qHist_[4][kMaxBands];   // gains of the last 4 slots before this frame (index 0 = oldest)
    bool histValid_;
    bool prevSinus_[kMaxBands];
    int noiseBase_, sineBase_, rate_ = 24000;
};

}}} // namespace
