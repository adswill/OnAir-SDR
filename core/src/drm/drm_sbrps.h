// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM HE-AAC v2, step 4: baseline parametric stereo (ISO/IEC 14496-3 8.6.4, 20 band hybrid, IID and ICC only) on the 30 QMF slots of a DRM frame. The mono QMF
// matrix goes through the hybrid analysis (the low three QMF bands split into 10 sub-subbands), the decorrelator (all-pass chains, delays, transient attenuation),
// the stereo mixing with the parameters interpolated across the envelopes, and the hybrid synthesis. The output lags the input by 6 slots (the 13 tap hybrid
// filter); that is the same for left and right and is constant, also when no PS data is valid (then left = right = the delayed mono). Our own code from the standard's
// formulas; the tables are computed at start up. Private.
#pragma once
#include "drm_sbr.h"
#include <complex>

namespace dect2 { namespace drm { namespace sbr {

class Ps {
public:
    typedef std::complex<float> cf;
    Ps();
    void reset();
    // q: the mono QMF slots of one frame (64 bands); ps may be null (mono to both channels). l, r: the stereo QMF slots.
    void process(const cf (*q)[64], const PsData* ps, cf (*l)[64], cf (*r)[64]);
    static constexpr int kDelaySlots = 6;
private:
    cf hist_[12][64];                    // the last 12 input slots
    cf sHist_[71][14];                   // hybrid signal history for the delays of the decorrelator
    cf ap_[30][3][8];                    // all-pass link outputs, ring by slot number
    float peak_[20], smooth_[20], diffSmooth_[20];
    float hPrev_[20][4];
    bool hasPrev_;
    unsigned t_;
};

}}} // namespace
