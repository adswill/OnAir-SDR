// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// One short look (20 ms) at a TV or DAB channel for the channel scan: which OFDM or DTMB standard is there. No receiver runs.
// x[n] x*[n+L] is folded at the symbol period of every FFT size and guard (or DTMB frame header) of the scan's standard, with L within
// +-100 ppm. z is the strongest guard window over the noise's sigma: noise alone stays under kLookSign, every signal the receivers can
// decode is over kLookNamed. The neighbours are cut off first. A pure function of the samples, safe on any thread.
// ATSC 1.0 has no such repetition: the scan finds it by its power, which is far over the floor whenever it can be decoded.
#pragma once
#include "dect2/autodet/autodet.h"
#include <cstddef>
#include <vector>

namespace dect2 {
namespace autodet {

enum class LookMode { Dvb, Isdbt, Atsc3, Dtmb, Dab };

constexpr double kLookNamed = 5.5;   // the standard is known
constexpr double kLookSign = 4.5;    // perhaps something: never call the channel empty

struct TvLook {
    double z = 0;                 // of the best hypothesis, also when it is too low for a name
    int std = TvUnknown;          // TvDvbt, TvDvbt2, TvIsdbt, TvAtsc3, TvDtmb; TvUnknown while z < kLookNamed, and for DAB
    bool sure = false;            // DVB: false when both DVB-T and DVB-T2 use what was found; std is then the one to try first
    double chanMhz = 0;           // the channel width of the hypothesis
    int fftK = 0;                 // 1..32; ISDB-T 2 / 4 / 8 for modes 1 / 2 / 3; 0 DTMB
    bool named() const { return z >= kLookNamed; }
};

// iq: a capture with the channel in its middle, 10 ms or more. cutMhz: the width kept around the centre (the channel raster).
// widthsMhz: the channel widths to try (not used for DAB and ATSC 3.0).
TvLook lookTv(const cf32* iq, size_t n, double rateHz, LookMode mode, double cutMhz, const std::vector<double>& widthsMhz);

} // namespace autodet
} // namespace dect2
