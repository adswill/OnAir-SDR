// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The cheap first stage of the automatic music receiver: it looks at the incoming IQ and names the width-variant profiles that could be on air, so
// only those get a full receiver (instead of one receiver for each of the ~26 variants).
//  - per sample-rate class (48 / 96 / 192 / 384 / 768 / 1536 kHz, the OFDM rates of the profiles; a class above the input rate is not looked at): the input is brought to that rate and the cyclic-prefix correlation is
//    folded over the 48 ms symbol length. An OFDM signal of that rate shows a sharp peak once per symbol, noise shows none.
//  - the occupied bandwidth and the centre of the signal come from an averaged spectrum of the input (edges where the level leaves the noise floor).
// A profile is a candidate when its class shows the cyclic-prefix peak and its width is close to the measured one.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/kaalm/profile.h"
#include <memory>
#include <vector>

namespace kaalapp {

constexpr int kClasses = 6;           // the OFDM sample-rate classes: 48 kHz doubling up to 1.536 MHz

struct WidthResult {
    uint64_t seq = 0;                 // grows with every new estimate (about twice a second)
    bool classFound[kClasses] = {};   // 48 / 96 / 192 / 384 / 768 / 1536 kHz class shows the cyclic-prefix peak
    float cpScore[kClasses] = {};            // mean correlation at the peak minus the mean elsewhere (0 .. 1)
    double widthHz = 0;               // occupied bandwidth, 0 = nothing above the noise floor
    double centreHz = 0;              // centre of the occupied band, relative to the tuned centre
    bool fillsSpan = false;           // the signal fills the whole input span: it is probably wider than the radio can show
    std::vector<dect2::kaalm::ProfileId> candidates;   // width variants worth a full receiver, closest width first
};

class WidthDetector {
public:
    WidthDetector();
    ~WidthDetector();
    void configure(double inputRateHz);
    void reset();
    void feed(const dect2::cf32* iq, size_t n);
    const WidthResult& result() const;
    // The pure part: the width variants whose class is in `classFound` and whose width is within the tolerance of `widthHz`.
    static std::vector<dect2::kaalm::ProfileId> match(double widthHz, const bool classFound[kClasses], size_t maxCount = 4);
    static int classOf(int sampleRate);   // 0 .. 5 for 48 / 96 / 192 / 384 / 768 / 1536 kHz (the smallest class that holds the rate)
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}  // namespace kaalapp
