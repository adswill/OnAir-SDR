// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT receiver, first part: the front end (radio samples to 12 kHz) and the detector (is there a NAVDAT signal, which mode and width, where does
// its frame start, how far is it off in frequency).
#pragma once
#include "dect2/navdat/navdat_defs.h"
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2::navdat {

// Radio samples in, the signal at 0 Hz and kRate out. Flat to 5.3 kHz. The input is worked on in steps of 10 ms, so how it is cut does not matter.
class FrontEnd {
public:
    FrontEnd();
    ~FrontEnd();
    void configure(double rate);              // of the input; starts anew
    void setSignalOffset(double hz);          // where the signal is in the input; from the next step on
    void feed(const cf32* x, size_t n, std::vector<cf32>& out);   // appends to out
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

struct Hit {
    Mode mode = Mode::A;
    Width width = Width::k10;
    double start = 0;                         // first sample of the head frame (the guard interval of symbol 1) on the strongest path; sample 0 is the first one after reset()
    double freqHz = 0;                        // how far the signal is above its nominal place
    float syncScore = 0, pilotScore = 0;      // nats: e^-score is the chance that noise does as well in one try
};

// Looks for head frames. One is reported when it is complete and the next multiple of kFrameLen samples has come, each one once. A signal that
// is heard for the first time is also looked for in the samples kept, so Hit::start can be up to kHistory samples back.
class Detector {
public:
    static constexpr int kHistory = 7 * kFrameLen;
    explicit Detector(const Assumptions& a = {});   // only the order of the pilot signs matters here
    ~Detector();
    void reset();
    const std::vector<Hit>& push(const cf32* x12k, size_t n);   // the hits that these samples complete, mostly none; valid until the next call
    // A clear synchronisation symbol came in the last 10 s, but the pilots behind it were not where they belong
    bool syncButNoPilots() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2::navdat
