// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT receiver, second part: follows a signal the Detector found, frame by frame (frequency, clock, timing, channel), and gives its equalised cells.
#pragma once
#include "dect2/navdat/navdat_defs.h"
#include "dect2/navdat/navdat_sync.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2::navdat {

struct EqCell { cf32 z; float noise = 0; };   // the sent value plus noise of this mean square (real and imaginary part together)

struct TrackedFrame {
    int64_t number = 0;                // counts on over frames that were missing
    bool head = false;                 // symbol 1 is the synchronisation symbol. With Assumptions::syncInEveryFrame it always is: then only the MIS tells
    float syncMatch = 0;               // 1: symbol 1 is the synchronisation symbol, 0: silence or something else
    std::vector<EqCell> mis, tis;      // filled in every frame; they mean something in a head frame
    std::vector<EqCell> data;          // Layout::data in a head frame, else Layout::dataStd
    float snrDb = 0;                   // power of a cell over the noise, from the pilots
    float merDb = 0;                   // the same with the error of the channel estimate as noise
    double freqHz = 0;                 // how far the signal is above its nominal place
    double clockPpm = 0;               // positive: a frame lasts longer than 4800 samples
    double start = 0;                  // sample where the frame begins, for the middle of the echoes; numbered as Hit::start
    // Every cell, for a receiver that wants another Layout of the same mode and width
    int K = 0, ns = 0;
    std::vector<EqCell> grid;          // symbols 1 .. ns, each with the carriers -K .. K
    const EqCell& at(Cell c) const { return grid[(size_t)((c.sym - 1) * (2 * K + 1) + c.k + K)]; }
    void pick(const std::vector<Cell>& cells, std::vector<EqCell>& out) const;
};

// Give it every sample the Detector gets, also while it follows nothing: a Hit lies in the past. A frame comes out when about four symbols of the
// next one are there. The first ones come later and together, when it is sure which symbol is the first one.
class Tracker {
public:
    explicit Tracker(const Assumptions& a = {});
    ~Tracker();
    void reset();                              // sample 0 is the next one
    void start(const Hit& h);                  // follow this signal from now on; the work begins with the next push()
    void stop();
    const std::vector<TrackedFrame>& push(const cf32* x12k, size_t n);   // the frames these samples complete; valid until the next call
    bool running() const;                      // follows a signal, or is still checking it
    bool locked() const;                       // ... and knows its first symbol
    bool lost() const;                         // it gave up: no pilots for 10 s, or no symbol 1 to be found behind the Hit. Until the next start()
    int64_t missing() const;                   // frames without pilots since start()
    int missingNow() const;                    // ... the ones in a row up to now
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2::navdat
