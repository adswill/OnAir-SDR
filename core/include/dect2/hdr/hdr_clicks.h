// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio: takes clicks (ignition, power lines, switching) out of the baseband. The digital part lies 20 dB under the analog one, so a
// click of a few microseconds drowns a whole symbol. An FM signal has a constant envelope, so a click is easily told; the piece it covers is
// bridged from the samples before it to those after it, as a hole in the strong analog signal would be a click of its own. The AM baseband
// holds many stations, whose sum has peaks of its own: there a click must stand out more.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 { namespace hdr {

// Works in place on baseband at kRateFm; the output comes kDelay samples late (zeros first).
class ClickRemover {
public:
    static constexpr int kDelay = 256;
    explicit ClickRemover(float limit = 2.5f) : limit_(limit) { reset(); }     // times the mean magnitude
    void reset();
    void process(std::vector<cf32>& x);
    uint64_t clicks() const { return clicks_; }     // bridged so far
private:
    void bridge(size_t from, size_t to);
    std::vector<cf32> buf_;            // the last samples, not handed out yet
    float limit_;
    std::vector<uint8_t> hit_;         // of buf_: 2 a click, 1 perhaps its edge
    float mean_ = 0;                   // of the magnitude, clicks left out
    float share_ = 0;                  // of the samples that stand out, lately
    float often_ = 0;                  // click starts per sample, lately
    int since_ = 0;                    // samples since the last hit
    uint64_t clicks_ = 0;
};

}}
