// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT modulator: finished packets in, complex baseband out (ITU-R M.2010-3 Annexes 3 and 4, M.2058-2). Every mode, width, modulation and code rate.
// Nothing is transmitted here: the samples only exist in memory or in a file.
#pragma once
#include "dect2/navdat/navdat_defs.h"
#include <functional>
#include <memory>
#include <vector>

namespace dect2::navdat {

// The next packet: dataCoding(mis).packetBytes bytes with header and CRC, first bit first in each byte. Empty: nothing to send now. The modulator
// then fills the length of one packet with 0xFF, so packets always start on the same grid, and asks again. Another length counts as empty.
using PacketSource = std::function<std::vector<uint8_t>()>;

struct GenConfig {
    Mis mis;
    Tis tis;
    Assumptions assume;
    int superFrame = 5;                // frames, the first one is the head frame (the standard: 5; 1 in the scan signal before a broadcast)
    double rate = kRate;               // of generate()
    float level = 0.2f;                // rms of a head frame behind symbol 1; the other frames leave the places of MIS and TIS empty and are a little weaker
};

class NavdatGenerator {
public:
    NavdatGenerator(const GenConfig& c, PacketSource source);
    ~NavdatGenerator();
    // The next frame: kFrameLen samples at kRate. The first one is a head frame. The useful part of symbol s starts at (s - 1) * symLen() + ng.
    void frame(cf32* out);
    // The next n samples at GenConfig::rate; the first one is the first one of a head frame. Use either this or frame().
    void generate(cf32* out, size_t n);
    const DataCoding& coding() const;
    float cellGain() const;            // what a cell of amplitude 1 adds to a sample
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2::navdat
