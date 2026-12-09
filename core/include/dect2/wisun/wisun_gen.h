// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN test signal: 2-GFSK SUN FSK packets on chosen channels inside one wide capture.
// The samples only exist in memory or in a file; nothing is transmitted.
#pragma once
#include "dect2/engine/mode_synth.h"
#include "dect2/wisun/wisun_proto.h"
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 {

struct WisunGenFrame {
    std::vector<uint8_t> mpdu;     // without the FCS
    double mhz = 916.2;
    int bitRate = 150000;
    double modIndex = 0.5;
    double gapSec = 0.004;         // silence after the frame
    double ampScale = 1;
    double cfoHz = 0;
    int preambleOctets = 8;
    bool fcs2 = false;
    bool whiten = true;
    bool badFcs = false;           // corrupt the last FCS octet
    bool msError = false;          // set the mode switch bit of the PHR
};

struct WisunGenConfig {
    double rate = 20e6;
    double centerMhz = 921.5;
    double snrDb = 30;             // carrier to noise in 400 kHz; 99 and above: no noise
    double cfoHz = 0;
    double clockPpm = 0;           // transmit bit clock error
    double amp = 0.3;
    double leadSec = 0.002;
    bool loop = true;
    uint32_t seed = 1;
    std::vector<WisunGenFrame> frames;
};

class WisunGenerator {
public:
    explicit WisunGenerator(const WisunGenConfig& cfg);
    ~WisunGenerator();
    void generate(cf32* out, size_t n);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// the PPDU of one frame, one 0/1 per element in the order sent
std::vector<uint8_t> wisunPpduBits(const WisunGenFrame& f);

// a small Australian network (border router, router, meter) hopping over the channels within spanMhz of centerMhz
std::vector<WisunGenFrame> wisunTestSchedule(double centerMhz = 921.5, double spanMhz = 6.0);

std::unique_ptr<ModeSynth> makeWisunSynth(const SynthConfig& cfg, double sampleRate);   // nullptr when the rate is not positive

} // namespace dect2
