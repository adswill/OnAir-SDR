// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola DTR / CLR 900 MHz hop follower: telemetry shared by the receiver and the screens. Only the channel grid is public; the hop order, the dwell
// and the frame format are measured from what is heard (nothing is decoded, voice is never decoded).
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace dect2 {

constexpr int kDtrChannels = 500, kDtrHopsets = 10, kDtrPerHopset = 50;
constexpr double kDtrFirstHz = 902.525e6, kDtrStepHz = 50e3;
inline double dtrChannelHz(int ch) { return kDtrFirstHz + kDtrStepHz * ch; }
inline int dtrHopsetOf(int ch) { return ch % kDtrHopsets + 1; }          // 1..10 (hopset k, channel n = 902.525 + 0.050 (k-1) + 0.5 n MHz)
inline int dtrIndexInHopset(int ch) { return ch / kDtrHopsets; }          // n, 0..49
inline int dtrChannelOf(int hopset, int n) { return (hopset - 1) + kDtrHopsets * n; }

struct DtrBurstPt { float tSec = 0, durMs = 0, db = 0; int ch = 0; };

struct DtrHopsetInfo {
    int hopset = 0;                 // 1..10
    bool active = false;            // at least 6 bursts on at least 3 channels, the last one within 3 s
    uint64_t bursts = 0;
    int channelsSeen = 0;           // of 50
    double dwellMs = 0;             // median burst length (0 = not measured yet)
    double hopRate = 0;             // hops per second from the burst starts (0 = not periodic or too few bursts)
    double coherence = 0;           // 0..1, how well the burst starts fit one period
    double lastHeardAgoSec = -1;    // -1 = never
    double levelDb = 0;             // median over the noise
    double devEstHz = 0;            // ESTIMATE: FSK level step from the spread of the burst spectrum (assuming 8 levels), 0 = none yet
    int group = 0;                  // 0 = not active; active hopsets are radios / groups 1, 2, ...
    bool overlapsOther = false;     // its bursts overlap in time with another active hopset's: a separate radio
    std::vector<int> order;         // the last channels (n, 0..49) in the order they were heard
};

struct DtrTelemetry {
    // the part every mode has (the engine copies it into RxTelemetry)
    uint64_t seq = 0;
    int state = 0;                  // 0 no signal, 1 bursts but no hopset yet, 2 hopset(s) active
    double cfoHz = 0;
    float snrDb = 0;
    bool dataValid = false;
    uint64_t blocksOk = 0, blocksBad = 0;   // bursts counted / short blips rejected
    // this mode's own fields
    double timeSec = 0, inputRate = 0, centreHz = 0;
    double coverLoMhz = 0, coverHiMhz = 0;  // the part of the band the capture spans (grid channels fully inside)
    int channelsCovered = 0;                // of 500
    int hopsetsActive = 0;
    double freqOffsetHz = 0;                // median offset of the bursts from the grid (the radio's or the receiver's clock error)
    double noiseDb = -120;
    DtrHopsetInfo hop[kDtrHopsets];
    std::vector<DtrBurstPt> map;            // the hop map: the last bursts, time against channel
};

inline std::string dtrSummary(const DtrTelemetry& t) {
    char b[120];
    if (t.hopsetsActive) { snprintf(b, sizeof b, "%d hopset%s active, %llu bursts", t.hopsetsActive, t.hopsetsActive == 1 ? "" : "s", (unsigned long long)t.blocksOk); return b; }
    if (t.state >= 1) return "bursts heard, no hopset yet";
    if (t.channelsCovered) { snprintf(b, sizeof b, "listening, %d of 500 channels in view", t.channelsCovered); return b; }
    return "listening on 902 - 928 MHz";
}

} // namespace dect2
