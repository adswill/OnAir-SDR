// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE (Hi-Vision) receiver telemetry, shared by the receiver and the UI.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>

namespace dect2 {

struct MuseTelemetry {
    uint64_t seq = 0;            // report counter, never restarts
    int state = 0;               // 0 searching, 1 line sync, 2 line sync and good frames
    double cfoHz = 0;            // carrier offset (not measured)
    float snrDb = 0;             // quality figure 0 to 40, from the sync and the frames (not a measured SNR)
    bool dataValid = false;      // the last frame was good
    uint64_t blocksOk = 0, blocksBad = 0;   // frames with and without both reference levels and frame pulses
    uint64_t lines = 0;          // lines tracked
    uint64_t missed = 0;         // lines whose sync was not found
    uint64_t frames = 0;         // full frames decoded
    uint64_t locks = 0;          // times line sync was acquired
    uint64_t reanchors = 0;      // times the frame position was corrected
    float syncQuality = 0;       // share of lines with sync, 0 to 1
    double lineErrPpm = 0;       // line period error against 480 samples at 16.2 MHz
    bool levelsOk = false;       // reference levels found in the last frame
    bool pulseOk = false;        // frame pulses found in the last frame
    int fieldMotion = -1;        // motion information of the first field (0 to 7), -1 unknown
    double inputRate = 0;        // configured input sample rate
    int audioMode = 0;           // 0 none, 1 mode A, 2 mode B
    int audioChannels = 0;       // sound channels
    int audioRate = 0;           // sound sample rate
    uint64_t audioErrors = 0;    // uncorrectable sound code rows plus lost samples
};

// One line for the command line and the log
inline std::string museSummary(const MuseTelemetry& t) {
    if (t.state == 0) return "MUSE: no signal";
    char b[160];
    snprintf(b, sizeof b, "MUSE: %s  sync %.0f%%  line clock %+.0f ppm  frames ok %llu bad %llu", t.state == 2 ? "locked" : "line sync",
             t.syncQuality * 100, t.lineErrPpm, (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    return b;
}

} // namespace dect2
