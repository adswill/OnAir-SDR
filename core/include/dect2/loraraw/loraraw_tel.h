// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRa (raw) monitor telemetry, shared by the receiver and the UI.
// The first members are copied into RxTelemetry (history plot, top bar): keep them and their meaning.
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace dect2 {

constexpr size_t kLrLogMax = 500;
constexpr int kLrAutoSync = -3;
constexpr int kLrDirectSync = -2;

// Every standard LoRa bandwidth: the code is the kHz rounded down (7.8, 10.4, 15.6, 20.8, 31.25, 41.7, 62.5 kHz, the SX127x set; 125 / 250 / 500 kHz;
// 203.125, 406.25, 812.5, 1625 kHz of the 2.4 GHz SX128x chips). bwKhz of the settings holds one of these codes.
constexpr int kLrBwCodes[] = {8, 10, 15, 20, 31, 41, 62, 125, 250, 500, 203, 406, 812, 1625};
constexpr size_t kLrBwCount = sizeof(kLrBwCodes) / sizeof(kLrBwCodes[0]);
inline double loraRawBwHz(int code) {
    switch (code) {
        case 8: return 7812.5;
        case 10: return 10416.0 + 2.0 / 3.0;
        case 15: return 15625.0;
        case 20: return 20833.0 + 1.0 / 3.0;
        case 31: return 31250.0;
        case 41: return 41666.0 + 2.0 / 3.0;
        case 62: return 62500.0;
        case 203: return 203125.0;
        case 406: return 406250.0;
        case 812: return 812500.0;
        case 1625: return 1625000.0;
        default: return code * 1e3;
    }
}
inline int loraRawBwCode(int khz) {          // the nearest standard bandwidth (a value 7.8 .. 1625 kHz)
    int best = 125; double bd = 1e18;
    for (int c : kLrBwCodes) { const double d = std::fabs(loraRawBwHz(c) - khz * 1e3) / loraRawBwHz(c); if (d < bd) { bd = d; best = c; } }
    return best;
}
inline int loraRawBwIndex(double bwHz) {
    size_t best = 0; double bd = 1e18;
    for (size_t i = 0; i < kLrBwCount; i++) { const double d = std::fabs(loraRawBwHz(kLrBwCodes[i]) - bwHz); if (d < bd) { bd = d; best = i; } }
    return (int)best;
}

// What the user sets (plain LoRa between two radios: nothing is assumed about the payload)
struct LoraRawSettings {
    bool autoSf = true;            // search the configured SF range
    int sf = 7;                    // 5..12 when not auto
    bool autoBw = true;            // search 62.5, 125, 250 and 500 kHz
    bool autoNarrow = false;       // with autoBw: also search 7.8, 10.4, 15.6, 20.8, 31.25 and 41.7 kHz (six more channel filters)
    int bwKhz = 125;               // one of kLrBwCodes (125 = 125 kHz, 62 = 62.5 kHz, 8 = 7.8 kHz, 203 = 203.125 kHz ...)
    int cr = 5;                    // implicit header only: 5..8 for 4/5..4/8 (explicit frames carry their own)
    bool crc = true;               // implicit header only: a payload CRC follows
    bool implicit = false;         // implicit header: length, rate and CRC are not sent, the settings above and the length below apply
    int length = 16;               // implicit header only: payload bytes
    int sync = 0x12;               // sync word, -1: try 0x12, 0x34 and 0x2B, -2: manual bins, -3: measure bins
    int preamble = 8;              // symbols (only places the frame start)
    int ldro = -1;                 // low data rate optimisation: -1 automatic (symbol >= 16 ms), 0 off, 1 on
    double offsetHz = 0;           // the channel's offset from the tuned frequency
    int syncBin1 = 8;
    int syncBin2 = 16;
    int autoSfMin = 7;             // lowest SF in automatic search (5 and 6 on request: more demodulators)
    int autoSfMax = 12;            // highest SF in automatic search
};

struct LrFrame {
    int64_t wallTime = 0;
    double sec = 0;                // signal time of the frame's start
    int sf = 0;
    double bwHz = 0;
    int cr = 0;                    // 5..8
    bool hasCrc = false;           // the frame carries a payload CRC
    bool crcOk = false;
    bool implicit = false;
    int sync = 0;                  // the sync word searched
    int len = 0;
    int corrected = 0;             // codewords with a corrected bit
    float snrDb = 0, levelDb = 0;  // SNR in the LoRa bandwidth, level dB re full scale
    double cfoHz = 0;              // carrier offset from the channel centre
    double freqHz = 0;             // the channel centre plus the offset, offset from the tuned frequency
    std::vector<uint8_t> payload;
    std::string hex, ascii;
    int syncBin1 = -1, syncBin2 = -1;   // measured bins, or -1 when unavailable
};

struct LrDecoderInfo {
    int sf = 0;
    double bwHz = 0;
    int sync = 0;
    bool inBand = false;
    uint64_t preambles = 0, frames = 0, crcBad = 0, headerBad = 0, syncBad = 0;
};

struct LoraRawTelemetry {
    uint64_t seq = 0;
    int state = 0;                 // 0 nothing heard, 1 frames heard in the last seconds
    double cfoHz = 0;              // carrier offset of the last good frame
    float snrDb = 0;               // SNR of the last good frame
    float levelDb = -200;
    bool dataValid = false;
    uint64_t blocksOk = 0;         // frames with a good CRC (or no CRC)
    uint64_t blocksBad = 0;        // frames whose CRC failed
    // details
    double timeSec = 0, inputRate = 0;
    LoraRawSettings cfg;
    uint64_t preambles = 0, headerBad = 0;
    uint64_t perSf[13] = {};       // good frames by spreading factor
    uint64_t perBw[kLrBwCount] = {}; // good frames by bandwidth (index of kLrBwCodes)
    std::vector<LrDecoderInfo> decoders;
    std::vector<LrFrame> log;      // newest first, at most kLrLogMax
};

inline std::string loraRawSummary(const LoraRawTelemetry& t) {
    char b[160];
    if (t.blocksOk + t.blocksBad == 0) {
        size_t n = 0;
        for (const auto& d : t.decoders) if (d.inBand) n++;
        if (t.cfg.autoSf || t.cfg.autoBw) snprintf(b, sizeof b, "searching %zu LoRa settings", n);
        else snprintf(b, sizeof b, "listening SF%d %.4g kHz", t.cfg.sf, loraRawBwHz(t.cfg.bwKhz) / 1e3);
        return b;
    }
    snprintf(b, sizeof b, "%llu frames, %llu CRC errors", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    return b;
}

} // namespace dect2
