// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PTC, the 220 MHz ITC radio of the US railroads: pi/4-DQPSK bursts at 8000 or 16000 symbols a second, each with a unique word, a coded header and data.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/strobe_bank.h"
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::rail {

struct PtcPacket {
    uint64_t id = 0;
    double timeSec = 0, intervalSec = 0, freqHz = 0, cfoHz = 0;   // intervalSec: since the burst before on this channel, 0: none
    int64_t wallTime = 0;
    int channel = 0, symbolRate = 0;    // channel N: 217.5875 MHz + 25 kHz x N
    float snrDb = 0;
    bool inverted = false, crcOk = false, cut = false;   // without crcOk only the type and the length are known
    int type = 0, length = 0, corrected = 0, layout = 0; // layout: which reading of the data fitted (ptcData)
    std::vector<uint8_t> payload, trailer;   // the trailer is a shortened authentication code: nothing here is verified as genuine
    int64_t radio = -1, toRadio = -1;   // 24 bits
    std::string wayside;                // "7.RRR.LLL.UUUUUU"
    int railroad = -1, stayingOn = -1, messageType = -1, version = -1, time16 = -1, sequence = -1;
    std::vector<uint8_t> status;        // the wayside's device bits; their order is each unit's own
};

const char* ptcTypeName(int type);
bool ptcHeader(const int* soft, int& length, int& type);   // 48 values, above 0: a 1
int ptcAirBytes(int length);                               // with the check bytes
// The bytes off the air -> the data with its CRC; the bytes repaired or -1. layout: 0 the expected reading, above that the alternatives
int ptcData(const std::vector<uint8_t>& air, int length, std::vector<uint8_t>& data, int& layout);
void ptcParse(const std::vector<uint8_t>& data, PtcPacket& p);   // data without its CRC

class PtcDecoder {
public:
    void configure(double rate, double residualHz);
    void feed(const cf32* wide, const cf32* narrow, size_t n, int64_t at, std::vector<PtcPacket>& out);
    void gap(std::vector<PtcPacket>& out);
    uint64_t syncs = 0, good = 0, bad = 0;
private:
    struct Path {
        double sps = 0;
        int baud = 0, lag = 0;
        std::array<int, 31> at{};
        std::vector<float> re, im, mag;  // each sample against the one a symbol before
        std::vector<cf32> past;          // the last `lag` samples
        dsp::StrobeBank pulse;
        size_t scan = 0, need = 0;       // need: the burst at hand is complete with this many samples
        bool held = false, inverted = false, headed = false;
        double start = 0, cfo = 0;
        PtcPacket packet;
    };
    bool hunt(Path& p);
    bool burst(Path& p, std::vector<PtcPacket>& out);
    void symbols(const Path& p, int count, std::vector<uint8_t>& bits, std::vector<int>* soft, int& errors, double& turn);
    double rate_ = 0, residual_ = 0;
    bool started_ = false;
    int64_t base_ = 0;
    std::vector<cf32> buf_, work_;
    std::array<Path, 2> path_;
};

} // namespace dect2::rail
