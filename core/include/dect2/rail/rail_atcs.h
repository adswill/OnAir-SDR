// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATCS, the 900 MHz code-line radio of the US railroads: 4800 bit/s FSK, frames of Reed-Solomon blocks, datagrams with railroad addresses.
#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <string>
#include <vector>

namespace dect2::rail {

struct AtcsAddress {
    std::string digits, text;           // "76340..." and the same with dots
    int type = -1, railroad = -1, line = -1, group = -1, device = -1;   // -1: this type of address has none
    std::string wayside;                // digits of the unit alone (types 3, 5 and 7)
    bool isWayside() const { return !wayside.empty(); }
};

enum class AtcsKind { Data, Ack, Nack, RfAck, Raw };

struct AtcsCodeLine { bool valid = false; char layout = 0; int bitCount = 0; std::vector<uint8_t> bytes; };   // the meaning of the bits is each location's own

struct AtcsPacket {
    uint64_t id = 0;
    double timeSec = 0, freqHz = 0, cfoHz = 0, deviationHz = 0;
    int64_t wallTime = 0;
    int channel = 0, direction = 0;     // channel 1 - 6, 0: another one; direction 1: base to field, 2: field to base, 0: not known
    float snrDb = 0;
    bool inverted = false;              // the higher tone was a 1
    int addressType = 0, blocks = 0, corrected = 0;   // corrected: symbols repaired
    AtcsKind kind = AtcsKind::Raw;
    int priority = -1, logicalChannel = -1, sendSeq = -1, recvSeq = -1;
    AtcsAddress to, from;
    int message = -1, part = -1, parts = -1, label = -1, version = -1;
    bool vital = false;
    AtcsCodeLine code;
    std::vector<uint8_t> datagram, user;
    std::string labelText() const;      // "9.2.11 indication"
};

constexpr int kAtcsControl = 0x1201, kAtcsRecall = 0x1248, kAtcsIndication = 0x128B;

// 85 bits as they come (0 / 1) -> 60 data bits; the symbols repaired, or -1. busy: the channel-busy bits in the block that were set
int atcsBlock(const uint8_t* air, uint8_t* data, int* busy = nullptr);
bool atcsHeader(const uint8_t* octets, int& blocks, int& padBits);      // 5 octets, CRC checked
AtcsAddress atcsAddress(const std::string& digits);
void atcsParse(const std::vector<uint8_t>& datagram, AtcsPacket& p);    // never fails: what cannot be read stays raw

// One channel's samples -> packets
class AtcsDecoder {
public:
    void configure(double rate, double residualHz);
    void feed(const cf32* z, size_t n, int64_t at, std::vector<AtcsPacket>& out);
    void gap();                         // the signal stopped
    uint64_t syncs = 0, good = 0, bad = 0, idle = 0;
private:
    bool hunt();
    bool bit(std::vector<AtcsPacket>& out);
    void blockDone(std::vector<AtcsPacket>& out);
    void resume(double from);
    float value(double t) const;
    double rate_ = 0, residual_ = 0, spb_ = 0, smooth_ = 0;   // samples a bit
    std::vector<float> w_, raw_, y_;
    std::vector<int> at_;
    cf32 prev_{0, 0};
    bool started_ = false, inFrame_ = false, failed_ = false;
    int64_t base_ = 0;                  // the channel time of y_[0]
    size_t scan_ = 0;
    double t_ = 0, mid_ = 0, dev_ = 0, frameStart_ = 0;   // dev_ < 0: the higher tone is a 1
    int last_ = 0, have_ = 0, block_ = 0, blocks_ = 0, pad_ = 0, corrected_ = 0;
    uint8_t air_[85] = {};
    std::vector<uint8_t> bits_;
};

} // namespace dect2::rail
