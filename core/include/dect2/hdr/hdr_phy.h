// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio physical layer: the OFDM transmitters and receivers for FM and AM. The FM side is in hdr_phy.cpp.
// Both receivers take complex baseband at kRateFm (hdr_fec.h) with the carrier near zero, and both transmitters give the same;
// the AM side changes to and from its own kRateAm itself.
#pragma once
#include "dect2/common/ring.h"
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dect2 { namespace hdr {

// Where a receiver delivers what it decodes. All bits are one per byte and already descrambled.
class L1Sink {
public:
    virtual ~L1Sink() = default;
    // one PIDS frame
    virtual void pids(const uint8_t* bits80) = 0;
    // one transfer frame of a logical channel (0 = P1, 1 = P3, 2 = P4); returns whether the layer above found it good
    virtual bool transfer(const uint8_t* bits, int lenBits, int channel) = 0;
    // block sync was found: what came before does not continue
    virtual void blockSync() = 0;
};

struct L1Stats {
    int state = 0;                 // 0 searching, 1 symbol timing found, 2 block sync
    double cfoHz = 0;              // carrier offset of the input
    float merLower = 0, merUpper = 0;   // dB, the sidebands below and above the carrier in the input
    double ber = 0;                // channel bit errors of the last P1 frame
    int mode = -1;                 // service mode indicator as sent (FM: 1 = MP1, 2 = MP2, 3 = MP3)
    int bc = -1;                   // block count of the last block
    uint64_t syncs = 0;
    uint64_t p1Frames = 0, p1Bad = 0;
    std::vector<cf32> constel;
};

class FmRx {
public:
    explicit FmRx(L1Sink* sink);
    ~FmRx();
    void reset();
    void feed(const cf32* x, size_t n);
    int state() const;
    L1Stats stats() const;
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

class AmRx {
public:
    explicit AmRx(L1Sink* sink);
    ~AmRx();
    void reset();
    void feed(const cf32* x, size_t n);
    int state() const;
    L1Stats stats() const;
    bool clockPpm(double& ppm);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

class FmTx {
public:
    FmTx();
    // Appends one block of kBlk symbols. pm: kPmBlock bits (a row of 720 per symbol); px: the extended partitions, a row of 72 per
    // symbol for psmi 2, 144 for psmi 3 and 288 for psmi 11 (PX1 then PX2), as for the mode a reserved
    // psmi falls back to; null for psmi 1; bc: block count 0..15. Each part of a data point is +-amp.
    void block(const uint8_t* pm, const uint8_t* px, int bc, int psmi, float amp, std::vector<cf32>& out);
private:
    std::vector<cf32> X_;
    std::vector<float> shape_;
};

struct AmLevels { float pri = 0, sec = 0, ter = 0, pids = 0, ref = 0; };
class AmTx {
public:
    AmTx();
    void block(const uint8_t* pl, const uint8_t* pu, const uint8_t* s, const uint8_t* t, const uint8_t* pids, int bc, const AmLevels& lv, std::vector<cf32>& out,
               bool ma3 = false, bool reduced = false);   // reduced: the reduced digital bandwidth configuration
private:
    std::vector<cf32> X_;
    std::vector<float> shape_;
    std::vector<cf32> over_;     // pulses that reach into the next block
};
cf32 amQam64(int w);
cf32 amQam16(int w);
cf32 amQpsk(int w);

}}
