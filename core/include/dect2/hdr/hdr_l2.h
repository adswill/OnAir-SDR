// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio Layer 2 receive side: takes the PIDS frames and transfer frames of Layer 1 apart (station information, audio PDUs, program
// service data, the station information guide, files) and keeps what the telemetry shows. Not thread safe: one receiver thread.
#pragma once
#include "hdr_audio_pdu.h"
#include "hdr_framing.h"
#include "hdr_l2_frame.h"
#include "hdr_lot.h"
#include "hdr_names.h"
#include "hdr_psd.h"
#include "hdr_sig.h"
#include "hdr_sis.h"
#include "hdr_tel.h"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 { namespace hdr {

class HdcAudio;

// One fixed data region that stands on its own (test signals): the sub-channel, a control channel that already holds its whole
// configuration, and the width as the synchronization byte.
struct FixedSpec {
    int subLen = 0;     // shortest sub-channel; it grows to hold everything given, and a shorter content is filled with flags
    int cccWidth = 20;  // even, 12..30
};
// Moves all of `sub` into the region appended to `out`.
void fixedRegion(const FixedSpec& s, std::vector<uint8_t>& sub, std::vector<uint8_t>& out);

class L2Decoder {
public:
    L2Decoder();
    ~L2Decoder();
    void reset();               // a new signal: everything but the log and audio hooks
    void resetTransport();      // the byte streams were interrupted: drop partial packets, keep what is known
    void setLog(std::function<void(const std::string&)> cb);
    void setTime(double sec);   // signal time
    void setAudio(HdcAudio* a);
    void pushPids(const uint8_t* bits);                                   // 80 bits in Layer 1 order
    void pushTransfer(const uint8_t* bits, int lenBits, int channel);     // channel: 0 P1, 1 P3, 2 P4
    void fill(HdrTelemetry& t) const;
    bool lotBytes(int port, int lot, std::vector<uint8_t>& out) const;    // a complete file
    void lot(int port, const uint8_t* p, size_t n);                       // one file fragment (the payload of an AAS packet)
    uint64_t pciOk(int channel = 0) const;
    uint64_t pciBad(int channel = 0) const;

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

}}
