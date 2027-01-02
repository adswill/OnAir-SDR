// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the railway data radio receivers show. Lists are bounded; packets come newest first.
#pragma once
#include "rail_atcs.h"
#include "rail_ptc.h"

namespace dect2 {
namespace rail {

enum class System { Atcs, Ptc };

struct ChannelState {
    double freqHz = 0, cfoHz = 0, lastSec = -1;   // lastSec: the last good packet
    int number = 0, direction = 0;      // as in the packets
    bool active = false;                // something is on the channel now
    float levelDb = -200, snrDb = 0;
    uint64_t bursts = 0, good = 0, bad = 0, idle = 0;   // bursts: times the channel became active
};

struct AtcsWayside {
    AtcsAddress address;
    double freqHz = 0, lastSec = 0;
    int64_t lastWall = 0;
    uint64_t packets = 0, indications = 0, controls = 0, recalls = 0;
    AtcsCodeLine indication, control;   // the last ones
    std::vector<int> changed;           // bit numbers (from 0, lowest bit of the first byte) that changed with the last indication
};

struct PtcWayside {
    std::string id;
    double freqHz = 0, lastSec = 0;
    int64_t lastWall = 0;
    uint64_t packets = 0;
    int sequence = -1;
    std::vector<uint8_t> status;
    std::vector<int> changed;           // bit numbers as above
};

struct PtcRadio { int64_t id = 0; double freqHz = 0, lastSec = 0; int64_t lastWall = 0; uint64_t packets = 0; int lastType = 0; };

} // namespace rail

struct RailTelemetry {
    uint64_t seq = 0;
    int state = 0;                      // 0: no samples can be used, 1: listening, 2: packets in the last 30 s
    double cfoHz = 0;                   // of the last good packet, with its SNR
    float snrDb = 0;
    bool dataValid = false;             // packets in the last 30 s
    uint64_t blocksOk = 0, blocksBad = 0, syncs = 0;   // packets with a good / a bad check
    double inputRate = 0, centerHz = 0, timeSec = 0;
    rail::System system = rail::System::Atcs;
    std::vector<rail::ChannelState> channels;
    std::vector<rail::AtcsPacket> atcs;
    std::vector<rail::AtcsWayside> atcsWaysides;
    std::vector<rail::PtcPacket> ptc;
    std::vector<rail::PtcWayside> ptcWaysides;
    std::vector<rail::PtcRadio> ptcRadios;
};

} // namespace dect2
