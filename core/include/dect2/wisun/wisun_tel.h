// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the Wi-SUN receiver reports: networks, nodes, links, the frame log and the channel activity.
#pragma once
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace dect2 {

constexpr int kWsPanMax = 64;
constexpr int kWsNodeMax = 2000;
constexpr int kWsLinkMax = 4000;
constexpr int kWsLogMax = 800;
constexpr int kWsHopMax = 3000;
constexpr int kWsPpsHist = 120;   // seconds
constexpr int kWsUttTypes = 12;

// colour index (0..11) of a node, from its EUI-64; receiver and display use the same one
inline int wisunNodeColour(uint64_t eui) { return (int)(((eui * 0x9E3779B97F4A7C15ULL) >> 32) % 12); }

struct WsPan {
    uint16_t pan = 0;              // PAN identifier
    std::string netName;           // network name
    int panSize = -1;              // nodes in the network
    int panVersion = -1;           // configuration version
    int tpsVersion = -1;           // 1 FAN 1.0, 2 FAN 1.1
    std::string borderRouter;      // border router
    std::string unicast;           // unicast schedule
    std::string broadcast;         // broadcast schedule
    std::string phyModes;          // PHY modes
    int nodes = 0;                 // nodes heard
    float rssi = -200;             // signal, dBFS
    uint64_t packets = 0;          // frames
    double firstSec = 0;           // first heard, s
    double lastSec = 0;            // last heard, s
    int64_t lastWall = 0;          // last heard, clock time
};

struct WsNode {
    std::string eui;               // EUI-64
    uint64_t euiNum = 0;           // EUI-64 as a number
    std::string vendor;            // maker
    int pan = -1;                  // PAN identifier
    std::string role;              // "border router", "router", "joining", "LFN" or "node"
    int routingCost = -1;          // routing cost
    int tpsVersion = -1;           // 1 FAN 1.0, 2 FAN 1.1
    float rssi = -200;             // signal, dBFS
    float snrDb = 0;               // SNR, dB
    uint64_t packets = 0;          // frames
    uint64_t perUtt[kWsUttTypes] = {};   // frames of each type
    uint64_t encrypted = 0;        // encrypted frames
    double lastMhz = 0;            // last channel, MHz
    std::vector<uint8_t> channels; // channels used (one flag per entry of chanMhz)
    int bitRate = 0;               // bit rate, bit/s
    std::string unicast;           // unicast schedule
    std::string broadcast;         // broadcast schedule
    std::string phyModes;          // PHY modes
    std::string authenticator;     // authenticator
    std::string eapState;          // authentication step
    uint32_t frameCounter = 0;     // frame counter
    double firstSec = 0;           // first heard, s
    double lastSec = 0;            // last heard, s
    int64_t lastWall = 0;          // last heard, clock time
    std::string last;              // last frame
};

// one direction of a link
struct WsLink {
    std::string src;               // from
    std::string dst;               // to
    uint64_t srcNum = 0;           // from, as a number
    uint64_t dstNum = 0;           // to, as a number
    uint64_t frames = 0;           // frames
    uint64_t acks = 0;             // acknowledgements
    int rslDbm = -999;             // reported receive level, dBm
    float rssi = -200;             // signal, dBFS
    double lastSec = 0;            // last heard, s
    int64_t lastWall = 0;          // last heard, clock time
};

struct WsFrame {
    int64_t wallTime = 0;          // clock time
    double sec = 0;                // time, s
    double mhz = 0;                // frequency, MHz
    int channel = -1;              // channel number
    int opClass = 0;               // operating class
    int bitRate = 0;               // bit rate, bit/s
    int utt = -1;                  // Wi-SUN frame type
    std::string type;              // type
    std::string src;               // from
    std::string dst;               // to
    int pan = -1;                  // PAN identifier
    int len = 0;                   // PSDU octets with FCS
    float rssi = -200;             // signal, dBFS
    float snrDb = 0;               // SNR, dB
    bool encrypted = false;        // encrypted
    std::string ies;               // information elements
    std::string info;              // details
    std::string hex;               // frame without FCS
};

struct WsHop {
    double sec = 0;                // time, s
    float mhz = 0;                 // frequency, MHz
    int utt = -1;                  // Wi-SUN frame type
    int node = -1;                 // node colour
};

struct WisunTelemetry {
    uint64_t seq = 0;              // update number
    int state = 0;                 // 1: a good frame recently
    double cfoHz = 0;              // frequency offset, Hz
    float snrDb = 0;               // SNR, dB
    float levelDb = -200;          // level, dBFS
    bool dataValid = false;        // data valid
    uint64_t blocksOk = 0;         // good frames
    uint64_t blocksBad = 0;        // bad frames
    uint64_t corrected = 0;        // corrected errors
    double timeSec = 0;            // time received, s
    double inputRate = 0;          // sample rate
    std::string region;            // region
    std::string bandName;          // band
    double bandLoMhz = 0;          // band start, MHz
    double bandHiMhz = 0;          // band end, MHz
    double loMhz = 0;              // covered from, MHz
    double hiMhz = 0;              // covered to, MHz
    int bins = 0;                  // filter bank bins
    double binKhz = 0;             // bin width, kHz
    int channelsCovered = 0;       // channels covered
    std::vector<double> chanMhz;   // channel frequencies, MHz
    uint64_t bursts = 0;           // bursts
    uint64_t dropped = 0;          // dropped
    uint64_t modeSwitches = 0;     // mode switches
    std::vector<std::pair<int, uint32_t>> switchModes;   // modes switched to, with counts
    uint64_t fecFrames = 0;        // FEC-coded frames
    uint64_t perUtt[kWsUttTypes] = {};   // frames of each type
    uint64_t plain = 0;            // clear frames
    uint64_t encryptedFrames = 0;  // encrypted frames
    std::vector<uint32_t> perChannel;    // frames per channel
    float pps = 0;                 // frames per second
    std::vector<float> ppsHist;    // frames per second, history
    float loadPct = 0;             // processing load, %
    std::vector<WsPan> pans;       // networks, newest first
    std::vector<WsNode> nodes;     // nodes
    std::vector<WsLink> links;     // links
    std::vector<WsFrame> log;      // frames, newest first
    std::vector<WsHop> hops;       // channel hops, oldest first
};

inline std::string wisunSummary(const WisunTelemetry& t) {
    char b[128];
    if (t.blocksOk) {
        std::snprintf(b, sizeof b, "%zu networks, %zu nodes, %zu links, %llu frames", t.pans.size(), t.nodes.size(), t.links.size(),
                      (unsigned long long)t.blocksOk);
    } else if (t.loMhz > 0) {
        std::snprintf(b, sizeof b, "listening %.1f - %.1f MHz", t.loMhz, t.hiMhz);
    } else {
        return "listening for Wi-SUN frames";
    }
    return b;
}

} // namespace dect2
