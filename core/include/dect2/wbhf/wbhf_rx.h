// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// Receiver for wideband HF data (MIL-STD-188-110D Appendix D, 3 to 48 kHz): finds every preamble by itself, receives every waveform (WID 0 - 13) and gives the bytes of
// each message. Receive only. A transmission joined after its preamble is not received.
#pragma once
#include "dect2/engine/mode_tuning.h"
#include "dect2/wbhf/wbhf_sync.h"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct WbhfMode {
    int bandwidthKHz = 0, wid = -1;     // 0: none yet
    std::string modulation;             // "QPSK"
    std::string codeRate;               // "3/4"; empty for WID 0
    int bitRate = 0;                    // bit/s
    std::string interleaver;            // "ultra short", "short", "medium", "long"
    int constraintLength = 0;           // 7 or 9
};

struct WbhfMessage {
    uint64_t id = 0;
    double timeSec = 0, durationSec = 0;    // start of the data, in the time of the receiver
    int64_t wallTime = 0;
    WbhfMode mode;
    float snrDb = 0;                        // in the bandwidth of the waveform, mean
    double cfoHz = 0;
    bool complete = false;                  // the end of message was seen; false: cut off
    uint64_t size = 0;                      // bytes received; `bytes` holds at most the first kWbhfMessageBytes of them
    std::vector<uint8_t> bytes;
    uint32_t blocks = 0, blocksBad = 0;     // interleaver blocks; the standard has no checksum, a bad one is doubtful by its share of channel errors
    std::vector<uint32_t> badBlocks;        // their numbers from 0, at most kWbhfBadListed
    uint32_t blockBytes = 0;                // block n holds the bytes from n * blockBytes on
    uint64_t channelErrors = 0, channelBits = 0;
};

inline constexpr size_t kWbhfMessages = 200, kWbhfMessageBytes = 4u << 20, kWbhfAllBytes = 16u << 20, kWbhfBadListed = 1000, kWbhfPoints = 512;

struct WbhfTelemetry {
    uint64_t seq = 0;
    double inputRate = 0, timeSec = 0;
    int state = 0;                      // 0 search, 1 receiving a preamble, 2 data
    bool dataValid = false;             // a block was good in the last 5 seconds
    WbhfMode mode;                      // of the signal received now or last
    double snrDb = 0, cfoHz = 0, clockPpm = 0, timingMs = 0;   // clockPpm: positive when the sender is fast; timingMs: how far the paths have moved
    double dataInSec = 0;               // state 1: until the data begin
    uint64_t preambles = 0, blocksOk = 0, blocksBad = 0, channelErrors = 0, channelBits = 0;   // since configure or clear
    std::vector<float> delayProfile;    // mean power by delay
    double delayFirstMs = 0, delayStepMs = 0;
    std::vector<cf32> constellation;    // mean power 1, the scrambling of PSK taken off
    uint64_t messageBytes = 0;          // of the message received now
    std::vector<uint8_t> messageTail;   // its newest bytes, at most 4096; the message enters the list when it ends
    std::vector<std::shared_ptr<const WbhfMessage>> messages;   // the newest first; never null, never changed
};

class WbhfReceiver {
public:
    enum class Place { Centred, Upper, Lower };
    WbhfReceiver();
    ~WbhfReceiver();
    void configure(double rate);
    void setSignalOffset(double hz);    // from the centre of the input to the middle of the signal, or to the dial frequency of a sideband radio
    void setBandwidthKhz(int kHz);      // 0: find it among all that fit into the input
    void setPlacement(Place p);
    bool ready() const;                 // false: no rate yet, no such bandwidth, or it does not fit into the input
    void reset();                       // the input starts afresh, the messages stay; a message under way is listed as cut
    void clearResults();
    std::string saveResults() const;    // with the message under way
    bool loadResults(const std::string& blob);
    void feed(const cf32* iq, size_t n);
    bool telemetry(WbhfTelemetry& out, uint64_t lastSeq);
    void setLogCallback(std::function<void(const std::string&)> cb);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

std::string wbhfModeText(const WbhfMode& m);   // "24 kHz WID 7, 8PSK 3/4, 38400 bit/s, short interleaver, K 7"
ModeTuning wbhfTuning();
std::string wbhfSummary(const WbhfTelemetry& t);

}   // namespace dect2
