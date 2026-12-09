// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Two more places a transmission can go instead of a radio (no radio is opened or claimed, no radio-only prompt applies):
//  - the network: the IQ as OnAir IQ-stream packets (docs/IQ-STREAM.md) over UDP or TCP, with the sample rate and the centre frequency in every packet,
//    so a receiver of OnAir that has the source "OnAir TX (UDP)" or "OnAir TX (TCP)" tunes and decodes it as if it were a radio. UDP sends to host:port;
//    TCP serves on host:port (127.0.0.1 this computer only, 0.0.0.0 every network interface) and the receiver connects.
//  - a program that listens for IQ (TxNetConfig::toListener): SimTX's transmission source "GNU Radio IQ", or a GNU Radio TCP source in server mode.
//    OnAir SDR connects to it, as GNU Radio's TCP sink does, and sends bare interleaved float32 I and Q: no header, no frequency. The receiving program
//    takes the sample rate from its own setting and puts the middle of the IQ on its own carrier, so the mode's tuning offset is taken out here.
//  - a sound card: the signal as stereo audio (left = I, right = Q) or as a mono real signal, for a cable into another radio or a virtual audio cable.
// Both write at the pace of the signal's own sample rate, so the generator is not run ahead of the listener.
#pragma once
#include "dect2/source/source.h"
#include <atomic>
#include <memory>
#include <string>

namespace dect2 {

struct TxSinkCounters {   // what the panel shows while the session owns the sink
    std::atomic<uint64_t> samples{0};
    std::atomic<int> clients{0};     // TCP: receivers connected
    std::atomic<double> rateHz{0};
    double seconds() const { const double r = rateHz.load(); return r > 0 ? (double)samples.load() / r : 0.0; }
};

struct TxNetConfig {
    bool udp = true;
    std::string host = "127.0.0.1";   // UDP: where to send. TCP: the address to serve on
    int port = 7355;
    bool toListener = false;          // TCP only: connect to a program that listens on host:port and send it bare float32 IQ (udp is ignored)
    const std::atomic<bool>* cancel = nullptr;   // toListener: set while the owner wants the send to end now (Stop): a write waiting on a stalled link returns at once
    double leadSec = 0;               // toListener: write this far ahead of the clock (the socket holds it) so a stall of the link does not open a hole; 0 = exactly at the pace
    std::string modeId;               // for the log of the receiving side, and (toListener) the mode's tuning offset
    std::shared_ptr<TxSinkCounters> counters;
};
std::unique_ptr<TxSink> makeNetTxSink(const TxNetConfig& c);

// The sample rate for a listening program, which has to be told the same number: the one chosen, else the first usual rate from 48 kHz up that
// holds a signal needing minHz.
double txListenerRate(double chosenHz, double minHz);

struct TxAudioConfig {
    std::string device;               // an output device by name (AudioOut::devices()); "" = the system default
    bool mono = false;                // false: left = I, right = Q. true: the real part on both channels
    float level = 0.7f;               // times the samples (1 = full scale)
    std::shared_ptr<TxSinkCounters> counters;
};
std::unique_ptr<TxSink> makeAudioTxSink(const TxAudioConfig& c);

} // namespace dect2
