// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT receiver: radio samples in, messages and files out (ITU-R M.2010-3, M.2058-2). Receive only.
#pragma once
#include "dect2/engine/mode_tuning.h"
#include "dect2/navdat/navdat_files.h"
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct NavdatMessage {
    uint32_t id = 0;                   // for messageData(); 0: the one on the air now
    bool fragment = false;             // its first packet was lost: no head, kind and size unknown
    bool complete = false;
    navdat::MessageHead head;          // number, subject, priority, who it is for ...
    std::string typeName;              // "text", "tar.gz", "zip"; "" when unknown
    std::string fileName;              // a name to save it under; the standard sends none
    size_t size = 0;                   // bytes; of a fragment: what is there
    int received = 0, total = 0;       // packets; total 0: unknown
    int heard = 1;                     // broadcasts it was put together from
    double firstSec = 0, lastSec = 0;  // NavdatTelemetry::timeSec
    int64_t firstWall = 0, lastWall = 0;   // the same by the clock of the computer
    std::string preview;               // the start of a text
};

struct NavdatTelemetry {
    enum State : int { Search = 0, SyncOnly, Tracking, Mis, Packets };
    uint64_t seq = 0;
    State state = State::Search;       // SyncOnly: a synchronisation symbol, but the pilots behind it do not fit. Mis: the kind of signal is known. Packets: good ones in the last 20 s
    double timeSec = 0;                // signal time since the receiver was made
    bool signal = false;               // a signal is followed; the fields up to clockPpm are of the last one
    uint32_t signalsFound = 0;         // how often one was found since the receiver was made
    navdat::Mode mode = navdat::Mode::A;
    navdat::Width width = navdat::Width::k10;
    bool misValid = false, tisValid = false;
    navdat::Mis mis;                   // modulation and code rate
    navdat::Tis tis;                   // station, area, start and length of the broadcast
    double bitsPerSec = 0;             // of the files
    float snrDb = 0, merDb = 0;
    double cfoHz = 0, clockPpm = 0;
    bool dataValid = false;            // good packets in the last 20 s
    uint64_t framesReceived = 0, framesMissing = 0;
    uint64_t packetsGood = 0, packetsBad = 0, packetsFiller = 0;
    uint64_t blocksOk = 0, blocksBad = 0;     // LDPC code words
    std::string assumptions;           // the choices that are not the defaults (Assumptions::describe)
    bool assumptionsFound = false;     // ... and the receiver found them by itself
    bool onAir = false;
    NavdatMessage current;             // with onAir
    std::vector<NavdatMessage> messages;      // the last one heard first; fragments behind the messages
    std::vector<cf32> constellation;   // data cells of the last frame, at most 512
    std::vector<float> channelDb;      // SNR of every carrier -K .. K in the last frame: the channel over the noise, at most 512
};

class NavdatReceiver {
public:
    NavdatReceiver();
    ~NavdatReceiver();
    void configure(double rate);              // of the input, from 12 kS/s; starts afresh, the messages stay
    void setSignalOffset(double hz);          // the middle of the signal in the input
    void setAssumptions(const navdat::Assumptions& a);   // starts afresh when they change
    void setAutoAssume(bool on);              // on by default: find other values of the open points by itself
    navdat::Assumptions assumptions() const;  // in use now
    bool ready() const;
    void reset();                             // the input starts afresh, the messages stay
    void clearResults();
    std::string saveResults() const;
    bool loadResults(const std::string& blob);
    void feed(const cf32* iq, size_t n);
    bool telemetry(NavdatTelemetry& out, uint64_t lastSeq) const;
    std::vector<uint8_t> messageData(uint32_t id) const;   // the whole file; what there is of it when it is not complete
    std::string messageText(uint32_t id) const;            // the same read as text, " [...] " where packets are missing
    void setLogCallback(std::function<void(const std::string&)> cb);   // called from feed()
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

ModeTuning navdatTuning();
std::vector<double> navdatChannelsMhz();   // the published channels, the default first
std::string navdatSummary(const NavdatTelemetry& t);

} // namespace dect2
