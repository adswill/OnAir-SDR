// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The log of the whole-band list: every signal the WideSession ever found, by frequency, also after it went silent or the radio was tuned away.
// One record per signal: what it is, when it was first and last heard, how long and how many times it was on the air, its best strength and the last
// thing its decoder said. station/heard.h searches decoded MESSAGES by who sent them; this keeps the signals, decoded or not.
// Pure logic, no clock and no files of its own: tests/engine/test_signal_log.cpp.
#pragma once
#include "dect2/channels/memory_bank.h"
#include "dect2/engine/wide_session.h"
#include <map>
#include <string>
#include <vector>

namespace dect2 {

struct SignalRecord {
    double absHz = 0, bandwidthHz = 0;
    WsKind kind = WsKind::Unknown;
    std::string identity;        // the last thing the identifier said (an unknown signal: empty)
    std::string lastText;        // the decoder's last line while the signal was decoded
    double first = 0, last = 0;  // Unix seconds
    double onAirSec = 0;         // time on the air, all transmissions together
    uint64_t times = 0;          // transmissions
    double bestSnrDb = 0;
    bool active = false;         // on the air at the last update (not saved)
    uint64_t pass = 0;           // the update that saw it last (not saved)
};

class SignalLog {
public:
    explicit SignalLog(size_t maxRecords = 20000) : max_(maxRecords ? maxRecords : 1) {}

    // The list as it is now. Call it a few times a second; entries without a known frequency are left out. Returns whether anything changed.
    bool update(const std::vector<WsEntry>& es, double nowUnix);
    // The session stopped or the radio was retuned: nothing is on the air until the next update
    void silence();

    const std::vector<SignalRecord>& records() const { return rec_; }   // in the order they were first heard
    void clear();
    uint64_t dropped() const { return dropped_; }   // records given up since the start because the log was full (the longest silent ones)

    std::string toText() const;                  // one line per record
    size_t fromText(const std::string& s);       // adds to an empty log; lines that make no sense are skipped. Returns the records read

private:
    int find(double absHz, double bandwidthHz) const;
    void makeRoom();
    std::vector<SignalRecord> rec_;
    std::multimap<double, int> byHz_;            // absHz -> index in rec_
    std::map<int, int> ofEntry_;                 // entry id -> index in rec_
    double lastUpdate_ = 0;
    uint64_t pass_ = 0;
    size_t max_;
    uint64_t dropped_ = 0;
};

// Frequency, mode or any part of the texts, upper and lower case alike; several words must all be found. An empty filter takes everything.
bool signalMatches(const SignalRecord& r, const std::string& filter);
bool signalMatches(const WsEntry& e, const std::string& filter);

// The groups the lists can be narrowed to
enum class SignalGroup : int { All = 0, Voice, Broadcast, ShipsAircraft, Data, Unknown, Count };
SignalGroup signalGroupOf(WsKind k);   // never All
inline bool signalInGroup(WsKind k, SignalGroup g) { return g == SignalGroup::All || signalGroupOf(k) == g; }

// "Open": what the memory recall needs to tune to this signal in its own mode. False for a signal nobody knows the mode of.
// absHz: for the fixed-frequency services any frequency of theirs; text: what is known about it (a pager: POCSAG or FLEX)
bool signalMemory(WsKind k, double absHz, double bandwidthHz, const std::string& text, Memory& out);

} // namespace dect2
