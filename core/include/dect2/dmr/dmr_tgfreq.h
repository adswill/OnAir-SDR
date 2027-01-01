// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #892: which talkgroup is heard on which frequency and time slot. The call log keeps the last 100 calls, which on a busy trunked
// system in whole-span decoding is a minute or less; this keeps a row per talkgroup, frequency and slot for as long as the user
// wants, counts each call once (it is seen again in every report while it is in the log) and gives a CSV for analysis elsewhere.
#pragma once
#include "dect2/dmr/dmr_tel.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace dect2 {

struct DmrTgFreqRow {
    uint32_t tg = 0;
    bool privateCall = false;     // a private call: tg is the called radio
    double freqHz = 0;            // absolute frequency (0 when decoding one channel and the frequency is not known)
    int slot = 0;
    int calls = 0;
    double airtimeSec = 0;
    std::set<uint32_t> radios;    // talkers heard
    int64_t firstWall = 0, lastWall = 0;
};

class DmrTgFreqLog {
public:
    // Feed the call log of one report. centreHz: the radio's centre (whole span: a call's carrierHz is relative to it), or the
    // channel's frequency when one channel is decoded. wall: Unix time now.
    void add(const std::vector<DmrCall>& log, double centreHz, int64_t wall) {
        for (const auto& c : log) {
            if (c.kind > 2 || c.dst == 0) continue;   // voice calls with a known target
            const double f = c.carrierId > 0 ? centreHz + c.carrierHz : centreHz;
            const double fr = std::round(f / 10) * 10;
            const auto key = std::make_tuple(c.carrierId, (int64_t)std::llround(c.startSec * 1000), c.slot, c.dst);
            auto it = seen_.find(key);
            if (it != seen_.end() && it->second < 0) continue;   // cleared by the user while still in the call log
            const double dur = c.active ? c.voiceFrames * 0.02 : std::max(0.0, c.endSec - c.startSec);
            DmrTgFreqRow& r = row(c.dst, c.kind == 1, fr, c.slot, wall);
            if (it == seen_.end()) { r.calls++; seen_[key] = dur; r.airtimeSec += dur; }
            else if (dur > it->second) { r.airtimeSec += dur - it->second; it->second = dur; }
            if (c.src) r.radios.insert(c.src);
            r.lastWall = wall;
        }
        if (seen_.size() > 20000) seen_.clear();   // the log holds 100 calls: old keys are never seen again
    }
    // busiest first
    std::vector<const DmrTgFreqRow*> rows() const {
        std::vector<const DmrTgFreqRow*> v;
        for (const auto& kv : rows_) v.push_back(&kv.second);
        std::sort(v.begin(), v.end(), [](const DmrTgFreqRow* a, const DmrTgFreqRow* b) { return a->airtimeSec != b->airtimeSec ? a->airtimeSec > b->airtimeSec : a->lastWall > b->lastWall; });
        return v;
    }
    size_t size() const { return rows_.size(); }
    // The calls counted so far stay marked, so the ones still in the call log do not bring their rows back
    void clear() { rows_.clear(); for (auto& kv : seen_) kv.second = -1; }
    std::string csv() const {
        std::string o = "talkgroup,private,frequency_mhz,slot,calls,airtime_s,radios,first_utc,last_utc\n";
        char b[200];
        for (const auto* r : rows()) {
            snprintf(b, sizeof b, "%u,%d,%.5f,%d,%d,%.1f,%zu,%lld,%lld\n", r->tg, (int)r->privateCall, r->freqHz / 1e6, r->slot, r->calls, r->airtimeSec, r->radios.size(),
                     (long long)r->firstWall, (long long)r->lastWall);
            o += b;
        }
        return o;
    }

private:
    DmrTgFreqRow& row(uint32_t tg, bool priv, double f, int slot, int64_t wall) {
        auto k = std::make_tuple(tg, priv, (int64_t)std::llround(f), slot);
        auto it = rows_.find(k);
        if (it == rows_.end()) {
            DmrTgFreqRow r; r.tg = tg; r.privateCall = priv; r.freqHz = f; r.slot = slot; r.firstWall = wall; r.lastWall = wall;
            it = rows_.emplace(k, r).first;
        }
        return it->second;
    }
    std::map<std::tuple<uint32_t, bool, int64_t, int>, DmrTgFreqRow> rows_;
    std::map<std::tuple<int, int64_t, int, uint32_t>, double> seen_;
};

}   // namespace dect2
