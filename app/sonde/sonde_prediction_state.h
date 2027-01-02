// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 OnAir contributors

#pragma once
#include "dect2/sonde/sonde_tel.h"
#include <atomic>
#include <string>

namespace sondemap {

// Without GPS time, anchor the receiver's clock once. Both ages refer to the same
// sample, so their difference tracks the frame even when the UI redraws late.
struct FrameClock {
    double firstUnix = -1, lastUnix = -1;
    uint64_t frames = 0;

    double update(const dect2::SondeInfo& s, double wall) {
        if (!s.hasTime && lastUnix >= 0 && frames == s.framesOk) return lastUnix;
        if (firstUnix < 0 || s.framesOk < frames) firstUnix = wall - s.firstHeardS;
        frames = s.framesOk;
        if (s.hasTime) lastUnix = s.unixTime;
        else if (s.firstHeardS > 0 && s.firstHeardS >= s.lastHeardS) lastUnix = firstUnix + (s.firstHeardS - s.lastHeardS);
        else lastUnix = wall - s.lastHeardS;   // first frame or no receiver age
        return lastUnix;
    }
};

// The UI owns the request. The worker only reads cancelled, which stays set
// until the old worker has finished, even if the same sonde is selected again.
struct HearingRequest {
    std::atomic<bool> cancelled{true};
    std::string serial;
    double startedAt = 0;
    bool findSpot = false;

    void start(const std::string& id, bool spot, double now) {
        serial = id;
        findSpot = spot;
        startedAt = now;
        cancelled = false;
    }
    bool due(const std::string& id, bool spot, double now) const {
        return cancelled.load() || id != serial || spot != findSpot || now - startedAt > 30;
    }
};

} // namespace sondemap
