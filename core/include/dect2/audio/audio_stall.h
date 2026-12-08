// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// When to open a sound output again. Android can stop a stream for good (a headset or Bluetooth change whose reroute fails, another app
// taking the output): the data callback is then never called again and the receiver plays into nothing until the app is restarted.
#pragma once
#include <cstdint>

namespace dect2 {

class AudioStallWatch {
public:
    static constexpr int64_t kStallMs = 2000;    // no callback for this long: the stream is dead
    static constexpr int64_t kSilentMs = 5000;   // the silent stand-in is running: try the real output this often
    static constexpr int64_t kGapMs = 1000;      // not asked for this long (nothing played, process frozen): count again from here

    // `callbacks`: how often the output has asked for sound so far; `silentDevice`: no real output was opened. true: reopen now.
    bool check(uint64_t callbacks, bool silentDevice, int64_t nowMs) {
        const bool restart = since_ < 0 || nowMs - last_ > kGapMs || (!silentDevice && callbacks != seen_);
        last_ = nowMs;
        seen_ = callbacks;
        if (restart) { since_ = nowMs; return false; }
        if (nowMs - since_ < (silentDevice ? kSilentMs : kStallMs)) return false;
        since_ = -1;
        return true;
    }
    void reset() { since_ = -1; }

private:
    uint64_t seen_ = 0;
    int64_t since_ = -1, last_ = 0;
};

} // namespace dect2
