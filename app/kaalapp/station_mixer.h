// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sound of the multi-station receiver. Every warm station feeds its decoded audio into a ring of its own (about 3 s, any source rate); the one
// output asks for 48 kHz stereo and gets the selected station, with a 20 ms gain crossfade when the selection changes. Nothing is reopened or reset
// on a switch: the new station's audio is already waiting in its ring.
#pragma once
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
#include <vector>

namespace kaalapp {

class StationMixer {
public:
    static constexpr int kOutRate = 48000;
    static constexpr double kRingSec = 3.0, kFadeSec = 0.02, kMinBackfillSec = 0.3;

    // Decoded mono audio of a station at rateHz (any thread; the ring keeps the newest ~3 s).
    void push(int id, const int16_t* mono, size_t n, int rateHz);
    void remove(int id);
    void clear();
    // The station that is heard (-1: none). Its ring is trimmed to the newest burst (at least 0.3 s): what a station delivered in blocks (a music
    // superframe) is played from its start, a continuous voice stream is not heard seconds late.
    void select(int id);
    int selected() const;
    void setStationGain(int id, float g);   // a station that is heard besides the selected one (0 = not)
    void setVolume(float v);
    void setMuted(bool m);
    void setSilent(bool s);                 // tests: the output is silence
    // The audio thread: frames of interleaved stereo float at kOutRate.
    void pull(float* stereo, int frames);
    size_t buffered(int id) const;          // samples waiting, at the station's own rate
    bool has(int id) const;
    int stationCount() const;
    // Milliseconds from the last select() to the first non-silent output sample of that station (-1 until it was heard).
    double lastSwitchMs() const;

private:
    struct Ring {
        std::vector<float> buf;
        size_t w = 0, count = 0;     // write position, unread samples
        double frac = 0;             // fractional read position between the oldest two samples
        int rate = 16000;
        size_t lastChunk = 0;
        float gain = 0, extra = 0;
    };
    mutable std::mutex mu_;
    std::map<int, Ring> rings_;
    int sel_ = -1;
    float volume_ = 0.8f;
    bool muted_ = false, silent_ = false;
    std::chrono::steady_clock::time_point selAt_;
    bool waitFirst_ = false;
    double switchMs_ = -1;
};

}  // namespace kaalapp
