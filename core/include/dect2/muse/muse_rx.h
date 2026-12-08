// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MUSE (Hi-Vision) receiver: FM channel to pictures and digital sound.
// feed() runs on the analysis thread; telemetry(), frame() and the setters may be called from other threads.
#pragma once
#include "dect2/atv/atv_tel.h"
#include "dect2/common/ring.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/muse/muse_tel.h"
#include <cstddef>
#include <functional>
#include <memory>
#include <string>

namespace dect2 {

ModeTuning museTuning();

class MuseReceiver {
public:
    MuseReceiver();
    ~MuseReceiver();
    void configure(double inputRateHz);
    void setSignalOffset(double hz);
    void setDeviationHz(double hz);   // FM deviation (Hz)
    bool ready() const;
    void reset();
    void feed(const cf32* x, size_t n);
    bool telemetry(MuseTelemetry& out, uint64_t lastSeq);
    std::shared_ptr<const AtvFrame> frame(uint64_t& lastSeq);
    void setVolume(float v);
    void setMuted(bool m);
    void setSilent(bool s);           // decode the sound without opening an audio device
    // Every block of decoded sound as interleaved stereo at 48 kHz, on the feed() thread. Set it before feeding.
    void setAudioTap(std::function<void(const float* stereo, size_t frames)> tap);
    void setLogCallback(std::function<void(const std::string&)> cb);

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2
