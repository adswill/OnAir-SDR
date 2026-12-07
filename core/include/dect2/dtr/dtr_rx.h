// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Motorola DTR / CLR 900 MHz hop follower, receive only. A wide capture (any centre and sample rate inside 902 - 928 MHz) is cut by an FFT into the 500 grid
// channels (902.525 MHz + 50 kHz steps); a burst on a channel is energy over that channel's noise floor with hysteresis. Each burst gives its hopset
// (channel mod 10 + 1) and place in it; per hopset the receiver measures the dwell, the hop rate (the period the burst starts fit), the channels seen and
// their order. Nothing is decoded; voice is never decoded. The hop order, dwell and frame format of real radios are not known: tested on simulated signals only.
#pragma once
#include "dtr_tel.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/common/ring.h"
#include <cstddef>
#include <functional>
#include <memory>
#include <string>

namespace dect2 {

class DtrReceiver {
public:
    DtrReceiver();
    ~DtrReceiver();
    void configure(double inputRateHz);
    void setSignalOffset(double hz);          // the dial frequency sits this far above 0 Hz of the input
    void setDialFreqHz(double hz);            // the frequency tuned (the centre of the capture, 915 MHz by default)
    bool ready() const;
    void reset();
    void feed(const cf32* x, size_t n);
    bool telemetry(DtrTelemetry& out, uint64_t lastSeq);
    void clearResults();
    std::string saveResults() const;
    bool loadResults(const std::string& blob);   // false: not this build's format
    void setLogCallback(std::function<void(const std::string&)> cb);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

ModeTuning dtrTuning();

} // namespace dect2
