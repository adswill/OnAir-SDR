// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Receivers for the data radio of the US railroads, ATCS (900 MHz) and PTC (220 MHz): every channel that lies inside the capture at once. Receive only.
#pragma once
#include "rail_tel.h"
#include <functional>
#include <memory>

namespace dect2 {

class RailReceiver {
public:
    explicit RailReceiver(rail::System system);
    ~RailReceiver();
    void configure(double rate);        // ATCS from 48 kS/s, PTC from 96 kS/s
    void setCenterHz(double hz);        // needed for the channel plan; without it only the tuned channel is received
    void setSignalOffset(double hz);    // the tuned channel, received too when it is not in the plan
    void setChannels(std::vector<double> hz);   // instead of the system's own plan; empty: back to that
    bool ready() const;
    void reset();
    void clearResults();
    void feed(const cf32* iq, size_t n);
    bool telemetry(RailTelemetry& out, uint64_t lastSeq);
    void setLogCallback(std::function<void(const std::string&)> cb);
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

std::vector<double> railChannels(rail::System system);   // Hz
std::string railSummary(const RailTelemetry& t);

} // namespace dect2
