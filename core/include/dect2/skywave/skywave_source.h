// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#pragma once
// The "skywave" virtual radio: the receive side of the Skywave engine (skywave_client.h) as an IqSource.
#include "dect2/skywave/skywave_client.h"
#include "dect2/source/source.h"
#include <map>
#include <memory>

namespace dect2 { class TxGenerator; }

namespace dect2::skywave {

// The station set-up the source starts the engine with when it is not running. Core reads no preferences: the app puts its stored Setup here.
void setStoredSetup(const Setup& s);
Setup storedSetup();

constexpr double kSourceRateHz = 768000;
DeviceInfo sourceDevice();   // the entry in the radio list (listRadios adds it when there is an engine)
std::unique_ptr<IqSource> makeSkywaveSource();
// The sample rate the source needs to receive this wide transmission with the dial at centreHz; 0: it cannot from there.
double wideRateNeeded(const WideSignal& w, double centreHz);

// Which catalogue stations to make with the dial at centreHz: those at or near it, nearest first, at most 3.
std::vector<WideSignal> nearSignals(std::vector<WideSignal> all, double centreHz);

// Makes signals from their mode and settings and adds them to a block of IQ centred on centreHz.
class SignalMixer {
public:
    SignalMixer(int maxAtOnce);
    ~SignalMixer();
    // unitsPerMilli: stream amplitude of a 0 dBm signal. unixSeconds: the time of the first sample (slotted modes start in step with the clock).
    void mix(const std::vector<WideSignal>& signals, double centreHz, double rateHz, double unitsPerMilli, std::vector<std::complex<float>>& out,
             double unixSeconds);
    void clear();

private:
    struct Voice;
    int max_;
    std::map<std::string, Voice> voices_;
};

}  // namespace dect2::skywave
