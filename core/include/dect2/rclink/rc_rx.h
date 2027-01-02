// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radio-control and mesh link monitor: Reticulum / RNode (LoRa), ExpressLRS sub-GHz and 2.4 GHz (LoRa, GFSK and FLRC), MAVLink on SiK radios, FrSky and FlySky. Each of them is its own
// entry in the mode list (a protocol mask, setProtocols). Receive only: nothing is transmitted, nothing here can command a vehicle.
//
// LoRa links use the demodulator of the mesh receiver (mesh_lora.h): one channel filter per channel and bandwidth, a demodulator per spreading factor.
// ELRS GFSK and FLRC share a filter per hop. Other FSK links share one burst finder over the whole capture (rc_fsk.h): a hopping link is heard on every hop channel inside the captured band.
// ExpressLRS: without a binding phrase only structure is shown; the phrase is held in memory only and is only ever the one the user typed.
//
// Written to the engine's contract: configure() once the sample rate is known, feed() from the analysis thread (never blocks), telemetry() and the setters
// from the interface thread.
#pragma once
#include "dect2/engine/mode_tuning.h"
#include "dect2/common/ring.h"
#include "dect2/rclink/rc_tel.h"
#include <functional>
#include <memory>
#include <string>

namespace dect2 {

class RcLinkReceiver {
public:
    RcLinkReceiver();
    ~RcLinkReceiver();
    void configure(double inputRateHz);
    void setSignalOffset(double hz);          // where the user's frequency sits in the samples
    void setCenterHz(double hz);              // the radio's centre (0: unknown, a file): the frequency shown with each frame
    bool ready() const;
    void reset();
    void clearResults();
    void feed(const cf32* x, size_t n);
    void flush();                             // tests, end of a file: decode what is still open
    bool telemetry(RcTelemetry& out, uint64_t lastSeq);
    void setLogCallback(std::function<void(const std::string&)> cb);

    // settings (any thread; applied at the next feed())
    void setProtocols(int mask);              // rclink::Proto bits
    void setBindingPhrase(const std::string& phrase);   // "" forgets it. Not stored anywhere.
    void setElrsDomain(int index);            // index into elrsDomains()
    static constexpr int kFlrcOnly = -1;
    void setElrsRateHz(int hz);              // 2.4 GHz: 0 Auto, -1 FLRC (F1000/F500/D500/D250), positive Hz select LoRa
    void setLoraPlan(double bwHz, int sf);    // Reticulum: 0 = the automatic search
    void setSikAirRate(int kbps);             // 0 = try every SiK air rate
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

struct RcElrsDomain {
    const char* name;
    double startHz, stopHz;
    int channels;
    bool firstHopSync = false; // 0.x and 1.x on wide bands
    int excludeFirst = -1, excludeLast = -1;
    double middleHopHz = 0; // nonuniform three-channel plans
    bool is2G4() const { return startHz > 2e9; }
    double tuneHz() const {
        if (is2G4()) return firstHopSync ? 2402e6 : 2440e6;
        if (firstHopSync) return startHz + 3e6; // keep the first hop inside an 8 Msps capture
        return (startHz + stopHz) / 2;
    }
};
const std::vector<RcElrsDomain>& rcElrsDomains();       // FHSS.cpp, with historical plans appended
ModeTuning rcLinkTuning();
ModeTuning crossfireTuning();   // TBS Crossfire (family 906, engine standard 908): the same receiver with only the Crossfire identifier on

} // namespace dect2
