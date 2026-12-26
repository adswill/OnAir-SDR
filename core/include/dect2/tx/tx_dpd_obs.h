// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The observation receivers of the DPD engine (tx_dpd.h): the radio that listens to the attenuated output of the power amplifier.
//   Dual-device: a second radio (RTL-SDR, Airspy, a second HackRF, ...) opened as an ordinary IqSource, used for nothing else.
//   Full duplex: the RX side of the transmit radio itself (a PlutoSDR through its own library, other full-duplex radios through the
//                TxSink::openObservation hook). No receiver of the app can use that radio's RX while the transmission runs.
#pragma once
#include "dect2/tx/tx.h"

namespace dect2::dpd {

struct ObsSetup {
    enum Kind { SecondRadio, SameRadio, Simulated } kind = SecondRadio;   // Simulated: a model of an amplifier and an unsynchronised receiver (no hardware, for trying the panel)
    DeviceInfo device;          // SecondRadio: the observation radio
    double rateHz = 2.4e6;      // the observation rate asked for (RTL-SDR: 2.048 to 2.4 Msps)
    double gainDb = 20;         // keep the observation below clipping: the signal there is attenuated, but the radio's own gain still matters
    int lnaDb = 16, vgaDb = 20;
    bool ampOn = false, biasTee = false;
    double centerHz = 0;        // 0: the transmit radio frequency; else a fixed centre (a transverter, an up-converter after the exciter)
    double offsetHz = 0;        // added to the centre when centerHz is 0 (a known offset of the observation chain)
    std::map<std::string, std::string> radio;   // the observation radio's own settings
    // Simulated only
    double simSat = 0.6;        // the amplifier's saturation amplitude (full scale 1.0): the lower, the harder the signal is compressed
    double simSnrDb = 60;       // noise of the simulated observation receiver
    double simLatencyMs = 40;   // delay of the simulated observation (USB buffers)
    double simCfoHz = 800;      // carrier offset of the simulated receiver
};

// The factory for TxDpdSetup::makeObserver.
std::function<std::unique_ptr<Observer>(const TxTune&, double, TxSink*, std::string&)> makeObserverFactory(const ObsSetup& s);

}
