// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal receive view: the spectrum and waterfall with the decode box, click to tune, a frequency readout under the cursor.
#pragma once
#include "multi_rx.h"
#include <vector>

struct Waterfall;
namespace kaalapp { struct Settings; }

namespace rxview {

struct In {
    const std::vector<float>* spec = nullptr;   // dBFS bins across the span, centred on centreHz
    Waterfall* wf = nullptr;                    // null until the texture exists
    double centreHz = 0, spanHz = 250e3, bwHz = 10e3, boxHz = 15e3, cfoHz = 0, stepHz = 12500;   // boxHz: the capture box, wider than the signal bwHz
    int state = 0;                              // 0 no input, 1 searching, 2 locked
    const std::vector<kaalapp::StationView>* stations = nullptr;   // the multi-station receiver's stations: a box each (the manual box is hidden while there are some)
    float minDb = -100, maxDb = -32, height = 300;
};
struct Out {
    bool tune = false;       // the user clicked: tune to newHz
    double newHz = 0;
    bool stepChanged = false;
    double newStepHz = 0;    // the wheel changed the step
    int pickId = -1;         // the user clicked the box of this station
};

// The channel width of the profile in the settings: 20 kHz for frame v4 and for v3 at 24 / 32 kbit/s, else 10 kHz.
double channelBandwidthHz(const kaalapp::Settings& s);
// The capture box: 1.5 times the signal width (30 kHz for a 20 kHz signal, 15 kHz for 10 kHz). The live receiver searches the whole 96 kHz it
// decimates to for the carrier and mixes it to 0 Hz itself (kaal_live.cpp coarseDecide), so the signal may lie anywhere in the box.
double captureBoxHz(double signalBwHz);
// Where the signal really is: the tuned centre plus the carrier offset the receiver reports.
double signalPosHz(double centreHz, double cfoHz);
// Whether that position (the signal's own width included) lies inside the box centred on centreHz.
bool signalInBox(double centreHz, double cfoHz, double boxHz, double signalBwHz);
// The ghost box a click at hz would give: its centre (hz rounded to the step) and its edges.
struct Box { double lo, hi, centre; };
Box ghostBox(double hz, double stepHz, double boxHz);
// The frequency of the strongest bin within +-halfRangeHz of hz (the snap of a double-click).
double snapToPeak(const std::vector<float>& spec, double centreHz, double spanHz, double hz, double halfRangeHz);
// hz rounded to the step.
double roundToStep(double hz, double stepHz);
Out draw(const In& in);

}  // namespace rxview
