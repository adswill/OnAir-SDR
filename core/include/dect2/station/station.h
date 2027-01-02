// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The radio for a mode: which of the connected radios can receive it, and when choosing a mode should move to another one. Also the plan that puts several
// channels on one capture (the Everything in view window). Pure logic: no ImGui, no engine, tests in tests/station/test_station.cpp, docs/STATION-3.8.md.
#pragma once
#include "dect2/source/converter.h"
#include <string>
#include <vector>

namespace dect2::station {

struct Radio {
    std::string id;           // persistent radio preference key
    std::string name;
    double minHz = 0, maxHz = 0;   // what it tunes, 0 = not known
    double maxRateHz = 0;          // fastest sample rate, 0 = not known
    bool autoPick = true;          // false for a source the user sets up and the sender tunes (an IQ stream, #798): its range is no promise, so the automatic choice never moves to it
    bool preferred = false;        // user's preferred/primary SDR (#1050): automatic selection returns to it whenever it can handle the mode/frequency
    double tuneOffsetHz = 0;       // mode/hardware offset for this candidate's effective sample rate, applied before converter rfToIf()
    Converter converter;          // evaluate the frequency at the radio input
};

struct ModeNeed {
    double freqHz = 0;        // 0 = not known
    double minRateHz = 0;     // 0 = not known
};

enum class Missing { RadioRange, RadioRate, NoRadioFree };

struct Verdict {
    bool ok = false;
    int radio = -1;                   // the best free radio; -1 = none
    std::vector<Missing> missing;     // what stands in the way
};

// The best radio for the need. busy[i] = radio i is taken by another receiver (may be empty). A busy radio is never chosen: when no other is left,
// radio = -1 with NoRadioFree first and what the best of them would still lack after it.
Verdict assess(const std::vector<Radio>& radios, const ModeNeed& n, const std::vector<bool>& busy = {});

// Should selecting this mode or tuning to a frequency change the radio? Returns the preferred radio when one is set, free, auto-pickable and
// capable; otherwise keeps `current` when it can handle the need (never overruling a working choice), or picks the best free radio.
// current = -1: not a radio (test signal, file): stays -1.
int pickRadio(const std::vector<Radio>& radios, const ModeNeed& n, int current, const std::vector<bool>& busy = {});

// Several modes on ONE capture: where to tune and how fast to sample so that every channel is inside, keeping the usable 80% of the span.
struct CaptureChannel { double freqHz = 0; double widthHz = 0; };
struct CapturePlan {
    bool fits = false;
    double centerHz = 0, rateHz = 0;
    std::vector<int> outside;       // indices of the channels that could not be included (the widest group that fits is kept; ties: the earlier channels)
};
// maxRateHz 0: no limit. The rate is the smallest that holds them, at least minRateHz; the centre avoids landing on a channel (DC spike) when it can.
CapturePlan planCapture(const std::vector<CaptureChannel>& ch, double maxRateHz, double minRateHz = 0);

} // namespace dect2::station
