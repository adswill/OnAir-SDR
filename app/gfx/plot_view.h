// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the spectrum and the waterfall show, kept for each receiver: one shared copy made two receivers with different sample rates
// reset each other's zoom every frame. Tests: tests/app/test_plot_view.cpp.
#pragma once
#include "../state/per_receiver.h"
#include <algorithm>

namespace plotview {

struct View {
    double lo = 0, hi = 0;                  // the frequency view the spectrum and the waterfall share, MHz
    double pendSpan = 0, pendUntil = 0;     // a span a recalled memory asked for, until the radio has settled
    double appliedC = 0, appliedFs = 0;     // the radio that span was last put on
    double lastC = 0, lastFs = 0;           // the radio the plot axis last saw
    double updC = 0, updFs = 0;             // the same for the zoom slider and keys
    float setMin = 1, setMax = 0;           // the dB range last given to the spectrum axis
    int specFrame = -10;                    // the frame the spectrum was last drawn
    bool lastCentre = false, follow = false; double lastMarker = 0;   // target mode: the view following the tuner
    double wfLo = 0, wfHi = 0; bool wfPending = false;   // the time view the wheel asks for (paused waterfall, or looking back)
    double wfFrac = 0;                      // how far the live picture had slid when it was last drawn
    bool wasBack = false;
    int wfFrame = -10;
    float sMin = 1e9f, sMax = 1e9f, wMin = 1e9f, wMax = 1e9f; double savedAt = 0;   // the ranges as last saved

    // The frequency axis for a radio at rc with a band fs wide, tuned to chan.
    void followBand(double rc, double fs, double chan) {
        const double bLo = rc - fs / 2, bHi = rc + fs / 2, span = hi - lo;
        if (lastFs != fs || !(hi > lo) || (lastC != rc && span >= lastFs * 0.999)) { lo = bLo; hi = bHi; }   // a new band, or a view that showed all of the old one
        else if (lastC != rc) {   // a retune keeps the user's zoom (#238): the same view if the channel is still in it, else the same span around the channel
            double l = chan >= lo && chan <= hi ? lo : chan - span / 2;
            l = std::max(bLo, std::min(l, bHi - span));
            lo = l; hi = l + span;
        }
        lastC = rc; lastFs = fs;
    }
};

inline View& of(int rx) { return perReceiver<View, 4>(rx); }

}  // namespace plotview
