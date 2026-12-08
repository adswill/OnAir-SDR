// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Retuning a running engine: each receiver that reports its centre frequency must report the new one. Which receivers are placed at all
// is checked from the source by tests/engine/check_retune_placement.py.
#include "dect2/dme/dme_live.h"
#include "dect2/edacs/edacs_rx.h"
#include "dect2/engine/engine.h"
#include "dect2/lorawan/lorawan_rx.h"
#include "dect2/ltr/ltr_rx.h"
#include "dect2/mpt1327/mpt1327_engine.h"
#include "dect2/smartnet/smartnet_rx.h"
#include "dect2/t2/t2rx.h"
#include "dect2/tetrapol/tetrapol_rx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
using namespace dect2;

static int fails = 0;

template <class Get> static void retune(const ModeTuning& mt, Get centre) {
    Engine e;
    DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "synthetic";
    TuneSettings tune;
    tune.sampleRate = mt.sampleRate; tune.bandwidthMhz = mt.bandwidthMhz; tune.centerHz = mt.defMhz * 1e6; tune.synth.mode = mt.stdMode;
    e.setStandard(mt.stdMode);
    if (!e.start(dev, tune, FileOptions{})) { printf("FAIL: %s: engine start\n", mt.id); fails++; return; }
    for (double step : {0.4e6, 0.0071e6}) {
        tune.centerHz = mt.defMhz * 1e6 + step;
        if (!e.retune(tune)) { printf("FAIL: %s: retune\n", mt.id); fails++; break; }
        const double want = tune.centerHz + mt.tuneOffsetHz;
        RxTelemetry t;
        double got = 0;
        for (int i = 0; i < 50 && std::fabs(got - want) > 1; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(100)); e.latestRx(t, 0); got = centre(t); }
        if (std::fabs(got - want) > 1) { printf("FAIL: %s: centre %.0f Hz after a retune, want %.0f\n", mt.id, got, want); fails++; }
    }
    e.stop();
}

int main() {
    retune(mpt1327Tuning(), [](const RxTelemetry& t) { return t.mpt1327.centerHz; });
    retune(ltrTuning(), [](const RxTelemetry& t) { return t.ltr.centerHz; });
    retune(edacsTuning(), [](const RxTelemetry& t) { return t.edacs.centerHz; });
    retune(smartnetTuning(), [](const RxTelemetry& t) { return t.smartnet.centerHz; });
    retune(lorawanTuning(), [](const RxTelemetry& t) { return t.lorawan.centerHz; });
    retune(tetrapolTuning(), [](const RxTelemetry& t) { return t.tetrapol.centerHz; });
    retune(dmeTuning(), [](const RxTelemetry& t) { return t.dme.centerHz; });
    if (!fails) printf("OK\n");
    return fails ? 1 : 0;
}
