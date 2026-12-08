// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Retuning with a channelised voice mode running: the receiver must learn the new centre (else a carrier is named off by the retune step), and in
// automatic the channel at the tuned frequency plays, else the strongest one, and the status says which.
#include "dect2/chanvoice/chv_gen.h"
#include "dect2/chanvoice/chv_rx.h"
#include "dect2/chanvoice/chv_tel.h"
#include "dect2/engine/engine.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
using namespace dect2;
using namespace dect2::chv;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static void engineRetune(Service svc) {
    const ModeTuning mt = chanVoiceTuning(svc);
    Engine e;
    DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "synthetic";
    TuneSettings tune;
    tune.sampleRate = mt.sampleRate; tune.bandwidthMhz = mt.bandwidthMhz; tune.centerHz = 439.0e6; tune.synth.mode = mt.stdMode;
    e.setStandard(mt.stdMode);
    CHECK(e.start(dev, tune, FileOptions{}), "%s: engine start", mt.id);
    for (double mhz : {439.4, 439.0071}) {
        tune.centerHz = mhz * 1e6;
        CHECK(e.retune(tune), "%s: retune", mt.id);
        RxTelemetry t;
        const double want = tune.centerHz + mt.tuneOffsetHz;
        for (int i = 0; i < 40 && std::fabs(t.chanvoice.centerHz - want) > 1; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(100)); e.latestRx(t, 0); }
        CHECK(std::fabs(t.chanvoice.centerHz - want) <= 1, "%s: centre %.0f Hz after a retune, want %.0f", mt.id, t.chanvoice.centerHz, want);
    }
    e.stop();
}

// a strong carrier at 439.050 MHz and a weaker one at 438.800 MHz, the receiver tuned to dialMhz
static ChvTelemetry listenAt(double dialMhz) {
    GenScene sc; sc.rate = 2e6; sc.centreMhz = 439.2; sc.durSec = 2.0; sc.noiseSigma = 0.003;
    GenTx a; a.mhz = 439.050; a.mod = Demod::Nfm; a.amp = 0.3; a.cfoHz = 600; a.startSec = 0.2; a.durSec = 1.8;
    GenTx b = a; b.mhz = 438.800; b.amp = 0.05; b.cfoHz = -500;
    sc.tx = {a, b};
    ChanVoiceReceiver rx;
    rx.setService(Service::Fsync); rx.setSilent(true);
    rx.configure(sc.rate);
    rx.setCenterHz(sc.centreMhz * 1e6);
    rx.setDialHz(dialMhz * 1e6);
    const auto x = makeChanVoiceScene(sc);
    for (size_t i = 0; i < x.size(); i += 8192) rx.feed(x.data() + i, std::min<size_t>(8192, x.size() - i));
    ChvTelemetry t;
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    rx.telemetry(t, 0);
    return t;
}

int main() {
    engineRetune(Service::Fsync);
    engineRetune(Service::Ham);
    struct Case { double dial, hears; int why; } cases[] = {{439.0, 439.050, kChvWhyStrongest}, {439.4, 439.050, kChvWhyStrongest}, {438.8, 438.800, kChvWhyTuned}, {439.05, 439.050, kChvWhyTuned}};
    for (const Case& c : cases) {
        const ChvTelemetry t = listenAt(c.dial);
        CHECK(std::fabs(t.playingMhz - c.hears) < 0.001 && t.playingWhy == c.why, "tuned %.4f: hears %.4f MHz (why %d), want %.4f (why %d): %s", c.dial, t.playingMhz, t.playingWhy, c.hears, c.why, chvSummary(t).c_str());
    }
    if (!fails) printf("OK\n");
    return fails ? 1 : 0;
}
