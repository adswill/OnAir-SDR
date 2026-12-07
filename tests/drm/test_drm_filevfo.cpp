// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A DRM recording whose station is not at the centre, opened as the app opens it (the tune box on the recording's centre): the engine must find the
// station, move the box to its kHz and decode it. The receiver alone can also centre the strongest block and decode it, but the box then stays on the
// recording's centre; this test pins the box. The layout is that of a real capture: 1.024 Msps cs8, centre 1213457.6 Hz, a mode A 20 kHz station with
// its reference at 907 kHz. A station that is at the centre must leave the box alone. Real time: about 30 s.
#include "dect2/drm/drm_find.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/modes.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
#include "../common/test_util.h"

namespace {
constexpr double kRate = 1024000, kCentre = 1213457.6, kStation = 907000;

// referenceHz: where the station's reference carrier sits, relative to the recording's centre
bool writeRecording(const std::string& path, double referenceHz, double seconds) {
    SynthConfig sc;
    sc.mode = 12;
    sc.modeOpt[0] = 1;   // robustness mode A
    sc.modeOpt[1] = 6;   // occupancy code 5: 20 kHz
    sc.snrDb = 100;      // the synth's own noise stops 24 kHz out; the white noise of a radio is added below
    const DrmTxConfig tc = drmTxConfigFromSynth(sc);
    const DrmTransmitter probe(tc, drmAudioFromSynth(sc, tc));
    auto synth = makeDrmSynth(sc, kRate);   // the occupied carriers are centred on 0 Hz
    if (!synth || !probe.ok()) return false;
    const double shift = referenceHz + probe.centreOffsetHz();
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    std::mt19937 rng(7);
    std::normal_distribution<float> noise(0.f, 0.024f);   // about 30 dB below the signal in its 20 kHz
    std::vector<cf32> x(65536);
    std::vector<int8_t> b(x.size() * 2);
    uint64_t at = 0;
    const uint64_t total = (uint64_t)(seconds * kRate);
    while (at < total) {
        synth->generate(x.data(), x.size());
        for (size_t i = 0; i < x.size(); i++) {
            const double ph = 2 * M_PI * std::fmod(shift * (double)(at + i) / kRate, 1.0);
            const cf32 v = x[i] * cf32((float)std::cos(ph), (float)std::sin(ph)) * 0.75f + cf32(noise(rng), noise(rng));   // the synth's rms is 0.2
            b[2 * i] = (int8_t)std::lrintf(std::max(-1.f, std::min(1.f, v.real())) * 127.f);
            b[2 * i + 1] = (int8_t)std::lrintf(std::max(-1.f, std::min(1.f, v.imag())) * 127.f);
        }
        if (std::fwrite(b.data(), 1, b.size(), f) != b.size()) { std::fclose(f); return false; }
        at += x.size();
    }
    return std::fclose(f) == 0;
}

struct Run { bool locked = false; double autoHz = 0, cfoHz = 0; DrmTelemetry drm; };

Run play(const std::string& path, double seconds) {
    Engine e;
    DeviceInfo dev;
    dev.kind = DeviceInfo::File;
    dev.name = "File";
    TuneSettings tune;
    tune.sampleRate = kRate;
    tune.centerHz = kCentre;   // as applyIqFileInfo() leaves it: the recording's own centre
    tune.bandwidthMhz = drmTuning().bandwidthMhz;
    FileOptions fo;
    fo.path = path;
    fo.format = FileFormat::CS8;
    fo.sampleRate = kRate;
    fo.centreHz = kCentre;
    fo.loop = true;
    e.setStandard(12);
    Run r;
    const bool started = e.start(dev, tune, fo);
    CHECK(started, "engine started");
    if (!started) return r;
    RxTelemetry t;
    uint64_t seq = 0;
    const auto t0 = std::chrono::steady_clock::now();
    while (!r.locked && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < seconds) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        if (double hz = 0; e.takeAutoVfo(hz)) r.autoHz = hz;
        if (e.latestRx(t, seq)) {
            seq = t.seq;
            if (t.standard == 11 && t.drm.state == 2 && t.drm.dataValid && !t.drm.services.empty()) { r.locked = true; r.drm = t.drm; }
        }
    }
    e.stop();
    return r;
}
}  // namespace

int main() {
    // mode A 20 kHz with its reference on 0 Hz occupies -4583..14583; a strong one is measured wider, and must still round to its own kHz
    for (double spread : {0.0, 250.0, 500.0, 700.0})
        CHECK(std::fabs(drmReferenceFromBlock(-4583 - spread, 14583 + spread)) < 400, "20 kHz block %.0f Hz wider each side: reference %.0f Hz", spread,
              drmReferenceFromBlock(-4583 - spread, 14583 + spread));
    const std::string off = "drm_filevfo_off.cs8", mid = "drm_filevfo_mid.cs8";
    CHECK(writeRecording(off, kStation - kCentre, 12), "write the recording with the station off centre");
    CHECK(writeRecording(mid, 0, 6), "write the recording with the station at the centre");

    const Run a = play(off, 45);
    printf("  off centre: box moved to %.1f Hz, locked %d, mode %c %.1f kHz\n", a.autoHz, (int)a.locked, a.drm.modeName, a.drm.bandwidthKhz);
    CHECK(std::fabs(a.autoHz - kStation) < 1, "the tune box goes to the station's own kHz: %.1f Hz", a.autoHz);
    CHECK(a.locked && a.drm.mode == 0 && a.drm.occupancy == 5, "the station decodes: locked %d mode %d occupancy %d", (int)a.locked, a.drm.mode, a.drm.occupancy);

    const Run b = play(mid, 30);
    printf("  at the centre: box moved to %.1f Hz, locked %d\n", b.autoHz, (int)b.locked);
    CHECK(b.autoHz == 0 && b.locked, "a station at the centre is decoded where it is");

    std::remove(off.c_str());
    std::remove(mid.c_str());
    return testSummary("drm_filevfo");
}
