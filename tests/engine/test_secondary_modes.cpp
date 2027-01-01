// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Modes that may run as the second decoder (Engine::setSecondary): for each of the narrow-channel modes added after the first allow-list, the mode's
// own test signal is written as a recording; it must decode (a) as the first mode alone and (b) as the second mode beside VDL Mode 2 (which only sees
// noise in it), through latestRx2(), with the same kind of result. Modes that stay refused must say why. SEC_MODES="65 67" limits the run.
#include "dect2/engine/engine.h"
#include "dect2/engine/engine_testkit.h"
#include "dect2/engine/mode_synth.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/modes.h"
#include "dect2/engine/vfo.h"
#include "dect2/pager/pager_rx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <sstream>
#include <thread>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"
#include "../common/test_long.h"

static std::string writeCapture(int sm, double rate, double secs) {
    SynthConfig cfg;
    auto g = makeModeSynth(sm, cfg, rate);
    if (!g) return "";
    const std::string path = (std::filesystem::temp_directory_path() / ("onair_sec_" + std::to_string(sm) + ".cs8")).string();
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return "";
    const size_t blk = 1 << 16;
    std::vector<cf32> v(blk);
    std::vector<int8_t> q(2 * blk);
    for (size_t done = 0; done < (size_t)(rate * secs); done += blk) {
        g->generate(v.data(), blk);
        for (size_t i = 0; i < blk; i++) {
            q[2 * i] = (int8_t)std::max(-127.f, std::min(127.f, std::round(v[i].real() * 127)));
            q[2 * i + 1] = (int8_t)std::max(-127.f, std::min(127.f, std::round(v[i].imag() * 127)));
        }
        fwrite(q.data(), 1, q.size(), f);
    }
    fclose(f);
    return path;
}

// a mode that counts decoded blocks or says its data is valid; the others (tables of sensors, devices, alerts) are judged by the reports they keep
// delivering with the rate ok, and their one-line summary is printed
static bool decoded(const RxTelemetry& t) { return t.dataValid || t.blocksOk > 0; }

// runs the engine on the capture; asSecond: the mode is the second beside VDL Mode 2; true when it decoded within limitSecs
static bool run(const std::string& path, int sm, double rate, bool asSecond, double limitSecs, int& reports, int& wrong, std::string& summary) {
    Engine e;
    DeviceInfo dev; dev.kind = DeviceInfo::File;
    FileOptions fo; fo.path = path; fo.format = FileFormat::CS8; fo.sampleRate = rate; fo.loop = true;
    const ModeTuning* mt = modeTuning(sm);
    TuneSettings t; t.centerHz = 100e6; t.sampleRate = rate; t.bandwidthMhz = mt ? mt->bandwidthMhz : 1;
    if (asSecond) {
        e.setStandard(29);
        if (!e.setSecondaryHz(sm, 100e6)) { printf("  refused: %s\n", e.secondaryNote().c_str()); return false; }
    } else e.setStandard(sm);
    if (!e.start(dev, t, fo)) { CHECK(false, "start"); return false; }
    if (asSecond && !e.secondaryRunning()) { printf("  not running: %s\n", e.secondaryNote().c_str()); e.stop(); return false; }
    RxTelemetry r;
    uint64_t seq = 0;
    reports = wrong = 0;
    bool ok = false;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < limitSecs && !ok) {
        if (asSecond ? e.latestRx2(r, seq) : e.latestRx(r, seq)) {
            seq = r.seq; reports++;
            if (r.standard != sm - 1) wrong++;
            else if (decoded(r)) { ok = true; summary = modeSummary(r); }
            else if (reports >= 40 && r.rateOk) { ok = true; summary = "(reports only) " + modeSummary(r); }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if (asSecond) CHECK(e.secondaryDropped() == 0, "second mode dropped %llu samples", (unsigned long long)e.secondaryDropped());
    e.stop();
    return ok;
}

// On a source with a tuning (the test signal here, a radio in life) the second receiver works at its own frequency, not at the first mode's: ACARS on
// 131.5 MHz beside VDL Mode 2 dialled 500 kHz below. late: the pair does not fit at the start and a retune brings the channel into the capture.
static void placedOnItsOwn(bool late) {
    const double acars = 131.5e6, first = 131.0e6;
    Engine e;
    DeviceInfo dev;   // the test signal
    TuneSettings t;
    t.sampleRate = 4e6; t.bandwidthMhz = 0.4; t.centerHz = late ? 120e6 : first;
    t.synth.mode = 18; t.synth.snrDb = 30; t.synth.cfoHz = acars - first; t.synth.modeVal[0] = 4; t.synth.pace = enginetest::kFastPace;
    e.setStandard(29);
    CHECK(e.setSecondaryHz(18, acars), "placement: refused: %s", e.secondaryNote().c_str());
    if (!e.start(dev, t, FileOptions())) { CHECK(false, "placement: start"); return; }
    if (late) {
        CHECK(!e.secondaryNote().empty(), "placement: 11.5 MHz away in a 4 Msps capture, but not suspended");
        t.centerHz = first;
        CHECK(e.retune(t), "placement: retune");
        CHECK(e.secondaryNote().empty(), "placement: still suspended: %s", e.secondaryNote().c_str());
    }
    RxTelemetry r; uint64_t seq = 0;
    enginetest::waitFor(90, [&] { if (e.latestRx2(r, seq)) seq = r.seq; return r.acars.blocksOk >= 5; });
    e.stop();
    printf("second mode at its own frequency%s: %llu blocks\n", late ? ", fits after a retune" : "", (unsigned long long)r.acars.blocksOk);
    CHECK(r.acars.blocksOk >= 5, "placement%s: %llu ACARS blocks", late ? " after a retune" : "", (unsigned long long)r.acars.blocksOk);
    for (const auto& c : r.acars.channels) {
        if (!c.messages) continue;
        bool known = false;
        for (double hz : {131.525e6, 131.725e6, 131.825e6}) known |= std::fabs(c.freqHz - hz) < 3e3;
        CHECK(known, "placement%s: messages on %.4f MHz, where nothing was sent", late ? " after a retune" : "", c.freqHz / 1e6);
    }
}

// What works on the whole capture (extra VFO channels, "Everything in view", Whole span) belongs to the first mode: the second mode's samples, shifted
// to its own frequency, do not go there, and its receiver still gets them. Pagers 250 kHz above the centre beside VDL Mode 2; the shift puts them at
// -50 kHz in the second mode's samples, where the capture is empty.
enum CaptureUser { kVfo, kWideAll, kWholeSpan };
static void besideCaptureUsers(CaptureUser u) {
    static const char* const names[] = {"VFO channels", "everything in view", "whole span"};
    const double centre = 466e6, pagers = centre + 250e3, off = pagerTuning().tuneOffsetHz;
    Engine e;
    DeviceInfo dev;   // the test signal
    TuneSettings t;
    t.centerHz = centre; t.sampleRate = 2e6; t.bandwidthMhz = 0.4;
    t.synth.mode = 25; t.synth.snrDb = 30; t.synth.cfoHz = pagers + off - centre; t.synth.modeOpt[2] = kPocsag512 + 1; t.synth.pace = enginetest::kFastPace;
    e.setStandard(29);
    e.setVfoSound(false);
    if (u == kVfo) {
        VfoConfig a, b;
        a.id = 1; a.mode = VfoMode::Pager; a.offsetHz = pagers - centre;
        b.id = 2; b.mode = VfoMode::Pager; b.offsetHz = -off;
        e.setVfoChannels({a, b});
    }
    if (u == kWideAll) e.setWideAll(true);
    if (u == kWholeSpan) e.setWideVoice(true);
    CHECK(e.setSecondaryHz(25, pagers), "%s: refused: %s", names[u], e.secondaryNote().c_str());
    if (!e.start(dev, t, FileOptions())) { CHECK(false, "%s: start", names[u]); return; }
    RxTelemetry r; uint64_t seq = 0;
    float onSignal = -200, onNothing = -200;
    const bool ok = enginetest::waitFor(60, [&] {
        if (e.latestRx2(r, seq)) seq = r.seq;
        for (const auto& s : e.vfoStatus()) { float& most = s.id == 1 ? onSignal : onNothing; most = std::max(most, s.levelDb); }
        return r.standard == 24 && decoded(r) && enginetest::signalSecs(e) > 5;
    });
    e.stop();
    printf("second mode beside %s: %s\n", names[u], ok ? "decodes" : "no result");
    CHECK(ok, "the second mode decodes nothing beside %s", names[u]);
    if (u == kVfo) CHECK(onSignal > onNothing + 10, "VFO channels: %.1f dB on the pagers, %.1f dB where the capture is empty", (double)onSignal, (double)onNothing);
}

// The first mode takes the second's receiver (a live change to ACARS) and gives it back: the second mode must be set up for its own rate again
static void takenAndGivenBack() {
    const double acars = 131.5e6, first = 131.0e6;
    Engine e;
    DeviceInfo dev;   // the test signal
    TuneSettings t;
    t.sampleRate = 4e6; t.bandwidthMhz = 0.4; t.centerHz = first;
    t.synth.mode = 18; t.synth.snrDb = 30; t.synth.cfoHz = acars - first; t.synth.modeVal[0] = 4; t.synth.pace = enginetest::kFastPace;
    e.setStandard(29);
    CHECK(e.setSecondaryHz(18, acars), "given back: refused: %s", e.secondaryNote().c_str());
    if (!e.start(dev, t, FileOptions())) { CHECK(false, "given back: start"); return; }
    const auto onward = [&] { const double s0 = enginetest::signalSecs(e); enginetest::waitFor(30, [&] { return enginetest::signalSecs(e) > s0 + 0.5; }); };
    onward();
    e.setStandard(18);
    CHECK(enginetest::waitFor(30, [&] { return !e.secondaryNote().empty(); }), "given back: the second mode was not suspended");
    e.setStandard(29);
    onward();
    for (double hz : {first + 25e3, first}) { t.centerHz = hz; CHECK(e.retune(t), "given back: retune"); }
    CHECK(e.secondaryRunning(), "given back: not resumed: %s", e.secondaryNote().c_str());
    onward();
    RxTelemetry r; uint64_t seq = 0;
    if (e.latestRx2(r, 0)) seq = r.seq;
    const uint64_t base = r.acars.blocksOk;
    const bool more = enginetest::waitFor(90, [&] { if (e.latestRx2(r, seq)) seq = r.seq; return r.acars.blocksOk >= base + 5; });
    e.stop();
    printf("second mode after the first took its receiver: %llu blocks, then %llu\n", (unsigned long long)base, (unsigned long long)r.acars.blocksOk);
    CHECK(more, "given back: no ACARS blocks after the second mode resumed");
}

int main() {
    std::vector<int> modes = {65, 67, 68, 71, 72, 73, 74, 76, 77, 78, 79, 80};
    if (const char* s = getenv("SEC_MODES")) { modes.clear(); std::istringstream is(s); int m; while (is >> m) modes.push_back(m); }
    // a source that tunes at the dial (an IQ stream) or a recording has no tuning offset; a tuner has the mode's own
    for (int sm : modes) {
        const ModeTuning* mt = modeTuning(sm);
        if (!mt || mt->tuneOffsetHz == 0) continue;
        for (const char* board : {"iqstream"}) {
            DeviceInfo d; d.kind = DeviceInfo::Native; d.board = board;
            CHECK(Engine::secondaryOffsetHz(d, sm) == 0, "mode %d on %s: offset %.0f Hz", sm, board, Engine::secondaryOffsetHz(d, sm));
        }
        DeviceInfo d; d.kind = DeviceInfo::Native; d.board = "hackrf";
        CHECK(Engine::secondaryOffsetHz(d, sm) == mt->tuneOffsetHz, "mode %d on a tuner: offset lost", sm);
        d.kind = DeviceInfo::File;
        CHECK(Engine::secondaryOffsetHz(d, sm) == 0, "mode %d from a recording", sm);
    }
    // Every mode at every rate it takes (#681, #1114): the dial stays well inside what the radio receives, and at the mode's own rate the
    // distance is the mode's own. At 500 kS/s and 250 kHz off, one heard the same noise on every frequency.
    for (int sm = 1; sm < 400; sm++) {
        const ModeTuning* mt = modeTuning(sm);
        if (!mt || mt->tuneOffsetHz == 0) continue;
        CHECK(tuneOffsetAt(*mt, mt->sampleRate) == mt->tuneOffsetHz, "%s: %.0f Hz at its own rate", mt->id, tuneOffsetAt(*mt, mt->sampleRate));
        for (double r : {mt->minSampleRate, 48e3, 96e3, 192e3, 250e3, 384e3, 500e3, 768e3, 1e6, 2e6}) {
            if (r <= 0 || r < mt->minSampleRate) continue;
            const double off = tuneOffsetAt(*mt, r);
            CHECK(off > 0 && off <= 0.3 * r + 1, "%s at %.0f: the dial is %.0f Hz from the centre", mt->id, r, off);
        }
    }
    // the ones that stay refused, with the reason
    for (int sm : {1, 2, 7, 8, 9, 10, 12, 14, 34, 44, 55, 66, 69, 70}) {
        CHECK(!Engine::secondaryAllowed(sm), "mode %d must stay refused", sm);
        CHECK(Engine::secondaryCheck(29, sm, 100e6, 20e6, 100e6).find("cannot run as a second mode") != std::string::npos, "mode %d: no reason", sm);
    }
    placedOnItsOwn(false);
    placedOnItsOwn(true);
    takenAndGivenBack();
    for (CaptureUser u : {kVfo, kWideAll, kWholeSpan}) besideCaptureUsers(u);
    for (int sm : modes) {
        const ModeTuning* mt = modeTuning(sm);
        if (!mt) { CHECK(false, "no tuning for mode %d", sm); continue; }
        // the capture's rate: the mode's own, doubled when the channel would not lie inside the part of the capture the filters keep (secondaryCheck)
        double rate = mt->sampleRate;
        if (!Engine::secondaryCheck(29, sm, 100e6, rate, 100e6).empty()) rate *= 2;
        printf("%s (mode %d), %.2f Msps, allowed as second: %s\n", mt->name, sm, rate / 1e6, Engine::secondaryAllowed(sm) ? "yes" : "no");
        // a refused mode's alone run has no check: by default it is left out (ONAIR_TEST_LONG=1 runs it, as before)
        if (!testLong() && !Engine::secondaryAllowed(sm)) continue;
        const std::string path = writeCapture(sm, rate, 8.0);
        if (path.empty()) { CHECK(false, "no test signal for mode %d", sm); continue; }
        int rep = 0, wrong = 0;
        std::string sum;
        const bool alone = run(path, sm, rate, false, 40, rep, wrong, sum);
        printf("  alone:  %s (%d reports) %s\n", alone ? "decodes" : "no result", rep, sum.c_str());
        if (Engine::secondaryAllowed(sm)) {
            const bool second = run(path, sm, rate, true, 60, rep, wrong, sum);
            printf("  second: %s (%d reports, %d of the wrong standard) %s\n", second ? "decodes" : "no result", rep, wrong, sum.c_str());
            CHECK(alone, "allowed as second but its own signal does not decode alone");
            CHECK(second, "mode %d decodes alone but not as the second mode", sm);
            CHECK(wrong == 0, "%d reports of the wrong standard", wrong);
        }
        std::error_code ec;
        std::filesystem::remove(path, ec);
    }
    printf(fails ? "secondary modes: %d FAILED\n" : "secondary modes: all passed\n", fails);
    return fails != 0;
}
