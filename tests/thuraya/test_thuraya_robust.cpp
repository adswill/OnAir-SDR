// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Thuraya (GMR-1) monitor under rough input: samples that are not numbers, infinite or huge, a strong burst of interference, a new signal
// offset, a reset or another sample rate in the middle of reception, and the input cut into blocks of any size.
#include "dect2/thuraya/thuraya_gen.h"
#include "dect2/thuraya/thuraya_rx.h"
#include "dect2/thuraya/thuraya_tel.h"
#include "dect2/common/stable_random.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

// the made-up beam into one receiver, piece by piece; `touch` may change the samples (the absolute index of the first one is given)
struct Feed {
    using Touch = std::function<void(std::vector<cf32>&, size_t)>;
    double rate;
    decltype(makeThurayaSynth(SynthConfig(), 1e6)) syn;
    ThurayaReceiver rx;
    size_t at = 0;
    Feed(double r, const SynthConfig& c) : rate(r), syn(makeThurayaSynth(c, r)) { rx.configure(r); rx.setDialFreqHz(kThurayaGenDialHz); }
    ThurayaTelemetry until(double secs, const Touch& touch = {}) {
        std::vector<cf32> b(10000);
        for (; (double)at < secs * rate; at += b.size()) {
            syn->generate(b.data(), b.size());
            if (touch) touch(b, at);
            rx.feed(b.data(), b.size());
        }
        return tel();
    }
    ThurayaTelemetry tel() { ThurayaTelemetry t; rx.telemetry(t, 0); return t; }
};

static SynthConfig beam(int scenario) { SynthConfig c; c.snrDb = 12; c.modeOpt[0] = scenario; return c; }

static size_t carriersWithTraffic(const ThurayaTelemetry& t) {
    size_t n = 0;
    for (const auto& c : t.carriers) if (c.role == 2) n++;
    return n;
}

// The reception from 3 s after the disturbance on, against the same signal undisturbed: the blocks of 3 s, and the carriers followed.
static void disturbed(const char* name, double atSec, const Feed::Touch& touch) {
    const double rate = 1e6;
    struct Clean { double at; uint64_t blocks; size_t traffic, all; };
    static std::vector<Clean> cleanRuns;
    uint64_t want = 0; size_t carriers = 0, allCarriers = 0;
    for (const auto& r : cleanRuns) if (r.at == atSec) { want = r.blocks; carriers = r.traffic; allCarriers = r.all; }
    if (!want) {
        Feed f(rate, beam(0));
        const uint64_t a = f.until(atSec + 3).blocksOk;
        const ThurayaTelemetry t = f.until(atSec + 6);
        want = t.blocksOk - a; carriers = carriersWithTraffic(t); allCarriers = t.carriers.size();
        cleanRuns.push_back({atSec, want, carriers, allCarriers});
        CHECK(want > 20 && carriers >= 1, "undisturbed: %d blocks, %zu carriers", (int)want, carriers);
    }
    Feed f(rate, beam(0));
    const uint64_t a = f.until(atSec + 3, touch).blocksOk;
    const ThurayaTelemetry t = f.until(atSec + 6);
    const uint64_t got = t.blocksOk - a;
    printf("%-26s at %.2f s: %d blocks of %d, %zu carriers of %zu\n", name, atSec, (int)got, (int)want, carriersWithTraffic(t), carriers);
    CHECK(got * 100 >= want * 95, "%s at %.2f s: %d blocks of %d", name, atSec, (int)got, (int)want);
    CHECK(carriersWithTraffic(t) >= carriers, "%s at %.2f s: %zu carriers of %zu", name, atSec, carriersWithTraffic(t), carriers);
    CHECK(t.carriers.size() <= allCarriers + 3, "%s at %.2f s: %zu carriers followed, %zu undisturbed (noise taken for carriers)", name, atSec,
          t.carriers.size(), allCarriers);
    CHECK(std::isfinite(t.levelDb) && std::isfinite(t.snrDb) && std::isfinite(t.cfoHz), "%s: the figures shown are numbers", name);
}

static void badSamples() {
    const float inf = std::numeric_limits<float>::infinity(), nan = std::numeric_limits<float>::quiet_NaN();
    const std::pair<const char*, cf32> bad[] = {{"not a number", {nan, 0.f}}, {"infinite", {0.f, -inf}}, {"1e30", {1e30f, 1e30f}}, {"1e19", {0.f, 1e19f}},
                                                {"1e15", {1e15f, 0.f}}, {"1e9", {1e9f, -1e9f}}};
    for (double atSec : {0.2, 4.0})   // before the first carrier is found, and in the middle of reception
        for (const auto& [name, v] : bad) {
            const cf32 val = v;
            disturbed(name, atSec, [&](std::vector<cf32>& b, size_t at) {
                const size_t i0 = (size_t)(atSec * 1e6);
                for (size_t i : {i0, i0 + 1, i0 + 7777}) if (i >= at && i < at + b.size()) b[i - at] = val;
            });
        }
}

static void strongBurst() {
    for (double atSec : {0.2, 4.0})
        for (bool tone : {false, true}) {
            std::mt19937 rng(5);
            dect2::normal_distribution<float> g(0.f, 1.f);
            double p = 0; size_t np = 0;
            disturbed(tone ? "a tone 80 dB up, 50 ms" : "noise 80 dB up, 50 ms", atSec, [&](std::vector<cf32>& b, size_t at) {
                const size_t i0 = (size_t)(atSec * 1e6), i1 = i0 + 50000;
                if (at < i0) { for (const auto& v : b) p += std::norm(v); np += b.size(); return; }
                const float a = (float)(1e4 * std::sqrt(p / (double)np));
                for (size_t i = 0; i < b.size(); i++)
                    if (at + i < i1) {
                        const double ph = 2 * 3.14159265358979 * 0.0713 * (double)(at + i - i0);
                        b[i] += tone ? cf32(a * (float)std::cos(ph), a * (float)std::sin(ph)) : cf32(a * 0.7071f * g(rng), a * 0.7071f * g(rng));
                    }
            });
        }
}

// a tone of 10 ms, 57 dB up, every 0.4 s from the start: the carriers are found and followed between the pulses
static void repeatedPulses() {
    uint64_t blocks[2];
    for (int k = 0; k < 2; k++) {
        const double rate = 4e6;
        Feed f(rate, beam(0));
        double p = 0; size_t np = 0;
        const ThurayaTelemetry t = f.until(8, [&](std::vector<cf32>& b, size_t at) {
            if (np < 1000000) { for (const auto& v : b) p += std::norm(v); np += b.size(); }
            if (k == 0 || at % (size_t)(0.4 * rate) >= (size_t)(0.01 * rate)) return;
            const float a = (float)std::sqrt(5e5 * p / (double)np);
            for (size_t i = 0; i < b.size(); i++) { const double ph = 2 * 3.14159265358979 * 0.0713 * (double)i; b[i] += cf32(a * (float)std::cos(ph), a * (float)std::sin(ph)); }
        });
        blocks[k] = t.blocksOk;
    }
    printf("pulses every 0.4 s: %d blocks of %d\n", (int)blocks[1], (int)blocks[0]);
    CHECK(blocks[0] > 50 && blocks[1] * 10 >= blocks[0] * 8, "pulses every 0.4 s: %d blocks of %d", (int)blocks[1], (int)blocks[0]);
}

// A strong signal is the easy case: as many blocks as at 12 dB, and only its own carriers followed. (A carrier's leakage over the spectrum was taken
// for carriers all over the band: at 40 dB they used up the places and nothing was decoded, at 30 dB the receiver cost three times as much.)
static void strongSignal() {
    const double rate = 4e6;
    Feed plain(rate, beam(0));
    const ThurayaTelemetry want = plain.until(6);
    for (const double snr : {30.0, 45.0}) {
        SynthConfig c = beam(0);
        c.snrDb = snr;
        Feed f(rate, c);
        const ThurayaTelemetry t = f.until(6);
        printf("%.0f dB: %d blocks of %d, %zu carriers followed of %zu\n", snr, (int)t.blocksOk, (int)want.blocksOk, t.carriers.size(), want.carriers.size());
        CHECK(want.blocksOk > 50 && t.blocksOk * 100 >= want.blocksOk * 95, "%.0f dB: %d blocks, %d at 12 dB", snr, (int)t.blocksOk, (int)want.blocksOk);
        CHECK(t.carriers.size() <= want.carriers.size() + 1, "%.0f dB: %zu carriers followed, %zu at 12 dB", snr, t.carriers.size(), want.carriers.size());
    }
}

static bool nbRead(const ThurayaTelemetry& t) {
    for (const auto& o : t.otherSignals) if (o.confirmed.find("physical cell ID " + std::to_string(kThurayaGenNbCellId)) != std::string::npos) return true;
    return false;
}

// the search for an NB-IoT carrier reads the input on its own: bad samples must not reach it
static void badSamplesInProbe() {
    SynthConfig c = beam(1); c.modeOpt[4] = 1;
    Feed f(2e6, c);
    const ThurayaTelemetry t = f.until(12, [](std::vector<cf32>& b, size_t at) {
        if (at % 200000 == 0) { b[3] = {std::numeric_limits<float>::quiet_NaN(), 0.f}; b[4] = {1e25f, 0.f}; }
    });
    CHECK(nbRead(t), "an NB-IoT carrier is read among bad samples (%zu other signals, \"%s\")", t.otherSignals.size(),
          t.otherSignals.empty() ? "" : t.otherSignals[0].confirmed.c_str());
}

// the dial frequency moves away from 0 Hz of the input: everything measured at the old place belongs to it
static void signalOffset() {
    const double off = 200e3;
    SynthConfig c = beam(1); c.modeOpt[4] = 1;
    Feed f(2e6, c);
    const ThurayaTelemetry a = f.until(10);
    CHECK(a.otherSignals.size() == 1 && nbRead(a), "before the move: one other signal, read (%zu)", a.otherSignals.size());
    f.rx.setSignalOffset(off);
    const Feed::Touch move = [&](std::vector<cf32>& b, size_t at) {
        for (size_t i = 0; i < b.size(); i++) {
            const double ph = 2 * 3.14159265358979 * (double)((at + i) % 10) * off / 2e6;   // 10 samples a turn
            b[i] *= cf32((float)std::cos(ph), (float)std::sin(ph));
        }
    };
    const ThurayaTelemetry s = f.until(10.6, move);
    CHECK(s.otherSignals.empty(), "just after the move: no other signals from the old place (%zu)", s.otherSignals.size());
    const ThurayaTelemetry b = f.until(20, move);
    CHECK(b.otherSignals.size() == 1 && nbRead(b), "after the move: one other signal, read (%zu)", b.otherSignals.size());
    CHECK(b.state == 3 && b.bcchBlocks > a.bcchBlocks + 10, "after the move: the beam is decoded (state %d, %d blocks more)", b.state,
          (int)(b.bcchBlocks - a.bcchBlocks));
}

// reset() and configure() in the middle: nothing is received until something is, and the results that stay go on in time
static void restart() {
    for (bool newRate : {false, true}) {
        const char* name = newRate ? "a new sample rate" : "reset";
        Feed f(1e6, beam(1));
        const ThurayaTelemetry a = f.until(40);
        CHECK(a.dataValid && a.satTracks.size() == 1 && a.satTracks[0].cfo.size() == 2, "%s: before it, valid %d", name, a.dataValid);
        if (newRate) f.rx.configure(1.2e6); else f.rx.reset();
        std::vector<cf32> noise(600000);
        std::mt19937 rng(9);
        dect2::normal_distribution<float> g(0.f, 0.05f);
        for (auto& v : noise) v = {g(rng), g(rng)};
        f.rx.feed(noise.data(), noise.size());
        const ThurayaTelemetry n = f.tel();
        CHECK(n.seq > a.seq && !n.dataValid, "%s: noise after it is not reception", name);
        if (newRate) continue;
        const ThurayaTelemetry b = f.until(75);
        CHECK(b.dataValid && b.satTracks.size() == 1 && b.satTracks[0].cfo.size() == 3, "%s: the satellite's track goes on (%zu points)", name,
              b.satTracks.empty() ? 0 : b.satTracks[0].cfo.size());
        CHECK(b.activity.size() == 2, "%s: the minutes of activity go on (%zu)", name, b.activity.size());
        for (size_t i = 1; i < b.events.size(); i++) CHECK(b.events[i].timeSec <= b.events[i - 1].timeSec, "%s: the events are in order of time", name);
    }
}

// all that a run found, as text; measured figures apart (the FFT's rounding depends on where a receiver's memory lies: the last digits differ
// between two receivers fed alike)
static std::string account(const ThurayaTelemetry& t, std::vector<double>& figures) {
    std::string s; char b[400];
    auto put = [&](const char* k, double v) { snprintf(b, sizeof b, "%s %.17g\n", k, v); s += b; };
    put("ok", (double)t.blocksOk); put("bad", (double)t.blocksBad); put("bcch", (double)t.bcchBlocks); put("pages", (double)t.pages);
    put("voice", (double)t.voiceBursts); put("data", (double)t.dataBursts); 
    figures = {t.cfoHz, t.snrDb, t.levelDb};
    for (const auto& c : t.carriers) { put("carrier", c.arfcn); put(" ok", (double)c.crcOk); put(" bad", (double)c.crcBad); }
    for (const auto& o : t.otherSignals) { figures.push_back(o.freqMhz * 1e3); figures.push_back(o.widthKhz); s += "other " + o.fit + "\n" + o.confirmed + "\n"; }
    for (const auto& e : t.events) { put("event", e.timeSec); s += e.text + "\n"; }
    return s;
}

// the same samples in blocks of 777, 65536 and 1 million
static void blockSizes(double rate, int millions, bool nr) {
    SynthConfig c = beam(nr ? 1 : 0);
    if (nr) c.modeOpt[5] = 1; else { c.modeOpt[4] = 1; c.modeOpt[6] = 1; }   // a 5G carrier, or an NB-IoT one and an unknown one: each has its probe
    const size_t sizes[] = {777, 65536, 1000000};
    ThurayaReceiver rx[3];
    for (auto& r : rx) { r.configure(rate); r.setDialFreqHz(kThurayaGenDialHz); }
    auto syn = makeThurayaSynth(c, rate);
    std::vector<cf32> b(1000000);
    for (int n = 0; n < millions; n++) {
        syn->generate(b.data(), b.size());
        for (int k = 0; k < 3; k++)
            for (size_t i = 0; i < b.size(); i += sizes[k]) rx[k].feed(b.data() + i, std::min(sizes[k], b.size() - i));
    }
    std::string want;
    std::vector<double> wantFig;
    for (int k = 0; k < 3; k++) {
        ThurayaTelemetry t; rx[k].telemetry(t, 0);
        std::vector<double> fig;
        const std::string got = account(t, fig);
        if (k == 0) {
            want = got; wantFig = fig;
            CHECK(t.blocksOk > 20, "blocks of 777: decoded (%d blocks)", (int)t.blocksOk);
            if (nr) CHECK(got.find("a 5G NR cell") != std::string::npos, "blocks of 777: the 5G cell is found");
            else CHECK(nbRead(t) && got.find("unknown signal at") != std::string::npos, "blocks of 777: NB-IoT read, the unknown carrier measured");
        }
        CHECK(fig.size() == wantFig.size(), "blocks of %zu: %zu figures, %zu", sizes[k], fig.size(), wantFig.size());
        for (size_t i = 0; i < std::min(fig.size(), wantFig.size()); i++)
            CHECK(std::fabs(fig[i] - wantFig[i]) < 0.01, "blocks of %zu: figure %zu is %.6f, with blocks of %zu %.6f", sizes[k], i, fig[i], sizes[0], wantFig[i]);
        size_t i = 0;
        while (i < std::min(got.size(), want.size()) && got[i] == want[i]) i++;
        CHECK(got == want, "blocks of %zu and of %zu differ: \"%s\" \"%s\"", sizes[k], sizes[0], got.substr(i > 40 ? i - 40 : 0, 160).c_str(),
              want.substr(i > 40 ? i - 40 : 0, 160).c_str());
    }
}

int main(int argc, char** argv) {
    const std::string only = argc > 1 ? argv[1] : "";   // one part by its name (all without)
    const std::pair<const char*, std::function<void()>> parts[] = {
        {"samples", badSamples}, {"burst", strongBurst}, {"pulses", repeatedPulses}, {"strong", strongSignal}, {"probe", badSamplesInProbe}, {"offset", signalOffset}, {"restart", restart},
        {"blocks", [] { blockSizes(2e6, 28, false); }}, {"blocks5g", [] { blockSizes(10e6, 45, true); }}};
    for (const auto& [name, run] : parts) if (only.empty() || only == name) run();
    return testSummary("thuraya_robust");
}
