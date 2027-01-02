// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ATCS and PTC: the engine on the synthetic source decodes packets on channels with their real frequencies, before and after a retune; tuning
// and engine wiring. Receive only: no transmit list may name them.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/modes.h"
#include "dect2/tx/tx.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static std::string readFile(const std::string& rel) {
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/" + rel);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
static bool has(const std::string& s, const std::string& t) { return s.find(t) != std::string::npos; }

static void engineRun(dect2::rail::System sys) {
    using namespace dect2;
    const bool atcs = sys == rail::System::Atcs;
    const ModeTuning mt = railTuning(sys);
    DeviceInfo dev;
    dev.kind = DeviceInfo::Synthetic;
    TuneSettings t;
    t.centerHz = mt.defMhz * 1e6; t.bandwidthMhz = mt.bandwidthMhz; t.sampleRate = mt.sampleRate;
    t.synth.mode = mt.stdMode;
    Engine e;
    e.setStandard(mt.stdMode);
    CHECK(e.start(dev, t, FileOptions{}), "%s: the engine did not start (%s)", mt.id, e.startError().c_str());
    RxTelemetry r;
    uint64_t seq = 0;
    std::set<double> channels;   // where packets came from
    std::set<int> kinds;
    const auto wait = [&](auto&& done) {
        const auto t0 = std::chrono::steady_clock::now();
        do {
            if (e.latestRx(r, seq)) seq = r.seq;
            for (const auto& p : r.rail.atcs) { channels.insert(p.freqHz); kinds.insert(p.label); CHECK(p.channel > 0, "channel of %.0f Hz", p.freqHz); }
            for (const auto& p : r.rail.ptc) { channels.insert(p.freqHz); kinds.insert(p.type); CHECK(p.channel > 0, "channel of %.0f Hz", p.freqHz); }
            if (done()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(40));
        return false;
    };
    const size_t want = atcs ? 3 : 2;
    const auto units = [&] { return atcs ? r.rail.atcsWaysides.size() : r.rail.ptcWaysides.size(); };
    CHECK(wait([&] { return channels.size() >= 4 && kinds.size() >= 3 && units() >= want; }), "%s: %zu channels, %zu kinds, %zu units", mt.id, channels.size(), kinds.size(), units());
    CHECK(r.standard == (atcs ? 917 : 918) && r.rail.system == sys && r.state == 2 && r.dataValid && r.rateOk && r.blocksOk > 0, "%s: standard %d, state %d", mt.id, r.standard, r.state);
    const double centre = mt.defMhz * 1e6 + tuneOffsetAt(mt, mt.sampleRate);
    CHECK(std::fabs(r.rail.centerHz - centre) < 1, "%s: the receiver has the centre %.0f, not %.0f", mt.id, r.rail.centerHz, centre);
    CHECK(has(modeSummary(r), atcs ? "ATCS " : "PTC "), "%s: summary", mt.id);

    // a retune: the channel plan follows, the lists stay
    const auto newest = [&]() -> uint64_t { return atcs ? (r.rail.atcs.empty() ? 0 : r.rail.atcs[0].id) : (r.rail.ptc.empty() ? 0 : r.rail.ptc[0].id); };
    const size_t had = r.rail.atcs.size() + r.rail.ptc.size();
    t.centerHz = atcs ? railCentresMhz(sys)[1] * 1e6 : t.centerHz + 25e3;
    const double moved = t.centerHz + tuneOffsetAt(mt, mt.sampleRate);
    e.retune(t);
    CHECK(wait([&] { return std::fabs(r.rail.centerHz - moved) < 1; }), "%s: centre %.0f after the retune to %.0f", mt.id, r.rail.centerHz, moved);
    const uint64_t last = newest();   // packets of the old place may still have come in just before the move: only later ones count
    CHECK(wait([&] { return newest() > last; }), "%s: no packet after the retune", mt.id);
    CHECK(r.rail.atcs.size() + r.rail.ptc.size() > had, "%s: %zu packets after the retune, had %zu", mt.id, r.rail.atcs.size() + r.rail.ptc.size(), had);
    if (atcs) CHECK(!r.rail.atcs.empty() && r.rail.atcs[0].direction == 2 && r.rail.atcs[0].freqHz < 900e6, "field channels after the retune");
    e.stop();
    std::printf("%s engine: %zu channels, %zu kinds, %llu good, %llu bad\n", mt.id, channels.size(), kinds.size(), (unsigned long long)r.blocksOk, (unsigned long long)r.blocksBad);
}

int main() {
    using namespace dect2;
    const ModeTuning a = railTuning(rail::System::Atcs), p = railTuning(rail::System::Ptc);
    CHECK(a.stdMode == 918 && modeTuningById("atcs") && modeTuningById("atcs")->stdMode == 918 && modeTuning(918), "ATCS tuning table");
    CHECK(p.stdMode == 919 && modeTuningById("ptc") && modeTuningById("ptc")->stdMode == 919 && modeTuning(919), "PTC tuning table");
    CHECK(a.defMhz == 936.4375 && p.defMhz == 220.9 && railCentresMhz(rail::System::Atcs).at(1) == 897.4375, "frequencies");
    for (const ModeTuning& m : {a, p}) {   // the whole plan of a band in the capture, the radio's spike outside the tuned channel
        const double off = tuneOffsetAt(m, m.sampleRate);
        CHECK(off >= m.bandwidthMhz * 1e6, "%s: offset %.0f", m.id, off);
        CHECK(!makeModeSynth(m.stdMode, SynthConfig{}, 8000) && makeModeSynth(m.stdMode, SynthConfig{}, 2e6), "%s: test signal", m.id);
    }
    { const std::string s = readFile("app/app.h"); const size_t q = s.find("constexpr int kNumFamilies = "); CHECK(q != std::string::npos && atoi(s.c_str() + q + 29) >= 918, "kNumFamilies"); }
    CHECK(Engine::kPollSeqSlots >= 918, "kPollSeqSlots");
    const std::string numbers = readFile("docs/MODE-NUMBERS.md");
    CHECK(has(numbers, "| ATCS (US train control) | 916 | 918 | 917 | 916 |") && has(numbers, "| PTC (positive train control) | 917 | 919 | 918 | 917 |"), "numbers table");
    for (int i = 0; i < 2; i++) CHECK(!txModeFor(918 + i) && !txModeForList(916 + i, "") && !txModeById(i ? "ptc" : "atcs") && !txRefusalReason(918 + i).empty(), "%s must not transmit", i ? "PTC" : "ATCS");
    engineRun(rail::System::Atcs);
    engineRun(rail::System::Ptc);
    std::printf(fails ? "rail mode: %d FAILED\n" : "rail mode: all passed\n", fails);
    return fails ? 1 : 0;
}
