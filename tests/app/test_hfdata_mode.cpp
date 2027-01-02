// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// NAVDAT and wideband HF data: the engine on the synthetic source delivers whole messages with the right bytes, before and after a retune; tuning
// and engine wiring. Receive only: no transmit list may name them.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/modes.h"
#include "dect2/navdat/navdat_synth.h"
#include "dect2/tx/tx.h"
#include "dect2/wbhf/wbhf_synth.h"

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static std::string readFile(const std::string& rel) {
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/" + rel);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}
static bool has(const std::string& s, const std::string& t) { return s.find(t) != std::string::npos; }
static std::string str(const std::vector<uint8_t>& b) { return std::string(b.begin(), b.end()); }

// The engine on the mode's own test signal
struct Run {
    Engine e;
    TuneSettings t;
    RxTelemetry r;
    uint64_t seq = 0;
    explicit Run(const ModeTuning& mt) {
        DeviceInfo dev;
        dev.kind = DeviceInfo::Synthetic;
        t.centerHz = mt.defMhz * 1e6; t.bandwidthMhz = mt.bandwidthMhz; t.sampleRate = mt.sampleRate;
        t.synth.mode = mt.stdMode;
        e.setStandard(mt.stdMode);
        CHECK(e.start(dev, t, FileOptions{}), "%s: the engine did not start (%s)", mt.id, e.startError().c_str());
    }
    template <class F> bool wait(F&& done) {
        const auto t0 = std::chrono::steady_clock::now();
        do {
            if (e.latestRx(r, seq)) seq = r.seq;
            if (done()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        } while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(60));
        return false;
    }
};

static void navdatRun() {
    Run run(navdatTuning());
    Engine& e = run.e;
    RxTelemetry& r = run.r;
    const auto got = [&](int number, const std::string& want) {
        for (const NavdatMessage& m : r.navdat.messages) if (!m.fragment && m.complete && m.head.number == number) return str(e.navdat().messageData(m.id)) == want;
        return false;
    };
    const std::string text = navdatDemoText(), file = str(navdatDemoFile());
    const auto both = [&] { return got(kNavdatDemoText, text) && got(kNavdatDemoFile, file); };
    CHECK(run.wait(both), "navdat: %zu messages, state %d", r.navdat.messages.size(), r.state);
    CHECK(r.standard == 919 && r.state == NavdatTelemetry::Packets && r.dataValid && r.rateOk && r.blocksOk > 0, "navdat: standard %d, state %d", r.standard, r.state);
    CHECK(r.navdat.mis.qam == 4 && !r.navdat.mis.rate34 && r.navdat.width == navdat::Width::k10 && r.navdat.mode == navdat::Mode::A, "navdat: kind of signal");
    CHECK(has(modeSummary(r), "NAVDAT mode A, 10 kHz"), "navdat: summary %s", modeSummary(r).c_str());

    // a retune: the receiver starts afresh, the messages stay
    const uint32_t found = r.navdat.signalsFound;
    run.t.centerHz = navdatChannelsMhz().at(1) * 1e6;
    e.retune(run.t);
    CHECK(run.wait([&] { return r.navdat.signalsFound > found; }), "navdat: the receiver went on after the retune");   // without pacing the gap is too short to be seen
    CHECK(both(), "navdat: the messages went with the retune");
    e.navdat().clearResults();   // what the old place has sent goes: only what is decoded after the move counts
    CHECK(run.wait([&] { return r.navdat.messages.empty(); }), "navdat: clear");
    CHECK(run.wait(both), "navdat: no messages after the retune, state %d", r.state);
    e.stop();
    std::printf("navdat engine: %llu code blocks good, %llu bad\n", (unsigned long long)r.blocksOk, (unsigned long long)r.blocksBad);
}

static void wbhfRun() {
    Run run(wbhfTuning());
    Engine& e = run.e;
    RxTelemetry& r = run.r;
    const auto got = [&](const WbhfDemo& d) {
        return std::any_of(r.wbhf.messages.begin(), r.wbhf.messages.end(), [&](const auto& m) {
            return m->complete && m->mode.bandwidthKHz == d.mode.kHz && m->mode.wid == d.mode.wid && m->blocksBad == 0 && str(m->bytes) == d.text; });
    };
    const auto& demo = wbhfDemoMessages();
    const auto all = [&] { return std::all_of(demo.begin(), demo.end(), got); };
    const bool whole = run.wait(all);
    CHECK(whole, "wbhf: %zu messages, state %d", r.wbhf.messages.size(), r.state);
    for (const WbhfDemo& d : demo) CHECK(got(d), "wbhf: %d kHz WID %d is missing", d.mode.kHz, d.mode.wid);
    CHECK(r.standard == 920 && r.dataValid && r.rateOk && r.blocksOk > 0, "wbhf: standard %d, state %d", r.standard, r.state);
    CHECK(!modeSummary(r).empty(), "wbhf: summary");

    // a retune inside a message: it is listed as cut, the others stay
    const auto cuts = [&] { return std::count_if(r.wbhf.messages.begin(), r.wbhf.messages.end(), [](const auto& m) { return !m->complete; }); };
    CHECK(run.wait([&] { return r.state == 2 && r.wbhf.mode.bandwidthKHz == 3 && r.wbhf.messageBytes > 0; }), "wbhf: no message under way");
    const auto had = cuts();   // a slow machine may have lost samples before
    run.t.centerHz = 9e6;
    e.retune(run.t);
    CHECK(run.wait([&] { return cuts() > had; }), "wbhf: the receiver went on after the retune");
    CHECK(all(), "wbhf: the messages went with the retune");
    e.wbhf().clearResults();   // what the old place has sent goes: only what is decoded after the move counts
    CHECK(run.wait([&] { return r.wbhf.messages.empty(); }), "wbhf: clear");
    CHECK(run.wait([&] { return std::any_of(demo.begin(), demo.end(), got); }), "wbhf: no message after the retune, state %d", r.state);

    // the settings reach the receiver: one bandwidth alone
    e.wbhf().setBandwidthKhz(12);
    e.wbhf().clearResults();
    CHECK(run.wait([&] { return r.wbhf.messages.empty(); }) && run.wait([&] { return got(demo[2]); }), "wbhf: 12 kHz alone");
    CHECK(std::all_of(r.wbhf.messages.begin(), r.wbhf.messages.end(), [](const auto& m) { return m->mode.bandwidthKHz == 12; }), "wbhf: another bandwidth than the chosen one");
    e.stop();
    std::printf("wbhf engine: %llu blocks good, %llu bad\n", (unsigned long long)r.blocksOk, (unsigned long long)r.blocksBad);
}

int main() {
    const ModeTuning n = navdatTuning(), w = wbhfTuning();
    CHECK(n.stdMode == 920 && modeTuningById("navdat") && modeTuningById("navdat")->stdMode == 920 && modeTuning(920), "NAVDAT tuning table");
    CHECK(w.stdMode == 921 && modeTuningById("wbhf") && modeTuningById("wbhf")->stdMode == 921 && modeTuning(921), "wideband HF data tuning table");
    CHECK(n.defMhz == 0.5 && n.bandwidthMhz == 0.01 && n.minSampleRate == 12000 && w.defMhz == 8 && w.bandwidthMhz == 0.048, "frequencies and widths");
    const std::vector<double> channels = navdatChannelsMhz();
    CHECK(channels.size() == 7 && channels[0] == n.defMhz && std::all_of(channels.begin(), channels.end(), [&](double f) { return f >= n.minMhz && f <= n.maxMhz; }), "NAVDAT channels");
    for (const ModeTuning& m : {n, w}) {
        CHECK(tuneOffsetAt(m, m.sampleRate) > 0.54 * m.bandwidthMhz * 1e6, "%s: the radio's spike is inside the signal", m.id);
        CHECK(!makeModeSynth(m.stdMode, SynthConfig{}, 8000) && makeModeSynth(m.stdMode, SynthConfig{}, 12000) && makeModeSynth(m.stdMode, SynthConfig{}, 2e6), "%s: test signal", m.id);
    }
    { const std::string s = readFile("app/app.h"); const size_t q = s.find("constexpr int kNumFamilies = "); CHECK(q != std::string::npos && atoi(s.c_str() + q + 29) >= 920, "kNumFamilies"); }
    CHECK(Engine::kPollSeqSlots >= 920, "kPollSeqSlots");
    const std::string numbers = readFile("docs/MODE-NUMBERS.md");
    CHECK(has(numbers, "| NAVDAT (maritime broadcast) | 918 | 920 | 919 | 918 |") && has(numbers, "| Wideband HF data (110D) | 919 | 921 | 920 | 919 |"), "numbers table");
    const std::string policy = readFile("server/web/web_policy.cpp");
    CHECK(has(policy, "\"navdat\",") && has(policy, "\"wbhf\","), "web policy");
    for (int i = 0; i < 2; i++) CHECK(!txModeFor(920 + i) && !txModeForList(918 + i, "") && !txModeById(i ? "wbhf" : "navdat") && !txRefusalReason(920 + i).empty(), "%s must not transmit", i ? "wideband HF data" : "NAVDAT");
    navdatRun();
    wbhfRun();
    std::printf(fails ? "hfdata mode: %d FAILED\n" : "hfdata mode: all passed\n", fails);
    return fails ? 1 : 0;
}
