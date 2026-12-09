// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The amber "SimTX is taking the signal slower than it is sent" notice of the Transmit page:
//  1. LinkThroughputWatch with a made-up clock: slow only after 3 s in a row under 90% of the rate, normal again only after 3 s in a row at or above it,
//     a short dip does nothing, a link that takes nothing at all shows as slow without any write returning;
//  2. the real controller and network sink against a 127.0.0.1 stand-in for SimTX whose clock runs at half the signal's rate for a while: the notice
//     comes up, says about how much the link takes, goes away 3 s after the far end is fast enough again, and the run is never stopped. A far end at the
//     right speed never raises it.
#include "kaalm_tx.h"
#include "loopback_simtx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

using namespace kaalapp;
using namespace dect2;
using namespace dect2::kaalm;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

namespace {
class SineSource : public IAudioSource {
public:
    size_t read(float* x, size_t frames) override {
        for (size_t i = 0; i < frames; i++, n_++) {
            const float v = (float)(0.3 * std::sin(2 * M_PI * 440.0 * (double)n_ / 48000.0) + 0.1 * std::sin(2 * M_PI * 1370.0 * (double)n_ / 48000.0));
            x[2 * i] = v; x[2 * i + 1] = v;
        }
        return frames;
    }
    int sampleRate() const override { return 48000; }
    int channels() const override { return 2; }
private:
    uint64_t n_ = 0;
};

// samples handed over per 0.1 s step at `share` of the rate, for `sec` seconds; returns the made-up clock
double feed(LinkThroughputWatch& w, double rate, double t, double& total, double share, double sec) {
    const int steps = (int)std::lround(sec * 10);
    for (int i = 0; i < steps; i++) { t += 0.1; total += rate * share * 0.1; w.note(t, total); }
    return t;
}

void unitTests() {
    const double R = 100000;
    {   // slow after 3 s, not before; a dip of 1.5 s does nothing
        LinkThroughputWatch w; w.reset(R, 0);
        double total = 0, t = 0;
        t = feed(w, R, t, total, 1.0, 2);
        CHECK(!w.state(t).slow);
        t = feed(w, R, t, total, 0.5, 1.5);
        t = feed(w, R, t, total, 1.0, 2);
        CHECK(!w.state(t).slow);
    }
    {
        LinkThroughputWatch w; w.reset(R, 0);
        double total = 0, t = 0;
        t = feed(w, R, t, total, 0.5, 2.5);
        CHECK(!w.state(t).slow);   // under 3 s
        t = feed(w, R, t, total, 0.5, 1.5);
        const auto st = w.state(t);
        CHECK(st.slow);
        CHECK(std::fabs(st.measuredHz - 0.5 * R) < 0.03 * R);
        CHECK(st.rateHz == R);
        // 95% is fine (at or above 90%): the notice clears 3 s later, not before
        t = feed(w, R, t, total, 0.95, 2);
        CHECK(w.state(t).slow);
        t = feed(w, R, t, total, 0.95, 2);
        CHECK(!w.state(t).slow);
        // 85% is slow again, after 3 s
        t = feed(w, R, t, total, 0.85, 2);
        CHECK(!w.state(t).slow);
        t = feed(w, R, t, total, 0.85, 2);
        CHECK(w.state(t).slow);
    }
    {   // once slow, one good second in the middle of a bad stretch does not clear it
        LinkThroughputWatch w; w.reset(R, 0);
        double total = 0, t = 0;
        t = feed(w, R, t, total, 0.4, 4);
        CHECK(w.state(t).slow);
        t = feed(w, R, t, total, 1.0, 1.5);
        t = feed(w, R, t, total, 0.4, 2);
        t = feed(w, R, t, total, 1.0, 2);
        CHECK(w.state(t).slow);
        t = feed(w, R, t, total, 1.0, 2);
        CHECK(!w.state(t).slow);
    }
    {   // a write that never returns: only the window thread asks, and the notice still comes
        LinkThroughputWatch w; w.reset(R, 0);
        double total = 0, t = 0;
        t = feed(w, R, t, total, 1.0, 2);
        bool seen = false;
        for (int i = 0; i < 60; i++) { t += 0.1; if (w.state(t).slow) { seen = true; break; } }
        CHECK(seen);
        CHECK(t > 3.5 && t < 7.5);   // the last write was at 2 s; the window that holds it is partly empty, then 3 s in a row
    }
    {   // a slow link hands over whole blocks: some windows hold none, the number shown is still the average (about 40%), never 0
        LinkThroughputWatch w; w.reset(R, 0);
        double total = 0, t = 0;
        for (int i = 0; i < 16; i++) { t += 1.25; total += R * 0.4 * 1.25; w.note(t, total); }
        const auto st = w.state(t);
        CHECK(st.slow);
        CHECK(std::fabs(st.measuredHz - 0.4 * R) < 0.08 * R);
    }
    {   // the text
        const std::string m = kaalmSlowLinkMessage(23999.6, 48000);
        CHECK(m == "SimTX is taking the signal slower than it is sent (about 24000 of 48000 samples per second). Check the SimTX connection or lower the link rate.");
    }
}

struct Run {
    bool everSlow = false, ended = false;
    double firstSlowSec = -1, clearedSec = -1, measuredAtSlow = 0, rateAtSlow = 0;
    bool stillRunningWhileSlow = false;
    std::string text;
};

// the far end runs at `throttle` times the rate from `fromSec` to `untilSec` (wall seconds after the connection); the run lasts `totalSec`
Run runOnce(double throttle, double fromSec, double untilSec, double totalSec) {
    Run out;
    ProfileId id = ProfileId::Layered2x24;
    for (const auto& r : kaalmRows(1, true)) if (r.ok) { id = r.id; break; }
    const BroadcastProfile& p = profileById(id);
    const double link = p.sampleRate;
    kaaltest::LoopbackSimTx sim;
    kaaltest::SimTxOptions so;
    so.paced = true; so.rate = link; so.prefillSec = 0.1;
    so.throttle = throttle; so.throttleFromSec = fromSec; so.throttleUntilSec = untilSec;
    const int port = sim.start(so);
    if (!port) { CHECK(false); return out; }
    KaalmTxConfig c;
    c.profile = id;
    for (int i = 0; i < p.slots && i < 8; i++) { c.slot[i].source = std::make_shared<SineSource>(); c.slot[i].name = "Slow" + std::to_string(i); c.slot[i].callsign = "TEST"; }
    c.seconds = 0;
    c.sampleRateHz = link;
    c.segmentSuperframes = 2;
    c.net.udp = false; c.net.toListener = true; c.net.host = "127.0.0.1"; c.net.port = port; c.net.leadSec = 0.2;
    KaalmTxController ctl;
    std::string err;
    if (!ctl.start(c, err)) { fprintf(stderr, "start: %s\n", err.c_str()); CHECK(false); sim.stop(); return out; }
    const auto t0 = std::chrono::steady_clock::now();
    auto since = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
    while (since() < totalSec) {
        const auto st = ctl.linkThroughput();
        if (st.slow && !out.everSlow) {
            out.everSlow = true; out.firstSlowSec = since(); out.measuredAtSlow = st.measuredHz; out.rateAtSlow = st.rateHz;
            out.stillRunningWhileSlow = ctl.running();
            out.text = kaalmSlowLinkMessage(st.measuredHz, st.rateHz);
        }
        if (out.everSlow && !st.slow && out.clearedSec < 0) out.clearedSec = since();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    out.ended = ctl.running();   // still running at the end: the notice never stopped it
    ctl.stop();
    sim.stop();
    return out;
}
}  // namespace

int main() {
    unitTests();

    // a far end at the right speed: no notice in 9 s
    const Run ok = runOnce(1.0, 0, 0, 9);
    printf("far end at full speed: ever slow %d\n", ok.everSlow);
    CHECK(!ok.everSlow);
    CHECK(ok.ended);

    // a far end at half speed from 1 s to 9 s, then normal: the notice comes up within a few seconds, says about half, clears 3+ s after the speed is back
    const Run slow = runOnce(0.5, 1.0, 9.0, 16);
    printf("far end at half speed 1..9 s: slow from %.1f s (%s), cleared at %.1f s, still running %d\n", slow.firstSlowSec, slow.text.c_str(), slow.clearedSec, slow.ended);
    CHECK(slow.everSlow);
    CHECK(slow.firstSlowSec > 3.5 && slow.firstSlowSec < 8.0);
    CHECK(slow.rateAtSlow > 0 && slow.measuredAtSlow > 0.3 * slow.rateAtSlow && slow.measuredAtSlow < 0.7 * slow.rateAtSlow);
    CHECK(slow.stillRunningWhileSlow);
    CHECK(slow.clearedSec > 9.0 + 2.5 && slow.clearedSec < 9.0 + 7.0);
    CHECK(slow.ended);

    printf(fails ? "FAILED: %d\n" : "OK\n", fails);
    return fails ? 1 : 0;
}
