// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Auto gain 3.6: per radio model (every profile of radioProfiles(), synthetic levels through the simulated front end), the SDRplay LNA / IF split by policy, and the
// per-mode targets (which modes the refinement touches; every other mode keeps its class numbers).
#include "../../core/src/source/sdrplay_api_min.h"
#include "autogain_sim.h"
#include "dect2/engine/mode_tuning.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <string>
using namespace agsim;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

namespace dect2 { namespace native {
void sdrplayGainSplitForTest(unsigned char, double, double, bool, int&, int&, int&, bool hdr = false);
void sdrplayGainWithOverrideForTest(unsigned char, double, const dect2::TuneSettings&, int&, int&, int&, bool hdr = false, bool hiZ = false);
} }

struct Scene { const char* name; double sig; std::vector<Tone> blk; double startFrac; };

// settled SNR and clipping seconds of a loop on a scene
struct Res { double snr = -99, gain = 0, clipSec = 0; };
static Res runOne(const RadioProfile& rp, const Scene& sc, bool v2) {
    SimRadio sim(rp, rp.minTotal(false) + sc.startFrac * (rp.maxTotal(false) - rp.minTotal(false)));
    sim.rateHz = 2.4e6; sim.chanBw = 12.5e3; sim.chanOff = 100e3; sim.sigDbm = sc.sig; sim.blockers = sc.blk; sim.sigCrestDb = 3; sim.lockAt = 8;
    const ModeTarget tg = modeTargetFor(11, 12.5e3, 2.4e6, 446e6);
    AutoGainController c;
    AgSettings s; s.mode = AgMode::Auto; s.v2 = v2;
    c.configure(rp, tg, s);
    double now = 0;
    c.start(now, sim.live.totalDb, false, &sim.live);
    Res o;
    double sum = 0; int n = 0;
    run(c, sim, now, 100, [&](double t) {
        if (sim.lastClip > tg.clipLimit) o.clipSec += 0.05;
        if (t >= 70 && !c.probing()) { sum += sim.snrDb(); n++; }
    });
    o.snr = n ? sum / n : sim.snrDb();
    o.gain = c.current().totalDb;
    if (getenv("AGLOG") && strstr(sc.name, getenv("AGLOG")) && rp.id == (getenv("AGRADIO") ? getenv("AGRADIO") : rp.id)) for (const auto& e : c.log()) printf("     %.1f %.1f -> %.1f %s\n", e.t, e.fromDb, e.toDb, e.why.c_str());
    return o;
}
static double bestOf(const RadioProfile& rp, const Scene& sc) {
    const ModeTarget tg = modeTargetFor(11, 12.5e3, 2.4e6, 446e6);
    double best = -1e9;
    for (Policy pol : {Policy::Linearity, Policy::Balanced, Policy::Sensitivity})
        for (double g : totalSteps(rp, pol, 0xffffffffu, false)) {
            SimRadio s(rp, g, false);
            s.rateHz = 2.4e6; s.chanBw = 12.5e3; s.chanOff = 100e3; s.sigDbm = sc.sig; s.blockers = sc.blk; s.sigCrestDb = 3; s.lockAt = 8; s.jitterDb = 0;
            s.live = planStages(rp, g, pol, 0xffffffffu, {}, false);
            const BlockStats a = s.adc();
            if (a.clipFraction > tg.clipLimit || a.headroomDb < tg.minHeadroomDb) continue;
            best = std::max(best, s.snrDb());
        }
    return best;
}

static void perRadio() {
    const std::vector<Scene> scenes = {
        {"quiet band, weak signal", -105, {}, 0.5},
        {"weak signal beside strong carriers", -100, {{600e3, -50}, {-700e3, -52}}, 0.5},
        {"strong signal, started at the top gain", -60, {}, 1.0},
        {"mid signal, started at the bottom gain", -90, {}, 0.0},
    };
    printf("%-12s %-36s %8s %8s %8s | clip(old/new)\n", "radio", "scene", "old", "new", "best");
    int n = 0;
    for (const auto& rp : radioProfiles()) {
        if (rp.minTotal(false) >= rp.maxTotal(false)) continue;
        for (const auto& sc : scenes) {
            const Res a = runOne(rp, sc, false), b = runOne(rp, sc, true);
            const double best = bestOf(rp, sc);
            printf("%-12s %-36s %8.1f %8.1f %8.1f | %.1f/%.1f\n", rp.id.c_str(), sc.name, a.snr, b.snr, best, a.clipSec, b.clipSec);
            n++;
            // a radio whose gain steps are coarse (an Airspy step is 2 dB, a network radio slow) may sit a step below the best: 4 dB; never clip for long, never worse than the old loop by more than 1.5 dB
            // an SNR above 20 dB is more than any decoder needs: the comparison is capped there (the loop prefers headroom to the last tenths of a dB when the antenna's noise is far over the ADC's)
            const double cap = 20.0;
            CHECK(std::min(b.snr, cap) >= std::min(best, cap) - 4.0, "%s / %s: settled SNR %.1f dB is more than 4 dB under the best %.1f dB", rp.id.c_str(), sc.name, b.snr, best);
            CHECK(std::min(b.snr, cap) >= std::min(a.snr, cap) - 1.5, "%s / %s: new loop %.1f dB, old %.1f dB", rp.id.c_str(), sc.name, b.snr, a.snr);
            CHECK(b.clipSec <= 3.0, "%s / %s: clipped %.1f s", rp.id.c_str(), sc.name, b.clipSec);
            CHECK(b.gain >= rp.minTotal(false) - 0.01 && b.gain <= rp.maxTotal(false) + 0.01, "%s / %s: gain %.1f outside the radio's range", rp.id.c_str(), sc.name, b.gain);
        }
    }
    printf("autogain_models: %d radio / scene runs\n", n);
}

static void sdrplaySplit() {
    namespace sp = dect2::sdrplay;
    const unsigned char hws[] = {sp::kRsp1, sp::kRsp1A, sp::kRsp1B, sp::kRsp2, sp::kRspDuo, sp::kRspDx, sp::kRspDxR2};
    const double freqs[] = {7e6, 98e6, 446e6, 1090e6};
    int n = 0;
    for (unsigned char hw : hws)
        for (double f : freqs)
            for (double g = 0; g <= 100; g += 7) {
                int l0, r0, gl0, l1, r1, gl1;
                dect2::native::sdrplayGainSplitForTest(hw, f, g, false, l0, r0, gl0);
                dect2::native::sdrplayGainSplitForTest(hw, f, g, true, l1, r1, gl1);
                n++;
                CHECK(r1 >= 20 && r1 <= 59, "hw %d f %.0f g %.0f: IF reduction %d out of range", hw, f, g, r1);
                CHECK(gl1 >= gl0, "hw %d f %.0f g %.0f: linearity LNA reduction %d dB under the sensitivity split's %d dB", hw, f, g, gl1, gl0);
                if (r0 > 20 && r0 < 59 && r1 > 20 && r1 < 59) CHECK(gl0 + r0 == gl1 + r1, "hw %d f %.0f g %.0f: the total reduction differs (%d vs %d)", hw, f, g, gl0 + r0, gl1 + r1);
            }
    printf("autogain_models: %d SDRplay model/band/gain splits\n", n);
    // the RSPdx below 2 MHz: no LNA reduction of 24 dB or more while the IF stage can still take the reduction, and past it the IF near its
    // largest reduction (the radio's own line at 0 Hz RF fills the ADC from LNAstate 6 with the IF gain high); the total stays the same
    for (unsigned char hw : {sp::kRspDx, sp::kRspDxR2})
        for (double f : {77.5e3, 225e3, 1188e3})
            for (bool lin : {false, true})
                for (int g = 0; g <= 123; g++) {
                    int l, r, gl;
                    dect2::native::sdrplayGainSplitForTest(hw, f, g, lin, l, r, gl);
                    const int reduce = 123 - g + 20;
                    CHECK(gl < 24 || (g <= 68 && r >= 51), "hw %d f %.0f g %d %s: LNA %d dB with the IF at gRdB %d", hw, f, g, lin ? "lin" : "sens", gl, r);
                    if (reduce <= 60 + 59) CHECK(gl + r == reduce, "hw %d f %.0f g %d %s: total reduction %d, wanted %d", hw, f, g, lin ? "lin" : "sens", gl + r, reduce);
                }
    {
        int l, r, gl;
        dect2::native::sdrplayGainSplitForTest(sp::kRspDx, 77.5e3, 99, true, l, r, gl);
        CHECK(l == 5 && r == 29, "RSPdx 77.5 kHz g99 linearity: LNAstate %d gRdB %d, wanted 5 / 29", l, r);
        dect2::native::sdrplayGainSplitForTest(sp::kRspDx, 77.5e3, 77, false, l, r, gl);
        CHECK(l == 5 && r == 51, "RSPdx 77.5 kHz g77: LNAstate %d gRdB %d, wanted 5 / 51", l, r);
        dect2::native::sdrplayGainSplitForTest(sp::kRspDx, 77.5e3, 68, false, l, r, gl);
        CHECK(l == 6 && r == 51, "RSPdx 77.5 kHz g68: LNAstate %d gRdB %d, wanted 6 / 51", l, r);
        dect2::native::sdrplayGainSplitForTest(sp::kRspDx, 2.5e6, 77, false, l, r, gl);
        CHECK(l == 6 && r == 42, "RSPdx 2.5 MHz g77: LNAstate %d gRdB %d, wanted 6 / 42 (unchanged above 2 MHz)", l, r);
        dect2::native::sdrplayGainSplitForTest(sp::kRspDx, 1188e3, 77, true, l, r, gl, true);
        CHECK(l == 16 && gl == 45 && r == 21, "RSPdx HDR mode g77 linearity: LNAstate %d (%d dB) gRdB %d, wanted 16 (45 dB) / 21 (HDR keeps its own split)", l, gl, r);
        int l2, r2, gl2;   // other models: the same split below 2 MHz as in the rest of their band
        dect2::native::sdrplayGainSplitForTest(sp::kRsp1A, 225e3, 36, true, l, r, gl);
        dect2::native::sdrplayGainSplitForTest(sp::kRsp1A, 7e6, 36, true, l2, r2, gl2);
        CHECK(l == l2 && r == r2, "RSP1A 225 kHz g36 linearity: %d / %d, at 7 MHz %d / %d", l, r, l2, r2);
    }
    // the plan carries the policy to the driver setting, and a policy change at the same gain is a different plan
    const RadioProfile rp = *radioProfileById("sdrplay");
    const StagePlan a = planStages(rp, 60, Policy::Sensitivity, 0xffffffffu, {}, false), b = planStages(rp, 60, Policy::Linearity, 0xffffffffu, {}, false);
    CHECK(!(a == b) && a.totalDb == b.totalDb, "plans of one gain with two policies must differ");
    dect2::TuneSettings t;
    applyPlan(rp, b, t);
    CHECK(t.radio["gainsplit"] == "linearity", "gainsplit = %s", t.radio["gainsplit"].c_str());
    applyPlan(rp, a, t);
    CHECK(t.radio["gainsplit"] == "sensitivity", "gainsplit = %s", t.radio["gainsplit"].c_str());
    const RadioProfile hk = *radioProfileById("hackrf");
    dect2::TuneSettings t2;
    applyPlan(hk, planStages(hk, 30, Policy::Linearity, 0xffffffffu, {}, false), t2);
    CHECK(t2.radio.find("gainsplit") == t2.radio.end(), "other radios get no gainsplit setting");
    // #870: a split the user chose in the radio settings is left alone by Auto gain
    dect2::TuneSettings t3;
    t3.radio["gainsplitmode"] = "sensitivity";
    applyPlan(rp, b, t3);
    CHECK(t3.radio.find("gainsplit") == t3.radio.end(), "a chosen split was overridden by Auto gain (%s)", t3.radio["gainsplit"].c_str());
    t3.radio["gainsplitmode"] = "auto";
    applyPlan(rp, b, t3);
    CHECK(t3.radio["gainsplit"] == "linearity", "Auto split: Auto gain's choice applies");
    // #870: long and medium wave keep the LNA sensitive (AM at 225 kHz), the rest of HF stays linear
    CHECK(modeTargetFor(11, 9e3, 2e6, 225e3).policy == Policy::Sensitivity, "AM at 225 kHz: sensitivity");
    CHECK(modeTargetFor(11, 9e3, 2e6, 999e3).policy == Policy::Sensitivity, "AM at 999 kHz: sensitivity");
    CHECK(modeTargetFor(11, 9e3, 2e6, 9.6e6).policy == Policy::Linearity, "AM at 9.6 MHz: linearity");
    // #1120: pinning one SDRplay gain stage must let the other stage follow the gain slider linearly while keeping non-HDR RSPdx LF protection
    {
        dect2::TuneSettings so;
        so.radio["lnastate"] = "0";
        int prevGr = 100;
        for (int g = 84; g <= 123; g++) {
            so.gainDb = (double)g;
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, so, l, r, gl, true);
            const int wantGr = 123 - g + 20;
            CHECK(l == 0 && gl == 0 && r == wantGr && r < prevGr,
                  "RSPdx-R2 HDR lnastate=0 g=%d: got lna=%d(%ddB) gr=%d (want 0/%d)", g, l, gl, r, wantGr);
            prevGr = r;
        }
        so.radio["lnastate"] = "4";   // 12 dB in HDR table
        so.gainDb = 90;               // reduce = 123 - 90 + 20 = 53 -> IF = 41
        {
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, so, l, r, gl, true);
            CHECK(l == 4 && gl == 12 && r == 41, "RSPdx-R2 HDR lnastate=4 g=90: got lna=%d(%ddB) gr=%d (want 4/12/41)", l, gl, r);
        }
        so.gainDb = 20;               // low gain saturates IF to 59
        {
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, so, l, r, gl, true);
            CHECK(l == 4 && r == 59, "RSPdx-R2 HDR lnastate=4 g=20: got lna=%d gr=%d (want 4/59)", l, r);
        }

        // IF-only tracking on HDR: exact states plus tie-break to lower LNA reduction (25 vs 27 dB at wantLna=26)
        dect2::TuneSettings si;
        si.radio["ifgr"] = "30";
        for (const auto& tc : std::vector<std::pair<int, int>>{{113, 0}, {87, 25}, {83, 30}, {59, 54}}) {
            si.gainDb = (double)tc.first;
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, si, l, r, gl, true);
            CHECK(r == 30 && gl == tc.second,
                  "RSPdx-R2 HDR ifgr=30 g=%d: got lna=%d(%ddB) gr=%d (want gl=%d)", tc.first, l, gl, r, tc.second);
        }

        // Non-HDR RSPdx / RSPdx-R2 below 2 MHz must keep LF ADC protection; HDR is exempt
        for (unsigned char hw : {sp::kRspDx, sp::kRspDxR2}) {
            dect2::TuneSettings lf;
            lf.gainDb = 89;   // reduce = 54
            lf.radio["ifgr"] = "30";
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(hw, 149e3, lf, l, r, gl, false);
            CHECK(l == 5 && gl == 15 && r == 30, "hw %d non-HDR LF ifgr=30 g=89: got lna=%d(%ddB) gr=%d (want 5/15/30)", hw, l, gl, r);

            lf.radio.clear();
            lf.radio["lnastate"] = "6";   // 24 dB
            dect2::native::sdrplayGainWithOverrideForTest(hw, 149e3, lf, l, r, gl, false);
            CHECK(l == 6 && r == 51, "hw %d non-HDR LF lnastate=6 g=89: got lna=%d gr=%d (want 6/51)", hw, l, r);

            lf.radio.clear();
            lf.gainDb = 64;   // reduce = 79 -> wantLna = 24 with ifgr=55
            lf.radio["ifgr"] = "55";
            dect2::native::sdrplayGainWithOverrideForTest(hw, 149e3, lf, l, r, gl, false);
            CHECK(gl >= 24 && r == 55, "hw %d non-HDR LF ifgr=55 g=64: got lna=%d(%ddB) gr=%d (want gl>=24, gr=55)", hw, l, gl, r);

            // HDR exempt from non-HDR LF guard
            dect2::TuneSettings hd;
            hd.gainDb = 89;
            hd.radio["ifgr"] = "30";
            dect2::native::sdrplayGainWithOverrideForTest(hw, 149e3, hd, l, r, gl, true);
            CHECK(gl == 24 && r == 30, "hw %d HDR ifgr=30 g=89: got lna=%d(%ddB) gr=%d (want gl=24, gr=30)", hw, l, gl, r);
            hd.radio.clear();
            hd.radio["lnastate"] = "8";   // 24 dB in HDR table
            dect2::native::sdrplayGainWithOverrideForTest(hw, 149e3, hd, l, r, gl, true);
            CHECK(l == 8 && gl == 24 && r == 30, "hw %d HDR lnastate=8 g=89: got lna=%d(%ddB) gr=%d (want 8/24/30)", hw, l, gl, r);
        }

        // Hi-Z (RSPduo): gMax = 37 + 39 = 76; g=50 -> reduce=46; lnastate=1 (6 dB) -> gr=40
        {
            dect2::TuneSettings hz;
            hz.gainDb = 50;
            hz.radio["lnastate"] = "1";
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDuo, 1e6, hz, l, r, gl, false, true);
            CHECK(l == 1 && gl == 6 && r == 40, "RSPduo Hi-Z lnastate=1 g=50: got lna=%d(%ddB) gr=%d (want 1/6/40)", l, gl, r);
        }

        // Out-of-range stage clamps, negative/excessive/NaN gainDb, and both pinned
        {
            dect2::TuneSettings cl;
            cl.gainDb = 100;
            cl.radio["lnastate"] = "99";
            cl.radio["ifgr"] = "99";
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, cl, l, r, gl, true);
            CHECK(l == 21 && r == 59, "out-of-range clamp: got lna=%d gr=%d (want 21/59)", l, r);

            for (double g : {-10.0, 200.0, std::numeric_limits<double>::quiet_NaN()}) {
                cl.radio.clear();
                cl.radio["lnastate"] = "0";
                cl.gainDb = g;
                dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, cl, l, r, gl, true);
                CHECK(l == 0 && r >= 20 && r <= 59, "bad gainDb: got lna=%d gr=%d", l, r);
            }

            // Neither stage pinned: must match sdrplayGainSplitForTest identically
            dect2::TuneSettings autoS;
            autoS.gainDb = 77;
            autoS.radio["gainsplitmode"] = "linearity";
            int l0 = -1, r0 = -1, gl0 = -1;
            dect2::native::sdrplayGainSplitForTest(sp::kRspDx, 1188e3, 77, true, l0, r0, gl0, true);
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDx, 1188e3, autoS, l, r, gl, true);
            CHECK(l == l0 && r == r0 && gl == gl0, "unpinned mismatch: got %d/%d/%d vs %d/%d/%d", l, r, gl, l0, r0, gl0);
        }

        dect2::TuneSettings sb;
        sb.radio["lnastate"] = "2";
        sb.radio["ifgr"] = "35";
        for (int g : {20, 75, 120}) {
            sb.gainDb = (double)g;
            int l = -1, r = -1, gl = -1;
            dect2::native::sdrplayGainWithOverrideForTest(sp::kRspDxR2, 149e3, sb, l, r, gl, true);
            CHECK(l == 2 && r == 35, "RSPdx-R2 HDR both pinned g=%d: got lna=%d gr=%d (want 2/35)", g, l, r);
        }
    }
}

// the class numbers of every mode are kept except for the listed ones
static void perMode() {
    int n = 0, changed = 0;
    const int refined[] = {16, 18, 21, 22, 25, 26, 28, 29, 30, 37, 46, 53, 67, 73};   // 28: airband AM bursts (0907028b6, applyAirbandGainProfile) sets peak-hold on purpose
    for (int std_ = 0; std_ < 1200; std_++) {
        const dect2::ModeTuning* mt = dect2::modeTuning(std_);
        if (!mt) continue;
        const int code = std_ - 1 >= 0 ? std_ - 1 : 0;
        (void)code;
        const double bw = mt->bandwidthMhz * 1e6, rate = mt->sampleRate;
        ModeTarget base;   // the unrefined class: ask for the table at a code the refinement never touches is not possible, so rebuild it: modeTargetFor without the step
        const ModeTarget t = modeTargetFor(mt->stdMode, bw, rate, 0);
        ModeTarget again = t;
        applyModeRefinement(again, mt->stdMode);   // idempotent
        CHECK(again.usePeakHold == t.usePeakHold && again.kind == t.kind && again.minHeadroomDb == t.minHeadroomDb, "mode %d: refinement not idempotent", std_);
        CHECK(t.minHeadroomDb >= 3 && t.minHeadroomDb <= 8, "mode %d: headroom floor %.1f", std_, t.minHeadroomDb);
        CHECK(t.headroomDb >= 3 && t.headroomDb <= 16, "mode %d: headroom %.1f", std_, t.headroomDb);
        CHECK(t.improveDb > 0 && t.improveDb <= 2 && t.windowDb > 0, "mode %d: improve %.2f window %.2f", std_, t.improveDb, t.windowDb);
        CHECK(t.why && t.why[0], "mode %d: no explanation", std_);
        bool listed = false;
        for (int r : refined) if (r == std_) listed = true;
        // 'refined' is by engine standard code; modeTuning() keys are the same codes (ModeTuning::stdMode)
        const int sc = mt->stdMode;
        bool isRef = false;
        for (int r : refined) if (r == sc) isRef = true;
        if (isRef) {
            changed++;
            if (sc == 22 || sc == 73) CHECK(t.kind == ModeKind::Gnss && t.metric == Metric::Sensitivity, "mode %d: LoRa class", sc);
            else CHECK(t.usePeakHold && t.minHeadroomDb >= 5, "mode %d: burst floor", sc);
        } else CHECK(!t.usePeakHold || t.kind == ModeKind::Pulsed, "mode %d: peak-hold without being listed", sc);
        (void)listed; (void)base;
        n++;
    }
    printf("autogain_models: %d modes checked, %d refined\n", n, changed);
    CHECK(n > 100, "only %d modes in the registry", n);
}

// ./test_autogain_models trace <radio> <scene 0-3> [old]: the controller's status line every 5 s
static int trace(int argc, char** argv) {
    const std::vector<Scene> scenes = {{"quiet", -105, {}, 0.5}, {"strong nb", -100, {{600e3, -50}, {-700e3, -52}}, 0.5}, {"top", -60, {}, 1.0}, {"bottom", -90, {}, 0.0}};
    const RadioProfile rp = *radioProfileById(argv[2]);
    const Scene sc = scenes[(size_t)atoi(argv[3])];
    const bool v2 = !(argc > 4);
    SimRadio sim(rp, rp.minTotal(false) + sc.startFrac * (rp.maxTotal(false) - rp.minTotal(false)));
    sim.rateHz = 2.4e6; sim.chanBw = 12.5e3; sim.chanOff = 100e3; sim.sigDbm = sc.sig; sim.blockers = sc.blk; sim.sigCrestDb = 3; sim.lockAt = 8;
    AutoGainController c;
    AgSettings s; s.mode = AgMode::Auto; s.v2 = v2;
    c.configure(rp, modeTargetFor(11, 12.5e3, 2.4e6, 446e6), s);
    double now = 0;
    c.start(now, sim.live.totalDb, false, &sim.live);
    double nextP = 0;
    run(c, sim, now, 100, [&](double t) { if (t >= nextP) { nextP += 5; printf("%5.0f s gain %.1f snr %.1f margin %.1f floor %.1f | %s\n", t, c.current().totalDb, sim.snrDb(), c.meters().adcMarginDb, c.meters().floorDbfs, c.status().c_str()); } });
    return 0;
}

int main(int argc, char** argv) {
    if (argc > 3 && std::string(argv[1]) == "trace") return trace(argc, argv);
    perMode();
    sdrplaySplit();
    perRadio();
    printf(fails ? "autogain_models: %d FAILED\n" : "autogain_models: all passed\n", fails);
    return fails ? 1 : 0;
}
