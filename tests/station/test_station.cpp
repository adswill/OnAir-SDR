// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The radio for a mode: verdicts, the automatic choice and the single-capture plan.
#include "dect2/station/station.h"
#include "dect2/engine/device_claims.h"
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/source/synth_group.h"
#include <cmath>
#include <cstdio>
using namespace dect2::station;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); fails++; } } while (0)

static Radio radio(const char* id, double lo, double hi, double rate) { Radio r; r.id = id; r.name = id; r.minHz = lo; r.maxHz = hi; r.maxRateHz = rate; return r; }
static ModeNeed need(double hz, double rate) { ModeNeed n; n.freqHz = hz; n.minRateHz = rate; return n; }
static bool has(const Verdict& v, Missing m) { for (Missing x : v.missing) if (x == m) return true; return false; }
static std::vector<Radio> two() { return {radio("rtl", 24e6, 1766e6, 3.2e6), radio("hackrf", 1e6, 6000e6, 20e6)}; }

static void testVerdicts() {
    { Verdict v = assess({}, need(100e6, 2e6)); CHECK(!v.ok); CHECK(v.radio == -1); CHECK(v.missing.empty()); }   // no radios: no claim
    const std::vector<Radio> s = two();
    Verdict v = assess(s, need(100e6, 2e6)); CHECK(v.ok); CHECK(v.radio == 0);   // the narrow radio is enough, the wide one stays free
    v = assess(s, need(100e6, 8e6)); CHECK(v.ok); CHECK(v.radio == 1);           // only the wide radio has the rate
    v = assess(s, need(5800e6, 2e6)); CHECK(v.ok); CHECK(v.radio == 1);          // only the wide radio tunes it
    v = assess(s, need(10000e6, 2e6)); CHECK(!v.ok); CHECK(has(v, Missing::RadioRange)); CHECK(!has(v, Missing::RadioRate));
    v = assess(s, need(100e6, 40e6)); CHECK(!v.ok); CHECK(has(v, Missing::RadioRate)); CHECK(!has(v, Missing::RadioRange));
    CHECK(assess(s, need(0, 0)).ok);                                             // an unknown frequency or rate makes no claim about either
    CHECK(assess({radio("x", 0, 0, 0)}, need(100e6, 2e6)).ok);                   // neither does a radio that does not say
}

static void testBusy() {
    const std::vector<Radio> s = two();
    Verdict v = assess(s, need(100e6, 2e6), {true, false}); CHECK(v.ok); CHECK(v.radio == 1);
    v = assess(s, need(100e6, 2e6), {true, true}); CHECK(!v.ok); CHECK(v.radio == -1); CHECK(has(v, Missing::NoRadioFree));
}

static void testNeverPickSetupSource() {   // #798: an IQ stream (range unbounded) must never win the automatic choice
    std::vector<Radio> s = {radio("rsp", 1e3, 2000e6, 10e6), radio("iqstream", 0, 281e12, 100e6)};
    s[1].autoPick = false;
    CHECK(pickRadio(s, need(5800e6, 2e6), 0) == 0);   // nobody else reaches it: stays on the RSP
    CHECK(assess(s, need(5800e6, 2e6)).radio != 1);
    s[1].autoPick = true;
    CHECK(pickRadio(s, need(5800e6, 2e6), 0) == 1);   // without the flag it would have been taken
}

static void testPick() {
    const std::vector<Radio> s = two();
    // the current one does the job: never moved, even with a "better" one around
    CHECK(pickRadio(s, need(100e6, 2e6), 1) == 1);
    CHECK(pickRadio(s, need(100e6, 2e6), 0) == 0);
    // the current one cannot: moved
    CHECK(pickRadio(s, need(100e6, 8e6), 0) == 1);
    CHECK(pickRadio(s, need(5800e6, 2e6), 0) == 1);
    // the current one is busy: moved
    CHECK(pickRadio(s, need(100e6, 2e6), 0, {true, false}) == 1);
    // nobody can do it: stays
    CHECK(pickRadio(s, need(10000e6, 2e6), 0) == 0);
    // not a radio (test signal, file)
    CHECK(pickRadio(s, need(100e6, 2e6), -1) == -1);
    // the only other is busy: stays
    CHECK(pickRadio(s, need(100e6, 8e6), 0, {false, true}) == 0);
}

static void testPreferredSwitchBack() {
    // #1050: MSI.SDR (10 kHz - 2 GHz, 10 Msps, preferred) + HackRF (1 MHz - 6 GHz, 20 Msps)
    std::vector<Radio> s = {radio("msisdr", 10e3, 2000e6, 10e6), radio("hackrf", 1e6, 6000e6, 20e6)};
    s[0].preferred = true;
    // Tuning to 2.4 GHz exceeds MSI.SDR range -> switches to HackRF
    CHECK(pickRadio(s, need(2400e6, 2e6), 0) == 1);
    // Tuning back to 433 MHz -> automatically returns to preferred MSI.SDR even though HackRF can tune 433 MHz
    CHECK(pickRadio(s, need(433e6, 2e6), 1) == 0);
    // Already on preferred MSI.SDR -> stays on MSI.SDR
    CHECK(pickRadio(s, need(433e6, 2e6), 0) == 0);
    // Preferred MSI.SDR busy -> stays on HackRF
    CHECK(pickRadio(s, need(433e6, 2e6), 1, {true, false}) == 1);
    // Preferred MSI.SDR cannot meet sample rate (16 Msps > 10 Msps) -> stays on HackRF
    CHECK(pickRadio(s, need(433e6, 16e6), 1) == 1);
    s[0].converter = dect2::converterFromRadio({{"conv", "hamitdown"}});
    CHECK(pickRadio(s, need(2400e6, 2e6), 1) == 0);   // IF 900 MHz
    CHECK(pickRadio(s, need(433e6, 2e6), 0) == 1);    // negative IF
    s[0].converter.mode = dect2::Converter::HighLo;
    CHECK(pickRadio(s, need(433e6, 2e6), 1) == 0);
    CHECK(pickRadio(s, need(2400e6, 2e6), 0) == 1);
    // Per-radio tuneOffsetHz shifts the RF frequency before converter rfToIf().
    s[0].converter = {};
    s[0].tuneOffsetHz = 100e3;   // RF + offset = 2000.05 MHz > MSI.SDR max 2000 MHz
    s[1].tuneOffsetHz = 100e3;
    ModeNeed edge = need(2000e6 - 50e3, 2e6);
    CHECK(pickRadio(s, edge, 1) == 1);
    CHECK(pickRadio(s, edge, 0) == 1);
    // Narrower candidate offset fits even when current wider radio's offset would exceed 2 GHz
    s[0].tuneOffsetHz = 125e3;   // 1999.8 + 0.125 = 1999.925 MHz <= 2000 MHz
    s[1].tuneOffsetHz = 250e3;   // 1999.8 + 0.250 = 2000.050 MHz
    CHECK(pickRadio(s, need(1999.8e6, 1e6), 1) == 0);
    s[0].tuneOffsetHz = 0;
    s[1].tuneOffsetHz = 0;
    // Preferred wins assess() even when wider than non-preferred
    std::vector<Radio> s2 = {radio("rtl", 24e6, 1766e6, 3.2e6), radio("airspy", 24e6, 1800e6, 10e6)};
    s2[1].preferred = true;
    CHECK(assess(s2, need(100e6, 2e6)).radio == 1);
    CHECK(pickRadio(s2, need(100e6, 2e6), 0) == 1);
}

static void testRadioIdentities() {
    using namespace dect2;
    DeviceInfo a; a.kind = DeviceInfo::Native; a.board = "rtlsdr"; a.serial = "ABC"; a.nativeArgs = "0";
    DeviceInfo b = a; b.nativeArgs = "1";
    // Plugging the second stick after unplugging the first leaves only one device on each scan.
    // Even a seemingly unique RTL serial must not create a persistent preference.
    CHECK(radioPreferenceKey(a, {a}).empty());
    CHECK(radioPreferenceKey(b, {b}).empty());
    CHECK(radioPreferenceKey(a, {a, b}).empty());
    DeviceInfo preferred = a; preferred.board = "mirics"; preferred.name = "MSI";
    const auto id = radioPreferenceKey(preferred, {preferred});
    CHECK(!id.empty() && id.find('|') == std::string::npos);
    DeviceInfo moved = preferred; moved.nativeArgs = "3";
    CHECK(id == radioPreferenceKey(moved, {b, moved}));
    CHECK(radioPreferenceKey(preferred, {preferred, moved}).empty());
    moved.serial = "00000001";
    CHECK(radioPreferenceKey(moved, {moved}).empty());
    moved.serial = "00000000";
    CHECK(radioPreferenceKey(moved, {moved}).empty());
    moved.serial.clear();
    CHECK(radioPreferenceKey(moved, {moved}).empty());
    moved = preferred; moved.network = true;
    CHECK(radioPreferenceKey(moved, {moved}).empty());
    b.serial = "DEF";
    CHECK(claimDevice(a, 1) && claimDevice(b, 2));
    SynthGroupDef g; g.name = "Test"; g.members = {memberOf(a), memberOf(b)};
    setSynthGroups({g});
    const auto groups = synthGroupDevices({a, b});
    CHECK(groups.size() == 1 && deviceHolderOther(groups[0], 1) == 2 && deviceHolderOther(groups[0], 2) == 1);
    setSynthGroups({});
    releaseDevice(1); releaseDevice(2);
}

static void testPreferredOffset() {
    using namespace dect2;
    auto s = two();
    s[0].preferred = true;
    DeviceInfo d; d.kind = DeviceInfo::Native; d.board = "mirics"; d.maxRateHz = 10e6;
    TuneSettings t; t.sampleRate = 4e6; t.bandwidthMhz = 0.25; t.centerHz = 24.1e6;
    // A 24 MHz lower limit accepts the FM dial, but cannot reach 23.95 MHz with automatic offset.
    auto p = Engine::startOffset(7, d, t, true, false);
    CHECK(p.plan.ok && p.plan.offsetHz == 150e3 && !p.removeDc);
    s[0].tuneOffsetHz = -p.plan.offsetHz;
    CHECK(pickRadio(s, need(t.centerHz, 2e6), 1) == 1);
    CHECK(pickRadio(s, need(24.15e6, 2e6), 1) == 0);
    CHECK(!Engine::startOffset(7, d, t, false, false).plan.ok);
    d.maxRateHz = 2e6;
    p = Engine::startOffset(7, d, t, true, false);
    CHECK(!p.plan.ok && p.removeDc);
    t.centerHz = 100e3; d.maxRateHz = 10e6;
    p = Engine::startOffset(7, d, t, true, false);
    CHECK(!p.plan.ok && p.removeDc);
    t.centerHz = 1e6; t.bandwidthMhz = 0.03;
    CHECK(Engine::startOffset(23, d, t, false, false).plan.ok);   // HD Radio AM always moves the carrier off DC
    t.bandwidthMhz = 0.25; t.sampleRate = 2e6; t.centerHz = 1765.9e6;
    const ModeTuning* mt = modeTuning(917);
    CHECK(mt != nullptr);
    if (!mt) return;
    CHECK(!Engine::startOffset(917, d, t, true, false).plan.ok);
    // The Unknown signal reader uses its own channel width even inside a wider custom capture.
    t.channelBwMhz = 0.0125;
    s[0].tuneOffsetHz = tuneOffsetAt(*mt, t.sampleRate, t.signalBwMhz() * 1e6);
    CHECK(s[0].tuneOffsetHz == 50e3);
    CHECK(pickRadio(s, need(t.centerHz, 2e6), 1) == 0);
    s[0].tuneOffsetHz = tuneOffsetAt(*mt, t.sampleRate, t.bandwidthMhz * 1e6);
    CHECK(pickRadio(s, need(t.centerHz, 2e6), 1) == 1);
}

static void testPlan() {
    // two channels inside 2 Msps
    CapturePlan p = planCapture({{144.8e6, 25e3}, {145.5e6, 25e3}}, 20e6);
    CHECK(p.fits); CHECK(p.outside.empty());
    CHECK(p.centerHz - p.rateHz * 0.4 <= 144.8e6 - 12.5e3); CHECK(p.centerHz + p.rateHz * 0.4 >= 145.5e6 + 12.5e3);
    CHECK(p.rateHz < 2e6);
    // minimum rate respected
    p = planCapture({{144.8e6, 25e3}}, 20e6, 2e6); CHECK(p.fits); CHECK(p.rateHz == 2e6);
    // too far apart for the radio: the bigger group wins
    p = planCapture({{100e6, 200e3}, {162e6, 25e3}, {161.975e6, 25e3}}, 3.2e6);
    CHECK(!p.fits); CHECK(p.outside.size() == 1); CHECK(p.outside[0] == 0);
    // a tie goes to the earlier channel of the list
    p = planCapture({{162e6, 25e3}, {100e6, 25e3}}, 3.2e6);
    CHECK(!p.fits); CHECK(p.outside.size() == 1); CHECK(p.outside[0] == 1);
    // one channel wider than the radio
    p = planCapture({{600e6, 8e6}}, 3.2e6); CHECK(!p.fits); CHECK(p.outside.size() == 1); CHECK(p.rateHz == 0);
    // no limit
    p = planCapture({{100e6, 1e6}, {900e6, 1e6}}, 0); CHECK(p.fits); CHECK(p.rateHz > 800e6);
    // nothing
    CHECK(!planCapture({}, 20e6).fits);
    // the centre stays off a channel when there is room: a channel in the middle of three
    p = planCapture({{100e6, 25e3}, {100.5e6, 25e3}, {101e6, 25e3}}, 20e6, 4e6);
    CHECK(p.fits);
    CHECK(!(p.centerHz >= 100.5e6 - 12.5e3 && p.centerHz <= 100.5e6 + 12.5e3));
    CHECK(p.centerHz - p.rateHz * 0.4 <= 100e6 - 12.5e3); CHECK(p.centerHz + p.rateHz * 0.4 >= 101e6 + 12.5e3);
    // exactly filling the usable part
    p = planCapture({{100e6, 8e6}}, 10e6); CHECK(p.fits); CHECK(std::fabs(p.rateHz - 10e6) < 1);
    // every order of three channels gives the same window
    double f[3] = {430e6, 433.9e6, 435e6};
    int perm[6][3] = {{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    for (auto& q : perm) {
        p = planCapture({{f[q[0]], 25e3}, {f[q[1]], 25e3}, {f[q[2]], 25e3}}, 20e6);
        CHECK(p.fits); CHECK(p.centerHz - p.rateHz * 0.4 <= 430e6 - 12.5e3); CHECK(p.centerHz + p.rateHz * 0.4 >= 435e6 + 12.5e3);
    }
}

int main() {
    testVerdicts(); testBusy(); testPick(); testRadioIdentities(); testPreferredSwitchBack(); testPreferredOffset(); testNeverPickSetupSource(); testPlan();
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("station ok\n");
    return 0;
}
