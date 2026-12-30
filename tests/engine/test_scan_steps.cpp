// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The pure decisions of the channel scanner (dect2/engine/scan_steps.h).
#include "dect2/engine/scan_steps.h"
#include <cstdio>
#include <random>

using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

struct Station { double offMhz, snrDb; };
struct Kind { const char* name; double chBw, occupied, fs; };   // occupied: the full width of the signal's spectrum

// Six frames of a spectrum: noise at -90 dBFS and flat stations with steep sides, every bin a chi-square draw (one FFT block a frame)
static ScanOccupancy look(const Kind& k, const std::vector<Station>& st, std::mt19937& rng, double noiseDb = -90) {
    ScanOccupancy o(k.chBw);
    std::exponential_distribution<double> e(1.0);
    const size_t n = 4096;
    std::vector<float> d(n);
    for (int fr = 0; fr < 6; fr++) {
        for (size_t b = 0; b < n; b++) {
            const double f = ((double)b / n - 0.5) * k.fs;
            double p = 1;
            for (const Station& s : st) if (std::fabs(f - s.offMhz) < k.occupied / 2) p += std::pow(10.0, s.snrDb / 10);
            d[b] = (float)(noiseDb + 10 * std::log10(p * e(rng) + 1e-9));
        }
        o.add(d, k.fs);
    }
    return o;
}

// the rule as it was: the mean level inside against the median of all bins beside the channel
static double oldRule(const Kind& k, const std::vector<Station>& st) {
    std::vector<double> beside;
    for (int b = 0; b < 4096; b++) {
        const double f = (b / 4096.0 - 0.5) * k.fs, a = std::fabs(f);
        if (!(a > k.chBw * 0.56 && a < k.fs * 0.47)) continue;
        double p = 1;
        for (const Station& s : st) if (std::fabs(f - s.offMhz) < k.occupied / 2) p += std::pow(10.0, s.snrDb / 10);
        beside.push_back(10 * std::log10(p));
    }
    std::sort(beside.begin(), beside.end());
    return 10 * std::log10(1 + std::pow(10.0, st[0].snrDb / 10)) - beside[beside.size() / 2] + 1.6;   // 1.6 dB: mean against median of a chi-square
}

static void neighbours() {
    std::mt19937 rng(58);
    const Kind kinds[] = {{"ATSC", 6, 5.95, 8}, {"ISDB-T", 6, 5.58, 8}, {"ATSC 3.0", 6, 5.83, 8}, {"DTMB", 8, 7.94, 10}, {"DVB-T", 8, 7.61, 10}, {"DVB-T2 ext", 8, 7.77, 10}};
    const double inf = std::numeric_limits<double>::infinity();
    for (const Kind& k : kinds) {
        for (double snr : {25.0, 12.0, 6.0}) {
            const double one = look(k, {{0, snr}, {k.chBw, snr}}, rng).occupancyDb(inf), two = look(k, {{0, snr}, {k.chBw, snr}, {-k.chBw, snr}}, rng).occupancyDb(inf);
            printf("  %-10s %2.0f dB: one equal neighbour %.1f dB, two %.1f dB (before: %.1f)\n", k.name, snr, one, two, oldRule(k, {{0, snr}, {k.chBw, snr}, {-k.chBw, snr}}));
            CHECK(one >= 5 && two >= 5, "%s at %.0f dB beside equal neighbours reads empty", k.name, snr);
        }
        // the gaps are filled as well (a station off its raster): the channels visited before tell the floor
        const ScanOccupancy full = look({k.name, k.chBw, k.chBw * 1.2, k.fs}, {{0, 20}, {k.chBw, 20}, {-k.chBw, 20}}, rng);
        ScanFloors fl;
        fl.add(look(k, {{40, 0}}, rng).floorDb());
        CHECK(full.occupancyDb(inf) < 5 && full.occupancyDb(fl.lowest()) >= 15, "%s: the floor of the channel before is not used", k.name);
        double worst = 0, worstBeside = 0;
        for (int i = 0; i < 60; i++) {   // an empty channel stays empty, also between two strong ones
            fl.add(look(k, {{40, 0}}, rng).floorDb());
            worst = std::max(worst, look(k, {{40, 0}}, rng).occupancyDb(fl.lowest()));
            worstBeside = std::max(worstBeside, look(k, {{k.chBw, 30}, {-k.chBw, 30}}, rng).occupancyDb(fl.lowest()));
        }
        printf("  %-10s empty: at most %.1f dB, between strong ones %.1f dB\n", k.name, worst, worstBeside);
        CHECK(worst < 3.5 && worstBeside < 3.5, "%s: an empty channel reads occupied", k.name);
    }
    ScanFloors f;
    for (double v : {-99.0, -90.0, -91.0, -92.0}) f.add(v);
    CHECK(f.lowest() == -92, "only the last three floors count");
    f.clear();
    CHECK(!std::isfinite(f.lowest()), "none after clear()");
}

// An engine whose reset is over before setBandwidth() returns (the analysis loop runs on another thread)
struct FakeEngine {
    double bw = 8; uint64_t resets = 0; int calls = 0;
    double activeBandwidth() const { return bw; }
    uint64_t resetCount() const { return resets; }
    void setBandwidth(double m) { calls++; if (m != bw) { bw = m; resets++; } }
};

static void width() {
    FakeEngine e;
    auto run = [&](double mhz) { const auto t = std::chrono::steady_clock::now(); scanSetWidth(e, mhz, [] { return false; }); return std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(); };
    const double changed = run(7), same = run(7);
    printf("  width change %.3f s, same width %.3f s\n", changed, same);
    CHECK(changed < 0.3 && e.bw == 7 && e.calls == 1, "a reset that is already over is waited for");
    CHECK(same < 0.3 && e.calls == 1, "the width the engine has already is waited for");
}

// A zero-IF radio's DC spike, 30 dB over all the noise of the capture: an empty channel stays empty, and a weak one is as visible as without it
static void dcSpike() {
    std::mt19937 rng(59);
    const double inf = std::numeric_limits<double>::infinity();
    const Kind k = {"DVB-T", 8, 7.61, 10};
    auto withSpike = [&](double snr) {
        ScanOccupancy o(k.chBw);
        std::exponential_distribution<double> e(1.0);
        std::vector<float> d(4096);
        for (int fr = 0; fr < 6; fr++) {
            for (int b = 0; b < 4096; b++) {
                double p = std::fabs((b / 4096.0 - 0.5) * k.fs) < k.occupied / 2 ? 1 + std::pow(10.0, snr / 10) : 1;
                p *= e(rng);
                if (std::abs(b - 2048) <= 1) p += 4096 * 1000 * (b == 2048 ? 2 / 3.0 : 1 / 6.0);   // the window spreads it over three bins
                d[(size_t)b] = (float)(-90 + 10 * std::log10(p + 1e-9));
            }
            o.add(d, k.fs);
        }
        return o.occupancyDb(inf);
    };
    const double empty = withSpike(-100), weak = withSpike(5);
    printf("  DC spike: empty %.1f dB, a 5 dB station %.1f dB\n", empty, weak);
    CHECK(empty < 3.5, "the DC spike makes an empty channel read occupied");
    CHECK(weak >= 5 && weak < 9, "a weak station beside a DC spike reads %.1f dB", weak);
}

static void settle() {
    CHECK(scanSettleSec(0.023, false) == 0.023, "a USB radio waits longer than its table says");
    CHECK(scanSettleSec(0.039, true) >= 0.25, "a network radio's looks can show the channel before");
}

// A multiplex with a complete list: the name of its network is waited for, but not for long, and not when it cannot come
static void leaving() {
    ScanTableState s;
    s.tables.pat = s.tables.pmt = s.tables.names = true;
    s.services = s.named = 4;
    s.wantNetwork = true;
    s.sinceStart = 1.0; s.sinceNames = 0.1;
    CHECK(scanTablesDone(s, 9, false) == ScanLeave::Stay && scanTablesDone(s, 9, true) == ScanLeave::Stay, "a multiplex is left before the name of its network came");
    s.network = true;
    CHECK(scanTablesDone(s, 9, false) == ScanLeave::Complete, "a multiplex with everything read is not left at once");
    s.network = false; s.sinceStart = 4.2; s.sinceNames = 3.1;
    CHECK(scanTablesDone(s, 9, false) == ScanLeave::Complete, "the wait for the network's name has no end");
    s.sinceStart = 9.1; s.sinceNames = 1;
    CHECK(scanTablesDone(s, 9, false) == ScanLeave::Complete, "the wait for the network's name goes over the limit of the visit");
    s.sinceStart = 1; s.sinceNames = 0.1; s.wantNetwork = false;
    CHECK(scanTablesDone(s, 9, false) == ScanLeave::Complete, "ATSC has no network name to wait for");
    s.wantNetwork = true; s.named = 0; s.sinceNames = -1;
    CHECK(scanTablesDone(s, 9, false) == ScanLeave::Complete, "services without names are waited for");
}

// The widths of a look: none that the radio's rate cannot hold (a receiver for 8 MHz needs 7.9 Msps, for 7 MHz 6.9)
static void widths() {
    using V = std::vector<double>;
    CHECK((scanOtherWidths(8, 10e6) == V{7, 6, 5, 1.7}), "10 Msps holds every width");
    CHECK((scanOtherWidths(7, 7.2e6) == V{6, 5, 1.7}), "7.2 Msps does not hold 8 MHz");
    CHECK((scanOtherWidths(6, 6e6) == V{5, 1.7}), "6 Msps holds neither 8 nor 7 MHz");
}

// What a channel needs next: nothing is empty before three looks, nothing with a sign is given up before a patient visit
static void order() {
    using S = ScanStep;
    ScanEvidence v;
    for (v.looks = 0; v.looks < 3; v.looks++) CHECK(scanNextStep(v, false, false, false) == S::Look, "called empty after %d looks", v.looks);
    CHECK(scanNextStep(v, false, false, false) == S::Done, "an empty channel is looked at for ever");
    v.z = 4.6;
    CHECK(scanNextStep(v, false, false, false) == S::Patient, "a weak sign of a standard is given up without a visit");
    v = {}; v.looks = 1; v.occupied = true;
    CHECK(scanNextStep(v, false, false, false) == S::Patient, "power without a name does not get the patient visit");
    v.named = true;
    CHECK(scanNextStep(v, false, false, false) == S::Decode, "a named channel is not decoded first");
    CHECK(scanNextStep(v, true, false, false) == S::Patient, "a named channel that did not decode is given up after the short visit");
    CHECK(scanNextStep(v, true, true, false) == S::Done, "a channel is visited patiently twice");
    CHECK(scanNextStep(v, true, false, true) == S::Done, "a finished channel is visited again");
    v = {};
    CHECK(scanLookSeconds(v) == 0.020, "the first look is not the short one");
    v.z = 4.2;
    CHECK(scanLookSeconds(v) == 0.040, "a half seen standard gets no longer look");
    v = {}; v.looks = 2; v.occupancyDb = 1.2;
    CHECK(scanLookSeconds(v) == 0.120, "weak power does not get the long look");
    v.occupancyDb = 0.3;
    CHECK(scanLookSeconds(v) == 0.020, "an empty channel gets a long look");
    for (int k = 0; k < 3; k++) {
        const ScanPatience p = scanFirstPatience(k > 0, k > 1);
        CHECK(p.noSign > 0 && p.withSign >= p.noSign, "a sign of a signal shortens the wait");
    }
}

// The time of a sample: a burst that waited in the ring reads late, and must not make its old samples look new
static void arrival() {
    const double rate = 1e6;
    ArrivalClock c;
    double t = 0;
    for (int i = 0; i < 50; i++) { t += 0.01; CHECK(std::fabs(c.add(t, 10000, rate) - (t - 0.01)) < 1e-6, "steady blocks: block %d at the wrong time", i); }
    // 200 ms of nothing, then the twenty blocks that waited, all at once
    const double late = t + 0.2;
    for (int i = 0; i < 20; i++) CHECK(std::fabs(c.add(late, 10000, rate) - (t + 0.01 * i)) < 1e-6, "the burst's block %d is taken for new", i);
    // 100 ms of samples lost: the estimate may be early, never late, and it recovers
    t = late + 0.1;
    double first = 0;
    for (int i = 0; i < 120; i++) { t += 0.01; first = c.add(t, 10000, rate); CHECK(first <= t - 0.01 + 1e-6, "after a loss old samples are taken for new"); }
    CHECK(std::fabs(first - (t - 0.01)) < 1e-6, "the clock does not recover from lost samples");
}

int main() {
    neighbours();
    dcSpike();
    settle();
    width();
    leaving();
    widths();
    order();
    arrival();
    printf(fails ? "scan steps: FAILED\n" : "scan steps: ok\n");
    return fails ? 1 : 0;
}
