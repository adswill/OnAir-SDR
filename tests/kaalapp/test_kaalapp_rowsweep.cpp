// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Every row of the Transmit page's rate list (profileList, 72 .. 1 kbit/s x 1..8 stations x strong / weak) through the receive chain of the app: the signal is made
// at the profile rate (Generator) or through the real transmit path (KaalmTxController at a link rate of 96 / 192 kHz), taken to the 250 kHz tuner rate with a 30 ppm
// clock error, shifted by 1.2 kHz, mixed with noise at (the row's measured threshold + a margin) in the SNR the receiver reports, and quantised to 8 bits.
// Two receivers: "kx" = KaalmRx on the row's own profile (core + rate path, no detector), "auto" = the AutoReceiver exactly as the app wires it.
// Without arguments a small default set runs as the ctest check. Arguments (key=value): mode=kx|auto|both, n=1..8 (comma list), rate=72,32,... (kbit/s, comma list),
// var=s|w|both, margin=4 (dB over the reported-SNR threshold; the input SNR is 3.5 dB higher), sf=superframes, link=0|96000|192000 (0: no transmit path), table=1 prints the rows only.
#include "auto_rx.h"
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/generator.h"
#include "kaalm_rx.h"
#include "kaalm_testsig.h"
#include "kaalm_tx.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

using namespace kaalsig;
namespace {
struct Out {
    bool locked = false;
    double lockSec = -1;
    float snr = 0, level = 0;
    int slotsOk = 0, slots = 0, layersOk = 0, layers = 0;
    std::string quality, station, text, cands;
    bool detOwn = true;
};

Out runKx(ProfileId id, const std::vector<cf32>& q) {
    kaalapp::KaalmRx rx(id);
    rx.setSilent(true);
    rx.configure(kRtl);
    Out o;
    for (size_t k = 0; k < q.size(); k += 16384) {
        rx.feed(q.data() + k, std::min<size_t>(16384, q.size() - k));
        float s;
        if (o.lockSec < 0 && rx.lockInfo(s)) o.lockSec = (double)k / kRtl;
    }
    const kaalapp::KaalmRxView v = rx.view();
    o.locked = v.locked; o.snr = v.snrDb; o.level = v.level; o.quality = v.quality; o.station = v.stationName; o.text = v.profileText;
    o.slots = v.slots; o.layers = v.audioLayersTotal; o.layersOk = v.audioLayersOk;
    for (const auto& s : v.slotInfo) o.slotsOk += s.controlOk ? 1 : 0;
    return o;
}
Out runAuto(ProfileId id, const std::vector<cf32>& q) {
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(kRtl);
    Out o;
    for (size_t k = 0; k < q.size(); k += 16384) {
        rx.feed(q.data() + k, std::min<size_t>(16384, q.size() - k));
        if (o.lockSec < 0 && rx.view().kind == kaalapp::AutoKind::Music) o.lockSec = (double)k / kRtl;
    }
    const kaalapp::AutoView v = rx.view();
    o.locked = v.kind == kaalapp::AutoKind::Music; o.snr = v.snrDb; o.level = v.level; o.quality = v.quality; o.station = v.stationName; o.text = v.profileText;
    o.slots = (int)v.stations.size();
    for (const auto& s : v.stations) o.slotsOk += s.live ? 1 : 0;
    for (ProfileId c : rx.detectorCandidates()) { char b[16]; std::snprintf(b, sizeof b, "%d ", (int)c); o.cands += b; o.detOwn = false; if (c == id) { o.detOwn = true; } }
    if (rx.detectorCandidates().empty()) o.detOwn = false;
    return o;
}

std::set<int> parseList(const char* s) {
    std::set<int> r;
    for (const char* p = s; *p;) { r.insert(std::atoi(p)); while (*p && *p != ',') p++; if (*p == ',') p++; }
    return r;
}
}  // namespace

int main(int argc, char** argv) {
    std::string mode = "kx", var = "both";
    std::set<int> ns, rates;
    double margin = 4;
    int sf = 12, link = 0;
    double cfo = 1200;
    bool norm = true;
    bool tableOnly = false, deflt = argc <= 1;
    for (int i = 1; i < argc; i++) {
        const char* a = argv[i];
        if (!std::strncmp(a, "mode=", 5)) mode = a + 5;
        else if (!std::strncmp(a, "n=", 2)) ns = parseList(a + 2);
        else if (!std::strncmp(a, "rate=", 5)) rates = parseList(a + 5);
        else if (!std::strncmp(a, "var=", 4)) var = a + 4;
        else if (!std::strncmp(a, "margin=", 7)) margin = std::atof(a + 7);
        else if (!std::strncmp(a, "sf=", 3)) sf = std::atoi(a + 3);
        else if (!std::strncmp(a, "link=", 5)) link = std::atoi(a + 5);
        else if (!std::strncmp(a, "cfo=", 4)) cfo = std::atof(a + 4);
        else if (!std::strncmp(a, "norm=", 5)) norm = std::atoi(a + 5) != 0;
        else if (!std::strncmp(a, "table=", 6)) tableOnly = std::atoi(a + 6) != 0;
    }
    if (deflt) { mode = "both"; ns = {1, 3, 5}; rates = {16, 2}; var = "s"; }
    int rows = 0, lockedKx = 0, lockedAuto = 0, skipped = 0;
    for (int n = 1; n <= kMaxVariantStations; n++) {
        if (!ns.empty() && !ns.count(n)) continue;
        for (ProfileId id : profileList(n)) {
            const BroadcastProfile& p = profileById(id);
            if (!rates.empty() && !rates.count(p.netKbps)) continue;
            const bool strong = p.variant == SignalVariant::Strong;
            if ((var == "s" && !strong) || (var == "w" && strong)) continue;
            const double need = kaalapp::kaalmNeedDb(p);
            const double inSnr = need + margin + 3.5;
            rows++;
            if (!p.available || p.sampleRate > 192000) {
                printf("ROW id %3d  N=%d %2d kbit/s %-6s %6.2f kHz %6d Hz: UNAVAILABLE (%s)\n", (int)id, n, p.netKbps, strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate, p.unavailableReason);
                skipped++;
                if (p.available) CHECK(false, "row %d: available but beyond the 192 kHz class", (int)id);   // the cap worker's classes are handled by the span rule below
                else CHECK(false, "row %d is unavailable: %s", (int)id, p.unavailableReason);
                continue;
            }
            if (tableOnly) { printf("ROW id %3d  N=%d %2d kbit/s %-6s %6.2f kHz %6d Hz need %.0f dB\n", (int)id, n, p.netKbps, strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate, need); continue; }
            if (p.widthHz() > 0.9 * kRtl) { printf("ROW id %3d: wider than the 250 kHz rtl_tcp span: not receivable by the app\n", (int)id); skipped++; continue; }
            double rate = 0;
            std::string err;
            const std::vector<cf32> bb = cleanSignal(id, sf, link, rate, err);
            if (bb.empty()) { CHECK(false, "row %d: %s", (int)id, err.c_str()); continue; }
            const std::vector<cf32> q = toTuner(bb, rate, p, inSnr, cfo, 30, norm);
            for (int m = 0; m < 2; m++) {
                if ((m == 0 && mode == "auto") || (m == 1 && mode == "kx")) continue;
                const Out o = m == 0 ? runKx(id, q) : runAuto(id, q);
                const bool ok = o.locked && o.level > 0.001f && (o.slots == 0 || o.slotsOk >= std::min(p.slots, 8));
                printf("ROW id %3d  N=%d %2d kbit/s %-6s %6.2f kHz %6d Hz need %2.0f in %.1f dB link %d %s: %s lock %.1f s snr %.1f slots %d/%d level %.3f quality '%s' station '%s' %s%s\n",
                       (int)id, n, p.netKbps, strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate, need, inSnr, link, m == 0 ? "kx  " : "auto", ok ? "LOCK" : "FAIL",
                       o.lockSec, (double)o.snr, o.slotsOk, p.slots, (double)o.level, o.quality.c_str(), o.station.c_str(), m == 1 ? "cands " : "", o.cands.c_str());
                fflush(stdout);
                if (m == 0) lockedKx += ok; else lockedAuto += ok;
                if (deflt || mode != "both") CHECK(ok, "row %d (%s): no lock", (int)id, m == 0 ? "kx" : "auto");
            }
        }
    }
    printf("rows %d, kx locked %d, auto locked %d, skipped %d\n", rows, lockedKx, lockedAuto, skipped);
    if (g_fail && deflt) { printf("kaalapp_rowsweep: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_rowsweep: done\n");
    return deflt && g_fail ? 1 : 0;
}
