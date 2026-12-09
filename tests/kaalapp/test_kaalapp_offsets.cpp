// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The carrier offset of a real tuner runs both ways (a crystal error of +-30 ppm at VHF is +-4 kHz, and the transmitter's own drift adds to it): every row must lock at
// offsets of either sign, with a clock error of either sign, through the AutoReceiver and through KaalmRx on the row's own profile. The signal is made with the
// Generator, taken to the 250 kHz tuner rate (ppm clock error), shifted by the offset, mixed with noise 4 dB over the row's threshold and quantised to 8 bits
// (kaalm_testsig.h, as test_kaalapp_rowsweep). Without arguments a compact set runs as the ctest check; arguments (key=value) run the full table:
//   rows=1x1,4x1,8x2,16x2,16x5,24x3,32x4  (rate kbit/s x stations, strong), weak=16x3,32x3 (weak variants), wide=72x1,
//   from=-4000 to=4000 step=500 (Hz), ppm=30 (comma list, e.g. 30,-30), mode=kx|auto|both, sf=12, margin=4, neighbour=<offset Hz>:<dB stronger> (a second signal, the narrow row).
#include "auto_rx.h"
#include "dect2/dsp/resampler.h"
#include "kaalm_rx.h"
#include "kaalm_testsig.h"
#include "kaalm_tx.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
using namespace kaalsig;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

namespace {
struct RowSpec { int kbps, n; bool strong; };

bool findRow(const RowSpec& r, ProfileId& id) {
    for (ProfileId c : profileList(r.n)) {
        const BroadcastProfile& p = profileById(c);
        if (p.netKbps == r.kbps && (p.variant == SignalVariant::Strong) == r.strong && p.available) { id = c; return true; }
    }
    return false;
}

bool lockKx(ProfileId id, const std::vector<cf32>& q) {
    kaalapp::KaalmRx rx(id);
    rx.setSilent(true);
    rx.configure(kRtl);
    for (size_t k = 0; k < q.size(); k += 16384) {
        rx.feed(q.data() + k, std::min<size_t>(16384, q.size() - k));
        float s;
        if (rx.lockInfo(s)) return true;
    }
    return false;
}
bool lockAuto(const std::vector<cf32>& q) {
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(kRtl);
    for (size_t k = 0; k < q.size(); k += 16384) {
        rx.feed(q.data() + k, std::min<size_t>(16384, q.size() - k));
        if (rx.view().kind == kaalapp::AutoKind::Music) return true;
    }
    return false;
}

std::vector<RowSpec> parseRows(const char* s, bool strong) {
    std::vector<RowSpec> r;
    for (const char* p = s; *p;) {
        RowSpec x{std::atoi(p), 1, strong};
        while (*p && *p != 'x' && *p != ',') p++;
        if (*p == 'x') { p++; x.n = std::atoi(p); }
        while (*p && *p != ',') p++;
        if (*p == ',') p++;
        r.push_back(x);
    }
    return r;
}
std::vector<double> parseNums(const char* s) {
    std::vector<double> r;
    for (const char* p = s; *p;) { r.push_back(std::atof(p)); while (*p && *p != ',') p++; if (*p == ',') p++; }
    return r;
}

// A second KAAL-like signal (the 8x1 row) nbOff Hz from the tuned centre, nbDb stronger than the wanted input in total power, clean (its noise floor is its own
// band's); then the sum goes through the tuner's 8-bit converter again with its gain set so the strong signal fills the range, as a real tuner's gain control does.
void addNeighbour(std::vector<cf32>& q, int sf, double nbOff, double nbDb) {
    ProfileId nid;
    if (!findRow({8, 1, true}, nid)) return;
    double nrate = 0;
    std::string e2;
    const std::vector<cf32> nb = cleanSignal(nid, sf, 0, nrate, e2);
    RationalResampler rs;
    rs.configure(nrate, kRtl * (1.0 - 10e-6));
    std::vector<cf32> n2;
    rs.process(nb.data(), nb.size(), n2);
    double pq = 0, pn = 0;
    const size_t m = std::min(q.size(), n2.size());
    for (size_t i = 0; i < m; i++) { pq += std::norm(q[i]); pn += std::norm(n2[i]); }
    const double g = std::sqrt(pq / (pn + 1e-20) * std::pow(10.0, nbDb / 10.0));
    double ph = 0, mx = 0;
    for (size_t i = 0; i < m; i++) {
        q[i] += n2[i] * cf32((float)(g * std::cos(ph)), (float)(g * std::sin(ph)));
        ph += 2 * M_PI * nbOff / kRtl;
        mx = std::max(mx, (double)std::max(std::fabs(q[i].real()), std::fabs(q[i].imag())));
    }
    q.resize(m);
    const double gain = mx > 0 ? 0.9 / mx : 1.0;
    auto quant = [&](double v) { const double x = std::max(-1.0, std::min(1.0, v)); return (float)((std::lround(127.5 + 127.5 * x) - 127.5) / 127.5); };
    for (auto& v : q) v = cf32(quant(gain * v.real()), quant(gain * v.imag()));
}
}  // namespace

int main(int argc, char** argv) {
    std::vector<RowSpec> rows;
    std::string mode = "kx";
    std::vector<double> ppms = {30};
    double from = -3000, to = 3000, step = 1500, margin = 4, nbOff = 0, nbDb = -1000;
    int sf = 12;
    const bool deflt = argc <= 1;
    if (deflt) { mode = "both"; rows = parseRows("1x1,8x2,16x2,24x3,32x4", true); const auto w = parseRows("16x3", false); rows.insert(rows.end(), w.begin(), w.end()); }
    for (int i = 1; i < argc; i++) {
        const char* a = argv[i];
        if (!std::strncmp(a, "rows=", 5)) { const auto v = parseRows(a + 5, true); rows.insert(rows.end(), v.begin(), v.end()); }
        else if (!std::strncmp(a, "weak=", 5)) { const auto v = parseRows(a + 5, false); rows.insert(rows.end(), v.begin(), v.end()); }
        else if (!std::strncmp(a, "wide=", 5)) { const auto v = parseRows(a + 5, true); rows.insert(rows.end(), v.begin(), v.end()); }
        else if (!std::strncmp(a, "from=", 5)) from = std::atof(a + 5);
        else if (!std::strncmp(a, "to=", 3)) to = std::atof(a + 3);
        else if (!std::strncmp(a, "step=", 5)) step = std::atof(a + 5);
        else if (!std::strncmp(a, "ppm=", 4)) ppms = parseNums(a + 4);
        else if (!std::strncmp(a, "mode=", 5)) mode = a + 5;
        else if (!std::strncmp(a, "sf=", 3)) sf = std::atoi(a + 3);
        else if (!std::strncmp(a, "margin=", 7)) margin = std::atof(a + 7);
        else if (!std::strncmp(a, "neighbour=", 10)) { nbOff = std::atof(a + 10); const char* c = std::strchr(a + 10, ':'); nbDb = c ? std::atof(c + 1) : 0; }
    }
    // the ctest run has a second pass: a strong narrow neighbour 20 kHz away (10 dB stronger in total power) must not stop the narrower rows locking
    for (int pass = 0; pass < (deflt ? 3 : 1); pass++) {
    if (pass == 1) { mode = "kx"; from = -1500; to = 1500; step = 3000; nbOff = -20000; nbDb = 10; rows = parseRows("1x1,8x2,16x2", true); printf("with a neighbour 20 kHz below, 10 dB stronger:\n"); }
    // the width detector sees both signals inside its 80 kHz window: the AutoReceiver must still name and lock the wanted one
    if (pass == 2) { mode = "auto"; from = -1500; to = 1500; step = 3000; nbOff = -25000; nbDb = 10; rows = parseRows("1x1,8x2,16x2", true); printf("AutoReceiver with a neighbour 25 kHz below, 10 dB stronger:\n"); }
    for (const RowSpec& r : rows) {
        ProfileId id;
        if (!findRow(r, id)) { printf("row %dx%d %s: not in the table\n", r.kbps, r.n, r.strong ? "strong" : "weak"); CHECK(false, "row %dx%d missing", r.kbps, r.n); continue; }
        const BroadcastProfile& p = profileById(id);
        const double need = kaalapp::kaalmNeedDb(p);
        double rate = 0;
        std::string err;
        const std::vector<cf32> bb = cleanSignal(id, sf, 0, rate, err);
        if (bb.empty()) { CHECK(false, "row %d: %s", (int)id, err.c_str()); continue; }
        for (double ppm : ppms) {
            printf("%2dx%d %-6s %6.2f kHz ppm %+3.0f |", r.kbps, r.n, r.strong ? "strong" : "weak", p.widthHz() / 1e3, ppm);
            for (double cfo = from; cfo <= to + 1e-6; cfo += step) {
                std::vector<cf32> q = toTuner(bb, rate, p, need + margin + 3.5, cfo, ppm, true);
                if (nbDb > -999) addNeighbour(q, sf, nbOff, nbDb);
                const bool okKx = mode == "auto" ? true : lockKx(id, q);
                const bool okAuto = mode == "kx" ? true : lockAuto(q);
                printf(" %+.1f:%s%s", cfo / 1e3, mode == "auto" ? "" : okKx ? "K" : "-", mode == "kx" ? "" : okAuto ? "A" : "-");
                fflush(stdout);
                if (deflt) {
                    CHECK(okKx, "%dx%d %s: KaalmRx does not lock at %+.0f Hz (%+.0f ppm)", r.kbps, r.n, r.strong ? "strong" : "weak", cfo, ppm);
                    CHECK(okAuto, "%dx%d %s: AutoReceiver does not lock at %+.0f Hz (%+.0f ppm)", r.kbps, r.n, r.strong ? "strong" : "weak", cfo, ppm);
                }
            }
            printf("\n");
        }
    }
    }
    if (g_fail) { printf("kaalapp_offsets: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_offsets: done\n");
    return 0;
}
