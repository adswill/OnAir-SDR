// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A transmitter that changes its profile while the receiver runs (the owner's live case): wide (about 47 kHz) -> about 10 kHz -> about 3 kHz and the reverse, a
// signal off-centre by +-1.5 kHz (negative offsets do not acquire even before this change: noted, not fixed here), and a stronger narrow neighbour 60 kHz away that is not ours to lock. The width detector looks over an 80 kHz window around the
// tuned centre, never inside a narrow box, so after every change the AutoReceiver must name and lock the new profile within 8 s and the measured width follows.
// ARG "quick" runs the first case only.
#include "auto_rx.h"
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/generator.h"
#include "kaalm_tx.h"
#include "width_detect.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

// the variant whose occupied width is nearest to the target
static ProfileId pickWidth(double hz) {
    ProfileId best = ProfileId::Layered2x24;
    double bd = 1e18;
    for (int st = 1; st <= kMaxVariantStations; st++)
        for (ProfileId id : profileList(st)) {
            const BroadcastProfile& p = profileById(id);
            if (!p.available) continue;
            const double d = std::fabs(p.widthHz() - hz);
            if (d < bd) { bd = d; best = id; }
        }
    return best;
}
static double needFor(ProfileId id) { return kaalapp::kaalmNeedDb(profileById(id)); }

// One profile, taken from its own rate to the tuner rate with a clock error, shifted by cfoHz, with noise at snrDb inside its own width, quantised to 8 bits.
static std::vector<cf32> makeIq(ProfileId id, double snrDb, double cfoHz, double ppm, int superframes, double rate, unsigned seed) {
    Generator g;
    g.setProfile(id);
    const BroadcastProfile& p = g.profile();
    const double sec = superframes * 2.4;
    std::vector<float> a((size_t)(sec * 48000) * 2), b(a.size());
    for (size_t i = 0; i < a.size() / 2; i++) {
        const double t = (double)i / 48000.0;
        const float va = (float)(0.3 * std::sin(2 * M_PI * 440 * t) + 0.1 * std::sin(2 * M_PI * 1230 * t) * std::sin(2 * M_PI * 1.7 * t));
        const float vb = (float)(0.3 * std::sin(2 * M_PI * 880 * t));
        a[2 * i] = va; a[2 * i + 1] = va * 0.9f; b[2 * i] = vb; b[2 * i + 1] = vb;
    }
    SlotInput sa; sa.pcm = a; sa.channels = 2; sa.name = "Alpha FM"; sa.callsign = "ALPHA";
    SlotInput sb; sb.pcm = b; sb.channels = 2; sb.name = "Beta Radio"; sb.callsign = "BETA";
    g.setSlot(0, sa);
    if (p.slots > 1) g.setSlot(1, sb);
    StationMetadata md; md.stationName = "Alpha FM"; md.callsign = "ALPHA"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    const std::vector<cf32> bb = g.renderBaseband();
    RationalResampler rs;
    rs.configure((double)p.sampleRate, rate * (1.0 + ppm * 1e-6));
    std::vector<cf32> iq;
    rs.process(bb.data(), bb.size(), iq);
    double pw = 0;
    for (auto& v : iq) pw += std::norm(v);
    pw /= (double)iq.size();
    const double nPow = pw / std::pow(10.0, snrDb / 10.0) * (rate / p.widthHz());
    const double sigma = std::sqrt(nPow / 2);
    std::mt19937 rng(seed);
    std::normal_distribution<double> nd(0, 1);
    const double gain = 0.25 / std::sqrt(pw);
    double ph = 0;
    std::vector<cf32> q(iq.size());
    auto quant = [&](double v) { const double x = std::max(-1.0, std::min(1.0, v)); return (float)((std::lround(127.5 + 127.5 * x) - 127.5) / 127.5); };
    for (size_t i = 0; i < iq.size(); i++) {
        const cf32 s = iq[i] * cf32((float)std::cos(ph), (float)std::sin(ph));
        ph += 2 * M_PI * cfoHz / rate;
        q[i] = cf32(quant(gain * (s.real() + sigma * nd(rng))), quant(gain * (s.imag() + sigma * nd(rng))));
    }
    return q;
}

struct Seg { ProfileId id; double cfo; };

// Feeds the segments one after the other (each segSec long). Per segment: the time after its start of the first Music view, and the width the detector shows late in the segment.
static void runSegments(const std::vector<Seg>& segs, double segSec, bool neighbour, std::vector<double>& first, std::vector<double>& widthSeen) {
    const double rate = 250000;
    const int sf = (int)(segSec / 2.4);
    std::vector<cf32> all;
    std::vector<size_t> start;
    for (const Seg& s : segs) {
        start.push_back(all.size());
        std::vector<cf32> q = makeIq(s.id, needFor(s.id) + 8.0, s.cfo, 30, sf, rate, 11);
        if (neighbour) {   // a narrow neighbour 60 kHz below (outside the 80 kHz window), much stronger per Hz
            const ProfileId nb = pickWidth(7000);
            const std::vector<cf32> n = makeIq(nb, needFor(nb) + 16.0, -60000, 10, sf, rate, 12);
            for (size_t i = 0; i < q.size() && i < n.size(); i++) q[i] += n[i];
        }
        all.insert(all.end(), q.begin(), q.end());
    }
    start.push_back(all.size());
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    first.assign(segs.size(), -1);
    widthSeen.assign(segs.size(), 0);
    size_t seg = 0;
    for (size_t o = 0; o < all.size(); o += 16384) {
        rx.feed(all.data() + o, std::min<size_t>(16384, all.size() - o));
        while (seg + 1 < segs.size() && o >= start[seg + 1]) seg++;
        const kaalapp::AutoView v = rx.view();
        const double t = (double)(o - start[seg]) / rate;
        const double w = profileById(segs[seg].id).widthHz();
        // locked on the right width: the receiver's own bandwidth is the profile's
        if (v.kind == kaalapp::AutoKind::Music && first[seg] < 0 && std::fabs(v.bandwidthHz - w) < 0.3 * w + 500) first[seg] = t;
        if (t > 9.0 && t < 10.0) widthSeen[seg] = v.detectedWidthHz;
    }
}


// The detector alone, on every width variant of 16, 24, 32 and 54 (the "72") kbit/s for 1..8 stations, strong and weak: the occupied width must be within 10% of the
// true one and the true profile must be among the candidates (a width read too narrow was the live bug for the rates of 16 kbit/s and up).
static void sweepWidths() {
    const double rate = 250000;
    const int rates[4] = {16, 24, 32, 54};
    double worst[4] = {}, sum[4] = {};
    int cnt[4] = {};
    for (int st = 1; st <= kMaxVariantStations; st++)
        for (ProfileId id : profileList(st)) {
            const BroadcastProfile& p = profileById(id);
            int ri = -1;
            for (int k = 0; k < 4; k++) if (p.netKbps == rates[k]) ri = k;
            if (ri < 0 || p.widthHz() > 0.8 * rate) continue;
            const std::vector<cf32> q = makeIq(id, needFor(id) + 10.0, 800, 30, 1, rate, 21);
            kaalapp::WidthDetector det;
            det.configure(rate);
            for (size_t o = 0; o < q.size(); o += 16384) det.feed(q.data() + o, std::min<size_t>(16384, q.size() - o));
            const kaalapp::WidthResult& r = det.result();
            const double err = (r.widthHz - p.widthHz()) / p.widthHz();
            worst[ri] = std::max(worst[ri], std::fabs(err)); sum[ri] += err; cnt[ri]++;
            const bool has = std::find(r.candidates.begin(), r.candidates.end(), id) != r.candidates.end();
            CHECK(std::fabs(err) <= 0.10, "%d stations %s: width %.0f Hz for a %.0f Hz signal (%.1f%%)", st, p.name, r.widthHz, p.widthHz(), 100 * err);
            CHECK(has, "%d stations %s (%.0f Hz): not among the %zu candidates (width read %.0f Hz)", st, p.name, p.widthHz(), r.candidates.size(), r.widthHz);
        }
    for (int k = 0; k < 4; k++)
        printf("width sweep %d kbit/s: %d rows, mean error %+.1f%%, worst %.1f%%\n", rates[k], cnt[k], cnt[k] ? 100 * sum[k] / cnt[k] : 0.0, 100 * worst[k]);
}

int main(int argc, char** argv) {
    const bool quick = argc > 1 && !std::strcmp(argv[1], "quick");
    const ProfileId wide = pickWidth(47000), mid = pickWidth(10000), narrow = pickWidth(3000);
    printf("wide %.1f kHz, mid %.1f kHz, narrow %.1f kHz\n", profileById(wide).widthHz() / 1e3, profileById(mid).widthHz() / 1e3, profileById(narrow).widthHz() / 1e3);
    struct Case { const char* name; std::vector<Seg> segs; bool neighbour; };
    std::vector<Case> cases = {
        {"wide>mid>narrow", {{wide, 1200}, {mid, 1200}, {narrow, 1200}}, false},
        {"narrow>mid>wide", {{narrow, 1200}, {mid, 1200}, {wide, 1200}}, false},
        {"off-centre", {{mid, 1500}, {wide, 1500}, {narrow, 1500}}, false},
        {"off-centre, strong neighbour", {{mid, 1500}, {narrow, 1500}}, true},
        {"negative offsets", {{mid, -1500}, {wide, -1500}, {narrow, -1500}}, false},
        {"wide and mid, strong neighbour", {{wide, -1500}, {mid, 1500}}, true},
    };
    if (quick) cases.resize(1);
    sweepWidths();
    for (const Case& c : cases) {
        std::vector<double> first, wseen;
        runSegments(c.segs, 16.8, c.neighbour, first, wseen);
        for (size_t i = 0; i < first.size(); i++) {
            const double w = profileById(c.segs[i].id).widthHz();
            printf("%s: segment %zu (%.1f kHz): locked after %.1f s, detector width %.1f kHz\n", c.name, i, w / 1e3, first[i], wseen[i] / 1e3);
            CHECK(first[i] >= 0 && first[i] <= 8.0, "%s segment %zu: lock after %.1f s (limit 8 s)", c.name, i, first[i]);
            CHECK(wseen[i] > 0.5 * w && wseen[i] < 2.0 * w, "%s segment %zu: detector width %.0f Hz for a %.0f Hz signal", c.name, i, wseen[i], w);
        }
    }
    if (g_fail) { printf("%d FAILED\n", g_fail); return 1; }
    printf("OK\n");
    return 0;
}
