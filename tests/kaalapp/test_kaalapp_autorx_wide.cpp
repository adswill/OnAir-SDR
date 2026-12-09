// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The width variants through the AutoReceiver (the decoder of the Receive tab): a strong-signal and a weak-signal 72 kbit/s variant (96 kHz OFDM rate) are
// generated at their own rate, taken to the 250 kHz tuner rate with a 30 ppm clock error, shifted by 1.2 kHz, mixed with noise at threshold + 6.5 dB input SNR (the receiver reports about 3.5 dB less: threshold + 3 dB) and
// quantised to 8 bits. The detector must name the profile, the AutoReceiver must lock on it with audio, and never run the whole variant list.
// The detector's width/class matching is checked without a signal. ARG: "explore" prints the detector and lock state over SNR for the two variants.
#include "auto_rx.h"
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/generator.h"
#include "kaalm_tx.h"
#include "width_detect.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

struct Result {
    bool locked = false, music = false;
    float snr = 0, level = 0;
    std::string quality, station, profile;
    int variants = 0;
    std::vector<ProfileId> cand;
    bool candHasOwn = false;
};

static std::vector<cf32> makeIq(ProfileId id, double snrDb, double cfoHz, double ppm, int superframes, double rate) {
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
    const std::vector<cf32> bb = g.renderBaseband();   // at the profile's own rate
    RationalResampler rs;
    rs.configure((double)p.sampleRate, rate * (1.0 + ppm * 1e-6));   // a tuner clock error stretches the signal
    std::vector<cf32> iq;
    rs.process(bb.data(), bb.size(), iq);
    double pw = 0;
    for (auto& v : iq) pw += std::norm(v);
    pw /= (double)iq.size();
    // noise power over the whole tuner span so that it is snrDb inside the signal's own width
    const double nPow = pw / std::pow(10.0, snrDb / 10.0) * (rate / p.widthHz());
    const double sigma = std::sqrt(nPow / 2);
    std::mt19937 rng(11);
    std::normal_distribution<double> nd(0, 1);
    const double gain = 0.25 / std::sqrt(pw);   // the signal's rms uses a quarter of the 8-bit range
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

static Result run(ProfileId id, double snrDb) {
    const double rate = 250000;
    const std::vector<cf32> q = makeIq(id, snrDb, 1200, 30, 20, rate);
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    for (size_t o = 0; o < q.size(); o += 16384) rx.feed(q.data() + o, std::min<size_t>(16384, q.size() - o));
    const kaalapp::AutoView v = rx.view();
    Result r;
    r.music = v.kind == kaalapp::AutoKind::Music; r.locked = r.music; r.snr = v.snrDb; r.quality = v.quality; r.station = v.stationName; r.profile = v.profileText; r.level = v.level;
    r.variants = rx.variantReceivers();
    r.cand = rx.detectorCandidates();
    for (ProfileId c : r.cand) r.candHasOwn = r.candHasOwn || c == id;
    return r;
}

static double needFor(ProfileId id) { return kaalapp::kaalmNeedDb(profileById(id)); }

int main(int argc, char** argv) {
    const bool explore = argc > 1 && !std::strcmp(argv[1], "explore");
    const ProfileId strong = widthProfileId(1, 0, SignalVariant::Strong), weak = widthProfileId(1, 1, SignalVariant::Weak);   // 72 kbit/s strong, 32 kbit/s weak (72 weak is wider than the table makes)
    const BroadcastProfile &ps = profileById(strong), &pw = profileById(weak);
    printf("72 strong: %.2f kHz wide, %d Hz rate, need %.0f dB;  72 weak: %.2f kHz wide, %d Hz rate, need %.0f dB\n", ps.widthHz() / 1e3, ps.sampleRate, needFor(strong), pw.widthHz() / 1e3, pw.sampleRate, needFor(weak));
    CHECK(ps.available && pw.available, "the two variants must be makeable");

    // the pure matching: width and class
    {
        const bool all[3] = {true, true, true}, only48[3] = {true, false, false}, none[3] = {false, false, false};
        const auto m = kaalapp::WidthDetector::match(ps.widthHz(), all);
        CHECK(!m.empty() && m.front() == strong, "match by the exact width finds the strong variant first");
        CHECK(kaalapp::WidthDetector::match(ps.widthHz(), none).empty(), "no class found, no candidate");
        for (ProfileId c : kaalapp::WidthDetector::match(ps.widthHz(), only48)) CHECK(profileById(c).sampleRate == 48000, "class filter");
        CHECK(kaalapp::WidthDetector::match(0, all).empty(), "no width, no candidate");
        CHECK(kaalapp::WidthDetector::match(300000, all).empty(), "an absurd width matches nothing");
    }
    // noise only: no candidate, no variant receiver
    {
        std::mt19937 rng(5);
        std::normal_distribution<float> nd(0, 0.2f);
        std::vector<cf32> n(250000 * 3);
        for (auto& v : n) v = cf32(nd(rng), nd(rng));
        kaalapp::AutoReceiver rx;
        rx.setSilent(true);
        rx.configure(250000);
        for (size_t o = 0; o < n.size(); o += 16384) rx.feed(n.data() + o, std::min<size_t>(16384, n.size() - o));
        CHECK(rx.variantReceivers() == 0 && rx.detectorCandidates().empty(), "noise: %d variant receivers, %zu candidates", rx.variantReceivers(), rx.detectorCandidates().size());
        CHECK(rx.view().kind == kaalapp::AutoKind::Searching, "noise: still searching");
    }
    for (ProfileId id : {strong, weak}) {
        const char* n = id == strong ? "72 strong" : "32 weak";
        if (explore) {
            for (double d : {6.5, 5.5, 4.5, 3.5}) {
                const Result r = run(id, needFor(id) + d);
                printf("%s at need%+.1f dB: locked %d snr %.1f cand %zu own %d variants %d level %.3f quality '%s'\n", n, d, (int)r.locked, (double)r.snr, r.cand.size(), (int)r.candHasOwn, r.variants, (double)r.level, r.quality.c_str());
                fflush(stdout);
            }
            continue;
        }
        const double snr = needFor(id) + 3.5 + 3;   // the thresholds are receiver-reported SNR, about 3.5 dB below the input SNR
        const Result r = run(id, snr);
        printf("%s at %.0f dB (cfo 1200 Hz, 30 ppm, 8 bit): locked %d, snr %.1f, quality '%s', station '%s', level %.3f, variant receivers %d, candidates %zu, profile '%s'\n",
               n, snr, (int)r.locked, (double)r.snr, r.quality.c_str(), r.station.c_str(), (double)r.level, r.variants, r.cand.size(), r.profile.c_str());
        CHECK(r.candHasOwn, "%s: the detector did not name the profile", n);
        CHECK(r.locked, "%s: no lock at %.0f dB", n, snr);
        CHECK(r.station == "Alpha FM", "%s: station '%s'", n, r.station.c_str());
        CHECK(r.quality != "No audio" && r.quality.find("Needs about") == std::string::npos && r.level > 0.001f, "%s: no audio (quality '%s', level %.4f)", n, r.quality.c_str(), (double)r.level);
        CHECK(r.variants >= 1 && r.variants <= 5, "%s: %d variant receivers running (the whole list must not run)", n, r.variants);
        CHECK(r.profile.find(std::to_string(profileById(id).sampleRate / 1000) + " kHz rate") != std::string::npos && r.profile.find("kHz wide") != std::string::npos, "%s: profile text '%s'", n, r.profile.c_str());
    }
    // the Transmit page's many-station rows (16 kbit/s, strong signal, 2 / 3 / 4 stations) at their measured threshold + 6.5 dB input SNR
    if (!explore) for (int n = 2; n <= 4; n++) {
        const ProfileId id = widthProfileId(n, 3, SignalVariant::Strong);   // 16 kbit/s
        const double snr = needFor(id) + 3.5 + 3;
        const Result r = run(id, snr);
        printf("16 kbit/s x %d strong at %.1f dB (cfo 1200 Hz, 30 ppm, 8 bit): locked %d, snr %.1f, quality '%s', station '%s', level %.3f, variant receivers %d, candidates %zu, profile '%s'\n",
               n, snr, (int)r.locked, (double)r.snr, r.quality.c_str(), r.station.c_str(), (double)r.level, r.variants, r.cand.size(), r.profile.c_str());
        CHECK(r.candHasOwn, "16 x %d: the detector did not name the profile", n);
        CHECK(r.locked, "16 x %d: no lock at %.1f dB", n, snr);
        CHECK(r.station == "Alpha FM", "16 x %d: station '%s'", n, r.station.c_str());
        CHECK(r.quality != "No audio" && r.quality.find("Needs about") == std::string::npos && r.level > 0.001f, "16 x %d: no audio (quality '%s', level %.4f)", n, r.quality.c_str(), (double)r.level);
    }
    if (g_fail) { printf("kaalapp_autorx_wide: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_autorx_wide: ok\n");
    return 0;
}
