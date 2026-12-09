// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Lock time of the one receiver of the onair-kaal app (AutoReceiver), measured in stream time (seconds of IQ fed at the rtl_tcp rate, in chunks of
// 16384 samples as KaalRtlInput does): from the moment a KAAL-M broadcast appears in the tuned box to the first audible audio the receiver delivers.
//   cold:    noise only, then the broadcast appears at the centre
//   retune:  station A plays, the tuner moves onto station B (the decoder is told with retuned())
//   nudge:   station A plays, the tuner moves 3 kHz (the carrier keeps going, only its place in the box changes)
// `test_kaalapp_locktime` runs the 2x24 and the 1x16 profile and fails when a cold start takes longer than kMaxColdSec.
// `test_kaalapp_locktime all` also runs the other scenarios; KAAL_LOCK_DEBUG=1 prints the steps of the sequence.
#include "auto_rx.h"
#include "dect2/kaalm/generator.h"
#include <chrono>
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

namespace {
constexpr double kRate = 250000;
constexpr size_t kChunk = 16384;
constexpr double kMaxColdSec = 3.5;   // the first frame arrives, then the audio of that first superframe

std::vector<float> tone(double hz, double sec) {
    std::vector<float> x((size_t)(sec * 48000) * 2);
    for (size_t i = 0; i < x.size() / 2; i++) {
        const double t = (double)i / 48000.0;
        const float v = (float)(0.3 * std::sin(2 * M_PI * hz * t) * (0.7 + 0.3 * std::sin(2 * M_PI * 1.3 * t)));
        x[2 * i] = v; x[2 * i + 1] = v * 0.9f;
    }
    return x;
}

// the 48 kHz broadcast at the rtl_tcp rate (linear interpolation: the receiver's own filter removes the images)
std::vector<cf32> broadcast(ProfileId id, double hz, const char* name, const char* call, double sec) {
    Generator g;
    g.setProfile(id);
    const int slots = g.profile().slots;
    for (int s = 0; s < slots; s++) {
        SlotInput in; in.pcm = tone(hz * (1 + s), sec); in.channels = 2; in.name = s ? std::string(name) + " 2" : name; in.callsign = call;
        g.setSlot(s, in);
    }
    StationMetadata md; md.stationName = name; md.callsign = call; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    const std::vector<cf32> bb = g.renderBaseband();
    const size_t n = (size_t)((double)bb.size() * kRate / 48000.0);
    std::vector<cf32> y(n);
    for (size_t i = 0; i < n; i++) {
        const double p = (double)i * 48000.0 / kRate;
        const size_t k = (size_t)p;
        const float u = (float)(p - (double)k);
        y[i] = bb[std::min(k, bb.size() - 1)] * (1 - u) + bb[std::min(k + 1, bb.size() - 1)] * u;
    }
    return y;
}

void rotate(std::vector<cf32>& x, size_t from, double hz) {
    for (size_t i = from; i < x.size(); i++) {
        const double ph = 2 * M_PI * hz * (double)(i - from) / kRate;
        x[i] *= cf32((float)std::cos(ph), (float)std::sin(ph));
    }
}

struct Run { double firstAudible = -1, afterEvent = -1, maxGap = 0, wallPerStream = 0; };

double goertzel(const int16_t* x, size_t n, double hz) {
    const double w = 2 * M_PI * hz / 48000.0, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0;
    for (size_t i = 0; i < n; i++) { const double s = x[i] / 32768.0 + c * s1 - s2; s2 = s1; s1 = s; }
    return (s1 * s1 + s2 * s2 - c * s1 * s2) / (double)n;
}

// Feed `iq` (the first `eventAt` seconds before the event); at the event call `onEvent`. The audio is judged where the receiver delivers it (the tap):
// afterEvent is the stream time from `from` to the first audible block that carries the NEW station's tone (`newHz`) and not the old one's (`oldHz`,
// 0 = none), so audio of the old station that is still arriving does not count. maxGap is the longest stretch without audible audio after `from`.
template <class F>
Run run(const std::vector<cf32>& iq, double eventAt, F onEvent, double from, double newHz, double oldHz) {
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(kRate);
    double now = 0, lastBlock = -1;
    Run r;
    rx.setAudioTap([&](const int16_t* x, size_t n) {
        float pk = 0;
        for (size_t i = 0; i < n; i++) pk = std::max(pk, std::fabs((float)x[i]) / 32768.f);
        if (pk <= 0.02f || now < from) return;
        const double gn = goertzel(x, n, newHz), go = oldHz > 0 ? goertzel(x, n, oldHz) : 0;
        if (gn <= 4 * go) return;
        if (lastBlock >= 0) r.maxGap = std::max(r.maxGap, now - lastBlock);
        lastBlock = now;
        if (r.afterEvent < 0) r.afterEvent = now - from;
    });
    bool fired = false;
    const auto w0 = std::chrono::steady_clock::now();
    for (size_t o = 0; o < iq.size(); o += kChunk) {
        const size_t n = std::min(kChunk, iq.size() - o);
        if (!fired && (double)o / kRate >= eventAt) { fired = true; onEvent(rx); }
        now = (double)(o + n) / kRate;
        rx.feed(iq.data() + o, n);
    }
    r.firstAudible = rx.firstAudibleSec();
    r.wallPerStream = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count() / ((double)iq.size() / kRate);
    return r;
}

std::vector<cf32> withNoise(std::vector<cf32> x, size_t activeFrom, unsigned seed) {
    double p = 0;
    for (size_t i = activeFrom; i < x.size(); i++) p += std::norm(x[i]);
    p /= (double)(x.size() - activeFrom);
    const double sigma2 = p * 250.0 / (48.0 * 100.0);   // 20 dB in the 48 kHz channel
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, (float)std::sqrt(sigma2 / 2));
    for (auto& v : x) v += cf32(nd(rng), nd(rng));
    return x;
}

void scenario(ProfileId id, const char* label, bool all) {
    const double sec = 18;
    const size_t pre = (size_t)(3.0 * kRate);
    // cold start: 3 s of nothing, then station A
    {
        std::vector<cf32> a = broadcast(id, 440, "Alpha FM", "ALPHA", sec);
        std::vector<cf32> iq(pre, cf32(0, 0));
        iq.insert(iq.end(), a.begin(), a.end());
        iq = withNoise(iq, pre, 11);
        const Run r = run(iq, 1e9, [](kaalapp::AutoReceiver&) {}, 3.0, 440, 0);
        printf("%-8s cold start:        first audible audio %.2f s after the signal appeared (cpu %.2f of real time)\n", label, r.afterEvent, r.wallPerStream);
        CHECK(r.afterEvent >= 0 && r.afterEvent <= kMaxColdSec, "%s cold start %.2f s (limit %.1f)", label, r.afterEvent, kMaxColdSec);
    }
    if (!all) return;
    // retune: A plays for 14.2 s (not a whole number of superframes), then B (another frame phase) is under the box
    {
        std::vector<cf32> a = broadcast(id, 440, "Alpha FM", "ALPHA", sec), b = broadcast(id, 660, "Beta FM", "BETA", sec);
        const size_t cut = (size_t)(14.2 * kRate);
        std::vector<cf32> iq(a.begin(), a.begin() + (long)cut);
        iq.insert(iq.end(), b.begin() + (long)(0.7 * kRate), b.end());
        iq = withNoise(iq, 0, 12);
        const Run r = run(iq, 14.2, [](kaalapp::AutoReceiver& rx) { rx.retuned(300e3); }, 14.2, 660, 440);
        printf("%-8s retune to other:   first audible audio of the new station %.2f s after the tuner moved\n", label, r.afterEvent);
    }
    // nudge: A plays, the tuner moves by 3 kHz at 14.2 s
    {
        std::vector<cf32> a = broadcast(id, 440, "Alpha FM", "ALPHA", sec);
        const size_t cut = (size_t)(14.2 * kRate);
        rotate(a, cut, -3000);
        a = withNoise(a, 0, 13);
        const Run r = run(a, 14.2, [](kaalapp::AutoReceiver& rx) { rx.retuned(3000); }, 14.2, 440, 0);
        printf("%-8s nudge 3 kHz:       longest audio gap after the tuner moved %.2f s\n", label, r.maxGap);
    }
}
}  // namespace

int main(int argc, char** argv) {
    const bool all = argc > 1 && std::strcmp(argv[1], "all") == 0;
    scenario(ProfileId::Layered2x24, "2x24", all);
    scenario(ProfileId::Narrow1x16, "1x16", all);
    if (g_fail) { printf("kaalapp_locktime: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_locktime: ok\n");
    return 0;
}
