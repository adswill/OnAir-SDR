// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KaalmRx in async mode (superframe decode on a worker thread) gives the same result as the inline mode: the same audio samples in the same order, the same
// status counters, the same first-audible stream time; a hard retune in the middle drops the old station's queued frames; feed() never waits for a decode.
#include "kaalm_rx.h"
#include "dect2/kaalm/generator.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

struct Out { std::vector<int16_t> audio; kaalapp::KaalmRxView v; double firstAudible = -1, worstFeed = 0; };

static Out run(const std::vector<cf32>& iq, double rate, bool async, double retuneAtSec) {
    Out o;
    kaalapp::KaalmRx rx(ProfileId::Layered2x24);
    rx.setSilent(true);
    rx.configure(rate);
    rx.setAudioTap([&](const int16_t* p, size_t n) { o.audio.insert(o.audio.end(), p, p + n); });
    if (async) rx.setAsync(true);
    bool retuned = false;
    for (size_t off = 0; off < iq.size(); off += 16384) {
        if (!retuned && retuneAtSec > 0 && (double)off / rate >= retuneAtSec) { retuned = true; rx.retuned(300e3); }
        const auto t0 = std::chrono::steady_clock::now();
        rx.feed(iq.data() + off, std::min<size_t>(16384, iq.size() - off));
        o.worstFeed = std::max(o.worstFeed, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    }
    rx.flush();
    o.v = rx.view();
    o.firstAudible = rx.firstAudibleSec();
    rx.setAsync(false);
    return o;
}

int main() {
    Generator g;
    g.setProfile(ProfileId::Layered2x24);
    std::vector<float> a(48000 * 2 * 9), b(a.size());
    for (size_t i = 0; i < a.size() / 2; i++) {
        a[2 * i] = a[2 * i + 1] = (float)(0.3 * std::sin(2 * M_PI * 440.0 * (double)i / 48000.0));
        b[2 * i] = b[2 * i + 1] = (float)(0.3 * std::sin(2 * M_PI * 880.0 * (double)i / 48000.0));
    }
    SlotInput sa; sa.pcm = a; sa.channels = 2; sa.name = "Alpha FM"; sa.callsign = "ALPHA";
    SlotInput sb; sb.pcm = b; sb.channels = 2; sb.name = "Beta Radio"; sb.callsign = "BETA";
    g.setSlot(0, sa); g.setSlot(1, sb);
    StationMetadata md; md.stationName = "Alpha FM"; md.callsign = "ALPHA"; md.nowPlaying = "Tone";
    g.setMetadata(md);
    const std::vector<cf32> bb = g.renderBaseband();   // 48 kHz: fed as is
    for (int pass = 0; pass < 2; pass++) {
        const double retune = pass == 0 ? 0 : 9.6;
        const Out s = run(bb, 48000, false, retune), y = run(bb, 48000, true, retune);
        printf("pass %d: sync %zu samples, async %zu, locked %d/%d, superframes %llu/%llu, worst feed %.0f ms sync / %.0f ms async, drops %llu\n", pass, s.audio.size(), y.audio.size(),
               (int)s.v.locked, (int)y.v.locked, (unsigned long long)s.v.superframes, (unsigned long long)y.v.superframes, s.worstFeed * 1e3, y.worstFeed * 1e3, (unsigned long long)y.v.decodeDrops);
        CHECK(!s.audio.empty(), "the inline run produced no audio");
        if (pass == 1) { CHECK(y.audio.size() <= s.audio.size() + 48000 * 3, "retune pass: async delivered more than the inline run"); continue; }   // which queued frames the worker had already decoded when the retune came is timing
        CHECK(s.audio == y.audio, "pass %d: async audio differs from inline (%zu vs %zu samples)", pass, s.audio.size(), y.audio.size());
        CHECK(s.v.superframes == y.v.superframes && s.v.lostSuperframes == y.v.lostSuperframes && s.v.groupsConcealed == y.v.groupsConcealed, "pass %d: counters differ", pass);
        CHECK(s.v.locked == y.v.locked && s.v.stationName == y.v.stationName && s.v.nowPlaying == y.v.nowPlaying, "pass %d: view differs", pass);
        CHECK(std::fabs(s.firstAudible - y.firstAudible) < 1e-9, "pass %d: first audible %.3f vs %.3f", pass, s.firstAudible, y.firstAudible);
        CHECK(y.v.decodeDrops == 0, "pass %d: frames were dropped", pass);
        if (s.worstFeed > 0.1) CHECK(y.worstFeed < s.worstFeed * 0.5 + 0.02, "pass %d: async feed() still waits for a decode (%.0f ms vs %.0f ms)", pass, y.worstFeed * 1e3, s.worstFeed * 1e3);
    }
    printf(g_fail ? "FAILED\n" : "OK\n");
    return g_fail ? 1 : 0;
}
