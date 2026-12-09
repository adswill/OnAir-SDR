// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Developer tool: how heavy is the receive path of the onair-kaal app while it decodes, and does it get in the way of the window?
//   kaal_perf_bench PROFILE_ID [SECONDS=20] [RATE_HZ=250000]
// A synthetic broadcast of the profile (kaalm ProfileId number: 0 = 2x24, 2 = 1x72 ...) is fed to the one receiver (AutoReceiver) in rtl_tcp sized
// blocks, paced at real time. A second thread plays the window: it asks for the view at 60 Hz as the panel does. Printed: the share of one core the
// feeding thread used (CPU seconds per stream second), the slowest feed() call, and how long the window's view() call waited (mean, 99th percentile, max).
#include "auto_rx.h"
#include "dect2/kaalm/generator.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
using Clock = std::chrono::steady_clock;

static double threadCpu() {
    timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}
static double procCpu() {
    timespec ts;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

int main(int argc, char** argv) {
    const ProfileId id = (ProfileId)(argc > 1 ? atoi(argv[1]) : 0);
    const double secs = argc > 2 ? atof(argv[2]) : 20;
    const double rate = argc > 3 ? atof(argv[3]) : 250000;
    const size_t chunk = 16384;

    Generator g;
    g.setProfile(id);
    for (int s = 0; s < g.profile().slots; s++) {
        SlotInput in;
        in.pcm.resize((size_t)(12 * 48000) * 2);
        for (size_t i = 0; i < in.pcm.size() / 2; i++) in.pcm[2 * i] = in.pcm[2 * i + 1] = (float)(0.3 * std::sin(2 * M_PI * (440.0 + 220 * s) * (double)i / 48000.0));
        in.channels = 2; in.name = "Bench"; in.callsign = "BENCH";
        g.setSlot(s, in);
    }
    StationMetadata md; md.stationName = "Bench"; md.callsign = "BENCH"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    const std::vector<cf32> bb = g.renderBaseband();
    const size_t n = (size_t)((double)bb.size() * rate / 48000.0);
    std::vector<cf32> iq(n);
    for (size_t i = 0; i < n; i++) {
        const double p = (double)i * 48000.0 / rate;
        const size_t k = (size_t)p;
        const float u = (float)(p - (double)k);
        iq[i] = bb[std::min(k, bb.size() - 1)] * (1 - u) + bb[std::min(k + 1, bb.size() - 1)] * u;
    }

    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    if (std::getenv("KAAL_ASYNC")) rx.setAsync(true);   // KAAL_ASYNC=1: the superframe decode runs on worker threads (as in the app)
    std::atomic<bool> run{true};
    std::vector<double> waits;
    std::thread ui([&] {
        while (run) {
            const auto t0 = Clock::now();
            const kaalapp::AutoView v = rx.view();
            (void)v;
            waits.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t0).count());
            std::this_thread::sleep_for(std::chrono::milliseconds(16));
        }
    });
    double maxFeed = 0, sumFeed = 0, maxFeedAt = 0, maxSteady = 0, maxSteadyAt = 0;   // steady: after the first 12 s (locked)
    long calls = 0;
    const double cpu0 = threadCpu(), pcpu0 = procCpu();
    const auto w0 = Clock::now();
    double streamSec = 0;
    size_t o = 0;
    while (streamSec < secs) {
        const size_t m = std::min(chunk, iq.size() - o);
        const auto t0 = Clock::now();
        rx.feed(iq.data() + o, m);
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
        if (ms > maxFeed) { maxFeed = ms; maxFeedAt = streamSec; }
        if (streamSec > 12 && ms > maxSteady) { maxSteady = ms; maxSteadyAt = streamSec; }
        sumFeed += ms; calls++;
        o = (o + m) % iq.size();
        streamSec += (double)m / rate;
        const double ahead = streamSec - std::chrono::duration<double>(Clock::now() - w0).count();   // real-time pacing
        if (ahead > 0) std::this_thread::sleep_for(std::chrono::duration<double>(ahead));
    }
    const double wall = std::chrono::duration<double>(Clock::now() - w0).count();
    const double cpu = threadCpu() - cpu0, pcpu = procCpu() - pcpu0;
    run = false;
    ui.join();
    std::sort(waits.begin(), waits.end());
    double mean = 0;
    for (double w : waits) mean += w;
    mean /= (double)std::max<size_t>(1, waits.size());
    const kaalapp::AutoView v = rx.view();
    printf("profile %d rate %.0f: stream %.1f s wall %.1f s | feed thread %.1f %% of a core, process %.1f %% | feed mean %.1f ms max %.1f ms at %.1f s, after 12 s max %.1f ms at %.1f s (%ld calls) | view() wait mean %.3f p99 %.3f max %.3f ms | locked: %s, snr %.1f\n",
           (int)id, rate, streamSec, wall, 100 * cpu / wall, 100 * pcpu / wall, sumFeed / (double)calls, maxFeed, maxFeedAt, maxSteady, maxSteadyAt, calls, mean,
           waits.empty() ? 0.0 : waits[(size_t)((double)waits.size() * 0.99)], waits.empty() ? 0.0 : waits.back(),
           v.kind == kaalapp::AutoKind::Music ? "music" : v.kind == kaalapp::AutoKind::VoiceData ? "voice" : "no", (double)v.snrDb);
    return 0;
}
