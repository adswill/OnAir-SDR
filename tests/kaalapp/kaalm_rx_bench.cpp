// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Developer tool: lock latency, decode cost and real-time factor of the app's receive chain (AutoReceiver, async as the app runs it) for rows of the rate list.
//   kaalm_rx_bench ROW [ROW...] [skip=1.0] [sf=14] [margin=6] [paced=1] [stages=1]
// ROW is KBPSxSTATIONS with s (strong, default) or w (weak): 16x5, 16x8w, 32x4, 24x3, 72x1; "legacy" is the old 2 x 24 profile.
// paced=1 feeds the 250 kHz IQ at real time in 16384-sample blocks like the rtl_tcp input and reports the WALL time from the first IQ to each step (detector
// verdict, first receiver lock, first audio) and the CPU seconds the process used per stream second. paced=0 feeds as fast as the chain takes it: real-time factor
// = stream seconds per CPU second. stages=1 prints the per-stage CPU (rxprof.h).
#include "auto_rx.h"
#include "dect2/kaalm/rxprof.h"
#include "kaalm_testsig.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
using namespace kaalsig;
using Clock = std::chrono::steady_clock;

static double procCpu() {
    timespec ts;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

static bool parseRow(const std::string& s, ProfileId& id) {
    if (s == "legacy") { id = ProfileId::Layered2x24; return true; }
    int kb = 0, n = 0;
    char v = 's';
    if (std::sscanf(s.c_str(), "%dx%d%c", &kb, &n, &v) < 2) return false;
    for (ProfileId c : profileList(n)) {
        const BroadcastProfile& p = profileById(c);
        if (p.netKbps == kb && (p.variant == SignalVariant::Weak) == (v == 'w')) { id = c; return true; }
    }
    return false;
}

int main(int argc, char** argv) {
    std::vector<std::string> rows;
    double skip = 1.0, margin = 6;
    int sf = 14;
    bool paced = true, stages = false, async = true;
    for (int i = 1; i < argc; i++) {
        const char* a = argv[i];
        if (!std::strncmp(a, "skip=", 5)) skip = std::atof(a + 5);
        else if (!std::strncmp(a, "sf=", 3)) sf = std::atoi(a + 3);
        else if (!std::strncmp(a, "margin=", 7)) margin = std::atof(a + 7);
        else if (!std::strncmp(a, "paced=", 6)) paced = std::atoi(a + 6) != 0;
        else if (!std::strncmp(a, "stages=", 7)) stages = std::atoi(a + 7) != 0;
        else if (!std::strncmp(a, "async=", 6)) async = std::atoi(a + 6) != 0;
        else rows.push_back(a);
    }
    if (rows.empty()) rows = {"16x5", "32x4"};
    if (stages) rxprof::enable(true);
    for (const std::string& row : rows) {
        ProfileId id;
        if (!parseRow(row, id)) { std::printf("%s: no such row\n", row.c_str()); continue; }
        const BroadcastProfile& p = profileById(id);
        if (!p.available) { std::printf("%s: row not available (%s)\n", row.c_str(), p.unavailableReason); continue; }
        double rate = 0;
        std::string err;
        const std::vector<cf32> bb = cleanSignal(id, sf, 0, rate, err);
        if (bb.empty()) { std::printf("%s: %s\n", row.c_str(), err.c_str()); continue; }
        const double need = kaalapp::kaalmNeedDb(p);
        std::vector<cf32> q = toTuner(bb, rate, p, need + margin + 3.5, 1200, 30, true);
        q.erase(q.begin(), q.begin() + (long)(skip * kRtl));   // the receiver is switched on somewhere inside a superframe
        const double streamSec = (double)q.size() / kRtl;

        kaalapp::AutoReceiver rx;
        rx.setSilent(true);
        rx.configure(kRtl);
        std::atomic<double> firstAudioWall{-1};
        std::atomic<uint64_t> audioSamples{0};
        std::atomic<double> lastAudioWall{0};
        const auto t0 = Clock::now();
        auto wall = [&] { return std::chrono::duration<double>(Clock::now() - t0).count(); };
        rx.setAudioTap([&](const int16_t*, size_t n) {
            if (firstAudioWall.load() < 0) firstAudioWall = wall();
            audioSamples += n;
            lastAudioWall = wall();
        });
        if (async) rx.setAsync(true);
        rxprof::reset();
        double detWall = -1, pickWall = -1, feedMax = 0, feedMaxAt = 0;
        std::vector<double> feeds;
        const double cpu0 = procCpu();
        const size_t chunk = 16384;
        size_t k = 0;
        while (k < q.size()) {
            const size_t n = std::min(chunk, q.size() - k);
            const double f0 = wall();
            rx.feed(q.data() + k, n);
            const double fd = wall() - f0;
            if (fd > feedMax) { feedMax = fd; feedMaxAt = f0; }
            feeds.push_back(fd);
            k += n;
            if (detWall < 0 && !rx.detectorCandidates().empty()) detWall = wall();
            if (pickWall < 0 && rx.view().kind == kaalapp::AutoKind::Music) pickWall = wall();
            if (paced) std::this_thread::sleep_until(t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>((double)k / kRtl)));
        }
        const double fedWall = wall();
        if (async) rx.flush();
        const double doneWall = wall();
        const double cpu = procCpu() - cpu0;
        const double audioSec = (double)audioSamples.load() / 48000.0;
        std::printf("ROW %-7s %2d kbit/s x%d %-6s %6.2f kHz %3d kHz rate | stream %.1f s: first IQ 0, detector %.2f s, picked %.2f s, FIRST AUDIO %.2f s | fed in %.2f s, drained at %.2f s, "
                    "cpu %.2f s => RTF %.2f (stream s per cpu s), audio %.1f s, slowest feed %.1f ms, view %s\n",
                    row.c_str(), p.netKbps, p.slots, p.variant == SignalVariant::Strong ? "strong" : "weak", p.widthHz() / 1e3, p.sampleRate / 1000, streamSec, detWall, pickWall,
                    firstAudioWall.load(), fedWall, doneWall, cpu, streamSec / cpu, audioSec, feedMax * 1e3, rx.view().kind == kaalapp::AutoKind::Music ? "music" : "NOT LOCKED");
        if (stages) {
            rxprof::print(streamSec);
            std::sort(feeds.begin(), feeds.end());
            std::printf("    feed times: median %.2f ms, p99 %.2f ms, max %.1f ms at %.2f s, feeds over 20 ms: %d of %zu\n", feeds[feeds.size() / 2] * 1e3, feeds[feeds.size() * 99 / 100] * 1e3, feedMax * 1e3, feedMaxAt,
                        (int)std::count_if(feeds.begin(), feeds.end(), [](double v) { return v > 0.02; }), feeds.size());
        }
        std::fflush(stdout);
    }
    return 0;
}
