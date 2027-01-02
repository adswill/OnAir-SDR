// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Time machine (time_machine.h, Engine::setTimeMachine): the rolling IQ memory and the pre/post-trigger save. A numbered sample pattern goes through
// the ring and the saved file must hold exactly the samples from `pre` seconds before the trigger to `post` seconds after it, contiguous, with the
// SigMF metadata; the memory budget shortens the window; decimation averages; a retune (discard) forgets; a second trigger during a save is refused;
// and the engine's live path keeps receiving the built-in FM signal while the ring runs.
#include "dect2/engine/engine.h"
#include "dect2/source/time_machine.h"
#include "../../app/panels/rewind_edge.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <thread>
#ifndef _WIN32
#include <atomic>
#include <csignal>
#include <ctime>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

using namespace dect2;
namespace fs = std::filesystem;

static int fails = 0;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); fails++; } } while (0)

static int pat(uint64_t k) { return (int)(k % 200) - 100; }
static int pat2(uint64_t k) { return (int)((k * 7) % 200) - 100; }

static void feed(TimeMachine& tm, uint64_t from, uint64_t n) {
    std::vector<cf32> b(4096);
    for (uint64_t i = 0; i < n;) {
        const size_t m = (size_t)std::min<uint64_t>(b.size(), n - i);
        for (size_t j = 0; j < m; j++) b[j] = cf32(pat(from + i + j) / 127.f, pat2(from + i + j) / 127.f);
        tm.push(b.data(), m);
        i += m;
    }
}

static bool waitDone(TimeMachine& tm, double secs) {
    secs = secs * 6 + 20;   // CI runs this beside a thousand other tests: a generous deadline, it returns as soon as the save is done
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < secs) {
        if (!tm.stats().saving) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

#ifndef _WIN32
// a guard page in the radio's block stops push() half way through its write, until the test lets it go on
static std::atomic<bool> gStalled{false}, gGo{false};
static void* gGuard = nullptr;
static size_t gGuardBytes = 0;
static void onGuard(int) {
    gStalled = true;
    const timespec ms{0, 1000000};
    while (!gGo.load()) nanosleep(&ms, nullptr);
    mprotect(gGuard, gGuardBytes, PROT_READ | PROT_WRITE);
}
#endif

static std::vector<int8_t> slurp(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    return std::vector<int8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

int main() {
    const fs::path dir = fs::temp_directory_path() / "onair_time_machine_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    const double kRate = 1e6;

    // 1. pre and post around a trigger, the ring has wrapped twice
    {
        TimeMachine tm;
        CHECK(!tm.enabled(), "off at start");
        std::string err;
        CHECK(!tm.trigger((dir / "off.cs8").string(), 1, 1, 0, true, err) && !err.empty(), "a trigger while off is refused");
        const double win = tm.configure(2.0, kRate, 1, 512);
        CHECK(std::abs(win - 2.0) < 1e-6, "window = what was asked");
        const uint64_t N = 4700000;   // 2.35 windows
        feed(tm, 0, N);
        const TimeMachineStats s0 = tm.stats();
        CHECK(s0.enabled && std::abs(s0.filledSeconds - 2.0) < 1e-6 && s0.bytes == 4000000, "ring full, 4 MB");
        const std::string path = (dir / "a.cs8").string();
        CHECK(tm.trigger(path, 1.0, 0.5, 93.9e6, true, err), "trigger accepted");
        CHECK(!tm.trigger((dir / "b.cs8").string(), 1, 0.1, 0, true, err), "a second trigger during a save is refused");
        feed(tm, N, 500000);   // the "after" part
        CHECK(waitDone(tm, 10), "save finished");
        const TimeMachineStats s1 = tm.stats();
        CHECK(s1.error.empty() && s1.saves == 1 && s1.lastMissing == 0, "no error, nothing missing");
        const auto d = slurp(path);
        CHECK(d.size() == 2 * 1500000, "file = 1.5 s x 1 Msps x 2 bytes");
        bool ok = d.size() == 3000000;
        for (size_t j = 0; ok && j < 1500000; j++) {
            const uint64_t k = N - 1000000 + j;
            if (d[2 * j] != pat(k) || d[2 * j + 1] != pat2(k)) { printf("  mismatch at %zu\n", j); ok = false; }
        }
        CHECK(ok, "the file holds exactly the samples from 1 s before to 0.5 s after the trigger, no gaps");
        CHECK(fs::exists(dir / "a.sigmf-meta") && fs::exists(dir / "a.sigmf-data"), "SigMF metadata and data link written");
        if (fs::exists(dir / "a.sigmf-meta")) {
            const auto m = slurp(dir / "a.sigmf-meta");
            const std::string txt(m.begin(), m.end());
            CHECK(txt.find("ci8_le") != std::string::npos && txt.find("\"core:sample_rate\": 1000000") != std::string::npos || txt.find("1000000") != std::string::npos, "metadata has the type and rate");
        }
        // asking for more than the ring has: only what exists
        const std::string p2 = (dir / "c.cs8").string();
        CHECK(tm.trigger(p2, 100.0, 0.0, 0, false, err), "pre longer than the ring is clipped");
        CHECK(waitDone(tm, 10) && [&]{ std::error_code ec; return fs::file_size(p2, ec) == 4000000 && !ec; }(), "clipped to the 2 s the ring holds");
        // a retune forgets the history
        tm.discard();
        CHECK(tm.stats().filledSeconds < 1e-6, "discard empties the history");
        CHECK(!tm.trigger((dir / "d.cs8").string(), 1, 0, 0, false, err), "nothing to save after a discard");
        tm.off();
        CHECK(!tm.enabled() && tm.stats().bytes == 0, "off frees the ring");
    }
    // 2. the memory budget
    {
        TimeMachine tm;
        const double win = tm.configure(100.0, 10e6, 1, 16);   // 16 MB at 10 Msps x 2 B = 0.8 s
        CHECK(std::abs(win - 16.0 * 1048576 / 2 / 10e6) < 1e-6 && tm.stats().bytes <= 16u << 20, "the memory budget shortens the window");
        const double w2 = tm.configure(100.0, 10e6, 8, 16);   // decimated by 8: 6.7 s
        CHECK(std::abs(w2 - 8 * win) < 1e-6 && std::abs(tm.storedRate() - 1.25e6) < 1, "decimation stretches the window");
    }
    // 3. decimation averages
    {
        TimeMachine tm;
        tm.configure(1.0, 1e6, 4, 64);
        std::vector<cf32> b(1000);
        for (size_t i = 0; i < b.size(); i++) b[i] = cf32(i % 4 == 0 ? 0.4f : 0.2f, -0.1f);   // mean of four: 0.25, -0.1
        for (int k = 0; k < 10; k++) tm.push(b.data(), b.size());
        std::string err;
        const std::string path = (dir / "dec.cs8").string();
        CHECK(tm.trigger(path, 1.0, 0.0, 0, false, err) && waitDone(tm, 5), "decimated save");
        const auto d = slurp(path);
        CHECK(d.size() == 2 * 2500 && d[0] == 32 && d[1] == -13, "boxcar mean of four samples (0.25 -> 32, -0.1 -> -13)");
    }
#ifndef _WIN32
    // 4. the radio goes on while the save runs and overwrites the oldest samples: only those are missing, not the whole chunk being copied.
    // The file is a pipe, so that the save waits for the reader and the samples arrive at a known point.
    {   // the whole window of a full ring, smaller than one copy chunk: the file just starts later
        TimeMachine tm;
        tm.configure(0.9, kRate, 1, 64);
        const uint64_t cap = 900000, N = 2 * cap;
        feed(tm, 0, N);
        const std::string path = (dir / "full.cs8").string();
        std::string err;
        CHECK(mkfifo(path.c_str(), 0600) == 0 && tm.trigger(path, 0.9, 0.0, 0, false, err), "full-window trigger");
        feed(tm, N, 1000);   // overwrites the 1000 oldest samples before the first copy
        const auto d = slurp(path);
        CHECK(waitDone(tm, 5), "full-window save finished");
        const TimeMachineStats s = tm.stats();
        const uint64_t n = d.size() / 2, lost = 1000 + 20000;   // what was overwritten and 20 ms of room
        CHECK(s.error.empty() && n == cap - lost && s.lastMissing == lost, "only the overwritten start is left out");
        bool ok = n > 0;
        for (uint64_t j = 0; ok && j < n; j++) ok = d[2 * j] == pat(N - n + j) && d[2 * j + 1] == pat2(N - n + j);
        CHECK(ok, "the rest of the window is there, unchanged");
    }
    {   // overwritten after the file was started: silence in place of the lost samples only, the timing stays
        TimeMachine tm;
        tm.configure(3.0, kRate, 1, 64);
        const uint64_t cap = 3000000, chunk = 1u << 20, over = chunk + 500000;
        feed(tm, 0, cap);
        const std::string path = (dir / "slow.cs8").string();
        std::string err;
        CHECK(mkfifo(path.c_str(), 0600) == 0 && tm.trigger(path, 3.0, 0.0, 0, false, err), "slow-disk trigger");
        std::ifstream in(path, std::ios::binary);
        std::vector<int8_t> d(1);
        in.read((char*)d.data(), 1);   // the first chunk is copied and being written
        feed(tm, cap, over);
        d.insert(d.end(), std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        CHECK(waitDone(tm, 5), "slow-disk save finished");
        CHECK(tm.stats().error.empty() && d.size() == 2 * cap && tm.stats().lastMissing == over - chunk, "only the overwritten samples are missing");
        bool ok = d.size() == 2 * cap;
        for (uint64_t j = 0; ok && j < cap; j++) {
            const bool gone = j >= chunk && j < over;
            ok = d[2 * j] == (gone ? 0 : pat(j)) && d[2 * j + 1] == (gone ? 0 : pat2(j));
        }
        CHECK(ok, "every other sample is in its place");
    }
    // a save while the radio is in the middle of a write: what it is overwriting is not saved as if it were the old samples
    for (int decim : {1, 2}) {
        TimeMachine tm;
        tm.configure(0.9, kRate, decim, 64);
        const double rate = tm.storedRate();
        const uint64_t cap = (uint64_t)(0.9 * rate), N = 2 * cap;
        const size_t block = 65536, half = block / 2;   // input samples; half of them is a whole number of pages
        auto in = [&](uint64_t stored) { return cf32(pat(stored) / 127.f, pat2(stored) / 127.f); };
        std::vector<cf32> b(4096);
        for (uint64_t i = 0; i < N * decim;) {
            const size_t m = (size_t)std::min<uint64_t>(b.size(), N * decim - i);
            for (size_t j = 0; j < m; j++) b[j] = in((i + j) / decim);
            tm.push(b.data(), m);
            i += m;
        }
        cf32* x = (cf32*)mmap(nullptr, block * sizeof(cf32), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
        CHECK(x != MAP_FAILED, "mmap");
        for (size_t j = 0; j < block; j++) x[j] = in(N + j / decim + 37);   // 37: not what the old samples in those places were
        gGuard = x + half;
        gGuardBytes = half * sizeof(cf32);
        gStalled = false;
        gGo = false;
        struct sigaction sa{}, oldSegv{}, oldBus{};
        sa.sa_handler = onGuard;
        sigaction(SIGSEGV, &sa, &oldSegv);
        sigaction(SIGBUS, &sa, &oldBus);   // macOS says bus error
        mprotect(gGuard, gGuardBytes, PROT_NONE);
        std::thread radio([&] { tm.push(x, block); });
        while (!gStalled.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        const std::string path = (dir / ("mid" + std::to_string(decim) + ".cs8")).string();
        std::string err;
        CHECK(tm.trigger(path, 0.9, 0.0, 0, false, err), "trigger in the middle of a write");
        CHECK(waitDone(tm, 5), "save during a write finished");
        const auto d = slurp(path);
        gGo = true;
        radio.join();
        sigaction(SIGSEGV, &oldSegv, nullptr);
        sigaction(SIGBUS, &oldBus, nullptr);
        munmap(x, block * sizeof(cf32));
        const uint64_t n = d.size() / 2;
        bool ok = n > cap / 2 && n <= cap;
        for (uint64_t j = 0; ok && j < n; j++) ok = d[2 * j] == pat(N - n + j) && d[2 * j + 1] == pat2(N - n + j);
        CHECK(ok, "only whole old samples are saved");
        CHECK(tm.stats().lastMissing == cap - n && n < cap, "what was being overwritten is counted as missing");
    }
#endif
    // 5. the engine: the live FM signal keeps being received while the ring runs, and a save works
    {
        Engine e;
        e.setStandard(7);
        e.player().setMuted(true);
        e.fm().setSilent(true);
        e.setTimeMachine(3.0, 1, 64);
        DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "test signal";
        TuneSettings t;
        t.sampleRate = kRate; t.centerHz = 93.9e6; t.bandwidthMhz = 0.2; t.synth.mode = 7; t.synth.snrDb = 30;
        CHECK(e.start(dev, t, FileOptions()), "engine started");
        int best = 0;
        uint64_t seq = 0;
        const auto t0 = std::chrono::steady_clock::now();
        std::string path = (dir / e.timeMachineName()).string(), err;
        bool trig = false;
        // run at least 4 s, and (on a starved machine) until the save has been triggered and finished, up to 60 s
        auto el = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); };
        while (el() < 4.0 || (el() < 60.0 && (!trig || e.timeMachineStats().saving || e.timeMachineStats().saves == 0))) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            RxTelemetry rt;
            if (e.latestRx(rt, seq)) { seq = rt.seq; if (rt.standard == 6) best = std::max(best, rt.fm.state); }
            if (!trig && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > 1.5) { trig = e.timeMachineSaveTo(path, 1.0, 0.5, err); CHECK(trig, "engine trigger accepted"); }
        }
        const TimeMachineStats s = e.timeMachineStats();
        CHECK(best >= 1, "the live signal was received with the ring running");
        CHECK(!s.saving && s.saves == 1 && s.error.empty(), "the engine's save finished");
        if (!s.error.empty()) printf("  save error: %s\n", s.error.c_str());
        std::error_code fec;
        const double bytes = fs::exists(path, fec) ? (double)fs::file_size(path, fec) : 0;
        printf("  engine save: %s  %.0f bytes (%.2f s), FM state %d\n", fs::path(path).filename().string().c_str(), bytes, bytes / 2 / kRate, best);
        CHECK(std::abs(bytes / 2 / kRate - 1.5) < 0.15, "about 1.5 s saved (pre 1 s + post 0.5 s)");
        CHECK(path.find("rewind-fm") != std::string::npos && std::abs(guessSampleRate(path) - kRate) < 1, "the name has the mode and the rate");
        e.stop();
        CHECK(!e.timeMachineStats().enabled, "stopped with the radio");
    }
    {   // two receivers ticked in turn: RX 1 saves and its squelch stays open, RX 2 does neither
        RewindEdge rx1, rx2;
        int end1 = 0, end2 = 0, open1 = 0, open2 = 0;
        for (int i = 0; i < 600; i++) {   // 60 s
            const double now = i * 0.1;
            const bool saving = now >= 1 && now < 11;   // the save the squelch started at 1 s
            end1 += rx1.saveEnded(saving);
            if (rx1.squelchOpened(now >= 1, true, saving && now > 1, now, 10)) { open1++; rx1.lastTrigger = now; }
            end2 += rx2.saveEnded(false);
            open2 += rx2.squelchOpened(false, true, false, now, 10);
        }
        CHECK(end1 == 1 && end2 == 0, "the end of a save is told once, by the receiver that saved");
        CHECK(open1 == 1 && open2 == 0, "a squelch that stays open starts one save");
        CHECK(rx1.squelchOpened(false, true, false, 61, 10) == false && rx1.squelchOpened(true, true, false, 62, 10), "and the next opening another");
    }
    fs::remove_all(dir);
    printf(fails ? "time machine: FAILED\n" : "time machine: ok\n");
    return fails ? 1 : 0;
}
