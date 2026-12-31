// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The samples a platform driver pushes in (iq_push.h; Android: PlutoSDR over USB): 16-bit values, overflow, a reset, a new rate and a stop
// while the driver is pushing.
#include "dect2/common/ring.h"
#include "dect2/source/iq_push.h"
#include "dect2/source/source.h"
#include "../common/test_util.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace dect2;
namespace dect2::native { std::unique_ptr<IqSource> makeIqPush(const DeviceInfo& d); }

static bool same(float a, float b) { return std::fabs(a - b) < 1.0e-7f; }

// frame k is (v, -v), v = 1 + k % 30000: a frame torn or shifted by one value shows
static int16_t valueOf(size_t k) { return (int16_t)(1 + k % 30000); }
static std::vector<int16_t> frames(size_t from, size_t n) {
    std::vector<int16_t> v(n * 2);
    for (size_t i = 0; i < n; i++) { v[2 * i] = valueOf(from + i); v[2 * i + 1] = (int16_t)-valueOf(from + i); }
    return v;
}

static void values() {
    iqPushConfigure(48000, 1.0);
    CHECK(iqPushRate() == 48000 && iqPushAvailable() == 0, "configured and empty");
    // one step of a 12-bit converter (16 of 32768) is lost when the samples are cut to 8 bits
    const int16_t in[8] = {-32768, 0, 16, -16, 255, 1, 32752, 32767};
    CHECK(iqPushWrite(in, 4) == 4, "four frames kept");
    float out[8] = {};
    CHECK(iqPushRead(out, 100) == 4, "four frames read");
    for (int i = 0; i < 8; i++) CHECK(same(out[i], (float)in[i] / 32768.0f), "value %d: %f for %d", i, (double)out[i], in[i]);
    CHECK(iqPushRead(out, 4) == 0, "empty again");
    CHECK(iqPushWrite(nullptr, 4) == 0 && iqPushWrite(in, 0) == 0 && iqPushAvailable() == 0, "nothing to write");
}

static void overflow() {
    const size_t cap = 48000;
    iqPushConfigure(48000, 1.0);
    iqPushReset();
    std::vector<float> out(cap * 2 + 16);
    // the read position is moved on first, so the writes wrap around the end of the buffer
    auto a = frames(0, 40000);
    iqPushWrite(a.data(), 40000);
    CHECK(iqPushRead(out.data(), 40000) == 40000, "first part read");
    a = frames(0, 30000);
    CHECK(iqPushWrite(a.data(), 30000) == 30000 && iqPushDropped() == 0, "fits, nothing dropped");
    a = frames(30000, 30000);
    CHECK(iqPushWrite(a.data(), 30000) == 30000, "the new frames are kept");
    CHECK(iqPushAvailable() == cap, "full: %zu", iqPushAvailable());
    CHECK(iqPushDropped() == 12000, "12000 of the oldest dropped: %llu", (unsigned long long)iqPushDropped());
    const size_t n = iqPushRead(out.data(), cap + 8);
    CHECK(n == cap, "read %zu", n);
    size_t bad = 0;
    for (size_t i = 0; i < n; i++) bad += !same(out[2 * i], (float)valueOf(12000 + i) / 32768.0f) || !same(out[2 * i + 1], -out[2 * i]);
    CHECK(bad == 0, "%zu frames are not the newest ones in order", bad);
    // more than the whole buffer in one call: its end stays
    iqPushReset();
    CHECK(iqPushDropped() == 0 && iqPushAvailable() == 0, "a reset empties the buffer and the count");
    a = frames(0, cap + 1000);
    CHECK(iqPushWrite(a.data(), cap + 1000) == cap && iqPushDropped() == 1000, "the first 1000 dropped");
    CHECK(iqPushRead(out.data(), 1) == 1 && same(out[0], (float)valueOf(1000) / 32768.0f), "starts at frame 1000");
    // a fast radio does not get a buffer of a hundred megabytes
    iqPushConfigure(61440000);
    const std::vector<int16_t> block(1u << 19, 1);
    for (int i = 0; i < 20; i++) iqPushWrite(block.data(), block.size() / 2);
    CHECK(iqPushAvailable() == iqPushMaxFrames, "at most %zu frames: %zu", iqPushMaxFrames, iqPushAvailable());
}

static void whilePushing() {
    iqPushConfigure(2400000);
    std::atomic<bool> run{true};
    std::atomic<size_t> pushed{0};
    std::thread driver([&] {
        const auto block = frames(0, 5000);
        while (run) { pushed += iqPushWrite(block.data(), 5000); std::this_thread::yield(); }
    });
    // new rates (the buffer is another one each time) and resets under the driver's hands
    std::vector<float> out(8192 * 2);
    size_t got = 0, torn = 0;
    for (int i = 0; i < 400; i++) {
        if (i % 4 == 0) iqPushConfigure(i % 8 ? 200000 : 3000000);
        if (i % 4 == 2) iqPushReset();
        const size_t n = iqPushRead(out.data(), 8192);
        for (size_t k = 0; k < n; k++) torn += out[2 * k] <= 0 || !same(out[2 * k + 1], -out[2 * k]);
        got += n;
        if (n == 0) std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    CHECK(got > 0 && torn == 0, "%zu frames read, %zu torn", got, torn);

    // the source over it: started, retuned and stopped while the driver goes on
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "pluto-push";
    IqRing ring(1u << 22);
    auto src = native::makeIqPush(d);
    TuneSettings t;
    t.centerHz = 433e6; t.sampleRate = 2e6; t.gainDb = 20;
    std::string err;
    for (int i = 0; i < 5; i++) {
        CHECK(src->start(t, ring, err), "start %d: %s", i, err.c_str());
        uint64_t offered = 0; int64_t ns = 0; size_t last = 0;
        const uint64_t before = ring.lastWrite(offered, ns, last) ? offered : 0;
        for (int k = 0; k < 2000 && !(ring.lastWrite(offered, ns, last) && offered > before); k++) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        CHECK(offered > before, "start %d: samples arrive in the receiver's ring", i);
        const auto t0 = std::chrono::steady_clock::now();
        src->stop();
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        CHECK(s < 1.0, "stop %d took %.2f s while the driver was pushing", i, s);
        ring.lastWrite(offered, ns, last);
        const uint64_t end = offered;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        ring.lastWrite(offered, ns, last);
        CHECK(offered == end, "nothing reaches the ring after stop %d", i);
        const auto late = frames(0, 100);
        CHECK(iqPushRate() == 0 && iqPushWrite(late.data(), 100) == 0 && iqPushAvailable() == 0, "stop %d frees the buffer, a late push is ignored", i);
        ring.clear();
    }
    run = false;
    driver.join();
    CHECK(pushed > 0, "the driver pushed");

    // what the driver polls, and a rate below what it can decimate to
    t.sampleRate = 48000;
    CHECK(src->start(t, ring, err) && src->sampleRate() == 200000 && iqPushControl().sampleRate == 200000, "200 ksps is the slowest: %f", src->sampleRate());
    t.centerHz = 868e6; t.gainDb = 31;
    CHECK(src->retune(t, err) && iqPushControl().centerHz == 868e6 && iqPushControl().gainDb == 31, "the driver sees the new frequency and gain");
    iqPushSetHardwareAgc(true);
    CHECK(iqPushControl().hardwareAgc, "and the AGC");
    src->stop();
}

int main() {
    values();
    overflow();
    whilePushing();
    return testSummary("iq_push");
}
