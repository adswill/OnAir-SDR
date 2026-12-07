// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// #665: a radio whose driver library delivers samples on its own thread (SDRplay, Airspy ...) gets that thread raised to the priority of the
// USB radios' reader threads at its first push, once per thread, and the samples still reach the ring.
#include "../../core/src/source/native_common.h"
#include <cstdio>
#include <thread>
#include <vector>

using namespace dect2;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

struct Stub : native::NativeSource {
    bool openDevice(const TuneSettings&, std::string&) override { return true; }
    bool configure(const TuneSettings&, std::string&, bool) override { return true; }
    void closeDevice() override {}
    void streamLoop() override {}
    using native::NativeSource::push;
    void attach(IqRing* r) { ring_ = r; }
};

int main() {
    IqRing ring(1u << 12);
    Stub s;
    s.attach(&ring);
    std::vector<cf32> blk(64, cf32(0.5f, -0.5f));
    const int before = native::callbackRaises().load();
    std::thread t([&] { for (int i = 0; i < 5; i++) s.push(blk.data(), blk.size()); });   // the driver's callback thread
    t.join();
    CHECK(native::callbackRaises().load() == before + 1);   // raised once, not per block
    std::thread t2([&] { s.push(blk.data(), blk.size()); });   // a second thread (a restarted stream) is raised too
    t2.join();
    CHECK(native::callbackRaises().load() == before + 2);
    CHECK(ring.available() == 6 * blk.size());   // the samples were written as before
    if (fails) return 1;
    printf("callback priority OK\n");
    return 0;
}
