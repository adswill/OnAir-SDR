// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// 5.2: a receiver that throws must not end the program. A plugin mode's sink (the receiver of engine standards 1001 and up) throws on
// its third block: the engine must count one restart, say so in the log, keep running, and give the receiver the blocks after it.
#include "dect2/engine/engine.h"
#include "dect2/engine/mode_tuning.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <stdexcept>
#include <thread>
#include "../common/test_util.h"

using namespace dect2;

int main() {
    const int kStd = kPluginStdBase + 7;
    registerPluginTuning(kStd, "faulttest-plugin", "Fault test plugin", 1, 6000, 100, 2e6, 0.2);
    Engine e;
    std::atomic<int> calls{0};
    e.setPluginSink([&calls](const float*, size_t, double) {
        if (++calls == 3) throw std::runtime_error("test fault");
    });
    e.setStandard(kStd);
    TuneSettings t;
    t.sampleRate = 2e6; t.bandwidthMhz = 0.2; t.centerHz = 100e6;
    DeviceInfo dev; dev.kind = DeviceInfo::Synthetic; dev.name = "test signal";
    FileOptions fo;
    CHECK(e.start(dev, t, fo) && e.running(), "the engine starts on the plugin mode");
    const auto t0 = std::chrono::steady_clock::now();
    while (calls.load() < 20 && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(20)) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    CHECK(e.receiverRestarts() == 1, "one restart after the exception (%llu)", (unsigned long long)e.receiverRestarts());
    CHECK(calls.load() >= 20, "the receiver kept getting blocks after the exception (%d)", calls.load());
    CHECK(e.running(), "the engine still runs");
    size_t n = 0; bool said = false;
    for (const std::string& l : e.logSnapshot(n)) if (l.find("was started again") != std::string::npos) said = true;
    CHECK(said, "the log says the receiver was started again");
    e.stop();
    return testSummary("rx_fault");
}
