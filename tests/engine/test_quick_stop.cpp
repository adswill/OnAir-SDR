// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Stopping the radio, or changing the mode, does not wait for a test signal that is still being built (ATSC 3.0 took 40 s on a busy machine).
// And an engine can end while its receiver still hands packets over.
#include "dect2/engine/engine.h"
#include "dect2/source/source.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <thread>

using namespace dect2;
using Clock = std::chrono::steady_clock;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)
static double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }

// a source whose end takes as long as `gate` says
static std::atomic<bool> gate{false};
static std::atomic<int> sourcesEnded{0}, alive{0};
class SlowEnd : public IqSource {
public:
    explicit SlowEnd(bool later) : later_(later) { alive++; }
    ~SlowEnd() override { alive--; }
    bool start(const TuneSettings& s, IqRing&, std::string&) override { rate_ = s.sampleRate; return true; }
    void stop() override {
        if (later_) while (!gate) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        sourcesEnded++;
    }
    bool stopLater() override { return later_; }
    bool retune(const TuneSettings&, std::string&) override { return true; }
    double sampleRate() const override { return rate_; }
private:
    bool later_;
    double rate_ = 0;
};

int main() {
    DeviceInfo dev;
    dev.kind = DeviceInfo::Synthetic;
    dev.name = "test signal";
    TuneSettings tune;
    tune.sampleRate = 10e6;
    {   // the engine: stop() returns although the source has not ended, and the next one starts beside it
        int made = 0;
        setTestSourceFactory([&](const DeviceInfo&) { return std::unique_ptr<IqSource>(new SlowEnd(made++ < 2)); });
        auto e = std::make_unique<Engine>();
        std::atomic<bool> through{false};
        std::thread guard([&] {   // without the hand-over stop() waits for the gate: open it after a while, so that the test fails instead of hanging
            for (int i = 0; i < 6000 && !through; i++) std::this_thread::sleep_for(std::chrono::milliseconds(5));
            gate = true;
        });
        for (int i = 0; i < 2; i++) {
            CHECK(e->start(dev, tune, FileOptions{}), "start %d", i + 1);
            e->stop();
            CHECK(!gate && sourcesEnded == 0, "stop %d waited for the source", i + 1);
        }
        CHECK(e->start(dev, tune, FileOptions{}), "the start beside the sources that still end");
        e->stop();
        CHECK(sourcesEnded == 1 && alive == 2, "an ordinary source is stopped at once: %d ended, %d there", sourcesEnded.load(), alive.load());
        through = true;
        e.reset();
        CHECK(sourcesEnded == 3 && alive == 0, "the engine went before its sources: %d ended, %d there", sourcesEnded.load(), alive.load());
        guard.join();
        setTestSourceFactory(nullptr);
    }
    {   // the test signal itself: let go in the middle of a build it writes nothing any more
        int caught = 0;
        for (int i = 0; i < 40 && !caught; i++) {   // the first build is the long one, the pictures and the sound are kept after it
            auto s = makeSource(dev);
            IqRing ring;
            ring.setCapacity(1 << 22);
            std::string err;
            tune.synth.mode = 5;   // ATSC 3.0, the longest build
            CHECK(s && s->start(tune, ring, err), "the test signal does not start: %s", err.c_str());
            std::this_thread::sleep_for(std::chrono::milliseconds(5 + 5 * i));
            const auto t0 = Clock::now();
            if (s->stopLater()) {
                caught++;
                const double told = since(t0);
                s->stop();
                CHECK(ring.available() == 0, "a source that was let go wrote %zu samples", ring.available());
                printf("let go in %.3f s, the build went on for %.3f s\n", told, since(t0));
            }
        }
        CHECK(caught == 1, "no build in progress was found");
    }
    // The engine ends while a receiver with an output thread of its own (ATSC) still has packets to hand over: they are dropped. (Crashed: the packets
    // went through parts of the engine that were gone already.)
    for (int i = 0; i < 3; i++) {
        TuneSettings t;
        t.sampleRate = 10e6; t.centerHz = 600e6; t.bandwidthMhz = 6;
        t.synth.atsc = true;
        auto e = std::make_unique<Engine>();
        std::atomic<int> bursts{0};
        e->setPacketTap([&](const uint8_t*, size_t, const TsSnapshot*, double) { bursts++; std::this_thread::sleep_for(std::chrono::milliseconds(150)); });   // slower than the signal: a queue builds up
        e->setStandard(3);   // ATSC 1.0
        CHECK(e->start(dev, t, FileOptions{}), "the ATSC test signal does not start");
        const auto t0 = Clock::now();
        while (bursts < 6 && since(t0) < 60) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        CHECK(bursts >= 6, "%d bursts of ATSC packets", bursts.load());
        e.reset();
        const int n = bursts;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        CHECK(bursts == n, "packets after the end of the engine");
    }
    printf(fails ? "quick stop: FAILED\n" : "quick stop: ok\n");
    return fails ? 1 : 0;
}
