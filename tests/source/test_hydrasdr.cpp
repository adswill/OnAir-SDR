// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The HydraSDR driver against the fake library (DECT2_NATIVE_LIBDIR): rate pick, gain, port and bias, unplug and reopen.
#include "../../core/src/source/native_common.h"
#include "fake_hydrasdr.h"

using namespace dect2;

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)
static void nap(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

int main() {
    FakeHydra& f = *fake_hydra();
    std::vector<DeviceInfo> devs;
    native::listHydra(devs);
    CHECK(devs.size() == 1);
    if (devs.empty()) return 1;
    CHECK(devs[0].name == "HydraSDR RFOne [55667788] (native, experimental)");
    CHECK(devs[0].serial == "1122334455667788");
    CHECK(devs[0].rateRanges.size() == 3 && devs[0].maxRateHz == 10e6);

    auto src = native::makeHydra(devs[0]);
    IqRing ring(1u << 18);
    TuneSettings s;
    s.centerHz = 100e6;
    s.sampleRate = 3e6;
    s.gainDb = 40;
    s.biasTee = true;
    std::string err;
    CHECK(src->start(s, ring, err));
    CHECK(f.rate == 5000000 && src->sampleRate() == 5e6);
    CHECK(f.freq == 100000000u && f.linearity == 21 && f.lna == -1);
    CHECK(f.bias == 1 && f.port == 0);

    const int biasCalls = f.biasCalls, portCalls = f.portCalls;
    s.gainDb = 7;
    s.radio["gainmode"] = "sensitivity";
    s.radio["gain.vga"] = "9";
    CHECK(src->retune(s, err));
    CHECK(f.sensitivity == 7 && f.vga == 9 && f.mixer == -1);
    CHECK(f.biasCalls == biasCalls && f.portCalls == portCalls);
    s.radio["rfport"] = "cable2";
    s.sampleRate = 20e6;
    CHECK(src->retune(s, err));
    CHECK(f.port == 2 && f.rate == 10000000);

    const int opens = f.opens;
    f.unplugged = true;
    nap(600);
    f.unplugged = false;
    nap(2000);
    CHECK(f.opens > opens);
    std::vector<cf32> v(1u << 18);
    ring.read(v.data(), v.size());
    nap(100);
    CHECK(ring.read(v.data(), v.size()) > 0);

    src->stop();
    src->stop();
    CHECK(f.biasAtClose == 0);
    CHECK(f.opens == f.closes);
    if (fails) { fprintf(stderr, "%d failure(s)\n", fails); return 1; }
    printf("hydrasdr: all passed\n");
    return 0;
}
