// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the Iridium receiver costs at 10 Msps on noise alone and with traffic (40 bursts a second all over the band): both threads together,
// against a chain of dependent products timed in the same program. The ratio says little about the machine and much about the code.
#include "dect2/iridium/iridium_testkit.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
using namespace dect2;
using namespace dect2::iridiumtest;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = processCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = processCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

struct Result { double ns = 0; Match m; uint64_t bursts = 0; };   // ns for each sample

static Result receive(double perSec) {
    SceneOpts so;
    so.secs = 3; so.esn0Db = 20; so.perSec = perSec; so.dopplerMax = 38e3; so.dopplerRate = 350; so.uplinkFrac = 0.2;
    const float sigma = 0.05f;
    const std::vector<IridiumTestBurst> bursts = perSec > 0 ? makeScene(so, sigma) : std::vector<IridiumTestBurst>();
    IridiumReceiver rx;
    rx.configure(so.rate);
    rx.setCenterMhz(1622);
    rx.setOffline(true);
    std::vector<Got> got;
    rx.setBurstCallback([&](const IridiumBurstBits& b, const IridiumFrame& f) { Got g; g.bits = b; g.type = f.type; got.push_back(g); });
    IridiumBurstPlayer player(so.rate);
    for (const IridiumTestBurst& b : bursts) player.add(b);
    genutil::NoiseSource noise(11);
    std::vector<cf32> x(65536);
    double cpu = 0, samples = 0;
    for (size_t done = 0; done < (size_t)(so.secs * so.rate); done += x.size()) {   // the generator's own time stays out
        std::fill(x.begin(), x.end(), cf32(0, 0));
        player.render(x.data(), x.size());
        noise.add(x.data(), x.size(), sigma);
        const double t0 = processCpuSecs();
        rx.feed(x.data(), x.size());
        cpu += processCpuSecs() - t0;
        samples += (double)x.size();
    }
    const double t0 = processCpuSecs();
    rx.flush();
    cpu += processCpuSecs() - t0;
    rx.setBurstCallback(nullptr);
    IridiumTelemetry tel;
    rx.telemetry(tel, 0);
    Result r;
    r.ns = cpu * 1e9 / samples;
    r.m = match(bursts, got, 1622e6);
    r.bursts = tel.bursts;
    return r;
}

int main() {
    const double chain = chainNs();
    const Result idle = receive(0), traffic = receive(40);
    printf("  one product %.2f ns; a sample costs %.2f products on noise (%llu bursts found) and %.2f with traffic (%d of %d bursts exact)\n", chain, idle.ns / chain,
           (unsigned long long)idle.bursts, traffic.ns / chain, traffic.m.exact, traffic.m.sent);
    CHECK(idle.bursts <= 3, "%llu bursts out of noise", (unsigned long long)idle.bursts);
    CHECK(traffic.m.sent > 100 && traffic.m.exact >= 0.98 * traffic.m.sent && traffic.m.extra == 0, "%d of %d bursts exact, %d more", traffic.m.exact, traffic.m.sent, traffic.m.extra);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    // measured on a Mac: 0.7 to 0.96 and 2.8 to 3.5; 1.7 to 2.2 and 3.2 to 4.8 when every frame was transformed
    CHECK(idle.ns / chain < 1.35 * room, "a sample of noise costs %.2f products", idle.ns / chain);
    CHECK(traffic.ns / chain < 6 * room, "a sample with traffic costs %.2f products", traffic.ns / chain);
    return testSummary("iridium cost");
}
