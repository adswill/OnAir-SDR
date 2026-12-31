// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the general receiver costs on AM at 2 Msps, with a station and on noise alone: its thread's time against a chain of dependent products
// timed in the same program; and what the sound processing (Auto quality, which the app switches on) adds. The ratio says little about the machine and much about the code.
#include "dect2/common/stable_random.h"
#include "dect2/common/mathconst.h"
#include "dect2/general/general_rx.h"
#include "../common/cpu_time.h"
#include "../common/test_util.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>
using namespace dect2;

static double chainNs() {
    volatile float seed = 1.0000001f;
    const float k = seed;
    float v = 1.f;
    double n = 0;
    const double t0 = threadCpuSecs();
    double t = t0;
    while (t - t0 < 0.5) {
        for (int i = 0; i < 1000000; i++) v = v * k;
        if (v > 2.f) v = 1.f;
        n += 1e6;
        t = threadCpuSecs();
    }
    seed = v;
    return (t - t0) / n * 1e9;
}

struct Result { double ns = 0, tone = 0; };   // ns for each sample; the amplitude of the station's 1 kHz tone

// 1 s to settle, then 4 s measured; the channel is 220 kHz beside the radio's centre
static Result receive(bool station, bool autoQuality = false) {
    const double rate = 2e6;
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, 0.02f);
    std::vector<float> noise(1 << 18);
    for (float& v : noise) v = g(rng);
    GeneralReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    rx.setDemod(GenAm);
    rx.setWidthHz(generalDefaultWidth(GenAm));
    rx.setChannelOffsetHz(220e3);
    if (autoQuality) rx.setAmAuto(true);
    double c = 0, s = 0;
    size_t audio = 0;
    rx.setAudioTap([&](const float* x, size_t n) {
        for (size_t i = 0; i < n; i++, audio++) {
            const double p = 2 * math::kPi * (double)(audio % 48) / 48;
            if (audio >= 48000 && audio < 4 * 48000) { c += x[i] * std::cos(p); s += x[i] * std::sin(p); }
        }
    });
    std::vector<cf32> x(20000);   // 10 ms: whole periods of the carrier and of the tone
    std::vector<cf32> sig(x.size());
    for (size_t i = 0; i < sig.size(); i++) {
        const double a = 0.2 * (1 + 0.8 * std::sin(2 * math::kPi * 1000 * (double)i / rate)), p = 2 * math::kPi * 220e3 * (double)i / rate;
        sig[i] = station ? cf32((float)(a * std::cos(p)), (float)(a * std::sin(p))) : cf32(0, 0);
    }
    double cpu = 0;
    for (int k = 0; k < 500; k++) {
        size_t j = rng() % 1000;   // noise that does not repeat
        for (size_t i = 0; i < x.size(); i++) { x[i] = sig[i] + cf32(noise[j], noise[j + 1]); j = j + 3 < noise.size() ? j + 2 : rng() % 1000; }
        const double t0 = threadCpuSecs();
        rx.feed(x.data(), x.size());
        if (k >= 100) cpu += threadCpuSecs() - t0;
    }
    return {cpu * 1e9 / (400.0 * (double)x.size()), 2 * std::hypot(c, s) / (3 * 48000)};
}

int main() {
    const double chain = chainNs();
    const Result st = receive(true), idle = receive(false), stAuto = receive(true, true), idleAuto = receive(false, true);
    // for each sample of sound: 2 Msps against 48 kHz
    const double add = (stAuto.ns - st.ns) / chain * (2e6 / 48e3), addIdle = (idleAuto.ns - idle.ns) / chain * (2e6 / 48e3);
    printf("  one product %.2f ns; a sample costs %.2f products with a station (tone %.3f), %.2f on noise (%.3f)\n", chain, st.ns / chain, st.tone, idle.ns / chain, idle.tone);
    printf("  Auto quality adds %.0f products for each sample of sound with a station (tone %.3f), %.0f on noise (%.3f)\n", add, stAuto.tone, addIdle, idleAuto.tone);
    CHECK(st.tone > 0.2, "the station's tone has an amplitude of %.3f", st.tone);
    CHECK(idle.tone < 0.05, "a tone of %.3f out of noise", idle.tone);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    CHECK(st.ns / chain < 6 * room, "a sample with a station costs %.2f products", st.ns / chain);
    CHECK(idle.ns / chain < 6 * room, "a sample of noise costs %.2f products", idle.ns / chain);
    CHECK(stAuto.tone > 0.1, "with Auto quality the station's tone has an amplitude of %.3f", stAuto.tone);
    CHECK(idleAuto.tone < 0.05, "with Auto quality a tone of %.3f out of noise", idleAuto.tone);
    CHECK(add < 210 * room, "Auto quality adds %.0f products for each sample of sound with a station", add);
    CHECK(addIdle < 210 * room, "Auto quality adds %.0f products for each sample of sound on noise", addIdle);
    return testSummary("general am cost");
}
