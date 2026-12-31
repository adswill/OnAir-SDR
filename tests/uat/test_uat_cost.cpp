// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the UAT receiver costs on noise alone and with 250 aircraft messages a second in noise, against a chain of dependent products timed in the
// same program: the ratio says little about the machine and much about the code. Noise looks like a sync word to the phase steps some thousand
// times a second, and each of those used to be demodulated as a whole ground frame. Then: a sync word hit by an impulse still counts as one.
#include "dect2/common/stable_random.h"
#include "dect2/uat/uat_burst.h"
#include "dect2/uat/uat_fec.h"
#include "dect2/uat/uat_frame.h"
#include "dect2/uat/uat_gen.h"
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

constexpr double kRate = 2e6;
constexpr float kAmp = 0.08f;   // uatBurst's amplitude at 0 dB

static std::vector<cf32> message(std::mt19937& rng) {
    UatTx tx;
    tx.frameBytes = UAT_SHORT_FRAME_DATA_BYTES;
    for (int i = 0; i < UAT_SHORT_FRAME_DATA_BYTES; i++) tx.frame[i] = (uint8_t)rng();
    tx.frame[0] &= 7;   // payload type 0: a short frame
    uat_fec_parity(tx.frame, UAT_SHORT_FRAME_DATA_BYTES, tx.frame + UAT_SHORT_FRAME_DATA_BYTES);
    tx.cfoHz = (double)(rng() % 20001) - 10000;
    return uatBurst(tx, kRate);
}

struct Result { double ns = 0; int sent = 0, got = 0; };   // ns for each sample

// blocks of 40 ms with `messages` messages in each, 20 dB over the noise; impulse: one 40 dB over the signal in every sync word
static Result receive(int blocks, int messages, bool impulse) {
    std::mt19937 rng(7);
    dect2::normal_distribution<float> g(0.f, kAmp * (float)std::sqrt(0.01 * kRate / 1.3e6 / 2));
    std::vector<float> noise(1 << 20);
    for (float& v : noise) v = g(rng);
    Result r;
    UatDemod rx;
    rx.configure(kRate);
    rx.setSink([&](UatRawFrame&) { r.got++; });
    std::vector<cf32> x((size_t)(kRate * 0.04));
    double cpu = 0;
    for (int b = 0; b < blocks; b++) {
        size_t j = rng() % 1000;
        for (cf32& v : x) { v = cf32(noise[j], noise[j + 1]); j = j + 3 < noise.size() ? j + 2 : rng() % 1000; }
        for (int m = 0; m < messages; m++) {
            const std::vector<cf32> y = message(rng);
            const size_t at = x.size() / (size_t)messages * (size_t)m + rng() % 1000;
            for (size_t i = 0; i < y.size(); i++) x[at + i] += y[i];
            if (impulse) x[at + 12 + rng() % 45] += std::polar(100 * kAmp, (float)(rng() % 628) * 0.01f);
            r.sent++;
        }
        const double t0 = processCpuSecs();
        rx.feed(x.data(), x.size());
        cpu += processCpuSecs() - t0;
    }
    std::fill(x.begin(), x.end(), cf32(0, 0));
    rx.feed(x.data(), x.size());
    r.ns = cpu * 1e9 / ((double)blocks * (double)x.size());
    return r;
}

int main() {
    const double chain = chainNs();
    const Result idle = receive(100, 0, false), busy = receive(100, 10, false), hit = receive(40, 20, true);
    printf("  one product %.2f ns; a sample costs %.1f products on noise (%d messages), %.1f with traffic (%d of %d messages); %d of %d with an impulse in the sync word\n", chain,
           idle.ns / chain, idle.got, busy.ns / chain, busy.got, busy.sent, hit.got, hit.sent);
    CHECK(idle.got == 0, "%d messages out of noise", idle.got);
    CHECK(busy.got == busy.sent, "%d of %d messages", busy.got, busy.sent);
    CHECK(hit.got >= hit.sent * 90 / 100, "%d of %d messages with an impulse in the sync word", hit.got, hit.sent);
#ifdef __APPLE__
    const double room = 1;
#else
    const double room = 5;
#endif
    // measured on a Mac: 14 and 17; 71 and 70 when every position and every ground frame out of noise was worked out one value at a time
    CHECK(idle.ns / chain < 30 * room, "a sample of noise costs %.1f products", idle.ns / chain);
    CHECK(busy.ns / chain < 34 * room, "a sample with traffic costs %.1f products", busy.ns / chain);
    return testSummary("uat cost");
}
