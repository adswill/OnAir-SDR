// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Demodulators and pulse detectors on synthesised I,Q.
#include "dect2/sensors/subghz_pulse.h"
#include "../common/test_util.h"
#include <cmath>
#include <cstdlib>
using namespace dect2::subghz;

namespace {
constexpr uint32_t kRate = 250000;

struct Signal {
    std::vector<uint8_t> iq;
    double phase = 0;
    uint32_t seed = 1;
    int noise() { seed = seed * 1103515245u + 12345u; return (int)((seed >> 16) % 5) - 2; }
    void add(int samples, double amplitude, double hz) {
        for (int i = 0; i < samples; i++) {
            phase += 2 * 3.14159265358979 * hz / kRate;
            iq.push_back((uint8_t)std::lround(127.5 + amplitude * std::cos(phase) + noise()));
            iq.push_back((uint8_t)std::lround(127.5 + amplitude * std::sin(phase) + noise()));
        }
    }
};

std::vector<Package> detect(const Signal& s, FskMode mode, size_t block) {
    Frontend f;
    f.setFskMode(mode);
    std::vector<Package> out;
    const auto keep = [&](const Package& p) { out.push_back(p); };
    for (size_t at = 0; at < s.iq.size() / 2; at += block) f.process(s.iq.data() + 2 * at, std::min(block, s.iq.size() / 2 - at), kRate, keep);
    f.flush(keep);
    return out;
}
}

int main() {
    // full scale power does not fit 16 bits signed
    const uint8_t corner[2] = {255, 255};
    int32_t power = 0;
    envelopePower(corner, 1, &power);
    CHECK(power == 32768, "power %d", (int)power);
    EnvelopeFilter filter;
    std::vector<int32_t> flat(500, 32768);
    filter.process(flat.data(), flat.size());
    CHECK(std::abs(flat.back() - 32768) <= 2, "filtered %d", (int)flat.back());
    const uint8_t zero[2] = {127, 127};
    CHECK(std::fabs(envelopePower(zero, 1, &power) + 42.1442f) < 0.01f, "silent block level");

    // on-off keying: widths survive, whatever the block size
    Signal ook;
    ook.add(3000, 0, 0);
    for (int i = 0; i < 20; i++) {
        ook.add(125, 100, 10000);
        ook.add(i % 2 ? 500 : 250, 0, 0);
    }
    ook.add(8000, 0, 0);
    for (const size_t block : {size_t(1) << 20, size_t(97)}) {
        const auto got = detect(ook, FskMode::Classic, block);
        CHECK(got.size() == 1 && !got[0].fsk, "packages %zu", got.size());
        if (got.size() != 1) continue;
        const Package& p = got[0];
        CHECK(p.pulse.size() == 20 && p.gap.size() == 20, "pulses %zu", p.pulse.size());
        for (size_t i = 0; i < p.pulse.size() && p.pulse.size() == 20; i++) {
            CHECK(std::abs(p.pulse[i] - 125) < 15, "pulse %zu = %d", i, p.pulse[i]);
            if (i < 19) CHECK(std::abs(p.gap[i] - (i % 2 ? 500 : 250)) < 15, "gap %zu = %d", i, p.gap[i]);
        }
        CHECK(p.gap.back() > 2500, "closing gap %d", p.gap.back());
        CHECK(std::abs(p.tone1 - (int)(10000.0 / (kRate / 2) * 32767)) < 300, "offset %d", p.tone1);
        CHECK(p.carrier > 5000 && p.noise < 100, "levels %d %d", p.carrier, p.noise);
    }

    // a dip shorter than ten samples is part of the pulse
    Signal dip;
    dip.add(3000, 0, 0);
    dip.add(100, 100, 0);
    dip.add(5, 0, 0);
    dip.add(100, 100, 0);
    dip.add(8000, 0, 0);
    const auto merged = detect(dip, FskMode::Classic, 4096);
    CHECK(merged.size() == 1 && merged[0].pulse.size() == 1 && std::abs(merged[0].pulse[0] - 205) < 15, "dip");

    // two tones inside one carrier; starting low gives an empty first pulse
    for (const FskMode mode : {FskMode::Classic, FskMode::MinMax})
        for (const bool lowFirst : {false, true}) {
            Signal fsk;
            fsk.add(3000, 0, 0);
            for (int i = 0; i < 60; i++) fsk.add(100, 100, ((i % 2 == 0) != lowFirst) ? 25000 : -25000);
            fsk.add(5000, 0, 0);
            const auto got = detect(fsk, mode, 1000);
            CHECK(got.size() == 1 && got[0].fsk, "mode %d low %d: packages %zu", (int)mode, (int)lowFirst, got.size());
            if (got.size() != 1 || !got[0].fsk) continue;
            const Package& p = got[0];
            CHECK(p.pulse.size() >= 28 && p.pulse.size() <= 32, "fsk pulses %zu", p.pulse.size());
            CHECK(lowFirst ? p.pulse[0] == 0 : p.pulse[0] > 0, "mode %d low %d: first pulse %d", (int)mode, (int)lowFirst, p.pulse[0]);
            for (size_t i = 2; i + 2 < p.pulse.size(); i++)
                CHECK(std::abs(p.pulse[i] - 100) < 12 && std::abs(p.gap[i] - 100) < 12, "fsk %zu: %d %d", i, p.pulse[i], p.gap[i]);
            CHECK(p.tone1 > 4000 && p.tone2 < -4000, "tones %d %d", p.tone1, p.tone2);
        }

    // noise and a steady carrier give no FSK package
    Signal idle;
    idle.add(3000, 0, 0);
    idle.add(30000, 100, 20000);
    idle.add(30000, 0, 0);
    for (const FskMode mode : {FskMode::Classic, FskMode::MinMax})
        for (const Package& p : detect(idle, mode, 4096)) CHECK(!p.fsk, "carrier taken for FSK");
    return testSummary("sensors_sg_pulse");
}
