// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Slicers on hand made pulse lists (one sample per microsecond), dispatch by priority, and the whole chain from I,Q.
#include "dect2/sensors/subghz_flex.h"
#include "dect2/sensors/subghz_pulse.h"
#include "../common/test_util.h"
#include <cmath>
using namespace dect2::subghz;

namespace {
Package package(std::initializer_list<std::pair<int, int>> pairs) {
    Package p;
    p.rate = 1000000;
    for (const auto& [a, b] : pairs) {
        p.pulse.push_back(a);
        p.gap.push_back(b);
    }
    return p;
}

// every message of the package as code text, separated by ';'
std::string cut(const Package& p, Coding c, Timing t) {
    std::string out;
    slice(p, c, t, [&](BitRows& rows) { out += (out.empty() ? "" : ";") + rows.code(); });
    return out;
}

#define SLICED(want, ...) do { const std::string got = cut(__VA_ARGS__); CHECK(got == want, "got %s", got.c_str()); } while (0)
}

int main() {
    // PPM: short gap 0, long gap 1; a closing silence below the reset time is still not a bit
    const Package ppm = package({{500, 1000}, {500, 2000}, {500, 2000}, {500, 4000}, {500, 2000}, {500, 1000}, {500, 30000}});
    SLICED("{3}6/{2}8", ppm, Coding::OokPpm, Timing{1000, 2000, 50000, 3000});
    SLICED("{3}6/{2}8", ppm, Coding::OokPpm, Timing{1000, 2000, 50000, 3000, 0, 200});
    SLICED("{2}8", package({{500, 2000}, {500, 1000}, {500, 40000}}), Coding::OokPpm, Timing{1000, 2000, 100000});
    SLICED("{3}6;{2}8", ppm, Coding::OokPpm, Timing{1000, 2000, 3500});

    // PWM: short pulse 1, long 0; sync starts a row; a spike is ignored
    const Package pwm = package({{1500, 500}, {400, 500}, {800, 500}, {50, 500}, {400, 9000}});
    SLICED("{3}a", pwm, Coding::OokPwm, Timing{400, 800, 20000, 0, 1500, 100});
    SLICED("{3}a", package({{1500, 500}, {420, 500}, {780, 500}, {390, 9000}}), Coding::OokPwm, Timing{400, 800, 7000, 0, 1500});
    SLICED("{1}8;{1}0", package({{400, 9000}, {800, 9000}}), Coding::FskPwm, Timing{400, 800, 7000});
    SLICED("{1}8/{1}0", package({{400, 2000}, {800, 9000}}), Coding::OokPwm, Timing{400, 800, 7000, 1000});

    // NRZ and return to zero; the closing silence gives zeros up to the reset time
    SLICED("{18}cb000", package({{200, 200}, {100, 100}, {200, 5000}}), Coding::FskPcm, Timing{100, 100, 1000});
    SLICED("{4}a", package({{50, 150}, {50, 5000}}), Coding::OokPcm, Timing{50, 100, 150});
    SLICED("{4}a", package({{90, 10}, {50, 150}, {50, 5000}}), Coding::OokPcm, Timing{50, 100, 150});

    // Manchester: implicit 0, then edges more than 1.5 half bits apart count
    SLICED("{4}6", package({{200, 100}, {100, 200}, {100, 5000}}), Coding::OokMcZerobit, Timing{100, 0, 1000});
    // the falling edge before a bad gap still counts
    SLICED("{2}4/{1}0", package({{200, 600}, {100, 5000}}), Coding::OokMcZerobit, Timing{100, 0, 1000, 0, 0, 30});

    SLICED("{2}8", package({{100, 100}, {200, 5000}}), Coding::OokDmc, Timing{100, 200, 1000, 0, 0, 30});
    SLICED("{4}d", package({{200, 100}, {100, 5000}}), Coding::OokPiwmRaw, Timing{100, 500, 1000, 0, 0, 30});
    SLICED("{3}6", package({{200, 100}, {100, 5000}}), Coding::OokPiwmDc, Timing{100, 200, 1000, 0, 0, 30});
    SLICED("{4}c", package({{250, 100}, {50, 5000}}), Coding::OokNrzs, Timing{100, 0, 1000});
    SLICED("{4}d", package({{200, 20}, {180, 5000}}), Coding::OokRzi, Timing{20, 100, 1000});

    Package osv1 = package({});
    osv1.rate = 1000000;
    for (int i = 0; i < 12; i++) {
        osv1.pulse.push_back(100);
        osv1.gap.push_back(i == 11 ? 200 : 100);
    }
    for (const auto& [a, b] : {std::pair<int, int>{400, 500}, {100, 100}, {100, 5000}}) {
        osv1.pulse.push_back(a);
        osv1.gap.push_back(b);
    }
    // sync gap longer than the sync pulse: its 0, then the 0 whose first half is the next gap
    SLICED("{2}0", osv1, Coding::OokMcOsv1, Timing{100, 0, 1000});

    SLICED("", ppm, Coding::OokPpm, Timing{0.5f, 2000, 50000});   // under one sample

    // dispatch: kind of package, then priority tiers
    DeviceSet set;
    set.select({});
    int calls[3] = {};
    for (int i = 0; i < 3; i++) {
        Device d;
        d.coding = i == 2 ? Coding::FskPwm : Coding::OokPwm;
        d.timing = Timing{400, 800, 7000};
        d.priority = i == 1 ? 10 : 0;
        d.decode = [&calls, i](BitRows&, const RecordSink& sink) {
            calls[i]++;
            if (i != 0) return (int)kRejectNotMine;
            sink(Record());
            return 1;
        };
        set.addCustom(d);
    }
    int records = 0;
    const int got = set.decode(package({{400, 9000}}), [&](const Record&) { records++; });
    CHECK(got == 1 && records == 1 && calls[0] == 1 && calls[1] == 0 && calls[2] == 0, "tiers %d %d %d", calls[0], calls[1], calls[2]);
    CHECK(set.customStats(0).successes == 1, "counted");

    // 2-FSK at 10 kbit/s, +-25 kHz, from I,Q to a record
    const uint32_t rate = 250000;
    const uint64_t word = 0x2dd4a5c3f00f9669ull;
    std::vector<uint8_t> iq;
    double phase = 0;
    uint32_t seed = 7;
    auto add = [&](int samples, double amplitude, double hz) {
        for (int i = 0; i < samples; i++) {
            phase += 2 * 3.14159265358979 * hz / rate;
            for (const double v : {std::cos(phase), std::sin(phase)}) {
                seed = seed * 1103515245u + 12345u;
                iq.push_back((uint8_t)std::lround(127.5 + amplitude * v + (int)((seed >> 16) % 5) - 2));
            }
        }
    };
    add(5000, 0, 0);
    for (int repeat = 0; repeat < 3; repeat++) {
        for (int i = 0; i < 16; i++) add(25, 100, i % 2 ? -25000 : 25000);
        for (int i = 63; i >= 0; i--) add(25, 100, (word >> i) & 1 ? 25000 : -25000);
        add(5000, 0, 0);
    }
    add(10000, 0, 0);
    Device flex;
    CHECK(makeFlex("n=fskword,m=FSK_PCM,s=100,l=100,r=1000,bits>=60", flex), "spec");
    for (const FskMode mode : {FskMode::Classic, FskMode::MinMax}) {
        DeviceSet rx;
        rx.select({});
        rx.addCustom(flex);
        Frontend front;
        front.setFskMode(mode);
        int hits = 0;
        std::string codes;
        const auto package_ = [&](const Package& p) {
            rx.decode(p, [&](const Record& r) {
                codes += r.json();
                hits += r.json().find("2dd4a5c3f00f9669") != std::string::npos;
            });
        };
        front.process(iq.data(), iq.size() / 2, rate, package_);
        front.flush(package_);
        if (mode == FskMode::Classic) CHECK(hits == 3, "classic: %d of 3, %s", hits, codes.c_str());
        else CHECK(!codes.empty(), "min/max: nothing");
    }
    return testSummary("sensors_sg_slice");
}
