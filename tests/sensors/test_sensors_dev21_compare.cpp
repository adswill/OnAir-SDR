// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch21 frames through the receiver's offline entry and through the new engine: the records must be the same.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/subghz.h"
#include "dev21_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    dect2::SensorsReceiver rx;
    for (const dev21::Frame& f : dev21::frames()) {
        BitRows rows;
        BitRows::parse(f.code, rows);
        DeviceSet set;
        set.select({f.num});
        std::string now, before;
        set.decodeRows(rows, [&](const Record& r) { now += r.json() + "\n"; });
        rx.setProtocolsOnly({f.num});
        std::vector<std::string> lines;
        rx.decodeCode(f.code, &lines);
        for (const auto& l : lines) before += l + "\n";
        CHECK(now == before, "protocol %u %s\n new: %s old: %s", f.num, f.code.c_str(), now.c_str(), before.c_str());
    }
    for (unsigned head = 0; head < 32; head++) {
        unsigned v = 0xc31528 >> 2;   // 22 bits
        v = (v & 0x1ffff) | head << 17;
        unsigned body = (v >> 5) & 0xffff;
        v = (v & ~15u) | (((body >> 12) + (body >> 8) + (body >> 4) + body) & 15);
        char code[40];
        snprintf(code, sizeof code, "{22}%06x/{22}%06x", v << 2, v << 2);
        rx.setProtocolsOnly({335});
        std::vector<std::string> lines;
        rx.decodeCode(code, &lines);
        printf("PROBE 335 %s -> %s\n", code, lines.empty() ? "" : lines[0].c_str());
    }
    CHECK(false, "probe");
    return testSummary("sensors_dev21_compare");
}
