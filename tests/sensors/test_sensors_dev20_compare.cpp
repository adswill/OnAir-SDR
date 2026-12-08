// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch20 frames through the receiver's offline entry and through the new engine: the records must be the same.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/subghz.h"
#include "dev20_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    dect2::SensorsReceiver rx;
    for (const dev20::Frame& f : dev20::frames()) {
        DeviceSet set;
        set.select({f.num});
        rx.setProtocolsOnly({f.num});
        std::string now, before;
        for (const std::string& code : dev20::packets(f)) {
            BitRows rows;
            BitRows::parse(code, rows);
            set.decodeRows(rows, [&](const Record& r) { now += r.json() + "\n"; });
            std::vector<std::string> lines;
            rx.decodeCode(code, &lines);
            for (const auto& l : lines) before += l + "\n";
        }
        CHECK(now == before, "protocol %u %s\n new: %s old: %s", f.num, f.code.c_str(), now.c_str(), before.c_str());
    }
    for (const dev20::Frame& f : dev20::frames()) {
        if (f.num != 178) continue;
        const auto p = dev20::packets(f);
        for (const std::string& code : {p[0], "{8}00" + p[1], p[1]}) {
            rx.setProtocolsOnly({178});
            std::vector<std::string> lines;
            rx.decodeCode(code, &lines);
            printf("PROBE 178 %s -> %s\n", code.c_str(), lines.empty() ? "" : lines[0].c_str());
        }
    }
    CHECK(false, "probe");
    return testSummary("sensors_dev20_compare");
}
