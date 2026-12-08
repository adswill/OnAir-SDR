// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch03 frames through the receiver's offline entry and through the new engine: the records must be the same.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/subghz.h"
#include "dev03_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    dect2::SensorsReceiver rx;
    for (const dev03::Frame& f : dev03::frames()) {
        std::fprintf(stderr, "protocol %u %s\n", f.num, f.code.c_str());
        BitRows rows;
        BitRows::parse(f.code, rows);
        DeviceSet set;
        set.select({f.num});
        std::string now, before;
        set.decodeRows(rows, [&](const Record& r) { now += r.json() + "\n"; });
        if (f.num == 283) {   // the previous decoder crashes: it passes a float where an integer is read
            CHECK(now == "{\"model\":\"Fineoffset-WH43\",\"id\":13920,\"battery_ok\":1,\"battery_pct\":80,\"ext_power\":0,"
                         "\"pm2_5_ug_m3\":9,\"estimated_pm10_0_ug_m3\":10,\"mic\":\"CRC\"}\n", "protocol 283 gave %s", now.c_str());
            continue;
        }
        rx.setProtocolsOnly({f.num});
        std::vector<std::string> lines;
        rx.decodeCode(f.code, &lines);
        for (const auto& l : lines) before += l + "\n";
        CHECK(now == before, "protocol %u %s\n new: %s old: %s", f.num, f.code.c_str(), now.c_str(), before.c_str());
    }
    return testSummary("sensors_dev03_compare");
}
