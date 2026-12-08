// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch14 frames through the receiver's offline entry and through the new engine: the records must be the same.
#include "dect2/sensors/sensors_rx.h"
#include "dect2/sensors/subghz.h"
#include "dev14_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    dect2::SensorsReceiver rx;
    for (const dev14::Frame& f : dev14::frames()) {
        BitRows rows;
        BitRows::parse(f.code, rows);
        DeviceSet set;
        set.select({f.num});
        std::string now, before;
        set.decodeRows(rows, [&](const Record& r) { now += r.json() + "\n"; });
        if (f.num == 176) continue;   // the previous receiver never runs this protocol (it takes a parameter)
        rx.setProtocolsOnly({f.num});
        std::vector<std::string> lines;
        rx.decodeCode(f.code, &lines);
        for (const auto& l : lines) before += l + "\n";
        CHECK(now == before, "protocol %u %s\n new: %s old: %s", f.num, f.code.c_str(), now.c_str(), before.c_str());
    }
    return testSummary("sensors_dev14_compare");
}
