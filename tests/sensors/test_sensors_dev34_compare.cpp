// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch34 frames through the previous library and through the engine: the records must be the same.
#include "old_decode.h"
#include "dect2/sensors/subghz.h"
#include "dev34_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    oldlib::Receiver rx;
    for (const dev34::Frame& f : dev34::frames()) {
        // 318: the previous library crashes on every valid frame (it hands over an integer where it declares text)
        if (f.num == 318) continue;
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
    return testSummary("sensors_dev34_compare");
}
