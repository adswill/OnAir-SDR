// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch20 frames through the previous library and through the engine: the records must be the same.
#include "old_decode.h"
#include "dect2/sensors/subghz.h"
#include "dev20_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    oldlib::Receiver rx;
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
    return testSummary("sensors_dev20_compare");
}
