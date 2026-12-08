// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch18 decoders on frames built from their descriptions.
#include "dev18_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    for (const dev18::Frame& f : dev18::frames()) {
        BitRows rows;
        CHECK(BitRows::parse(f.code, rows), "parse %s", f.code.c_str());
        DeviceSet set;
        set.select({f.num});
        std::vector<std::string> got;
        set.decodeRows(rows, [&](const Record& r) { got.push_back(r.json()); });
        CHECK(!got.empty(), "protocol %u took nothing from %s", f.num, f.code.c_str());
        if (!got.empty()) CHECK(got[0] == f.json, "protocol %u gave %s, expected %s", f.num, got[0].c_str(), f.json.c_str());

        if (f.num == 62) continue;   // this doorbell has no check at all
        for (unsigned i = 0; i < rows.size(); i++) {
            const unsigned n = rows[i].size();
            rows[i].clear();
            rows[i].resize(n);
        }
        const int zero = set.decodeRows(rows, [](const Record&) {});
        CHECK(zero == 0, "protocol %u reads zeros", f.num);
    }
    return testSummary("sensors_dev18");
}
