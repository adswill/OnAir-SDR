// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch24 decoders on frames built from their descriptions.
#include "dect2/sensors/subghz.h"
#include "dev24_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    for (const dev24::Frame& f : dev24::frames()) {
        BitRows rows;
        CHECK(BitRows::parse(f.code, rows), "parse %s", f.code.c_str());
        DeviceSet set;
        set.select({f.num});
        std::vector<std::string> got;
        set.decodeRows(rows, [&](const Record& r) { got.push_back(r.json()); });
        CHECK(!got.empty(), "protocol %u took nothing from %s", f.num, f.code.c_str());
        if (!got.empty())
            for (const std::string& w : f.want)
                CHECK(got[0].find(w) != std::string::npos, "protocol %u gave %s, without %s", f.num, got[0].c_str(), w.c_str());

        if (f.num == 118) continue;   // no check value and nothing that rules out zeros

        // rows of zeros of the same lengths decode to nothing
        for (unsigned i = 0; i < rows.size(); i++) {
            const unsigned len = rows[i].size();
            rows[i].clear();
            rows[i].resize(len);
        }
        const int zero = set.decodeRows(rows, [](const Record&) {});
        CHECK(zero == 0, "protocol %u reads zeros", f.num);
    }
    return testSummary("sensors_dev24");
}
