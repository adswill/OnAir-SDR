// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch23 decoders on frames built from their descriptions.
#include "dect2/sensors/subghz.h"
#include "dev23_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    for (const dev23::Frame& f : dev23::frames()) {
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

        // rows of zeros of the same lengths decode to nothing
        for (unsigned i = 0; i < rows.size(); i++) {
            const unsigned len = rows[i].size();
            rows[i].clear();
            rows[i].resize(len);
        }
        const int zero = set.decodeRows(rows, [](const Record&) {});
        CHECK(zero == 0, "protocol %u reads zeros", f.num);
    }

    // with a seed the Vivint status byte is read in place of the raw data
    setVivintSeeds("0019-0507610=05c9");
    for (const dev23::Frame& f : dev23::frames()) {
        if (f.num != 342) continue;
        BitRows rows;
        BitRows::parse(f.code, rows);
        DeviceSet set;
        set.select({f.num});
        std::string got;
        set.decodeRows(rows, [&](const Record& r) { got = r.json(); });
        CHECK(got.find("\"contact_open\":") != std::string::npos && got.find("\"data\":") == std::string::npos, "seeded: %s", got.c_str());
    }
    setVivintSeeds("");
    return testSummary("sensors_dev23");
}
