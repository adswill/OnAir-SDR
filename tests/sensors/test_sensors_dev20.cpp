// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch20 decoders on frames built from their descriptions.
#include "dect2/sensors/subghz.h"
#include "dev20_frames.h"
#include "../common/test_util.h"
using namespace dect2::subghz;

int main() {
    for (const dev20::Frame& f : dev20::frames()) {
        BitRows rows;
        DeviceSet set;
        set.select({f.num});
        std::vector<std::string> got;
        for (const std::string& code : dev20::packets(f)) {
            CHECK(BitRows::parse(code, rows), "parse %s", code.c_str());
            set.decodeRows(rows, [&](const Record& r) { got.push_back(r.json()); });
        }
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
    return testSummary("sensors_dev20");
}
