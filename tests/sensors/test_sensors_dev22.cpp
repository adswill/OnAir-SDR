// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The batch22 decoders on frames built from their descriptions.
#include "dect2/sensors/subghz.h"
#include "dev22_frames.h"
#include "../common/test_util.h"
#include <cstdlib>
#include <fstream>
#include <sstream>
using namespace dect2::subghz;

int main() {
    for (const dev22::Frame& f : dev22::frames()) {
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
    // recorded X10 Security transmissions: pulse and gap widths in microseconds, five copies each
    std::ifstream in(std::string(DECT2_SOURCE_DIR) + "/tests/sensors/families.txt");
    const char* const codes[] = {"\"code\":\"04\"", "\"code\":\"84\""};
    int recordings = 0;
    for (std::string line; std::getline(in, line);) {
        if (line.rfind("X10|X10-Security|", 0) != 0) continue;
        Package p;
        p.rate = 1000000;
        std::stringstream widths(line.substr(line.rfind('|') + 1));
        std::string w;
        for (size_t i = 0; std::getline(widths, w, ','); i++) (i & 1 ? p.gap : p.pulse).push_back(atoi(w.c_str()));
        p.gap.resize(p.pulse.size(), 0);
        DeviceSet set;
        set.select({99});
        std::vector<std::string> got;
        set.decode(p, [&](const Record& r) { got.push_back(r.json()); });
        CHECK(got.size() == 5, "recording %d gave %zu records", recordings, got.size());
        if (!got.empty() && recordings < 2) {
            CHECK(got[0].find("f58e") != std::string::npos, "recording %d gave %s", recordings, got[0].c_str());
            CHECK(got[0].find(codes[recordings]) != std::string::npos, "recording %d gave %s", recordings, got[0].c_str());
        }
        recordings++;
    }
    CHECK(recordings == 2, "%d X10 recordings", recordings);
    return testSummary("sensors_dev22");
}
