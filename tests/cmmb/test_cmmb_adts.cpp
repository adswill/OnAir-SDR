// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CMMB ADTS wrapping: the 13 bit frame length (n + 7) must not wrap, and the core rate follows the signalled sample rate.
#include "dect2/cmmb/cmmb_mfs.h"
#include "../common/test_util.h"
#include <vector>
using namespace dect2::cmmb;
int main() {
    std::vector<uint8_t> au(8191, 0x55);
    CHECK(cmmbAdtsFrame(au.data(), 8184, 6, 2).size() == 8184 + 7, "largest frame that fits");
    auto f = cmmbAdtsFrame(au.data(), 8184, 6, 2);
    CHECK(!f.empty() && (((f[3] & 3) << 11) | (f[4] << 3) | (f[5] >> 5)) == 8191, "length field is n+7 without wrapping");
    CHECK(cmmbAdtsFrame(au.data(), 8185, 6, 2).empty(), "n=8185 would wrap the length field");
    CHECK(cmmbAdtsFrame(au.data(), 8191, 6, 2).empty(), "n=8191 would wrap the length field");
    CHECK(cmmbAacCoreSrIdx(5) == 6 && cmmbAacCoreSrIdx(-1) == 6, "48 kHz and unsignalled use the 24 kHz core");
    CHECK(cmmbAacCoreSrIdx(4) == 7 && cmmbAacCoreSrIdx(3) == 8, "other signalled rates change the core index");
    return testSummary("cmmb_adts");
}
