// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Seeded mutation run of the UAT message decoder, meant for DECT2_SANITIZE=ON: downlink and uplink decodes of any bytes
// (full-size buffers, as the callers have) must never crash or hang. Also a libFuzzer target with -DONAIR_LIBFUZZER.
#include "dect2/uat/uat_msg.h"
#include "dect2/uat/uat_frame.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

static void one(const uint8_t* d, size_t n) {
    uint8_t f[UAT_UPLINK_FRAME_BYTES];
    memset(f, 0, sizeof f);
    memcpy(f, d, n < sizeof f ? n : sizeof f);
    dect2::UatDownlink a;
    dect2::uatDecodeDownlink(f, a);
    dect2::UatUplink u;
    dect2::uatDecodeUplink(f, u);
    for (const auto& fr : u.frames) {
        if (fr.offset < 0 || fr.length < 0 || fr.offset + fr.length > dect2::kUatAppDataBytes) abort();
        if (fr.fisb && (fr.payloadOffset < fr.offset || fr.payloadLength < 0 || fr.payloadOffset + fr.payloadLength > fr.offset + fr.length)) abort();
    }
}

#ifdef ONAIR_LIBFUZZER
extern "C" int LLVMFuzzerTestOneInput(const uint8_t* d, size_t n) { one(d, n); return 0; }
#else
int main() {
    const char* it = getenv("ONAIR_FUZZ_ITERS");
    const long iters = it ? atol(it) : 50000;
    std::mt19937 g(4242);
    for (long i = 0; i < iters; i++) {
        std::vector<uint8_t> s(UAT_UPLINK_FRAME_DATA_BYTES);
        for (auto& b : s) b = (uint8_t)(g() % 3 ? g() : (g() & 1 ? 0xFF : 0));
        if (g() % 2) s[6] |= 0x20;
        s.resize(g() % 2 ? s.size() : g() % s.size());
        one(s.data(), s.size());
    }
    printf("fuzz_uat_proto: %ld inputs, no crash\n", iters);
    return 0;
}
#endif
