// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/uat/uat_proto.h"
#include "dect2/uat/uat_decode_c.h"
#include "dect2/uat/uat_frame.h"
#include "dect2/uat/uat_fec.h"
#include <cstdio>
#include <cstring>
#include <vector>

using namespace dect2;
#include "../common/test_util.h"

static void testFecVector() {
    init_fec();
    uint8_t buf[UAT_SHORT_FRAME_BYTES];
    const char* hex = "FF8196782DD44238C1453855F89980C7524F5970940ED83AD89CE7A9BEF8761BBCD9FCC817D82E2D1ACF90CA78DA3C49";
    for (int i = 0; i < UAT_SHORT_FRAME_BYTES; i++) {
        const int hi = hex[i * 2] >= 'A' ? hex[i * 2] - 'A' + 10 : hex[i * 2] - '0';
        const int lo = hex[i * 2 + 1] >= 'A' ? hex[i * 2 + 1] - 'A' + 10 : hex[i * 2 + 1] - '0';
        buf[i] = (uint8_t)((hi << 4) | lo);
    }
    int rs = -1;
    const int ft = correct_adsb_frame(buf, &rs);
    CHECK(ft == 1 && rs >= 0 && rs <= 6, "DO-282 short frame FEC ft=%d rs=%d", ft, rs);
    uat_adsb_mdb mdb;
    memset(&mdb, 0, sizeof mdb);
    uat_decode_adsb_mdb(buf, &mdb);
    CHECK(mdb.has_sv && mdb.position_valid, "decoded SV position");
    CHECK(mdb.address == 0x7E6987, "address %06X", mdb.address);
}

// k data bytes and their parity; seed varies the content, `type` sets the payload type of the first byte
static std::vector<uint8_t> codeWord(int k, unsigned seed, int type) {
    std::vector<uint8_t> w((size_t)k);
    for (auto& v : w) { seed = seed * 1103515245u + 12345u; v = (uint8_t)(seed >> 16); }
    w[0] = (uint8_t)((type << 3) | (w[0] & 7));
    uint8_t par[32];
    const int np = uat_fec_parity(w.data(), k, par);
    w.insert(w.end(), par, par + np);
    return w;
}

// damages `count` distinct bytes (a step of 7 repeats no position of a 30, 48 or 92 byte word)
static std::vector<int> damage(uint8_t* w, int n, int count, int seed) {
    std::vector<int> at;
    for (int i = 0; i < count; i++) {
        const int p = (seed + i * 7) % n;
        w[p] ^= (uint8_t)(1 + (seed + i * 31) % 255);
        at.push_back(p);
    }
    return at;
}

// the codes of DO-282 against a valid basic frame: 18 data bytes give its 12 parity bytes
static void testFecParity() {
    const char* hex = "007E6987D2D74238C1453855F89980C7524F5970940ED83AD89CE7A9BEF8";
    uint8_t w[UAT_SHORT_FRAME_BYTES], par[32];
    for (int i = 0; i < UAT_SHORT_FRAME_BYTES; i++) {
        unsigned v = 0;
        sscanf(hex + i * 2, "%2x", &v);
        w[i] = (uint8_t)v;
    }
    CHECK(uat_fec_parity(w, UAT_SHORT_FRAME_DATA_BYTES, par) == 12, "parity length");
    CHECK(memcmp(par, w + UAT_SHORT_FRAME_DATA_BYTES, 12) == 0, "parity of the DO-282 frame");
    CHECK(uat_fec_parity(w, 17, par) == 0, "unknown block length");
}

static void testFecLimits() {
    for (int seed = 0; seed < 100; seed++) {
        for (int longFrame = 0; longFrame < 2; longFrame++) {
            const int k = longFrame ? UAT_LONG_FRAME_DATA_BYTES : UAT_SHORT_FRAME_DATA_BYTES;
            const std::vector<uint8_t> good = codeWord(k, (unsigned)seed, longFrame);
            const int n = (int)good.size(), t = (n - k) / 2;
            for (int errors = 0; errors <= t + 1; errors++) {
                uint8_t buf[UAT_LONG_FRAME_BYTES] = {};
                memcpy(buf, good.data(), good.size());
                damage(buf, n, errors, seed);
                int rs = -1;
                const int ft = correct_adsb_frame(buf, &rs);
                if (errors <= t)
                    CHECK(ft == 1 + longFrame && rs == errors && memcmp(buf, good.data(), good.size()) == 0, "n=%d errors=%d ft=%d rs=%d", n, errors, ft, rs);
                else
                    CHECK(ft == -1 || memcmp(buf, good.data(), good.size()) != 0, "n=%d: %d errors cannot be corrected", n, errors);
            }
            // erasures: two of them and as many errors as the other roots allow
            uint8_t buf[UAT_LONG_FRAME_BYTES] = {};
            memcpy(buf, good.data(), good.size());
            const std::vector<int> at = damage(buf, n, 2 + (n - k - 2) / 2, seed);
            int rs = -1;
            const int ft = correct_adsb_frame_eras(buf, at.data(), 2, at.data(), 2, &rs);
            CHECK(ft == 1 + longFrame && rs == (int)at.size() && memcmp(buf, good.data(), good.size()) == 0, "n=%d erasures ft=%d rs=%d", n, ft, rs);
        }

        const std::vector<uint8_t> up = codeWord(UAT_UPLINK_BLOCK_DATA_BYTES, (unsigned)seed + 1000u, 1);
        CHECK((int)up.size() == UAT_UPLINK_BLOCK_BYTES, "uplink block length");
        std::vector<uint8_t> w = up;
        damage(w.data(), UAT_UPLINK_BLOCK_BYTES, 10, seed);
        CHECK(correct_uplink_block_eras(w.data(), nullptr, 0) == 10 && w == up, "uplink 10 errors");
        w = up;
        damage(w.data(), UAT_UPLINK_BLOCK_BYTES, 11, seed);
        const std::vector<uint8_t> bad = w;
        CHECK(correct_uplink_block_eras(w.data(), nullptr, 0) == -1 && w == bad, "uplink 11 errors fail, block untouched");
        w = up;
        const std::vector<int> at = damage(w.data(), UAT_UPLINK_BLOCK_BYTES, 20, seed);
        CHECK(correct_uplink_block_eras(w.data(), at.data(), 20) == 20 && w == up, "uplink 20 erasures");
    }
}

static void testDecodeFrame() {
    UatRawFrame raw;
    raw.uplink = false;
    raw.dataBytes = UAT_SHORT_FRAME_DATA_BYTES;
    raw.timeSec = 1.0;
    const char* expect = "007E6987D2D74238C1453855F89980C7524F";
    for (int i = 0; i < UAT_SHORT_FRAME_DATA_BYTES; i++) {
        const int hi = expect[i * 2] >= 'A' ? expect[i * 2] - 'A' + 10 : expect[i * 2] - '0';
        const int lo = expect[i * 2 + 1] >= 'A' ? expect[i * 2 + 1] - 'A' + 10 : expect[i * 2 + 1] - '0';
        raw.data[i] = (uint8_t)((hi << 4) | lo);
    }
    UatDecoded out;
    CHECK(uatDecodeFrame(raw, out), "decode");
    CHECK(out.kind == UatDecoded::Kind::Adsb && out.ac.hasPos, "adsb position");
    CHECK(out.ac.icao == 0x7E6987, "icao");
}

static void testRawLine() {
    UatRawFrame r;
    r.dataBytes = 4; r.data[0] = 0x00; r.data[1] = 0x7E; r.data[2] = 0x69; r.data[3] = 0x87;
    CHECK(uatRawLine(r) == "-007E6987;", "downlink line %s", uatRawLine(r).c_str());
    r.rsErrors = 3;
    CHECK(uatRawLine(r) == "-007E6987;rs=3;", "downlink with rs %s", uatRawLine(r).c_str());
    r.uplink = true; r.rsErrors = 0;
    CHECK(uatRawLine(r) == "+007E6987;", "uplink line %s", uatRawLine(r).c_str());
}

int main() {
    testRawLine();
    testFecVector();
    testFecParity();
    testFecLimits();
    testDecodeFrame();
    if (fails) { printf("%d failures\n", fails); return 1; }
    printf("uat proto OK\n");
    return 0;
}
