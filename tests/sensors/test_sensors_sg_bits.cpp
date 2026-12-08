// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Bit rows and checksum helpers of the sub-GHz engine.
#include "dect2/sensors/subghz_check.h"
#include <cstring>
#include "../common/test_util.h"
using namespace dect2::subghz;

static Row row(const char* bits) { Row r; for (const char* p = bits; *p; p++) r.push(*p == '1'); return r; }
static std::string str(const Row& r) { std::string s; for (unsigned i = 0; i < r.size(); i++) s += r.bit(i) ? '1' : '0'; return s; }

int main() {
    // the usual check string "123456789" against catalogued CRCs without final XOR
    const uint8_t* m = (const uint8_t*)"123456789";
    CHECK(crc8(m, 9, 0x07, 0) == 0xf4, "crc8 %02x", crc8(m, 9, 0x07, 0));
    CHECK(crc8Reflected(m, 9, 0x31, 0) == 0xa1, "crc8 reflected %02x", crc8Reflected(m, 9, 0x31, 0));
    CHECK(crc16(m, 9, 0x1021, 0xffff) == 0x29b1, "crc16");
    CHECK(crc16(m, 9, 0x1021, 0) == 0x31c3, "crc16 xmodem");
    CHECK(crc16Lsb(m, 9, 0xa001, 0) == 0xbb3d, "crc16 arc");
    CHECK(crc16Lsb(m, 9, 0x8408, 0xffff) == 0x6f91, "crc16 mcrf4xx");
    CHECK(crc7(m, 9, 0x09, 0) == 0x75, "crc7 %02x", crc7(m, 9, 0x09, 0));

    // digests, worked by hand: a single 0x80 byte adds the key once, 0x40 the key after one step
    const uint8_t hi = 0x80, second = 0x40, lo = 0x01, two[2] = {0x80, 0x00};
    CHECK(lfsrDigest8(&hi, 1, 0x98, 0x3e) == 0x3e, "digest first bit");
    CHECK(lfsrDigest8(&second, 1, 0x98, 0x3e) == 0x1f, "digest second bit");
    CHECK(lfsrDigest8Reflect(&lo, 1, 0x31, 0x5a) == 0x5a, "reflect digest first bit");
    CHECK(lfsrDigest16(&hi, 1, 0x8810, 0xabcd) == 0xabcd, "digest16");
    CHECK(lfsrDigest8Reverse(two, 2, 0x98, 0x3e) != 0x3e && lfsrDigest8(two, 2, 0x98, 0x3e) == 0x3e, "byte order");

    CHECK(parity8(0x07) == 1 && parity8(0x03) == 0, "parity");
    const uint8_t v[3] = {0x12, 0x34, 0xff};
    CHECK(xorBytes(v, 3) == 0xd9 && sumBytes(v, 3) == 0x145 && sumNibbles(v, 3) == 40, "sums");
    CHECK(reverse8(0x01) == 0x80 && reverse8(0xd2) == 0x4b && reverseNibbles(0x12) == 0x84 && reverse32(1) == 0x80000000u, "reversal");

    uint8_t ibm[8] = {0}, ccitt[8] = {0};
    whitenIbm(ibm, 8);
    whitenCcitt(ccitt, 8);
    const uint8_t wantIbm[8] = {0xff, 0xe1, 0x1d, 0x9a, 0xed, 0x85, 0x33, 0x24}, wantCcitt[8] = {0xff, 0x87, 0xb8, 0x59, 0xb7, 0xa1, 0xcc, 0x24};
    CHECK(!memcmp(ibm, wantIbm, 8), "ibm whitening %02x %02x %02x", ibm[0], ibm[1], ibm[2]);
    CHECK(!memcmp(ccitt, wantCcitt, 8), "ccitt whitening");

    // line codes
    CHECK(str(unstuff4b1s(row("10101" "00111" "11110" "00001"))) == "10100011", "4b1s");
    CHECK(uart8n1(row("0100000101" "0010000101" "0111111110")) == (std::vector<uint8_t>{0x41, 0x42}), "8n1 stops at a bad stop bit");
    CHECK(uart8n2(row("111" "01000000011")) == std::vector<uint8_t>{0x01}, "8n2");
    CHECK(uart8o1(row("1" "00000001" "1" "0")) == std::vector<uint8_t>{0x01}, "8o1");
    CHECK(uart8o1(row("1" "00000001" "0" "0")).empty(), "8o1 parity");
    CHECK(str(symbolDecode(row("111" "10" "110" "10" "0"), row("10"), row("110"), row("111"))) == "010", "symbols");

    // rows
    Row a = row("1011001110");
    CHECK(a.hex() == "b38" && a.code() == "{10}b38", "hex %s", a.hex().c_str());
    CHECK(a.byteAt(2) == 0xce && a.extract(2, 4) == std::vector<uint8_t>{0xc0}, "extract");
    CHECK(a.find(row("0011")) == 4 && a.find(row("0011"), 5) == a.size() && a.find(row("11111111111")) == a.size(), "find");
    Row b = a;
    b.invert();
    CHECK(str(b) == "0100110001" && b.bytes()[1] == 0x40, "invert keeps the padding clear");
    b = row("0011");
    b.nrzsDecode();
    CHECK(str(b) == "1101", "nrz-s %s", str(b).c_str());
    b = row("0011");
    b.nrzmDecode();
    CHECK(str(b) == "0010", "nrz-m");
    b = row("1000000011");
    b.reflectBytes();
    CHECK(str(b) == "0000000111", "reflect %s", str(b).c_str());
    Row out;
    CHECK(row("011001" "11" "01").manchesterDecode(0, out) == 6 && str(out) == "101", "manchester");
    out.clear();
    CHECK(row("11" "01" "00" "00").diffManchesterDecode(0, out) == 6 && str(out) == "101", "diff manchester %s", str(out).c_str());
    out.clear();
    CHECK(row("01" "1").manchesterDecode(0, out) == 4 && str(out) == "10", "manchester pair past the end %s", str(out).c_str());
    out.clear();
    CHECK(row("1" "00" "11").diffManchesterDecode(0, out) == 5 && str(out) == "11", "diff manchester starting a bit early %s", str(out).c_str());
    out.clear();
    CHECK(row("10" "11").diffManchesterDecode(0, out, 2) == 4 && str(out) == "01", "diff manchester leading zero %s", str(out).c_str());

    BitRows rows;
    CHECK(BitRows::parse("{24}0xa9878c", rows) && rows.size() == 1 && rows[0].size() == 24, "parse");
    CHECK(BitRows::parse("{36}6a80d6f2f/{36}6a80d6f2f {36}6a80d6f2f{5}ff", rows) && rows.size() == 5 && rows[1].empty() && rows[4].size() == 5, "parse rows");
    CHECK(rows.countEqual(0) == 3 && rows.findRepeated(3, 36) == 0 && rows.findRepeated(4, 1) == -1, "repeats");
    CHECK(rows.code() == "{36}6a80d6f2f/{0}0/{36}6a80d6f2f/{36}6a80d6f2f/{5}f8", "print %s", rows.code().c_str());
    CHECK(BitRows::parse("ab/ac/a", rows) && rows.findRepeatedPrefix(3, 4) == 0 && rows.findRepeatedPrefix(2, 8) == -1, "prefix");
    CHECK(BitRows::parse("/{8}ab/", rows) && rows.size() == 4 && rows[2].size() == 8 && rows[3].empty(), "slashes at the ends");
    CHECK(!BitRows::parse("{4", rows) && !BitRows::parse("zz", rows), "bad text");

    BitRows many;
    for (int i = 0; i < 60; i++) { many.addRow(); many.addBit(1); }
    CHECK(many.size() == kMaxRows && many[kMaxRows - 1].size() == 1, "row limit");
    BitRows longRow;
    for (unsigned i = 0; i < 3000; i++) longRow.addBit((i * 7 / 3) & 1);
    for (int i = 0; i < 60; i++) longRow.addRow();
    CHECK(longRow[0].size() == 3000 && longRow.size() == kMaxRows - 2, "a long row takes three slots, %u rows", longRow.size());
    BitRows noise;
    for (int i = 0; i < 480; i++) noise.addBit(1);
    CHECK(noise[0].size() == 240, "noise cut");
    BitRows sync;
    sync.addSync();
    sync.addSync();
    sync.addBit(1);
    sync.addSync();
    CHECK(sync.size() == 2 && sync[0].syncs() == 2 && sync[1].syncs() == 1, "sync marks");

    return testSummary("sensors_sg_bits");
}
