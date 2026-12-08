// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Packets and pictures of the reference SSDV program (tests/ssdv/data: *.jpg went in, *.bin and *.dec.jpg came out). Its packets check and
// give its picture, and so do ours made from the same JPEG. The reference keeps run-of-16-zeros codes in front of an end of block where
// quantising has emptied the tail of a block; we do not write them. Where a picture has none (exact), packets and file match byte for byte
// (the last packet only up to the filler after the picture data).
#include "dect2/ssdv/ssdv_proto.h"
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include "../common/test_util.h"
using namespace dect2;

static std::vector<uint8_t> load(const std::string& name) {
    const std::string here = __FILE__;
    std::ifstream f(here.substr(0, here.find_last_of("/\\")) + "/data/" + name, std::ios::binary);
    return std::vector<uint8_t>(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}

static bool samePicture(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    ssdv::Rgb x, y;
    return ssdv::decodeJpeg(a.data(), a.size(), x) && ssdv::decodeJpeg(b.data(), b.size(), y) && x.w == y.w && x.h == y.h && x.rgb == y.rgb;
}

int main() {
    struct Case { const char* bin; const char* src; int id, quality, mode; bool noFec, exact; };
    const Case cases[] = {
        {"a", "a", 7, 4, 0, false, false}, {"big", "big", 7, 4, 0, false, true}, {"big_nofec", "big", 8, 4, 0, true, true},
        {"m440", "m440", 7, 4, 1, false, false}, {"m422", "m422", 7, 4, 2, false, false}, {"m444", "m444", 7, 4, 3, false, false},
        {"q0", "a", 0, 0, 0, false, false}, {"q1", "a", 1, 1, 0, false, false}, {"q2", "a", 2, 2, 0, false, false}, {"q3", "a", 3, 3, 0, false, false},
        {"q5", "a", 5, 5, 0, false, true}, {"q6", "a", 6, 6, 0, false, true}, {"q7", "a", 7, 7, 0, false, true}};
    for (const Case& c : cases) {
        const std::vector<uint8_t> bin = load(std::string(c.bin) + ".bin"), want = load(std::string(c.bin) + ".dec.jpg");
        CHECK(!bin.empty() && bin.size() % ssdv::kPktSize == 0 && !want.empty(), "%s: vectors missing", c.bin);
        const size_t n = bin.size() / ssdv::kPktSize;
        const auto ours = ssdv::encodePackets(load(std::string(c.src) + ".jpg"), "ONAIR", c.id, c.quality, c.noFec);
        CHECK(ours.size() == n, "%s: %zu packets, the reference has %zu", c.bin, ours.size(), n);
        ssdv::Assembler as;
        for (size_t i = 0; i < n; i++) {
            std::array<uint8_t, ssdv::kPktSize> p;
            std::memcpy(p.data(), &bin[i * ssdv::kPktSize], ssdv::kPktSize);
            int e = -1; ssdv::Info in;
            CHECK(ssdv::check(p.data(), &e, &in) && e == 0 && in.call == "ONAIR" && in.imageId == c.id && in.quality == c.quality && in.mcuMode == c.mode && in.type == (c.noFec ? 1 : 0), "%s packet %zu: header", c.bin, i);
            as.add(p.data());
            if (!c.exact || i >= ours.size()) continue;
            if (i + 1 < n) CHECK(ours[i] == p, "%s packet %zu differs from the reference", c.bin, i);
            else CHECK(std::memcmp(ours[i].data(), p.data(), 15) == 0, "%s: last header differs", c.bin);
        }
        CHECK(as.complete() && samePicture(as.jpeg(), want) && (!c.exact || as.jpeg() == want), "%s: picture differs from the reference decoder's", c.bin);
        // our own packets, last one included, rebuild the same picture
        ssdv::Assembler mine;
        for (auto p : ours) { CHECK(ssdv::check(p.data(), nullptr, nullptr), "%s: own packet refused", c.bin); mine.add(p.data()); }
        CHECK(samePicture(mine.jpeg(), want), "%s: own packets give another picture", c.bin);
        // damaged reference packets are repaired to the same bytes
        if (!c.noFec) {
            std::array<uint8_t, ssdv::kPktSize> p, d;
            std::memcpy(p.data(), bin.data(), ssdv::kPktSize);
            d = p;
            for (int k = 0; k < 16; k++) d[(size_t)(1 + k * 16)] ^= 0xA5;
            int e = 0;
            CHECK(ssdv::check(d.data(), &e, nullptr) && e == 16 && d == p, "%s: 16 errors, corrected %d", c.bin, e);
        }
    }
    const std::pair<int, const char*> calls[] = {{0, "012345"}, {1, "6789AB"}, {2, "CDEFGH"}, {3, "IJKLMN"}, {4, "OPQRST"}, {5, "UVWXYZ"}, {7, "ABC-XY"}, {8, "A-B"}};
    const char* sent[] = {"012345", "6789AB", "CDEFGH", "IJKLMN", "OPQRST", "UVWXYZ", "abc-xy", "A B"};
    for (size_t i = 0; i < 8; i++) {
        std::vector<uint8_t> bin = load("call" + std::to_string(calls[i].first) + ".bin");
        CHECK(bin.size() == ssdv::kPktSize, "call vector missing");
        if (bin.size() != ssdv::kPktSize) continue;
        CHECK(ssdv::header(bin.data()).call == calls[i].second, "callsign reads %s", ssdv::header(bin.data()).call.c_str());
        const auto ours = ssdv::encodePackets(load("tiny.jpg"), sent[i], 1, 4, false);
        CHECK(ours.size() == 1 && std::memcmp(ours[0].data(), bin.data(), 15) == 0, "callsign %s encodes differently", sent[i]);
    }
    return testSummary("ssdv_vectors");
}
