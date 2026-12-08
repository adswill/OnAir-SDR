// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Framing, CRC and LBJ pairing edge cases.
#include "dect2/lbj/lbj_proto.h"
#include "dect2/railway/railway_gen.h"
#include "dect2/railway/railway_rx.h"
#include "../common/test_util.h"
#include <string>
using namespace dect2;
using namespace dect2::railway;

static std::vector<uint8_t> klwFrame(const std::vector<uint8_t>& payload) {
    auto f = demoFrame(Protocol::Klw);
    f.resize(11);
    f[1] = uint8_t(payload.size() + 11);
    f[10] = uint8_t(payload.size());
    f.insert(f.end(), payload.begin(), payload.end());
    const auto c = crc16(f.data(), f.size());
    f.push_back(uint8_t(c >> 8));
    f.push_back(uint8_t(c));
    return f;
}

static std::vector<Message> find(const std::vector<uint8_t>& bits, FrameFinder& finder) {
    std::vector<Message> out;
    for (auto b : bits) finder.feed(b != 0, out);
    return out;
}

static lbj::Page page(uint32_t address, const std::string& text) {
    lbj::Page p;
    p.ric = address;
    p.digits = text;
    return p;
}

int main() {
    Message m;
    // an odd length has a padding byte that is not part of the frame
    const auto odd = klwFrame({0x12, 0x34, 0, 0x24, 0xFF, 0xFF});
    CHECK(odd.size() % 2 == 1, "odd frame");
    FrameFinder a;
    auto found = find(airBits(odd), a);
    CHECK(found.size() == 1 && found[0].raw == odd && a.syncWords >= 1, "padded frame");
    // two errors in the sync word are accepted, three are not
    auto bits = airBits(odd);
    bits[160] ^= 1;
    bits[175] ^= 1;
    FrameFinder b;
    CHECK(find(bits, b).size() == 1, "sync with two errors");
    bits[190] ^= 1;
    FrameFinder c;
    CHECK(find(bits, c).empty(), "sync with three errors");
    // lengths and codes that do not belong to a layout
    CHECK(!parseFrame(klwFrame(std::vector<uint8_t>(12, 0)), m) && m.raw.empty(), "unknown KLW length");
    CHECK(!parseFrame(klwFrame({0x23, 0x90, 0x03, 0x75, 0, 0x92, 0x12, 0x34, 0x56, 0xFF, 0xFF, 0x26, 0x10, 0x20, 0x12, 0x34, 0x56}), m), "17 bytes needs a clock command");
    CHECK(parseFrame(klwFrame({0x12, 0x34, 0x56, 0x78, 0, 0x92, 0xAA, 0xAA, 0xA0, 0x04, 0x86}), m) && m.tailId.empty() && m.locomotive == "1234" && m.extra == "5678aaaaa0", "11 bytes without a tail ID");
    auto tdcs = demoFrame(Protocol::Tdcs);
    tdcs[15] = 0x01;
    const auto crc = crc16(tdcs.data(), tdcs.size() - 2);
    tdcs[tdcs.size() - 2] = uint8_t(crc >> 8);
    tdcs.back() = uint8_t(crc);
    CHECK(!parseFrame(tdcs, m), "unprintable train prefix");

    RailwayReceiver rx(Protocol::Klw);
    CHECK(!rx.loadResults("cir1\n1\t0\tzz\n") && !rx.loadResults("cir1\n1\t259\t00\n") && !rx.loadResults("cir2\n"), "bad results");
    CHECK(rx.loadResults("cir1\n") && !rx.ready(), "empty results");
    rx.configure(96000);
    CHECK(!rx.ready() && !makeRailwaySynth(SynthConfig(), 96000, Protocol::Klw), "rate too low");

    // LBJ pairing
    const std::string detail = "204U2390093130U-(2 9U- (-(202011720927939053465000";
    const auto basic = page(lbj::kAddrBasic, "123 23 123");
    lbj::LbjSessionState st;
    LbjMessage o;
    lbj::parsePage(basic, 1, st, o);
    CHECK(lbj::parsePage(page(lbj::kAddrDetail, detail), 6, st, o) && o.paired && o.timeSec == 6 && o.address == lbj::kAddrDetail, "5 s is inside the window");
    lbj::parsePage(basic, 10, st, o);
    CHECK(!lbj::parsePage(page(1000, "1"), 11, st, o) && st.rejected == 0, "foreign address");
    CHECK(lbj::parsePage(page(lbj::kAddrDetail, detail), 12, st, o) && !o.paired, "a foreign page breaks the pair");
    CHECK(lbj::parsePage(page(lbj::kAddrBasic, "456 23 123"), 20, st, o) && !o.paired, "old detail");
    lbj::parsePage(basic, 21, st, o);
    CHECK(lbj::parsePage(page(lbj::kAddrDetail, detail), 22, st, o) && o.train == "K123", "the newest basic pairs");
    CHECK(!lbj::parsePage(page(lbj::kAddrBasic, "----- --- -----"), 30, st, o) && st.rejected == 0 && st.emptyFrames == 1, "blank page");
    auto lost = page(lbj::kAddrDetail, detail);
    lost.missing = 1;
    CHECK(!lbj::parsePage(lost, 31, st, o) && st.rejected == 1, "detail with a lost word");
    const std::string both = lbj::formatBasic("123", 23, 123) + detail;
    CHECK(lbj::parsePage(page(lbj::kAddrBasic, both), 40, st, o) && o.paired && o.train == "K123" && o.address == lbj::kAddrDetail && o.positionValid, "combined page");
    CHECK(lbj::parsePage(basic, 41, st, o) && !o.paired, "nothing pending after a combined page");
    return testSummary("test_railway_cases");
}
