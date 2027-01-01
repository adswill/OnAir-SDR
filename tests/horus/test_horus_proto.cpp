// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Project Horus protocol layer: the CRC and the packet layout against the test packet and test sentence published on the
// horusdemodlib wiki ("5 Customising a Horus Binary v2 Packet"), the custom field worked example from the same page, Golay
// correction, the layer 2 frame round trip with bit errors, the tables and the RTTY sentence parser.
#include "dect2/horus/horus_proto.h"
#include "dect2/horus/horus_tel.h"
#include "../common/test_util.h"
#include <cstring>
#include <random>
#include <cstdlib>
#include <string>
using namespace dect2::horus;

static std::vector<uint8_t> hex(const char* h) {
    std::vector<uint8_t> v;
    for (size_t i = 0; h[i] && h[i + 1]; i += 2) { char b[3] = {h[i], h[i + 1], 0}; v.push_back((uint8_t)strtoul(b, nullptr, 16)); }
    return v;
}

int main() {
    // the wiki's test sentence and its CRC
    CHECK(crc16(std::string("4FSKTEST-V2,95,12:34:56,0.00000,0.00000,0,0,0,0,0.00,1,1.234568,3.92,12.3,12.34")) == 0xBBDB, "UKHAS sentence CRC");

    // the wiki's test packet: CRC little-endian at bytes 30..31, ID 256, sequence 95, 12:34:56
    const auto pkt = hex("00015F000C223800000000000000000000000000000152069E3FC87BD20429BE");
    CHECK(pkt.size() == 32, "test packet length");
    Tables t;
    CHECK(parseIdList(defaultIdList(), t.ids) == 0 && t.ids[256] == "4FSKTEST-V2", "default ID list");
    // the decoded line on the wiki was made with these custom fields (B f B B H), not with the RS41ng default entry
    std::string err;
    CHECK(parseCustomFields("{\"4FSKTEST-V2\": {\"comment\": \"test\", \"struct\": \"<BfBBH\", \"fields\": [[\"a\",\"none\"],[\"b\",\"none\"],[\"c\",\"battery_5v_byte\"],[\"d\",\"divide_by_10\"],[\"e\",\"divide_by_100\"]]}}", t.formats, &err), "custom fields JSON: %s", err.c_str());
    Packet p;
    CHECK(parseBinary(pkt.data(), 32, t, p), "test packet CRC");
    CHECK(p.kind == 2 && p.payloadId == 256 && p.callsign == "4FSKTEST-V2" && p.seq == 95 && p.hour == 12 && p.minute == 34 && p.second == 56, "test packet header");
    CHECK(p.sentence == "$$4FSKTEST-V2,95,12:34:56,0.00000,0.00000,0,0,0,0,0.00,1,1.234568,3.92,12.3,12.34*BBDB", "the wiki's decoded line: %s", p.sentence.c_str());
    auto bad = pkt; bad[5] ^= 1;
    CHECK(!parseBinary(bad.data(), 32, t, p), "a flipped bit fails the CRC");

    // the wiki's worked example for the RS41ng default fields: 12014AFE0048040000 -> 2.74, -43.8, 0, 109.6
    std::map<std::string, CustomFormat> def;
    CHECK(parseCustomFields(defaultCustomFields(), def, &err) && def.count("4FSKTEST-V2"), "default custom field list");
    const auto cb = hex("12014AFE0048040000");
    const auto cf = applyFormat(def["4FSKTEST-V2"], cb.data(), 9);
    CHECK(cf.size() == 4 && cf[0].second == "2.74" && cf[1].second == "-43.8" && cf[2].second == "0" && cf[3].second == "109.6", "worked example");
    CHECK(cf.size() == 4 && cf[0].first == "ascent_rate" && cf[3].first == "ext_pressure", "field names");

    // Golay: every pattern of up to 3 errors is corrected
    std::mt19937 rng(7);
    int golayFails = 0;
    for (int k = 0; k < 4000; k++) {
        const uint32_t d = rng() & 0xFFF, c = golayEncode(d);
        uint32_t e = 0;
        const int ne = k % 4;
        auto bits = [](uint32_t v) { int n = 0; for (; v; v &= v - 1) n++; return n; };
        while (bits(e) < ne) e |= 1u << (rng() % 23);
        int fx = 0;
        if (golayDecode(c ^ e, &fx) != d || fx != ne) golayFails++;
    }
    CHECK(golayFails == 0, "Golay corrects up to 3 errors (%d failures)", golayFails);

    // layer 2: sizes, and a round trip through the interleaver and scrambler with Golay-correctable errors
    CHECK(frameBytes(22) == 45 && frameBytes(32) == 65, "frame sizes 45 / 65");
    CHECK(interleaverStep(43) == 337 && interleaverStep(63) == 389, "interleaver constants");
    for (int v = 1; v <= 2; v++) {
        Packet q; q.payloadId = v == 2 ? 300 : 7; q.seq = 1234; q.hour = 1; q.minute = 2; q.second = 3; q.lat = 54.9; q.lon = 23.9; q.altM = 12345; q.speedKmh = 40; q.sats = 9; q.tempC = -40; q.battV = 3.3;
        const auto pl = buildBinary(q, v);
        auto fr = encodeFrame(pl.data(), (int)pl.size());
        CHECK(fr.size() == (size_t)frameBytes((int)pl.size()) && fr[0] == 0x24 && fr[1] == 0x24, "frame v%d starts with the unique word", v);
        std::vector<uint8_t> out(pl.size());
        int fx = -1;
        decodeFrame(fr.data() + 2, (int)pl.size(), out.data(), &fx);
        CHECK(out == pl && fx == 0, "clean round trip v%d", v);
        for (int i = 0; i < 6; i++) { const int b = (int)(rng() % ((fr.size() - 2) * 8)); fr[2 + b / 8] ^= uint8_t(1 << (b % 8)); }
        decodeFrame(fr.data() + 2, (int)pl.size(), out.data(), &fx);
        Packet r;
        CHECK(parseBinary(out.data(), (int)out.size(), t, r) && r.seq == 1234 && r.altM == 12345 && r.tempC == -40, "round trip v%d with 6 bit errors (%d corrected)", v, fx);
    }

    // #835: bit-for-bit interoperability with horusdemodlib horus_l2.c when (8 * n) % 12 != 0 (partial final Golay codeword)
    {
        // OnAir 5.9 transmitted a different parity word for this valid v1 payload.
        const auto oldV1 = hex("2424402B303C041DC5C9D336FDC6CD96D4EF7F2C2811D88C5A81FB2A477BC1FAD0419435CBC45EDF7CD9605A98");
        const auto payload = hex("000000000000000000000000000000000000449B6205");
        std::vector<uint8_t> restored(22);
        int oldFixes = -1;
        decodeFrame(oldV1.data() + 2, 22, restored.data(), &oldFixes);
        CHECK(restored == payload && oldFixes == 0, "read an OnAir 5.9 partial word");
        const auto standard = encodeFrame(payload.data(), 22);
        decodeFrame(standard.data() + 2, 22, restored.data(), &oldFixes);
        CHECK(standard != oldV1 && restored == payload && oldFixes == 0, "prefer the standard partial word");

        const auto refV2 = hex("242448FB1024ACDD87EBA214AFEBC9947F0AFF2E2B14DE44D3A46B0323C895B9F4D35C1149D014575ADC02FA1D3B6232D92D793C9281A516F032E6A541B3E922D7");
        CHECK(encodeFrame(pkt.data(), 32) == refV2, "wiki v2 frame matches horus_l2.c bit-for-bit");
        std::vector<uint8_t> dec(32);
        int fx = -1;
        decodeFrame(refV2.data() + 2, 32, dec.data(), &fx);
        CHECK(dec == pkt && fx == 0, "decode horus_l2.c wiki v2 frame (fx=%d)", fx);

        std::vector<uint8_t> v1(22); for (int i = 0; i < 22; i++) v1[i] = (uint8_t)(0x11 + i * 7); v1[21] = 0xA7;
        const auto refV1 = hex("2424CF621FC3938C8835810E1F4D9491B0FC765FEF23EFE64AA3ADF2AB45D383C70ECF1B0A0C10DB742416D339");
        CHECK(encodeFrame(v1.data(), 22) == refV1, "v1 (22B, rem=8) frame matches horus_l2.c bit-for-bit");
        std::vector<uint8_t> dec1(22);
        decodeFrame(refV1.data() + 2, 22, dec1.data(), &fx);
        CHECK(dec1 == v1 && fx == 0, "decode horus_l2.c v1 frame (fx=%d)", fx);

        std::vector<uint8_t> v3(64); for (int i = 0; i < 64; i++) v3[i] = (uint8_t)(0x23 + i * 13); v3[63] = 0xCD;
        const auto refV3 = hex("242499C959BEEB2FC043824FC86488508389031C65A1338C796FC87CC427ECBA8EC5A68713ADBD53AF6D37001ED79B51D769D78E5D3ECAB561C32E7F92C3E9984ACC92C9C5F5E98EEC6F0610B0AE8C32E764AC793C90C4479C1037B7D876E330ACE1B9D5B3BFB08545C007D3AC49A0BA7FB14867A821B9DDE3AB92628EC1");
        CHECK(encodeFrame(v3.data(), 64) == refV3, "v3 (64B, rem=8) frame matches horus_l2.c bit-for-bit");
        std::vector<uint8_t> dec3(64);
        decodeFrame(refV3.data() + 2, 64, dec3.data(), &fx);
        CHECK(dec3 == v3 && fx == 0, "decode horus_l2.c v3-64 frame (fx=%d)", fx);

        std::vector<uint8_t> v4(128); for (int i = 0; i < 128; i++) v4[i] = (uint8_t)(0x35 + i * 29); v4[127] = 0xB6;
        const auto refV4 = hex("2424DB0C80D6F5A82986D6C4637D1FFFD0DC89DD618F937115AF57E47B0760F3DCA0BE99BBD53A545D67666C1D01EC5EF4A190F1E849A078D0539D2BE51A55851A8C5FBC85D34D81A4CD79916FCA465B4C11F8454CA73CE9B2E7E5AAC6DFF9CD7F5C58DFD2745755D167CC743FFF9B68D7DBFDC1926D0B06CB8AC92439C05EA024B905A2F8EC60DC96857A2E885AD99770A0935F8C4AA0F26E88104FF922ED8B46F638F99546AC98A151D2F73D0AA496A9229F7654F59D9DB633A9F8BED5C3AD0153BE302CFC745911CF8836D8E8BEAB7905078228FE5A58412E3718D71E64566522A1B50A783FF2171F6A55810F7585B1E8D32450F2CBD163");
        CHECK(encodeFrame(v4.data(), 128) == refV4, "v3 (128B, rem=4) frame matches the standard alignment bit-for-bit");
        std::vector<uint8_t> dec4(128);
        decodeFrame(refV4.data() + 2, 128, dec4.data(), &fx);
        CHECK(dec4 == v4 && fx == 0, "decode standard v3-128 frame (fx=%d)", fx);
    }

    // a tracker without a GPS fix may send filler: the packet stays, the impossible time or position is unknown
    for (int v : {1, 2}) {
        const size_t o = v == 2 ? 1 : 0;
        Packet q;
        q.payloadId = 7; q.seq = 55; q.hour = 12; q.minute = 34; q.second = 56; q.lat = 54.5; q.lon = 23.5; q.altM = 1200; q.sats = 0; q.battV = 2.5;
        const auto good = buildBinary(q, v);
        const auto with = [&](size_t at, std::vector<uint8_t> bytes) {
            auto b = good;
            std::copy(bytes.begin(), bytes.end(), b.begin() + (std::ptrdiff_t)(at + o));
            const uint16_t c = crc16(b.data(), b.size() - 2);
            b[b.size() - 2] = uint8_t(c); b[b.size() - 1] = uint8_t(c >> 8);
            return b;
        };
        Packet r;
        CHECK(parseBinary(good.data(), (int)good.size(), t, r) && r.timeKnown && !r.odd, "v%d good packet", v);
        const auto noTime = with(3, {0xFF, 0xFF, 0xFF});
        CHECK(parseBinary(noTime.data(), (int)noTime.size(), t, r) && r.seq == 55 && !r.timeKnown && r.hour == 0 && r.odd && std::fabs(r.lat - 54.5) < 1e-6, "v%d filler time", v);
        const auto noPos = with(6, {0x00, 0x00, 0x7A, 0x44, 0x00, 0x00, 0x7A, 0x44});   // 1000.0, 1000.0
        CHECK(parseBinary(noPos.data(), (int)noPos.size(), t, r) && r.seq == 55 && r.timeKnown && r.hour == 12 && r.odd && r.lat == 0 && r.lon == 0 && r.altM == 1200, "v%d filler position", v);
        CHECK(!r.hasFix(), "v%d filler position is no fix", v);
        dect2::HorusTelemetry tel;
        tel.state = 1;
        tel.payloads.resize(1);
        tel.payloads[0].callsign = "X";
        tel.payloads[0].last = r;
        CHECK(dect2::horusSummary(tel) == "Horus X #55 position unknown 1200 m", "summary without a fix: %s", dect2::horusSummary(tel).c_str());
    }

    // RTTY sentences
    Packet s;
    CHECK(parseSentence("$$4FSKTEST-V2,95,12:34:56,0.00000,0.00000,0,0,0,0,0.00,1,1.234568,3.92,12.3,12.34*BBDB\n", t, s) && s.kind == 0 && s.seq == 95 && s.callsign == "4FSKTEST-V2", "sentence parse");
    CHECK(!parseSentence("$$4FSKTEST-V2,95,12:34:56,0.00000,0.00000,0,0,0,0,0.00,1,1.234568,3.92,12.3,12.35*BBDB", t, s), "sentence CRC");
    Packet b; b.kind = 0; b.callsign = "HORUS"; b.seq = 12; b.hour = 10; b.minute = 11; b.second = 12; b.lat = -34.5; b.lon = 138.6; b.altM = 2345;
    const std::string line = buildSentence(b);
    CHECK(parseSentence(line, t, s) && s.lat == -34.5 && s.altM == 2345, "built sentence reads back: %s", line.c_str());

    std::map<int, std::string> ids;
    CHECK(parseIdList("# x\n0, HORUSBINARY\n1\tCALL-1 # comment\nbad line here\n70000, X\n", ids) == 2 && ids[0] == "HORUSBINARY" && ids[1] == "CALL-1", "ID list parse");
    return testSummary("test_horus_proto");
}
