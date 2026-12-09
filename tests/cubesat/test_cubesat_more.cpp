// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The further CubeSat framings. All vectors are made here; what the encoders send is checked against the code definitions with
// arithmetic written out below, then the decoders and the stream hunter run on clean, damaged and inverted streams.
#include "dect2/cubesat/cubesat_more.h"
#include <algorithm>
#include <random>
#include <string>
#include <vector>
#include "dect2/cubesat/cubesat_proto.h"
using namespace dect2::cubesat;
#include "../common/test_util.h"
#include "rs_check.h"

using Bytes = std::vector<uint8_t>;

static Bytes randomBytes(std::mt19937& rng, size_t n) {
    Bytes b(n);
    for (auto& v : b) v = (uint8_t)rng();
    return b;
}
static Bytes bitsOf(const Bytes& b) {
    Bytes v;
    for (uint8_t c : b)
        for (int k = 7; k >= 0; k--) v.push_back((uint8_t)((c >> k) & 1));
    return v;
}
static uint64_t word(const Bytes& b, size_t at, int n) {
    uint64_t w = 0;
    for (int i = 0; i < n; i++) w = (w << 8) | b[at + (size_t)i];
    return w;
}
static Bytes derandomized(const Bytes& b, size_t at) {
    Bytes out(b.begin() + (ptrdiff_t)at, b.end());
    const Bytes pn = rscheck::pnSequence(out.size());
    for (size_t i = 0; i < out.size(); i++) out[i] ^= pn[i];
    return out;
}
// the generator that is not inverted, 0x4F (taps 0,1,2,3,6), undone symbol by symbol from state 0
static Bytes unconvolve(const Bytes& sym) {
    Bytes bits;
    for (size_t i = 0; 2 * i < sym.size(); i++) {
        int b = sym[2 * i];
        for (int tap : {1, 2, 3, 6})
            if ((int)i >= tap) b ^= bits[i - (size_t)tap];
        bits.push_back((uint8_t)b);
    }
    return bits;
}
static Bytes pack(const Bytes& bits) {
    Bytes b(bits.size() / 8, 0);
    for (size_t i = 0; i < b.size() * 8; i++) b[i / 8] |= (uint8_t)(bits[i] << (7 - i % 8));
    return b;
}

static void testCodes(std::mt19937& rng) {
    const uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    CHECK(crc16X25(digits, 9) == 0x906E, "X.25 check value");
    CHECK(crc16Xmodem(digits, 9) == 0x31C3, "XMODEM check value");
    // impulse responses: 0x4F = 1001111, 0x6D = 1101101 with the newest bit in the LSB
    const Bytes impulse = {1, 0, 0, 0, 0, 0, 0};
    const Bytes ccsds = convEncode(impulse, ConvCcsds), u482c = convEncode(impulse, ConvU482c);
    const int g1[7] = {1, 1, 1, 1, 0, 0, 1}, g2[7] = {1, 0, 1, 1, 0, 1, 1};
    for (int i = 0; i < 7; i++) {
        CHECK(ccsds[2 * (size_t)i] == g1[i] && ccsds[2 * (size_t)i + 1] == (g2[i] ^ 1), "CCSDS impulse %d", i);
        CHECK(u482c[2 * (size_t)i] == g2[i] && u482c[2 * (size_t)i + 1] == g1[i], "U482C impulse %d", i);
    }
    for (int nroots : {16, 32}) {
        Bytes w = randomBytes(rng, 31);
        w.resize(31 + (size_t)nroots, 0);
        rsParityN(w.data(), 31, nroots, w.data() + 31);
        CHECK(rscheck::syndromesZero(w, nroots), "RS %d syndromes", nroots);
        Bytes bad = w;
        for (int i = 0; i < nroots / 2; i++) bad[(size_t)i * 2] ^= 0x5A;
        CHECK(rsDecodeN(bad.data(), bad.size(), nroots) == nroots / 2 && bad == w, "RS %d correction", nroots);
    }
}

static void testU482c(std::mt19937& rng) {
    for (int flags = 0; flags < 8; flags++) {
        const int f = flags << 8;
        const Bytes pkt = randomBytes(rng, f & kU482cRs ? 223 : 255);
        Bytes air = u482cEncode(pkt, f);
        CHECK(air.size() > 7 && word(air, 0, 4) == 0xC3AA6655u, "sync");
        const size_t len = pkt.size() + (f & kU482cRs ? 32 : 0);
        CHECK(golayDecode((uint32_t)word(air, 4, 3)) == (int)((len & 0xFF) | (size_t)f), "length field, flags %x", f);
        CHECK(air.size() == 7 + (f & kU482cConv ? ((len * 8 + 6) * 2 + 7) / 8 : len), "air length, flags %x", f);
        if (f & (kU482cRs | kU482cConv)) air[40] ^= 0x10;
        Bytes out;
        int rs = 0, got = 0;
        CHECK(u482cDecode(air.data() + 4, air.size() - 4, out, rs, got) && out == pkt && got == f, "round trip, flags %x", f);
    }
}

static void testConcat(std::mt19937& rng) {
    ConcatParams p;
    const Bytes frame = randomBytes(rng, 223);
    const Bytes sym = ccsdsConcatEncode(frame, p);
    CHECK(sym.size() == (4 + 255 + 4) * 16, "symbols %zu", sym.size());
    const Bytes air = pack(unconvolve(sym));
    CHECK(word(air, 0, 4) == 0x1ACFFC1Du && word(air, 259, 4) == 0x55555555u, "sync and tail");
    Bytes block = derandomized(Bytes(air.begin(), air.begin() + 259), 4);
    CHECK(std::equal(frame.begin(), frame.end(), block.begin()), "systematic data");
    p.interleave = 2; p.frameSize = 114; p.dualBasis = false;
    const Bytes f2 = randomBytes(rng, 114);
    const Bytes a2 = pack(unconvolve(ccsdsConcatEncode(f2, p)));
    Bytes b2 = derandomized(Bytes(a2.begin(), a2.begin() + 4 + 178), 4);
    for (int c = 0; c < 2; c++) {
        Bytes cw;
        for (size_t i = (size_t)c; i < b2.size(); i += 2) cw.push_back(b2[i]);
        CHECK(rscheck::syndromesZero(cw, 32), "interleaved codeword %d", c);
    }
    for (int i = 0; i < 20; i++) b2[(size_t)i] ^= 0xFF;
    const Bytes pn = rscheck::pnSequence(b2.size());
    for (size_t i = 0; i < b2.size(); i++) b2[i] ^= pn[i];
    Bytes out;
    int rs = 0;
    CHECK(ccsdsConcatDecode(b2.data(), p, out, rs) && out == f2 && rs == 20, "burst over two codewords, %d", rs);
}

static void testUsp(std::mt19937& rng) {
    for (size_t n : {(size_t)30, (size_t)44, (size_t)45, (size_t)219}) {
        const Bytes ax = randomBytes(rng, n);
        const Bytes sym = uspEncode(ax);
        const int data = n + 4 <= 48 ? 48 : 223;
        CHECK(sym.size() == 128 + (size_t)(data + 32) * 16, "symbols %zu", sym.size());
        const Bytes head = pack(Bytes(sym.begin(), sym.begin() + 128));
        CHECK(word(head, 0, 8) == 0x5072F64B2D90B1F5ull, "sync");
        CHECK(word(head, 8, 8) == (data == 48 ? 0x719D83C953422DFAull : 0x24C8D69C061778AFull), "PLS");
        const Bytes block = derandomized(pack(unconvolve(Bytes(sym.begin() + 128, sym.end()))), 0);
        CHECK(block[0] == 0 && block[1] == 0 && block[2] == (n & 0xFF) && block[3] == (n >> 8), "header");
        std::vector<float> soft;
        for (size_t i = 64; i < sym.size(); i++) soft.push_back(sym[i] ? 1.f : -1.f);
        for (size_t i = 100; i < soft.size(); i += 97) soft[i] = -soft[i];
        Bytes out;
        int rs = 0, len = 0;
        CHECK(uspDecode(soft.data(), soft.size(), out, rs, &len) && out == ax && len == data, "round trip %zu", n);
    }
    CHECK(uspEncode(Bytes(220, 1)).empty(), "too long");
}

static void testNgham(std::mt19937& rng) {
    const int words[7] = {47, 79, 111, 159, 191, 223, 255}, maxPayload[7] = {28, 60, 92, 124, 156, 188, 220};
    const uint32_t tags[7] = {0x3B49CD, 0x4DDA57, 0x76939A, 0x9BB4AE, 0xA0FD63, 0xD66EF9, 0xED2734};
    for (int s = 0; s < 7; s++) {
        CHECK(nghamCodewordBytes(s) == words[s], "size %d", s);
        const Bytes pay = randomBytes(rng, (size_t)maxPayload[s] - 3);
        Bytes air = nghamEncode(pay, 5);
        CHECK(air.size() == 7 + (size_t)words[s] && word(air, 0, 4) == 0x5DE62A7Eu && word(air, 4, 3) == tags[s], "layout %d", s);
        const Bytes cw = derandomized(air, 7);
        CHECK(cw[0] == ((5 << 5) | 3) && std::equal(pay.begin(), pay.end(), cw.begin() + 1), "header %d", s);
        CHECK(word(cw, pay.size() + 1, 2) == crc16X25(cw.data(), pay.size() + 1), "CRC %d", s);
        CHECK(rscheck::syndromesZero(cw, s < 3 ? 16 : 32), "parity %d", s);
        Bytes out;
        int rs = -2, flags = 0;
        CHECK(nghamDecode(air.data() + 4, air.size() - 4, out, rs, &flags) && out == pay && rs == 0 && flags == 5, "clean %d", s);
        air[4] ^= 0x03;
        air[9] ^= 0x80;
        air[20] ^= 0x01;
        CHECK(nghamDecode(air.data() + 4, air.size() - 4, out, rs) && out == pay && rs == 2, "damaged %d: %d", s, rs);
        const Bytes plain = nghamEncode(pay, 0, false);
        CHECK(nghamDecode(plain.data() + 4, plain.size() - 4, out, rs) && out == pay && rs == -1, "no RS %d: %d", s, rs);
    }
    CHECK(nghamCodewordBytes(7) == 0 && nghamCodewordBytes(-1) == 0 && nghamEncode(Bytes(221, 0)).empty(), "range");
}

static MobitexFrame sampleMobitex(std::mt19937& rng, int blocks) {
    MobitexFrame f;
    f.control[0] = 0x40;
    f.control[1] = 0x17;
    f.callsign = "DP0AB";
    for (int i = 0; i < blocks; i++) f.blocks.push_back(randomBytes(rng, 18));
    return f;
}

static void testMobitex(std::mt19937& rng) {
    for (int variant : {(int)MobitexDefault, (int)MobitexBeesat1, (int)MobitexBeesat9}) {
        const MobitexFrame f = sampleMobitex(rng, 3);
        Bytes air = mobitexEncode(f, true, variant);
        const int count = variant == MobitexBeesat9 ? 32 : 3;
        const size_t head = variant == MobitexBeesat1 ? 3 : 11;
        CHECK(air.size() == 2 + head + (size_t)count * 30 && word(air, 0, 2) == 0x0EF0, "layout %d", variant);
        CHECK(air[2] == (0x40 | (count - 1)) && air[3] == 0x17, "control %d", variant);
        if (variant != MobitexBeesat1)
            CHECK(std::string(air.begin() + 5, air.begin() + 11) == "DP0AB " && word(air, 11, 2) == crc16Xmodem(air.data() + 5, 6), "callsign");
        CHECK(mobitexMaxBytes(variant) == head + 960, "maximum %d", variant);
        air[2] ^= 0x04;                                   // one control bit
        if (variant != MobitexBeesat1) { air[6] ^= 0x01; air[9] ^= 0x40; }
        air[2 + head + 5] ^= 0x20;                        // one bit in the first block
        for (int i = 30; i < 60; i++) air[2 + head + (size_t)i] ^= 0xA5;   // the second block lost
        MobitexFrame out;
        CHECK(mobitexDecode(air.data() + 2, air.size() - 2, variant, out), "decode %d", variant);
        CHECK(out.blocks.size() == (size_t)count && out.blockOk[0] && !out.blockOk[1] && out.blockOk[2], "block checks %d", variant);
        CHECK(out.blocks[0] == f.blocks[0] && out.blocks[2] == f.blocks[2], "block data %d", variant);
        CHECK(out.callsign == (variant == MobitexBeesat1 ? "" : "DP0AB"), "callsign '%s'", out.callsign.c_str());
        const size_t body = 2 + (variant == MobitexBeesat1 ? 0 : 8) + (size_t)count * 18;
        CHECK(out.reframed.size() == body + 6 && out.reframed[body] == 0xAA && out.reframed[body + 1] == 0x02 && out.reframed.back() == 0xBB, "reframed %d", variant);
    }
}

static void testHunter(std::mt19937& rng) {
    std::vector<float> stream;
    std::vector<Bytes> want;
    std::vector<int> framings;
    auto noise = [&](size_t n) { for (size_t i = 0; i < n; i++) stream.push_back(rng() & 1 ? 1.f : -1.f); };
    auto symbols = [&](const Bytes& bits) { for (uint8_t b : bits) stream.push_back(b ? 1.f : -1.f); };
    auto add = [&](int framing, const Bytes& data, const Bytes& bits) {
        noise(301);
        framings.push_back(framing);
        want.push_back(data);
        symbols(bits);
    };
    const Bytes a = randomBytes(rng, 80);
    add(U482c, a, bitsOf(u482cEncode(a, kU482cRs | kU482cScrambler | kU482cConv)));
    const Bytes b = randomBytes(rng, 100);
    add(Ngham, b, bitsOf(nghamEncode(b)));
    const Bytes c = randomBytes(rng, 60);
    add(Usp, c, uspEncode(c));
    const Bytes air = mobitexEncode(sampleMobitex(rng, 4), false, MobitexDefault);
    MobitexFrame mf;
    CHECK(mobitexDecode(air.data() + 2, air.size() - 2, MobitexDefault, mf), "mobitex reference");
    add(Mobitex, mf.reframed, bitsOf(air));
    const Bytes d = randomBytes(rng, 223);
    add(CcsdsConcat, d, ccsdsConcatEncode(d, ConcatParams()));
    noise(700);

    for (int variant = 0; variant < 4; variant++) {       // bit 0: inverted, bit 1: one symbol of delay
        MoreHunter h;
        std::vector<MoreFrame> got;
        h.onFrame = [&](const MoreFrame& m) { got.push_back(m); };
        if (variant & 2) h.push(1.f);
        for (float s : stream) h.push(variant & 1 ? -s : s);
        CHECK(got.size() == want.size() && h.frames == want.size(), "variant %d: %zu frames", variant, got.size());
        for (size_t i = 0; i < want.size(); i++) {
            const bool found = std::any_of(got.begin(), got.end(), [&](const MoreFrame& m) { return m.framing == framings[i] && m.data == want[i]; });
            CHECK(found, "variant %d: framing %d missing", variant, framings[i]);
        }
        for (const MoreFrame& m : got)
            if (m.framing != CcsdsConcat) CHECK(m.inverted == ((variant & 1) != 0), "polarity of %s", m.name.c_str());
    }

    // NRZ-M, and a stream that ends with the encoder's tail
    ConcatParams p;
    p.differential = true;
    p.dualBasis = false;
    MoreConfig cfg;
    cfg.u482c = cfg.ngham = cfg.mobitex = cfg.usp = false;
    cfg.concatParams = p;
    MoreHunter h;
    h.configure(cfg);
    int hits = 0;
    h.onFrame = [&](const MoreFrame& m) { hits += m.data == d; };
    for (uint8_t s : ccsdsConcatEncode(d, p)) h.push(s ? -1.f : 1.f);
    CHECK(hits == 1 && !h.busy(), "differential, inverted: %d", hits);

    // a sync marker with no frame behind it, as noise can give, must not hide the frame that follows inside its block
    {
        // far enough ahead that the false start is beyond what Reed-Solomon corrects (a shift of a few bytes is not)
        Bytes lone = {0x1A, 0xCF, 0xFC, 0x1D};
        lone.resize(lone.size() + 64, 0x5A);
        std::vector<uint8_t> bits;
        for (uint8_t b : lone)
            for (int k = 7; k >= 0; k--) bits.push_back((b >> k) & 1);
        for (size_t i = 1; i < bits.size(); i++) bits[i] ^= bits[i - 1];
        h.reset();
        hits = 0;
        for (uint8_t s : convEncode(bits, p.conv)) h.push(s ? 1.f : -1.f);
        for (uint8_t s : ccsdsConcatEncode(d, p)) h.push(s ? 1.f : -1.f);
        CHECK(hits == 1, "marker ahead of the frame: %d", hits);
    }

    // nothing out of noise
    MoreHunter quiet;
    int false_ = 0;
    quiet.onFrame = [&](const MoreFrame&) { false_++; };
    for (int i = 0; i < 400000; i++) quiet.push(rng() & 1 ? 1.f : -1.f);
    CHECK(false_ == 0, "%d frames from noise", false_);
}

int main() {
    std::mt19937 rng(20261208);
    testCodes(rng);
    testU482c(rng);
    testConcat(rng);
    testUsp(rng);
    testNgham(rng);
    testMobitex(rng);
    testHunter(rng);
    return testSummary("cubesat_more");
}
