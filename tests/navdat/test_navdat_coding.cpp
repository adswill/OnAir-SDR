// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT coding: the 24 LDPC codes against their printed matrices and with noise, the polar codes of MIS and TIS, CRCs, energy dispersal, and the
// cells of every mode and bandwidth against Tables 25 and 26 of M.2010-3 and M.2058-2.
#include "dect2/common/stable_random.h"
#include "dect2/navdat/navdat_defs.h"
#include "../../core/src/navdat/navdat_tables.h"
#include <cmath>
#include <cstring>
#include <random>
#include <set>
using namespace dect2;
using namespace dect2::navdat;
#include "../common/test_util.h"

static std::mt19937 rng(7);
static Bits randomBits(size_t n) { Bits b(n); for (auto& x : b) x = (uint8_t)(rng() >> 31); return b; }
// BPSK with noise as LLRs in their true scale; esN0 in dB for one coded bit
static std::vector<float> noisy(const Bits& b, double esN0) {
    const float s = (float)std::sqrt(0.5 * std::pow(10.0, -esN0 / 10));
    dect2::normal_distribution<float> g(0.f, s);
    std::vector<float> l;
    for (uint8_t x : b) l.push_back(2.f * ((x ? -1.f : 1.f) + g(rng)) / (s * s));
    return l;
}

// H c = 0 straight from the printed matrix. The punctured bits are unknown: a check with one of them gives it, all the others have to hold.
static bool holds(const LdpcBase& b, const LdpcCode& c, const Bits& word, int& tested) {
    const int kb = b.cols - b.rows;
    std::vector<int8_t> x((size_t)(b.cols * b.L), -1);
    for (int i = 0; i < kb * b.L; i++) x[(size_t)i] = i < b.k ? (int8_t)word[(size_t)i] : 0;
    for (int i = 0; i < b.n - b.k; i++) x[(size_t)(kb * b.L + i)] = (int8_t)word[(size_t)(b.k + i)];
    std::vector<uint8_t> done((size_t)(b.rows * b.L), 0);
    tested = 0;
    for (bool more = true; more;) {
        more = false;
        for (int r = 0; r < b.rows; r++) for (int i = 0; i < b.L; i++) {
            uint8_t& d = done[(size_t)(r * b.L + i)];
            if (d) continue;
            int sum = 0, unknown = 0, at = 0;
            for (int col = 0; col < b.cols; col++) {
                const int s = b.m[r * b.cols + col];
                if (s < 0) continue;
                const int j = col * b.L + (i + s) % b.L;
                if (x[(size_t)j] < 0) { unknown++; at = j; } else sum ^= x[(size_t)j];
            }
            if (unknown > 1) continue;
            d = 1; more = true;
            if (unknown) x[(size_t)at] = (int8_t)sum; else if (sum) return false; else tested++;
        }
    }
    return tested == b.rows * b.L - c.punctured();
}

static void ldpc() {
    std::set<std::pair<int, int>> used;
    for (const LdpcBase& b : kLdpcBases) {
        LdpcCode c(b.n, b.k);
        CHECK(c.ok() && c.n() == b.n && c.k() == b.k, "code %d %d", b.n, b.k);
        CHECK(c.padded() >= 0 && c.punctured() >= 0 && b.cols * b.L - c.padded() - c.punctured() == b.n, "sizes %d %d", b.n, b.k);
        const bool half = b.rows * 2 == b.cols, small = b.n < 400;
        const double esN0 = (half ? -3.0 : -1.25) + (half ? (small ? 6.0 : 3.0) : (small ? 6.5 : 4.5));   // the sum's second part: Eb/N0
        int wrong = 0, iterations = 0;
        for (int t = 0; t < 20; t++) {
            const Bits info = randomBits((size_t)b.k);
            Bits w((size_t)b.n), back((size_t)b.k);
            c.encode(info.data(), w.data());
            int tested = 0;
            CHECK(holds(b, c, w, tested), "H c, code %d %d, %d checks", b.n, b.k, tested);
            CHECK(std::equal(info.begin(), info.end(), w.begin()), "systematic %d %d", b.n, b.k);
            w[(size_t)(t * 7) % w.size()] ^= 1;
            CHECK(!holds(b, c, w, tested), "a wrong bit passes, code %d %d", b.n, b.k);
            w[(size_t)(t * 7) % w.size()] ^= 1;
            int it = 0;
            if (!c.decode(noisy(w, esN0).data(), back.data(), 40, &it) || back != info) wrong++;
            iterations += it;
        }
        printf("LDPC (%d,%d): %d of 20 lost at Es/N0 %.2f dB, %.1f iterations\n", b.n, b.k, wrong, esN0, iterations / 20.0);
        CHECK(wrong == 0, "code %d %d: %d words lost", b.n, b.k, wrong);
        Bits back((size_t)b.k);
        if (!small) CHECK(!c.decode(noisy(randomBits((size_t)b.n), 0).data(), back.data()), "noise decodes %d %d", b.n, b.k);
    }
    CHECK(!LdpcCode(5120, 2561).ok(), "an unknown code");
    // every mode uses one of them and a packet is a whole number of blocks; frames a packet lasts, M.2058-2 Table 27 (twelfths; the two 1 kHz misprints corrected)
    static const int frames[3][4][6] = {
        {{72, 48, 36, 24, 24, 24}, {96, 24, 48, 12, 96, 12}, {96, 48, 48, 24, 96, 48}, {12, 12, 12, 12, 12, 12}},
        {{96, 96, 96, 48, 96, 48}, {24, 24, 24, 12, 24, 24}, {96, 24, 48, 24, 96, 24}, {96, 96, 48, 48, 32, 32}},
        {{192, 96, 96, 48, 96, 96}, {48, 96, 24, 96, 48, 96}, {96, 24, 48, 12, 96, 12}, {96, 48, 48, 24, 32, 16}}};
    for (int m = 0; m < 3; m++) for (int w = 0; w < 4; w++) for (int q = 1; q <= 3; q++) for (int r = 0; r < 2; r++) {
        Mis s;
        s.mode = (Mode)m; s.width = (Width)w; s.qam = 2 * q; s.rate34 = r;
        const DataCoding d = dataCoding(s);
        CHECK(LdpcCode(d.n, d.k).ok() && d.blocks == q, "code of mode %d width %d", m, w);
        CHECK(d.packetBlocks * d.k == d.packetBytes * 8, "packet of mode %d width %d qam %d rate %d: %d bytes", m, w, q, r, d.packetBytes);
        CHECK(12 * d.packetBlocks == frames[m][w][2 * (q - 1) + r] * d.blocks, "frames of a packet, mode %d width %d qam %d rate %d: %d blocks", m, w, q, r, d.packetBlocks);
        used.insert({d.n, d.k});
    }
    CHECK(used.size() == kLdpcCodes, "%zu codes in use", used.size());
}

static std::vector<Assumptions> signallingVariants() {
    std::vector<Assumptions> v(5);
    v[1].crcSignal = Assumptions::Crc::Ones; v[2].crcSignal = Assumptions::Crc::Zero;
    v[3].scrambleSignal = false; v[4].tisHalvesMixed = true;
    return v;
}

static void signalling() {
    for (const Assumptions& a : signallingVariants()) {
        int n = 0;
        for (int w = 0; w < 4; w++) for (int mo = 0; mo < 3; mo++) for (int q = 1; q <= 3; q++) for (int f = 0; f < 4; f++) {
            Mis m, back;
            m.width = (Width)w; m.mode = (Mode)mo; m.qam = 2 * q; m.tis16 = f & 1; m.rate34 = f & 2;
            const Bits c = misEncode(m, a);
            CHECK(c.size() == 48 && misBits(m, a).size() == 16, "MIS size");
            const float fit = misDecode(noisy(c, 2.0).data(), a, back);
            CHECK(back == m && fit > 0.5f, "MIS %d %d %d %d: fit %.2f", w, mo, q, f, fit);
            n++;
        }
        CHECK(n == 144, "MIS count");
        int lost = 0;
        for (int i = 0; i < 40; i++) {
            Tis t{1 + (int)(rng() % 31), (int)(rng() % 2048), (int)(rng() % 24), (int)(rng() % 60), (int)(rng() % 64)}, back;
            const bool q16 = i & 1;
            const Bits c = tisEncode(t, q16, a);
            CHECK(c.size() == (q16 ? 304u : 152u), "TIS size");
            if (!tisDecode(noisy(c, 1.0).data(), q16, a, back) || !(back == t)) lost++;
        }
        CHECK(lost == 0, "TIS: %d of 40 lost (%s)", lost, a.describe().c_str());
        Tis none;
        CHECK(!tisDecode(noisy(randomBits(152), 0).data(), false, a, none), "TIS out of noise");
    }
    // field order: 16 bits with the values of Tables 12 to 16
    Mis m;
    m.width = Width::k5; m.mode = Mode::B; m.tis16 = true; m.qam = 4; m.rate34 = true;
    const Bits b = misBits(m, {}), want = {1, 0, 0, 1, 1, 0, 1, 1};
    CHECK(std::equal(want.begin(), want.end(), b.begin()), "MIS fields");
}

static void crcs() {
    Bits b;
    for (const char* p = "123456789"; *p; p++) for (int i = 7; i >= 0; i--) b.push_back((uint8_t)((*p >> i) & 1));
    using C = Assumptions::Crc;
    CHECK(crc8(b.data(), b.size(), C::OnesInverted) == 0x4B, "CRC-8");                                          // catalogue: SAE J1850
    CHECK(crc16(b.data(), b.size(), C::OnesInverted) == 0xD64E && crc16(b.data(), b.size(), C::Ones) == 0x29B1   // GENIBUS, CCITT-FALSE
          && crc16(b.data(), b.size(), C::Zero) == 0x31C3, "CRC-16");                                            // XMODEM
    Bits s(1100, 0), part(300, 0);
    scrambleBits(s.data(), s.size(), 0);
    for (size_t i = 0; i < 1100; i++) {                                     // x^9 + x^5 + 1 from all ones
        auto at = [&](size_t back) { return i >= back ? s[i - back] : 1; };
        if (s[i] != (at(9) ^ at(5))) { CHECK(false, "energy dispersal, bit %zu", i); break; }
    }
    scrambleBits(part.data(), part.size(), 700);
    CHECK(std::equal(part.begin(), part.end(), s.begin() + 700), "energy dispersal from a place on");
}

static void cells() {
    static const int pilots[3][4] = {{56, 159, 271, 532}, {47, 140, 243, 485}, {57, 190, 323, 665}};
    static const int data[3][4] = {{252, 793, 1325, 2660}, {205, 700, 1185, 2399}, {171, 570, 969, 1957}};   // signalling included
    for (int m = 0; m < 3; m++) for (int w = 0; w < 4; w++) for (int v = 0; v < 4; v++) {
        Assumptions a;
        a.tisFirst = v == 1; a.cellsByCarrier = v == 2; a.dataFillsStandardFrame = v == 3;
        const ModeParams& p = modeParams((Mode)m);
        CHECK(p.symLen() * p.ns == kFrameLen, "frame length %c", p.name);
        const auto l = makeLayout((Mode)m, (Width)w, a);
        CHECK(l->pilots == pilots[m][w] && (int)l->data.size() == data[m][w] - 100, "mode %c %d kHz: %d pilots, %zu data cells", p.name, widthKhz((Width)w), l->pilots, l->data.size());
        CHECK(l->mis.size() == (size_t)kMisCells && l->tis.size() == (size_t)kTisCells, "signalling cells");
        CHECK((int)l->dataStd.size() == data[m][w] - (v == 3 ? 0 : 100), "data cells of a standard frame");
        Mis s;
        s.mode = (Mode)m; s.width = (Width)w;
        CHECK(2 * (int)l->data.size() - dataCoding(s).n <= 1 && 2 * (int)l->data.size() >= dataCoding(s).n, "mode %c %d kHz: the code does not fill the cells", p.name, widthKhz((Width)w));
        std::set<std::pair<int, int>> all;
        int signs = 0;
        for (const auto* c : {&l->mis, &l->tis, &l->data}) for (const Cell& x : *c) {
            CHECK(x.sym >= 2 && x.sym <= p.ns && x.k && std::abs(x.k) <= l->K && !isPilot((Mode)m, x.sym, x.k), "a cell out of place");
            all.insert({x.sym, x.k});
        }
        CHECK((int)all.size() == data[m][w], "cells used twice");
        for (const auto* c : {&l->mis, &l->tis}) for (const Cell& x : *c) CHECK(!(x.k & 1) && std::abs(x.k) <= 10, "signalling on carrier %d", x.k);
        for (int k = -l->K; k <= l->K; k++) if (isPilot((Mode)m, 2, k)) { const int s2 = pilotSign((Mode)m, l->K, 2, k, a); CHECK(s2 == (signs++ & 1 ? 1 : -1) || signs > 6, "pilot sign %d", k); }
        CHECK((int)l->sync.size() == 2 * l->K + 1, "sync length");
        for (int k = -l->K; k <= l->K; k++) CHECK(std::abs(l->sync[(size_t)(k + l->K)]) == (k ? 1 : 0), "sync carrier %d", k);
    }
    // both orders of the bits use every bit once
    for (int qam : {2, 4, 6}) for (bool across : {false, true}) {
        Assumptions a;
        a.blocksAcrossBits = across;
        std::set<size_t> seen;
        for (size_t c = 0; c < 71; c++) for (int b = 0; b < qam; b++) seen.insert(codedBitIndex(qam, 71, c, b, a));
        CHECK(seen.size() == 71u * (size_t)qam && *seen.rbegin() == 71u * (size_t)qam - 1, "bit order %d %d", qam, across);
    }
}

int main() {
    ldpc();
    signalling();
    crcs();
    cells();
    return testSummary("navdat_coding");
}
