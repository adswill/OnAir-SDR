// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/cmmb2/layout.h"
#include "dect2/cmmb2/tables.h"
#include <cmath>

namespace dect2::cmmb2 {

namespace {

const int kContinual8[] = {
    0,    22,   78,   92,   168,  174,  244,  274,  278,  344,  382,  424,  426,  496,  500,  564,  608,  650,  688,  712,  740,
    772,  846,  848,  932,  942,  950,  980,  1012, 1066, 1126, 1158, 1214, 1244, 1276, 1280, 1326, 1378, 1408, 1508, 1537, 1538,
    1566, 1666, 1736, 1748, 1794, 1798, 1830, 1860, 1916, 1948, 2008, 2062, 2094, 2124, 2132, 2142, 2226, 2228, 2302, 2334, 2362,
    2386, 2424, 2466, 2510, 2574, 2578, 2648, 2650, 2692, 2730, 2796, 2800, 2830, 2900, 2906, 2982, 2996, 3052, 3075};
const int kContinual2[] = {0,   20,  32,  72,  88,  128, 146, 154, 156, 216, 220, 250, 296, 313,
                           314, 330, 388, 406, 410, 470, 472, 480, 498, 538, 554, 594, 606, 627};
const int kInfo8[16][4] = {
    {22, 650, 1860, 2466},  {78, 688, 1916, 2510},  {92, 712, 1948, 2574},   {168, 740, 2008, 2578},
    {174, 772, 2062, 2648}, {244, 846, 2094, 2650}, {274, 848, 2124, 2692},  {278, 932, 2132, 2730},
    {344, 942, 2142, 2796}, {382, 950, 2226, 2800}, {424, 980, 2228, 2830},  {426, 1012, 2302, 2900},
    {496, 1066, 2334, 2906}, {500, 1126, 2362, 2982}, {564, 1158, 2386, 2996}, {608, 1214, 2424, 3052}};
const int kInfo2[16] = {20, 32, 72, 88, 128, 146, 154, 156, 470, 472, 480, 498, 538, 554, 594, 606};
const uint16_t kSeeds[kScramblerSeedCount] = {0x001, 0x093, 0x04C, 0x2B3, 0x744, 0x04C, 0x16D, 0x2B3};

// A shift register as the figures draw it: stage 0 is the leftmost box and gives the output, the contents move
// left, and the sum of the tapped stages enters at the right. Bit i of the word is stage i.
struct ShiftRegister {
    uint32_t stages;
    uint32_t taps;
    int length;
    unsigned bit(int stage) const { return (stages >> stage) & 1u; }
    void step() {
        uint32_t x = stages & taps;
        unsigned sum = 0;
        for (; x; x &= x - 1) sum ^= 1u;
        stages = (stages >> 1) | (static_cast<uint32_t>(sum) << (length - 1));
    }
};
// The figures print the initial value with stage 0 first.
uint32_t asStages(uint32_t printed, int length) {
    uint32_t s = 0;
    for (int i = 0; i < length; ++i) s |= ((printed >> (length - 1 - i)) & 1u) << i;
    return s;
}

}  // namespace

std::vector<int> continualPilots(Bandwidth b) {
    if (b == Bandwidth::Mhz8) return {std::begin(kContinual8), std::end(kContinual8)};
    return {std::begin(kContinual2), std::end(kContinual2)};
}

std::vector<int> scatteredPilots(Bandwidth b, int symbol) {
    const int count = numerology(b).scatteredPerSymbol;
    const int first = (symbol & 1) ? 5 : 1;
    std::vector<int> v(count);
    for (int p = 0; p < count; ++p) v[p] = 8 * p + first + (p < count / 2 ? 0 : 2);
    return v;
}

std::vector<int> dataCarriers(Bandwidth b, int symbol) {
    std::vector<uint8_t> pilot(numerology(b).activeCarriers, 0);
    for (int c : continualPilots(b)) pilot[c] = 1;
    for (int c : scatteredPilots(b, symbol)) pilot[c] = 1;
    std::vector<int> v;
    v.reserve(numerology(b).dataPerSymbol);
    for (int c = 0; c < static_cast<int>(pilot.size()); ++c)
        if (!pilot[c]) v.push_back(c);
    return v;
}

int carrierBin(Bandwidth b, int carrier) {
    const Numerology& n = numerology(b);
    const int half = n.activeCarriers / 2;
    return carrier < half ? carrier + 1 : carrier + n.fftSize - n.activeCarriers;
}

int syncBin(Bandwidth b, int k) {
    const Numerology& n = numerology(b);
    return k < n.syncPnLen / 2 ? k + 1 : k + n.syncFft - n.syncPnLen;
}

int txIdBin(Bandwidth b, int k) {
    const Numerology& n = numerology(b);
    // 191 and 37 are odd: the lower side takes the smaller half (95 and 18)
    return k < n.txIdBits / 2 ? k + 1 : k + n.txIdFft - n.txIdBits;
}

uint16_t packTransmissionInfo(const TransmissionInfo& t) {
    unsigned w = 0;
    for (int k = 0; k < 6; ++k) w |= ((static_cast<unsigned>(t.slot) >> (5 - k)) & 1u) << k;
    w |= (t.interleaverStart ? 1u : 0u) << 6;
    w |= (t.configToggle ? 1u : 0u) << 7;
    w |= (t.reserved & 0xFFu) << 8;
    return static_cast<uint16_t>(w);
}

TransmissionInfo unpackTransmissionInfo(uint16_t word) {
    TransmissionInfo t;
    for (int k = 0; k < 6; ++k) t.slot |= ((word >> k) & 1) << (5 - k);
    t.interleaverStart = (word >> 6) & 1;
    t.configToggle = (word >> 7) & 1;
    t.reserved = static_cast<uint16_t>(word >> 8);
    return t;
}

std::vector<int> transmissionInfoCarriers(Bandwidth b, int k) {
    if (b == Bandwidth::Mhz8) return {std::begin(kInfo8[k]), std::end(kInfo8[k])};
    return {kInfo2[k]};
}

Cplx mapSymbol(Modulation m, unsigned value) {
    auto sign = [value](int bit) { return (value >> bit) & 1u ? -1.0f : 1.0f; };
    const float r2 = 1.0f / std::sqrt(2.0f);
    if (m == Modulation::Bpsk) return {sign(0) * r2, sign(0) * r2};
    if (m == Modulation::Qpsk) return {sign(1) * r2, sign(0) * r2};   // figure 12 labels b1 b0
    const float r10 = 1.0f / std::sqrt(10.0f);
    // figure 13 labels b3 b2 b1 b0: b3, b2 are the signs of I and Q; b1, b0 pick the inner ring of I and Q
    const float i = (value >> 1) & 1u ? 1.0f : 3.0f;
    const float q = value & 1u ? 1.0f : 3.0f;
    return {sign(3) * i * r10, sign(2) * q * r10};
}

std::vector<uint8_t> syncPn(Bandwidth b) {
    // figure 5: 11 stages, taps at stages 0 and 2 (x^11 + x^9 + 1)
    ShiftRegister r{asStages(0x3AD, 11), (1u << 0) | (1u << 2), 11};   // 01110101101
    std::vector<uint8_t> v(numerology(b).syncPnLen);
    for (auto& bit : v) {
        bit = static_cast<uint8_t>(r.bit(0));
        r.step();
    }
    return v;
}

std::vector<uint8_t> txIdSequence(Bandwidth b, int index) {
    const bool wide = b == Bandwidth::Mhz8;
    const uint8_t* bytes = wide ? tables::kTxId8[index] : tables::kTxId2[index];
    const int total = wide ? 192 : 40;
    const int bits = numerology(b).txIdBits;
    std::vector<uint8_t> v(bits);
    for (int k = 0; k < bits; ++k) {
        const int at = total - bits + k;
        v[k] = static_cast<uint8_t>((bytes[at / 8] >> (7 - at % 8)) & 1);
    }
    return v;
}

uint16_t scramblerSeed(int option) { return kSeeds[option]; }

std::vector<Cplx> scramblerSequence(Bandwidth b, int seedOption) {
    // figure 15: 12 stages, taps at stages 0, 1, 4 and 6; S_i leaves stage 0, S_q stage 3
    ShiftRegister r{asStages(scramblerSeed(seedOption), 12), (1u << 0) | (1u << 1) | (1u << 4) | (1u << 6), 12};
    const float a = 1.0f / std::sqrt(2.0f);
    std::vector<Cplx> v(static_cast<size_t>(kSymbolsPerSlot) * numerology(b).activeCarriers);
    for (auto& p : v) {
        p = {r.bit(0) ? -a : a, r.bit(3) ? -a : a};
        r.step();
    }
    return v;
}

}  // namespace dect2::cmmb2
