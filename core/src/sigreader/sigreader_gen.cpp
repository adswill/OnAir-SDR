// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sigreader/sigreader_gen.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/crc.h"
#include <cstring>

namespace dect2::sigreader::gen {
namespace {

// ITU-T F.1, international telegraph alphabet 2: the words for A to Z, bit 0 sent first; space 4, letters shift 31
constexpr uint8_t kLetters[26] = {3, 25, 14, 9, 1, 13, 26, 20, 6, 11, 15, 18, 28, 12, 24, 22, 23, 10, 5, 16, 7, 30, 19, 29, 21, 17};

std::vector<int> teletypeBits() {
    std::vector<int> b(10, 1);
    auto word = [&](int w) { b.push_back(0); for (int i = 0; i < 5; i++) b.push_back((w >> i) & 1); b.push_back(1); };
    word(31);
    for (const char* c = TestSignal::teletypeText(); *c; c++) word(*c >= 'A' && *c <= 'Z' ? kLetters[*c - 'A'] : 4);
    return b;
}
std::vector<int> packetBits(std::mt19937& rng) {
    std::vector<int> b;
    auto flag = [&] { for (int i : {0, 1, 1, 1, 1, 1, 1, 0}) b.push_back(i); };
    for (int f = 0; f < 4; f++) {
        for (int i = 0; i < 12; i++) flag();
        std::vector<uint8_t> d(30 + rng() % 40);
        for (auto& v : d) v = (uint8_t)rng();
        const uint16_t c = crc::crc16X25(d.data(), d.size());
        d.push_back((uint8_t)c); d.push_back((uint8_t)(c >> 8));
        int ones = 0;
        for (uint8_t v : d) for (int i = 0; i < 8; i++) {
            const int bit = (v >> i) & 1;
            b.push_back(bit);
            ones = bit ? ones + 1 : 0;
            if (ones == 5) { b.push_back(0); ones = 0; }
        }
    }
    flag();
    int level = 0, turns = 0;
    for (int v : b) turns += !v;
    if (turns & 1) b.push_back(0);   // the level ends where it began, so that the loop joins
    for (int& v : b) { if (!v) level ^= 1; v = level; }   // NRZI
    return b;
}

}  // namespace

struct TestSignal::Impl {
    Which w;
    double fs, rate, sps, offset, shift = 0, noise, ph = 0, rot = 0;
    uint64_t i = 0;
    std::vector<int> data;                     // symbols, over and over
    std::vector<float> tab;
    static constexpr int R = 512, S = 6;
    std::mt19937 rng;
};

const char* TestSignal::name(Which w) {
    static const char* const n[] = {"Teleprinter 50 Bd", "Packets 1200 Bd", "QPSK repeating frame", "2-FSK bursts"};
    return n[(int)w % WhichCount];
}
const char* TestSignal::teletypeText() { return "THE STATION SENDS ITS REPORT EVERY HOUR WIND FROM THE NORTH WEST SEA SLIGHT AND THE SKY IS CLEAR "; }

TestSignal::TestSignal(Which w, double fs, double offsetHz, double snrDb, uint32_t seed) : p_(std::make_unique<Impl>()) {
    Impl& m = *p_;
    m.w = w; m.fs = fs; m.offset = offsetHz; m.rng.seed(seed);
    m.rate = w == Teletype ? 50 : w == Packet ? 1200 : 4800;
    m.shift = w == Teletype ? 170 : w == Packet ? 1000 : w == Bursts ? 4800 : 0;
    m.sps = fs / m.rate;
    m.noise = m.sps / std::pow(10.0, snrDb / 10);
    if (w == Teletype) m.data = teletypeBits();
    else if (w == Packet) m.data = packetBits(m.rng);
    else {
        m.data.resize(w == Frames ? 128 : 4093);
        for (int& v : m.data) v = (int)(m.rng() % (w == Frames ? 4u : 2u));
    }
    m.tab.resize((size_t)(2 * Impl::S * Impl::R) + 2);
    for (size_t k = 0; k < m.tab.size(); k++) {
        const double t = (double)k / Impl::R - Impl::S;
        m.tab[k] = (float)(w == Frames ? rrc(t, 0.35) * (0.54 + 0.46 * std::cos(kPi * t / Impl::S)) : gaussPulse(t, w == Teletype ? 1.0 : 0.5));
    }
}
TestSignal::~TestSignal() = default;
double TestSignal::rate() const { return p_->rate; }
double TestSignal::widthHz() const { return p_->w == Frames ? 1.35 * p_->rate : p_->shift + p_->rate; }

void TestSignal::generate(std::complex<float>* out, size_t n) {
    Impl& m = *p_;
    const long span = m.w == Frames ? Impl::S : 3, len = (long)m.data.size();
    dect2::normal_distribution<float> g(0.f, (float)std::sqrt(m.noise / 2));
    for (size_t j = 0; j < n; j++, m.i++) {
        const double t = (double)m.i / m.sps;
        float re = 0, im = 0;
        for (long k = std::max(0L, (long)std::ceil(t - (double)span)); k <= (long)std::floor(t + (double)span); k++) {
            const float h = m.tab[(size_t)((t - (double)k + Impl::S) * Impl::R + 0.5)];
            const int v = m.data[(size_t)(k % len)];
            if (m.w == Frames) {
                static const float c[4] = {0.7071f, -0.7071f, -0.7071f, 0.7071f}, s[4] = {0.7071f, 0.7071f, -0.7071f, -0.7071f};
                re += h * c[v]; im += h * s[v];
            } else re += h * ((float)v - 0.5f);
        }
        cf y(re, im);
        if (m.w != Frames) {
            m.ph = math::wrapPhase(m.ph + 2 * kPi * re * m.shift / m.fs);
            y = cf((float)std::cos(m.ph), (float)std::sin(m.ph));
            if (m.w == Bursts && std::fmod((double)m.i / m.fs, 0.120) >= 0.050) y = cf(0, 0);
        }
        m.rot = math::wrapPhase(m.rot + 2 * kPi * m.offset / m.fs);
        const float ni = g(m.rng), nq = g(m.rng);   // in this order on every compiler
        out[j] = y * cf((float)std::cos(m.rot), (float)std::sin(m.rot)) + cf(ni, nq);
    }
}

}  // namespace dect2::sigreader::gen
