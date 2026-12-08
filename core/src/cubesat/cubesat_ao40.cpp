// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// AO-40 FEC: see cubesat_ao40.h.
#include "dect2/cubesat/cubesat_ao40.h"
#include "dect2/cubesat/cubesat_proto.h"
#include "cubesat_viterbi.h"
#include <array>

namespace dect2 {
namespace cubesat {
namespace {

constexpr int kRows = 65;
constexpr int kBytes = 320;          // both Reed-Solomon words
constexpr int kWordData = 128, kWord = 160;
constexpr int kTail = 6;
constexpr char kSync[] = "11111110000111011110010110010010000001000100110001011101011011000";
static_assert(sizeof(kSync) == kAo40SyncBits + 1, "sync vector length");

// where logical symbol i is sent
constexpr int airPos(int i) { return kAo40Step * (i % kRows) + i / kRows; }

} // namespace

bool ao40Viterbi(const float* soft, size_t n, std::vector<uint8_t>& bits) {
    if (n / 2 < 8) { bits.clear(); return false; }
    return k7::decode(soft, n, 0, true, bits);
}

std::vector<float> ao40Encode(const std::vector<uint8_t>& frame) {
    std::array<uint8_t, kBytes> block{};
    for (int w = 0; w < 2; w++) {
        uint8_t data[kWordData] = {}, par[kRsParity];
        for (int i = 0; i < kWordData; i++) {
            const size_t k = (size_t)(2 * i + w);
            data[i] = k < frame.size() && k < (size_t)kAo40Frame ? frame[k] : 0;
        }
        rsParity(data, kWordData, par);
        for (int i = 0; i < kWordData; i++) block[(size_t)(2 * i + w)] = data[i];
        for (int i = 0; i < kRsParity; i++) block[(size_t)(2 * (kWordData + i) + w)] = par[i];
    }
    ccsdsRandomize(block.data(), block.size());

    std::vector<float> air(kAo40Window, 1.f);      // the three padding symbols stay 1
    for (int i = 0; i < kAo40SyncBits; i++) air[(size_t)airPos(i)] = kSync[i] == '1' ? 1.f : -1.f;
    unsigned reg = 0;
    int pos = kAo40SyncBits;
    for (int i = 0; i < kBytes * 8 + kTail; i++) {
        const unsigned bit = i < kBytes * 8 ? (block[(size_t)(i / 8)] >> (7 - i % 8)) & 1u : 0u;
        reg = ((reg << 1) | bit) & 0x7Fu;
        const int s = k7::symbols(0, reg);
        air[(size_t)airPos(pos++)] = s & 2 ? 1.f : -1.f;
        air[(size_t)airPos(pos++)] = s & 1 ? 1.f : -1.f;
    }
    return air;
}

bool ao40DecodeWindow(const float* soft5200, std::vector<uint8_t>& frame, int& rsErrors, std::vector<uint8_t>* postViterbi) {
    rsErrors = 0;
    std::vector<float> coded(kAo40Coded);
    for (int i = 0; i < kAo40Coded; i++) coded[(size_t)i] = soft5200[airPos(kAo40SyncBits + i)];
    std::vector<uint8_t> bits;
    if (!ao40Viterbi(coded.data(), coded.size(), bits)) return false;
    std::array<uint8_t, kBytes> block{};
    for (int i = 0; i < kBytes * 8; i++) block[(size_t)(i / 8)] |= (uint8_t)(bits[(size_t)i] << (7 - i % 8));
    if (postViterbi) postViterbi->assign(block.begin(), block.end());
    ccsdsRandomize(block.data(), block.size());

    std::vector<uint8_t> out(kAo40Frame);
    for (int w = 0; w < 2; w++) {
        uint8_t word[kWord];
        for (int i = 0; i < kWord; i++) word[i] = block[(size_t)(2 * i + w)];
        const int e = rsDecode(word, kWord);
        if (e < 0) return false;
        rsErrors += e;
        for (int i = 0; i < kWordData; i++) out[(size_t)(2 * i + w)] = word[i];
    }
    frame = std::move(out);
    return true;
}

void Ao40Hunter::push(float soft) {
    ring_[head_] = soft;
    head_ = (head_ + 1) % kAo40Window;
    if (wait_ > 0 && --wait_ > 0) return;
    int wrong = 0;
    for (int i = 0; i < kAo40SyncBits; i++)
        wrong += (ring_[(head_ + (size_t)(i * kAo40Step)) % kAo40Window] > 0.f) != (kSync[i] == '1');
    const bool inverted = kAo40SyncBits - wrong <= maxSyncErrors;
    if (wrong > maxSyncErrors && !inverted) return;
    syncs++;
    std::vector<float> window(kAo40Window);
    for (int i = 0; i < kAo40Window; i++) {
        const float v = ring_[(head_ + (size_t)i) % kAo40Window];
        window[(size_t)i] = inverted ? -v : v;
    }
    std::vector<uint8_t> frame;
    int errs = 0;
    if (!ao40DecodeWindow(window.data(), frame, errs)) { failed++; return; }
    frames++;
    wait_ = kAo40Window;
    if (onFrame) onFrame(frame, errs);
}

} // namespace cubesat
} // namespace dect2
