// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/railway/railway_proto.h"
#include <algorithm>
#include <array>
#include <bit>

namespace dect2::railway {
namespace {

constexpr uint32_t kGenerator = 0x5B9;         // x^10+x^8+x^7+x^5+x^4+x^3+1
constexpr size_t kMaxReadings = 64;
constexpr size_t kMaxCollectors = 4;

uint32_t remainder26(uint32_t word) {
    for (int bit = kWordBits - 1; bit >= 10; bit--)
        if (word & (1u << bit)) word ^= kGenerator << (bit - 10);
    return word & 0x3FF;
}

// For every syndrome, all error patterns of one or two bits that give it.
const std::array<std::vector<uint32_t>, 1024>& errorTable() {
    static const auto table = [] {
        std::array<std::vector<uint32_t>, 1024> t;
        for (int i = 0; i < kWordBits; i++) {
            t[remainder26(1u << i)].push_back(1u << i);
            for (int j = i + 1; j < kWordBits; j++) t[remainder26((1u << i) | (1u << j))].push_back((1u << i) | (1u << j));
        }
        return t;
    }();
    return table;
}

size_t frameLength(const std::vector<uint8_t>& b) { return size_t(b[1]) + 2; }

// What can already be said about a partly received frame.
bool plausible(const std::vector<uint8_t>& b) {
    if (b[0] != 0x0C || frameLength(b) < 13) return false;
    if (b.size() >= 12 && (int(b[1]) != int(b[10]) + 11 || b[7] != 0x1F || b[8] != 0x8C)) return false;
    return true;
}

} // namespace

uint16_t crc16(const uint8_t* data, size_t n) {
    uint16_t crc = 0;
    for (size_t i = 0; i < n; i++) {
        crc ^= uint16_t(data[i] << 8);
        for (int k = 0; k < 8; k++) crc = uint16_t((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
    return crc;
}

uint32_t codeWord(uint16_t data) {
    const uint32_t shifted = uint32_t(data) << 10;
    return shifted | remainder26(shifted);
}

bool FrameFinder::addWord(Collector& c) {
    const uint32_t syndrome = remainder26(c.word);
    std::vector<uint32_t> clean{0};
    const std::vector<uint32_t>& patterns = syndrome ? errorTable()[syndrome] : clean;
    std::vector<Reading> next;
    for (const Reading& r : c.live) {
        for (uint32_t error : patterns) {
            const uint32_t data = (c.word ^ error) >> 10;
            Reading n = r;
            n.flipped += std::popcount(error);
            n.bytes.push_back(uint8_t(data >> 8));
            n.bytes.push_back(uint8_t(data));
            if (!plausible(n.bytes)) continue;
            const bool complete = n.bytes.size() >= frameLength(n.bytes);
            if (complete) n.bytes.resize(frameLength(n.bytes));      // drops the padding byte
            auto& list = complete ? c.done : next;
            auto same = std::find_if(list.begin(), list.end(), [&](const Reading& o) { return o.bytes == n.bytes; });
            if (same != list.end()) same->flipped = std::min(same->flipped, n.flipped);
            else list.push_back(std::move(n));
            if (next.size() + c.done.size() > kMaxReadings) {
                c.done.clear();
                c.live.clear();
                return false;
            }
        }
    }
    c.live = std::move(next);
    return !c.live.empty();
}

void FrameFinder::finish(const Collector& c, std::vector<Message>& out, bool& published) {
    if (c.done.empty()) {
        abandoned++;
        return;
    }
    Message found;
    int valid = 0;
    for (const Reading& r : c.done) {
        Message m;
        if (!parseFrame(r.bytes, m)) continue;
        m.correctedBits = r.flipped;
        found = std::move(m);
        valid++;
    }
    if (valid == 1) {
        out.push_back(std::move(found));
        published = true;
    } else if (valid > 1) {
        ambiguous++;
    } else {
        crcFailures++;
    }
}

void FrameFinder::feed(bool bit, std::vector<Message>& out) {
    bool published = false;
    for (size_t i = 0; i < collectors_.size() && !published;) {
        Collector& c = collectors_[i];
        c.word = (c.word << 1) | uint32_t(bit != c.inverted);
        if (++c.bits < kWordBits) {
            i++;
            continue;
        }
        const bool growing = addWord(c);
        c.word = 0;
        c.bits = 0;
        if (growing) {
            i++;
            continue;
        }
        finish(c, out, published);
        collectors_.erase(collectors_.begin() + std::ptrdiff_t(i));
    }
    if (published) collectors_.clear();

    shift_ = (shift_ << 1) | uint32_t(bit);
    const int distance = std::popcount(shift_ ^ kSyncWord);
    if (distance <= 2 || distance >= 30) {
        syncWords++;
        if (collectors_.size() >= kMaxCollectors) collectors_.erase(collectors_.begin());
        Collector c;
        c.live.emplace_back();
        c.inverted = distance >= 30;
        collectors_.push_back(std::move(c));
    }
}

} // namespace dect2::railway
