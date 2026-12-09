// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include <cmath>
#include <cstdlib>

#include "dect2/kaalm/music_codec.h"

namespace dect2 {
namespace kaalm {

void RangeEncoder::shiftLow() {
    if ((uint32_t)low_ < 0xFF000000u || (low_ >> 32) != 0) {
        const uint8_t carry = (uint8_t)(low_ >> 32);
        uint8_t t = cache_;
        do {
            out_.push_back((uint8_t)(t + carry));
            t = 0xFF;
        } while (--cacheSize_ != 0);
        cache_ = (uint8_t)(low_ >> 24);
    }
    cacheSize_++;
    low_ = (low_ & 0x00FFFFFFu) << 8;
}

void RangeEncoder::encode(uint32_t cum, uint32_t freq, uint32_t total) {
    symbols++;
    const uint32_t r = range_ / total;
    low_ += (uint64_t)r * cum;
    range_ = r * freq;
    while (range_ < (1u << 24)) {
        range_ <<= 8;
        shiftLow();
    }
}

void RangeEncoder::encodeBits(uint32_t value, int nbits) { encode(value, 1, 1u << nbits); }

std::vector<uint8_t> RangeEncoder::finish() {
    // pick the value in [low, low+range) with the most trailing zero bits, so the tail is as short as possible
    for (int s = 32; s >= 0; s--) {
        const uint64_t m = (1ull << s) - 1, x = (low_ + m) & ~m;
        if (x < low_ + range_) { low_ = x; break; }
    }
    for (int i = 0; i < 5; i++) shiftLow();
    std::vector<uint8_t> o(out_.begin() + 1, out_.end());  // first byte is always 0
    while (!o.empty() && o.back() == 0) o.pop_back();
    return o;
}

RangeDecoder::RangeDecoder(const uint8_t* data, size_t n) : data_(data), n_(n) {
    for (int i = 0; i < 4; i++) code_ = (code_ << 8) | next();
}

uint32_t RangeDecoder::target(uint32_t total) {
    r_ = range_ / total;
    const uint32_t v = code_ / r_;
    return v < total ? v : total - 1;
}

void RangeDecoder::consume(uint32_t cum, uint32_t freq) {
    code_ -= r_ * cum;
    range_ = r_ * freq;
    while (range_ < (1u << 24)) {
        code_ = (code_ << 8) | next();
        range_ <<= 8;
    }
}

uint32_t RangeDecoder::decodeBits(int nbits) {
    const uint32_t v = target(1u << nbits);
    consume(v, 1);
    return v;
}

AdaptiveModel::AdaptiveModel(int nsym, double ratio, int centre) : f_(nsym) {
    for (int s = 0; s < nsym; s++) {
        f_[s] = (uint16_t)(1 + (int)std::lround(512.0 * std::pow(ratio, std::abs(s - centre))));
        total_ += f_[s];
    }
}

AdaptiveModel::AdaptiveModel(const uint16_t* freq, int nsym) : f_(freq, freq + nsym) {
    for (int s = 0; s < nsym; s++) total_ += f_[s];
}

void AdaptiveModel::update(int sym) {
    f_[sym] += 24;
    total_ += 24;
    if (total_ > (1u << 13)) {
        total_ = 0;
        for (auto& v : f_) { v = (uint16_t)((v + 1) >> 1); total_ += v; }
    }
}

void AdaptiveModel::encode(RangeEncoder& e, int sym) {
    uint32_t cum = 0;
    for (int i = 0; i < sym; i++) cum += f_[i];
    e.encode(cum, f_[sym], total_);
    update(sym);
}

int AdaptiveModel::decode(RangeDecoder& d) {
    const uint32_t t = d.target(total_);
    uint32_t cum = 0;
    int s = 0;
    while (cum + f_[s] <= t) cum += f_[s++];
    d.consume(cum, f_[s]);
    update(s);
    return s;
}

}  // namespace kaalm
}  // namespace dect2
