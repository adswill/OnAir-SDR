// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_lot.h"
#include <algorithm>

namespace dect2 { namespace hdr {

namespace {
constexpr size_t kBaseHeader = 8, kFileHeader = 16, kBuildFragment = 256;

void put32(std::vector<uint8_t>& v, uint32_t x) { for (int i = 0; i < 4; i++) v.push_back((uint8_t)(x >> (8 * i))); }
uint32_t get32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
}

std::vector<std::vector<uint8_t>> lotFragments(const LotFile& f, int repeat) {
    std::vector<std::vector<uint8_t>> out;
    const std::string name = f.name.substr(0, 255 - kBaseHeader - kFileHeader);
    for (size_t at = 0, n = 0; at < f.bytes.size() || n == 0; at += kBuildFragment, n++) {
        std::vector<uint8_t> p = {(uint8_t)(kBaseHeader + (n == 0 ? kFileHeader + name.size() : 0)), (uint8_t)repeat,
                                  (uint8_t)f.lot, (uint8_t)(f.lot >> 8)};
        put32(p, (uint32_t)n);
        if (n == 0) {
            put32(p, 1);   // version
            put32(p, 0);   // no expiry
            put32(p, (uint32_t)f.bytes.size());
            put32(p, f.mime);
            p.insert(p.end(), name.begin(), name.end());
        }
        const size_t take = std::min(kBuildFragment, f.bytes.size() - at);
        p.insert(p.end(), f.bytes.begin() + (std::ptrdiff_t)at, f.bytes.begin() + (std::ptrdiff_t)(at + take));
        out.push_back(std::move(p));
    }
    return out;
}

bool parseLotFragment(const uint8_t* p, size_t n, LotFragment& out) {
    if (n < kBaseHeader || p[0] < kBaseHeader || p[0] > n) return false;
    const size_t header = p[0];
    out = LotFragment();
    out.repeat = p[1];
    out.lot = p[2] | (p[3] << 8);
    out.number = get32(p + 4);
    if (header >= kBaseHeader + kFileHeader) {
        out.hasHeader = true;
        out.version = get32(p + 8);
        out.expiry = get32(p + 12);
        out.size = get32(p + 16);
        out.mime = get32(p + 20);
        out.name.assign((const char*)p + kBaseHeader + kFileHeader, header - kBaseHeader - kFileHeader);
        while (!out.name.empty() && out.name.back() == '\0') out.name.pop_back();
    }
    out.data = p + header;
    out.length = n - header;
    return true;
}

bool LotObject::add(const LotFragment& f) {
    if (f.hasHeader) {
        if (header_ && (f.version != version_ || f.size != size_ || f.name != name_ || f.mime != mime_)) clear();   // new content
        header_ = true;
        version_ = f.version; expiry_ = f.expiry; size_ = f.size; mime_ = f.mime; name_ = f.name;
        refused_ = f.size > kLotMaxBytes;
        if (refused_) clear();
    }
    if (refused_ || complete_ || f.number >= kLotMaxFrags) return false;
    if (!parts_.count(f.number) && held_ + f.length <= kLotMaxBytes + 0x10000) {
        parts_[f.number].assign(f.data, f.data + f.length);
        held_ += f.length;
    }
    if (!header_ || held_ < size_) return false;
    // the fragments must run from 0 without a gap up to the announced size
    uint32_t next = 0;
    size_t total = 0;
    for (const auto& part : parts_) {
        if (part.first != next || total >= size_) break;
        next++;
        total += part.second.size();
    }
    if (total < size_) return false;
    bytes_.reserve(total);
    for (const auto& part : parts_) {
        if (bytes_.size() >= size_) break;
        bytes_.insert(bytes_.end(), part.second.begin(), part.second.end());
    }
    bytes_.resize(size_);
    complete_ = true;
    return true;
}

uint32_t LotObject::have() const { return (uint32_t)std::min<size_t>(held_, size_ ? size_ : held_); }

}} // namespace dect2::hdr
