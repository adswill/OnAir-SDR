// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Large object transfer: a file sent as numbered fragments on one AAS port. A fragment is a header length, a repeat count, the object
// id (16 bits) and the fragment number (32 bits); a fragment with a longer header also names the file: version, expiry, size, MIME
// hash (32 bits each) and the file name. All numbers are little-endian.
#pragma once
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace dect2 { namespace hdr {

constexpr uint32_t kLotMaxFrags = 2048, kLotMaxBytes = 1u << 20;

struct LotFile { int lot; std::string name; uint32_t mime; std::vector<uint8_t> bytes; };
std::vector<std::vector<uint8_t>> lotFragments(const LotFile& f, int repeat);   // AAS payloads; the first one carries the file header

struct LotFragment {
    int lot = 0, repeat = 0;
    uint32_t number = 0;
    bool hasHeader = false;
    uint32_t version = 0, expiry = 0, size = 0, mime = 0;
    std::string name;
    const uint8_t* data = nullptr;
    size_t length = 0;
};
bool parseLotFragment(const uint8_t* p, size_t n, LotFragment& out);

// One object being collected. Objects announcing more than kLotMaxBytes are refused.
class LotObject {
public:
    // True when this fragment completes the object (again only after its header changed).
    bool add(const LotFragment& f);
    bool complete() const { return complete_; }
    uint32_t size() const { return size_; }       // 0 until the header came
    uint32_t have() const;                        // bytes received so far, at most size()
    uint32_t mime() const { return mime_; }
    uint32_t expiry() const { return expiry_; }   // as sent
    const std::string& name() const { return name_; }
    const std::vector<uint8_t>& bytes() const { return bytes_; }   // empty until complete

private:
    void clear() { parts_.clear(); bytes_.clear(); held_ = 0; complete_ = false; }
    std::map<uint32_t, std::vector<uint8_t>> parts_;
    std::vector<uint8_t> bytes_;
    std::string name_;
    uint32_t version_ = 0, expiry_ = 0, size_ = 0, mime_ = 0;
    size_t held_ = 0;
    bool header_ = false, refused_ = false, complete_ = false;
};

}} // namespace dect2::hdr
