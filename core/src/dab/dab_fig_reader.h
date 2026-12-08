// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by the FIG decoders. Each FIG has one decoding function that writes the field tree and, when asked, files what it read into a
// DabFicInfo, so the analyser tree and the summary cannot disagree.
#pragma once
#include "dect2/dab/dab_fig.h"
#include <map>

namespace dect2::figdec {

// Bytes of a FIG data field. Reading past the end gives zero and marks the field as cut short; a decoder tests ok() before using an entry.
class Bytes {
public:
    Bytes(const uint8_t* p, size_t n) : p_(p), n_(n) {}
    size_t left() const { return n_ - at_; }
    bool ok() const { return !short_; }
    uint32_t u8() { if (at_ >= n_) { short_ = true; return 0; } return p_[at_++]; }
    uint32_t u16() { const uint32_t h = u8(); return h << 8 | u8(); }
    uint32_t u32() { const uint32_t h = u16(); return h << 16 | u16(); }
    uint32_t sid(bool wide) { return wide ? u32() : u16(); }
    // The next `len` bytes as a field of their own (clipped to what is there)
    Bytes take(size_t len) {
        if (len > left()) { short_ = true; len = left(); }
        Bytes b(p_ + at_, len);
        at_ += len;
        return b;
    }
    const uint8_t* here() const { return p_ + at_; }
private:
    const uint8_t* p_;
    size_t n_, at_ = 0;
    bool short_ = false;
};

struct Fig {
    const DabFigRecord& rec;
    const DabFigContext& ctx;
    DabFigDecoded& out;
    DabFicInfo* info = nullptr;
    std::map<int, std::string>* regionNames = nullptr;   // lower part of the RegionId -> FIG 1/3 label

#if defined(__GNUC__)
    __attribute__((format(printf, 3, 4)))
#endif
    void line(int level, const char* fmt, ...);
    void error(const std::string& e) { out.errors.push_back(e); }
};

// Each takes the type 0 field (the bytes after the C/N, OE, P/D, extension byte). False: no decoder for this extension.
bool decodeMux(Fig& f, Bytes& b);       // clause 6: multiplex configuration
bool decodeService(Fig& f, Bytes& b);   // clause 8.1: service information

std::string audioTypeName(int ascty);
std::string dataTypeName(int dscty);

} // namespace dect2::figdec
