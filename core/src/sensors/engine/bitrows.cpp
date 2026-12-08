// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sensors/subghz.h"
#include "dect2/sensors/subghz_check.h"

namespace dect2::subghz {

namespace {
// a long row of one repeated byte is noise that keeps the slicer busy: cut it back
constexpr unsigned kGuardBits = 480, kGuardKeep = 240, kGuardFirst = 20, kGuardLast = 59;

int hexDigit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}
}

void Row::push(int bit) {
    if (bits_ >= kMaxRowBits) return;
    if ((bits_ & 7) == 0) data_.push_back(0);
    if (bit) data_[bits_ >> 3] |= (uint8_t)(0x80 >> (bits_ & 7));
    bits_++;
    if (bits_ == kGuardBits) {
        bool same = true;
        for (unsigned i = kGuardFirst + 1; i <= kGuardLast && same; i++) same = data_[i] == data_[kGuardFirst];
        if (same) truncate(kGuardKeep);
    }
}

void Row::pushBits(uint32_t value, unsigned count) {
    while (count--) push((value >> count) & 1);
}

void Row::appendNibble(unsigned v) {
    const unsigned at = bits_;
    resize(at + 4);
    for (unsigned k = 0; k < 4 && at + k < bits_; k++)
        if (v & (8u >> k)) data_[(at + k) >> 3] |= (uint8_t)(0x80 >> ((at + k) & 7));
}

void Row::truncate(unsigned bits) {
    if (bits >= bits_) return;
    bits_ = bits;
    data_.resize((bits + 7) / 8);
    if (bits & 7) data_.back() &= (uint8_t)(0xff << (8 - (bits & 7)));
}

void Row::resize(unsigned bits) {
    if (bits > kMaxRowBits) bits = kMaxRowBits;
    if (bits <= bits_) { truncate(bits); return; }
    data_.resize((bits + 7) / 8, 0);
    bits_ = bits;
}

uint8_t Row::byteAt(unsigned pos) const {
    unsigned v = 0;
    for (unsigned i = 0; i < 8; i++) v = (v << 1) | (unsigned)bit(pos + i);
    return (uint8_t)v;
}

void Row::extract(unsigned pos, unsigned count, uint8_t* out) const {
    for (unsigned i = 0; i < (count + 7) / 8; i++) out[i] = byteAt(pos + 8 * i);
    if (count & 7) out[count / 8] &= (uint8_t)(0xff << (8 - (count & 7)));
}

std::vector<uint8_t> Row::extract(unsigned pos, unsigned count) const {
    std::vector<uint8_t> out((count + 7) / 8);
    extract(pos, count, out.data());
    return out;
}

void Row::invert() {
    for (auto& b : data_) b = (uint8_t)~b;
    if (bits_ & 7) data_.back() &= (uint8_t)(0xff << (8 - (bits_ & 7)));
}

void Row::reflectBytes() {
    const unsigned whole = bits_ / 8, rest = bits_ & 7;
    for (unsigned i = 0; i < whole; i++) data_[i] = reverse8(data_[i]);
    // the reversed byte holds the valid bits at its low end: move them back up
    if (rest) data_[whole] = (uint8_t)(reverse8(data_[whole]) << (8 - rest));
}

void Row::nrzsDecode() {
    int prev = 0;
    for (unsigned i = 0; i < bits_; i++) {
        const int cur = bit(i);
        const uint8_t mask = (uint8_t)(0x80 >> (i & 7));
        if (cur == prev) data_[i >> 3] |= mask; else data_[i >> 3] &= (uint8_t)~mask;
        prev = cur;
    }
}

void Row::nrzmDecode() {
    nrzsDecode();
    invert();
}

unsigned Row::find(const uint8_t* pattern, unsigned count, unsigned from) const {
    for (unsigned pos = from; count <= bits_ && pos <= bits_ - count; pos++) {
        unsigned k = 0;
        while (k < count && bit(pos + k) == ((pattern[k >> 3] >> (7 - (k & 7))) & 1)) k++;
        if (k == count) return pos;
    }
    return bits_;
}

unsigned Row::find(const Row& pattern, unsigned from) const { return find(pattern.data_.data(), pattern.bits_, from); }

unsigned Row::manchesterDecode(unsigned from, Row& out, unsigned maxBits) const {
    unsigned pos = from, n = 0;
    // the second half of the last pair may lie one bit past the row end, where it reads as 0
    while (n < maxBits && pos < bits_ && bit(pos) != bit(pos + 1)) {
        out.push(bit(pos + 1));
        pos += 2;
        n++;
    }
    return pos;
}

unsigned Row::diffManchesterDecode(unsigned from, Row& out, unsigned maxBits) const {
    unsigned pos = from, n = 0;
    bool aligning = true, checkBoundary = false;
    // a period or the look-ahead may reach one bit past the row end, where it reads as 0
    while (n < maxBits && pos < bits_) {
        const int a = bit(pos), b = bit(pos + 1);
        if (aligning) {
            // `from` may lie one raw bit before the period grid
            if (a == b) aligning = false;
            else if (b == bit(pos + 2)) { aligning = false; pos++; continue; }
        } else if (checkBoundary && a == bit(pos - 1)) {
            break;
        }
        out.push(bit(pos) == bit(pos + 1));
        checkBoundary = !aligning;
        pos += 2;
        n++;
    }
    return pos;
}

bool Row::sameAs(const Row& other) const { return bits_ == other.bits_ && data_ == other.data_; }

bool Row::samePrefix(const Row& other, unsigned count) const {
    if (bits_ < count || other.bits_ < count) return false;
    for (unsigned i = 0; i < count / 8; i++) if (data_[i] != other.data_[i]) return false;
    for (unsigned i = count & ~7u; i < count; i++) if (bit(i) != other.bit(i)) return false;
    return true;
}

std::string Row::hex() const {
    static const char* digits = "0123456789abcdef";
    std::string s;
    for (unsigned i = 0; i < (bits_ + 3) / 4; i++) s += digits[(data_[i / 2] >> (i & 1 ? 0 : 4)) & 15];
    return s;
}

std::string Row::code() const { return "{" + std::to_string(bits_) + "}" + (bits_ ? hex() : "0"); }

bool BitRows::hasData() const {
    for (const auto& r : rows_) if (!r.empty()) return true;
    return false;
}

unsigned BitRows::slotsUsed() const {
    unsigned n = 0;
    for (const auto& r : rows_) n += r.size() > kSlotBits ? (r.size() + kSlotBits - 1) / kSlotBits : 1;
    return n;
}

void BitRows::addBit(int bit) {
    if (rows_.empty()) rows_.emplace_back();
    Row& r = rows_.back();
    if (r.size() && r.size() % kSlotBits == 0 && slotsUsed() >= kMaxRows) return;   // no slot left to grow into
    r.push(bit);
}

void BitRows::addRow() {
    if (slotsUsed() < kMaxRows) rows_.emplace_back();
    else rows_.back().clear();
}

void BitRows::addSync() {
    if (rows_.empty() || rowHasBits()) addRow();
    rows_.back().addSyncMark();
}

void BitRows::append(Row row) {
    if (slotsUsed() < kMaxRows) rows_.push_back(std::move(row));
    else rows_.back() = std::move(row);
}

void BitRows::invert() {
    for (auto& r : rows_) r.invert();
}

unsigned BitRows::countEqual(unsigned row) const {
    unsigned n = 0;
    for (const auto& r : rows_) n += r.sameAs(rows_[row]);
    return n;
}

int BitRows::findRepeated(unsigned minRepeats, unsigned minBits) const {
    for (unsigned i = 0; i < size(); i++)
        if (rows_[i].size() >= minBits && countEqual(i) >= minRepeats) return (int)i;
    return -1;
}

int BitRows::findRepeatedPrefix(unsigned minRepeats, unsigned minBits) const {
    for (unsigned i = 0; i < size(); i++) {
        if (rows_[i].size() < minBits) continue;
        unsigned n = 0;
        for (const auto& r : rows_) n += r.samePrefix(rows_[i], minBits);
        if (n >= minRepeats) return (int)i;
    }
    return -1;
}

bool BitRows::parse(const std::string& text, BitRows& out) {
    out.clear();
    Row row;
    long length = -1;
    bool digits = false;
    bool slash = false;   // a '/' opened the current row, so a '{' after it opens yet another one
    auto close = [&] {
        if (length >= 0) row.resize((unsigned)length);
        out.append(std::move(row));
        row = Row();
        length = -1;
        digits = false;
        slash = false;
    };
    for (size_t i = 0; i < text.size(); i++) {
        const char c = text[i];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        if (c == '/') { close(); slash = true; continue; }
        if (c == '{') {
            if (digits || length >= 0 || slash) close();
            length = 0;
            size_t k = i + 1;
            for (; k < text.size() && text[k] >= '0' && text[k] <= '9'; k++) {
                length = length * 10 + (text[k] - '0');
                if (length > (long)kMaxRowBits) return false;
            }
            if (k == i + 1 || k >= text.size() || text[k] != '}') return false;
            i = k;
            continue;
        }
        if (!digits && c == '0' && i + 1 < text.size() && (text[i + 1] == 'x' || text[i + 1] == 'X')) { i++; continue; }
        const int v = hexDigit(c);
        if (v < 0) return false;
        // typed text is not noise: placed directly, past the guard of push()
        if (row.size() + 4 > kMaxRowBits) return false;
        row.appendNibble((unsigned)v);
        digits = true;
    }
    if (digits || length >= 0 || slash) close();
    return true;
}

std::string BitRows::code() const {
    std::string s;
    for (const auto& r : rows_) {
        if (!s.empty()) s += '/';
        s += r.code();
    }
    return s;
}

}  // namespace dect2::subghz
