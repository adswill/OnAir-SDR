// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sensors/subghz_check.h"

namespace dect2::subghz {

namespace {
// MSB-first CRC of `width` <= 8 bits, worked left aligned in a byte
uint8_t crcNarrow(const uint8_t* d, size_t n, unsigned width, uint8_t poly, uint8_t init) {
    const unsigned shift = 8 - width;
    unsigned r = (init << shift) & 0xff;
    const unsigned p = (poly << shift) & 0xff;
    for (size_t i = 0; i < n; i++) {
        r ^= d[i];
        for (int k = 0; k < 8; k++) r = (r & 0x80 ? (r << 1) ^ p : r << 1) & 0xff;
    }
    return (uint8_t)(r >> shift);
}

uint8_t pn9Byte(unsigned& state) {
    const uint8_t out = (uint8_t)state;
    for (int k = 0; k < 8; k++) {
        const unsigned fed = (state ^ (state >> 5)) & 1;
        state = (state >> 1) | (fed << 8);
    }
    return out;
}

// frames of start bit, 8 data bits and the given trailer
std::vector<uint8_t> uartFrames(const Row& in, unsigned from, int start, bool msbFirst, bool parity, int stop, unsigned stops) {
    std::vector<uint8_t> out;
    const unsigned frame = 9 + (parity ? 1 : 0) + stops;
    for (unsigned pos = from; pos + frame <= in.size(); pos += frame) {
        if (in.bit(pos) != start) break;
        uint8_t b = in.byteAt(pos + 1);
        if (!msbFirst) b = reverse8(b);
        unsigned k = pos + 9;
        if (parity && in.bit(k++) != parity8(b)) break;
        bool ok = true;
        for (unsigned s = 0; s < stops; s++) ok = ok && in.bit(k + s) == stop;
        if (!ok) break;
        out.push_back(b);
    }
    return out;
}

bool matchesAt(const Row& in, unsigned pos, const Row& pat) {
    if (pat.empty() || pos + pat.size() > in.size()) return false;
    for (unsigned i = 0; i < pat.size(); i++) if (in.bit(pos + i) != pat.bit(i)) return false;
    return true;
}
}

uint8_t crc4(const uint8_t* d, size_t n, uint8_t poly, uint8_t init) { return crcNarrow(d, n, 4, poly, init); }
uint8_t crc7(const uint8_t* d, size_t n, uint8_t poly, uint8_t init) { return crcNarrow(d, n, 7, poly, init); }
uint8_t crc8(const uint8_t* d, size_t n, uint8_t poly, uint8_t init) { return crcNarrow(d, n, 8, poly, init); }

uint16_t crc16(const uint8_t* d, size_t n, uint16_t poly, uint16_t init) {
    unsigned r = init;
    for (size_t i = 0; i < n; i++) {
        r ^= (unsigned)d[i] << 8;
        for (int k = 0; k < 8; k++) r = (r & 0x8000 ? (r << 1) ^ poly : r << 1) & 0xffff;
    }
    return (uint16_t)r;
}

uint8_t crc8Reflected(const uint8_t* d, size_t n, uint8_t poly, uint8_t init) {
    unsigned r = reverse8(init);
    const unsigned p = reverse8(poly);
    for (size_t i = 0; i < n; i++) {
        r ^= d[i];
        for (int k = 0; k < 8; k++) r = r & 1 ? (r >> 1) ^ p : r >> 1;
    }
    return (uint8_t)r;
}

uint16_t crc16Lsb(const uint8_t* d, size_t n, uint16_t poly, uint16_t init) {
    unsigned r = init;
    for (size_t i = 0; i < n; i++) {
        r ^= d[i];
        for (int k = 0; k < 8; k++) r = r & 1 ? (r >> 1) ^ poly : r >> 1;
    }
    return (uint16_t)r;
}

uint8_t lfsrDigest8(const uint8_t* d, size_t n, uint8_t gen, uint8_t key) {
    unsigned sum = 0, k = key;
    for (size_t i = 0; i < n; i++)
        for (int b = 7; b >= 0; b--) {
            if ((d[i] >> b) & 1) sum ^= k;
            k = k & 1 ? (k >> 1) ^ gen : k >> 1;
        }
    return (uint8_t)sum;
}

uint16_t lfsrDigest16(const uint8_t* d, size_t n, uint16_t gen, uint16_t key) {
    unsigned sum = 0, k = key;
    for (size_t i = 0; i < n; i++)
        for (int b = 7; b >= 0; b--) {
            if ((d[i] >> b) & 1) sum ^= k;
            k = k & 1 ? (k >> 1) ^ gen : k >> 1;
        }
    return (uint16_t)sum;
}

uint8_t lfsrDigest8Reverse(const uint8_t* d, size_t n, uint8_t gen, uint8_t key) {
    unsigned sum = 0, k = key;
    for (size_t i = n; i-- > 0;)
        for (int b = 7; b >= 0; b--) {
            if ((d[i] >> b) & 1) sum ^= k;
            k = k & 1 ? (k >> 1) ^ gen : k >> 1;
        }
    return (uint8_t)sum;
}

uint8_t lfsrDigest8Reflect(const uint8_t* d, size_t n, uint8_t gen, uint8_t key) {
    unsigned sum = 0, k = key;
    for (size_t i = n; i-- > 0;)
        for (int b = 0; b < 8; b++) {
            if ((d[i] >> b) & 1) sum ^= k;
            k = (k & 0x80 ? (k << 1) ^ gen : k << 1) & 0xff;
        }
    return (uint8_t)sum;
}

int parity8(uint8_t b) {
    b ^= (uint8_t)(b >> 4);
    b ^= (uint8_t)(b >> 2);
    b ^= (uint8_t)(b >> 1);
    return b & 1;
}

int parityBytes(const uint8_t* d, size_t n) { return parity8(xorBytes(d, n)); }

uint8_t xorBytes(const uint8_t* d, size_t n) {
    uint8_t x = 0;
    for (size_t i = 0; i < n; i++) x ^= d[i];
    return x;
}

unsigned sumBytes(const uint8_t* d, size_t n) {
    unsigned s = 0;
    for (size_t i = 0; i < n; i++) s += d[i];
    return s;
}

unsigned sumNibbles(const uint8_t* d, size_t n) {
    unsigned s = 0;
    for (size_t i = 0; i < n; i++) s += (d[i] >> 4) + (d[i] & 15);
    return s;
}

uint8_t reverseNibbles(uint8_t b) {
    b = (uint8_t)(((b & 0xaa) >> 1) | ((b & 0x55) << 1));
    return (uint8_t)(((b & 0xcc) >> 2) | ((b & 0x33) << 2));
}

uint8_t reverse8(uint8_t b) {
    b = reverseNibbles(b);
    return (uint8_t)((b >> 4) | (b << 4));
}

uint32_t reverse32(uint32_t v) {
    uint32_t r = 0;
    for (int i = 0; i < 32; i++) r |= ((v >> i) & 1u) << (31 - i);
    return r;
}

void reverseBuffer(uint8_t* d, size_t n) {
    for (size_t i = 0; i < n; i++) d[i] = reverse8(d[i]);
}

void reverseNibbleBuffer(uint8_t* d, size_t n) {
    for (size_t i = 0; i < n; i++) d[i] = reverseNibbles(d[i]);
}

void whitenIbm(uint8_t* d, size_t n) {
    unsigned state = 0x1ff;
    for (size_t i = 0; i < n; i++) d[i] ^= pn9Byte(state);
}

void whitenCcitt(uint8_t* d, size_t n) {
    unsigned state = 0x1ff;
    for (size_t i = 0; i < n; i++) d[i] ^= reverse8(pn9Byte(state));
}

Row unstuff4b1s(const Row& in, unsigned from) {
    Row out;
    for (unsigned pos = from; pos + 5 <= in.size() && in.bit(pos + 4); pos += 5)
        for (unsigned k = 0; k < 4; k++) out.push(in.bit(pos + k));
    return out;
}

std::vector<uint8_t> uart8n1(const Row& in, unsigned from) { return uartFrames(in, from, 0, false, false, 1, 1); }

std::vector<uint8_t> uart8n2(const Row& in, unsigned from) {
    while (from < in.size() && in.bit(from)) from++;
    return uartFrames(in, from, 0, false, false, 1, 2);
}

std::vector<uint8_t> uart8o1(const Row& in, unsigned from) { return uartFrames(in, from, 1, true, true, 0, 1); }

Row symbolDecode(const Row& in, const Row& zero, const Row& one, const Row& sync, unsigned from) {
    Row out;
    for (unsigned pos = from; pos < in.size();) {
        if (matchesAt(in, pos, sync)) pos += sync.size();
        else if (matchesAt(in, pos, zero)) { out.push(0); pos += zero.size(); }
        else if (matchesAt(in, pos, one)) { out.push(1); pos += one.size(); }
        else break;
    }
    return out;
}

}  // namespace dect2::subghz
