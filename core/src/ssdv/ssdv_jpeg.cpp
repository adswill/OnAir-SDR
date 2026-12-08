// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "ssdv_jpeg.h"
#include <algorithm>
#include <cstdlib>

namespace dect2 {
namespace ssdv {

int BitReader::bits(int n) {
    int v = 0;
    for (int i = 0; i < n; i++, pos++) {
        if (pos >= bytes * 8) { ok = false; return 0; }
        v = (v << 1) | ((data[pos >> 3] >> (7 - (pos & 7))) & 1);
    }
    return v;
}

void BitWriter::put(uint32_t v, int len) {
    for (int i = len - 1; i >= 0; i--) {
        acc = (acc << 1) | ((v >> i) & 1);
        if (++n == 8) {
            out.push_back((uint8_t)acc);
            if (stuff && (uint8_t)acc == 0xFF) out.push_back(0);
            acc = 0; n = 0;
        }
    }
}

void BitWriter::align() { if (n) put(0xFF, 8 - n); }

bool Huffman::build(const uint8_t* counts, const uint8_t* values, int nValues) {
    int code = 0, k = 0;
    len_.fill(0);
    for (int l = 1; l <= 16; l++) {
        first_[l] = code; index_[l] = k; count_[l] = counts[l - 1];
        for (int i = 0; i < counts[l - 1]; i++, k++, code++) {
            if (k >= nValues || k >= 256 || code >= (1 << l)) return false;
            values_[k] = values[k];
            code_[values[k]] = (uint16_t)code;
            len_[values[k]] = (uint8_t)l;
        }
        code <<= 1;
    }
    return true;
}

int Huffman::decode(BitReader& r) const {
    int code = 0;
    for (int l = 1; l <= 16; l++) {
        code = (code << 1) | r.bits(1);
        if (!r.ok) return -1;
        if (code - first_[l] < count_[l] && code >= first_[l]) return values_[index_[l] + code - first_[l]];
    }
    r.ok = false;
    return -1;
}

namespace {

// ITU-T T.81 Annex K, tables K.3 to K.6
const uint8_t kDcCounts[2][16] = {{0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0}, {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0}};
const uint8_t kDcValues[12] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11};
const uint8_t kAcCounts[2][16] = {{0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7D}, {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77}};
const uint8_t kAcValues[2][162] = {
    {0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08,
     0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1, 0xF0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27, 0x28,
     0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
     0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
     0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6,
     0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1, 0xE2,
     0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA},
    {0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91,
     0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52, 0xF0, 0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A, 0x26,
     0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
     0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
     0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4,
     0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA,
     0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA}};

// The tables of quality level 4 (Annex K with even values), zigzag order; the other levels scale them
const uint8_t kQuant[2][64] = {
    {16, 12, 12, 14, 12, 10, 16, 14, 14, 14, 18, 18, 16, 20, 24, 40, 26, 24, 22, 22, 24, 50, 36, 38, 30, 40, 58, 52, 62, 60, 58, 52,
     56, 56, 64, 72, 92, 78, 64, 68, 88, 70, 56, 56, 80, 110, 82, 88, 96, 98, 104, 104, 104, 62, 78, 114, 122, 112, 100, 120, 92, 102, 104, 100},
    {18, 18, 18, 22, 22, 22, 48, 26, 26, 48, 100, 66, 56, 66, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
     100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100}};

int category(int v) {
    int n = 0;
    for (int a = std::abs(v); a; a >>= 1) n++;
    return n;
}

void putValue(BitWriter& w, int v, int n) { w.put((uint32_t)(v < 0 ? v + (1 << n) - 1 : v), n); }
int getValue(BitReader& r, int n) {
    const int v = r.bits(n);
    return n && v < (1 << (n - 1)) ? v - (1 << n) + 1 : v;
}

} // namespace

Tables standardTables(bool chroma) {
    struct All {
        Huffman dc[2], ac[2];
        All() { for (int i = 0; i < 2; i++) { dc[i].build(kDcCounts[i], kDcValues, 12); ac[i].build(kAcCounts[i], kAcValues[i], 162); } }
    };
    static const All a;
    return {&a.dc[chroma ? 1 : 0], &a.ac[chroma ? 1 : 0]};
}

bool readBlock(BitReader& r, const Huffman& dc, const Huffman& ac, Block& b) {
    b.fill(0);
    const int s = dc.decode(r);
    if (s < 0 || s > 15) return false;
    b[0] = getValue(r, s);
    for (int k = 1; k < 64; k++) {
        const int rs = ac.decode(r);
        if (rs < 0) return false;
        const int run = rs >> 4, size = rs & 15;
        if (!size) {
            if (run != 15) break;   // end of block
            k += 15;
            continue;
        }
        k += run;
        if (k > 63) return false;
        b[k] = getValue(r, size);
    }
    return r.ok;
}

void writeBlock(BitWriter& w, const Tables& t, const Block& b) {
    const int s = category(b[0]);
    t.dc->encode(w, s);
    putValue(w, b[0], s);
    int run = 0;
    for (int k = 1; k < 64; k++) {
        if (!b[k]) { run++; continue; }
        for (; run > 15; run -= 16) t.ac->encode(w, 0xF0);
        const int n = category(b[k]);
        t.ac->encode(w, (run << 4) | n);
        putValue(w, b[k], n);
        run = 0;
    }
    if (run) t.ac->encode(w, 0);
}

std::array<uint8_t, 64> quantTable(int quality, bool chroma) {
    static const int percent[8] = {0, 14, 29, 43, 50, 71, 86, 100};
    const int p = percent[quality & 7];
    const int scale = p == 0 ? 5000 : p < 50 ? 5000 / p : 200 - 2 * p;
    std::array<uint8_t, 64> t{};
    for (int i = 0; i < 64; i++) t[i] = (uint8_t)std::min(255, std::max(1, (kQuant[chroma ? 1 : 0][i] * scale + 50) / 100));
    return t;
}

bool readJpeg(const uint8_t* d, size_t n, Source& out) {
    if (n < 4 || d[0] != 0xFF || d[1] != 0xD8) return false;
    std::array<std::array<int, 64>, 4> q{};
    Huffman dc[4], ac[4];
    bool haveQ[4] = {}, haveDc[4] = {}, haveAc[4] = {};
    int id[3] = {}, tq[3] = {}, restart = 0;
    bool frame = false;
    size_t p = 2;
    while (p + 4 <= n) {
        if (d[p] != 0xFF) return false;
        const int m = d[p + 1];
        if (m == 0xFF) { p++; continue; }
        const size_t len = ((size_t)d[p + 2] << 8) | d[p + 3];
        if (len < 2 || p + 2 + len > n) return false;
        const uint8_t* s = d + p + 4;
        const size_t sn = len - 2;
        p += 2 + len;
        if (m == 0xDB) {
            for (size_t i = 0; i < sn;) {
                const int wide = s[i] >> 4, t = s[i] & 3;
                i++;
                if (i + (wide ? 128u : 64u) > sn) return false;
                for (int k = 0; k < 64; k++, i += wide ? 2 : 1) q[t][k] = wide ? (s[i] << 8) | s[i + 1] : s[i];
                haveQ[t] = true;
            }
        } else if (m == 0xC4) {
            for (size_t i = 0; i < sn;) {
                if (i + 17 > sn) return false;
                const int cls = s[i] >> 4, t = s[i] & 3;
                int total = 0;
                for (int k = 0; k < 16; k++) total += s[i + 1 + k];
                if (i + 17 + total > sn || !(cls ? ac : dc)[t].build(s + i + 1, s + i + 17, total)) return false;
                (cls ? haveAc : haveDc)[t] = true;
                i += 17 + total;
            }
        } else if (m == 0xC0 || m == 0xC1) {
            if (sn < 15 || s[0] != 8 || s[5] != 3) return false;
            out.height = (s[1] << 8) | s[2];
            out.width = (s[3] << 8) | s[4];
            for (int c = 0; c < 3; c++) { id[c] = s[6 + 3 * c]; tq[c] = s[8 + 3 * c] & 3; }
            const int y = s[7];
            if (s[10] != 0x11 || s[13] != 0x11) return false;
            if (y == 0x22) out.mode = 0; else if (y == 0x12) out.mode = 1; else if (y == 0x21) out.mode = 2; else if (y == 0x11) out.mode = 3; else return false;
            frame = true;
        } else if (m >= 0xC2 && m <= 0xCF && m != 0xC8 && m != 0xCC) {
            return false;   // progressive, lossless or arithmetic
        } else if (m == 0xDD) {
            if (sn < 2) return false;
            restart = (s[0] << 8) | s[1];
        } else if (m == 0xDA) {
            if (!frame || sn < 10 || s[0] != 3) return false;
            if (out.width < 16 || out.height < 16 || out.width > 4080 || out.height > 4080 || out.width % 16 || out.height % 16) return false;
            int td[3], ta[3];
            for (int c = 0; c < 3; c++) {
                if (s[1 + 2 * c] != id[c]) return false;
                td[c] = (s[2 + 2 * c] >> 4) & 3; ta[c] = s[2 + 2 * c] & 3;
                if (!haveDc[td[c]] || !haveAc[ta[c]] || !haveQ[tq[c]]) return false;
            }
            // the entropy-coded data without stuffing, cut at the restart markers
            std::vector<std::vector<uint8_t>> parts(1);
            for (size_t i = p; i < n; i++) {
                if (d[i] != 0xFF) { parts.back().push_back(d[i]); continue; }
                if (i + 1 >= n) break;
                const int nx = d[i + 1];
                if (nx == 0xFF) continue;
                i++;
                if (nx == 0) parts.back().push_back(0xFF);
                else if (nx >= 0xD0 && nx <= 0xD7) parts.emplace_back();
                else break;
            }
            const int luma = lumaH(out.mode) * lumaV(out.mode);
            const int mcus = (out.width / (8 * lumaH(out.mode))) * (out.height / (8 * lumaV(out.mode)));
            if (mcus > 0xFFFF) return false;
            out.blocks.clear();
            size_t part = 0;
            BitReader r{parts[0].data(), parts[0].size()};
            int pred[3] = {};
            for (int mcu = 0; mcu < mcus; mcu++) {
                if (restart && mcu && mcu % restart == 0) {
                    if (++part >= parts.size()) return false;
                    r = BitReader{parts[part].data(), parts[part].size()};
                    pred[0] = pred[1] = pred[2] = 0;
                }
                for (int k = 0; k < luma + 2; k++) {
                    const int c = k < luma ? 0 : k - luma + 1;
                    Block b;
                    if (!readBlock(r, dc[td[c]], ac[ta[c]], b)) return false;
                    pred[c] = std::min(32767, std::max(-32768, pred[c] + b[0]));
                    b[0] = pred[c];
                    for (int i = 0; i < 64; i++) b[i] = (int)std::min<long long>(1 << 20, std::max<long long>(-(1 << 20), (long long)b[i] * q[tq[c]][i]));
                    out.blocks.push_back(b);
                }
            }
            return true;
        }
    }
    return false;
}

std::vector<uint8_t> jpegHeaders(int width, int height, int mode, int quality) {
    std::vector<uint8_t> o = {0xFF, 0xD8, 0xFF, 0xE0, 0, 16, 'J', 'F', 'I', 'F', 0, 1, 1, 1, 0, 72, 0, 72, 0, 0};
    auto segment = [&](int marker, size_t body) {
        o.insert(o.end(), {0xFF, (uint8_t)marker, (uint8_t)((body + 2) >> 8), (uint8_t)(body + 2)});
    };
    for (int t = 0; t < 2; t++) {
        const auto q = quantTable(quality, t != 0);
        segment(0xDB, 65);
        o.push_back((uint8_t)t);
        o.insert(o.end(), q.begin(), q.end());
    }
    segment(0xC0, 15);
    o.insert(o.end(), {8, (uint8_t)(height >> 8), (uint8_t)height, (uint8_t)(width >> 8), (uint8_t)width, 3,
                       1, (uint8_t)((lumaH(mode) << 4) | lumaV(mode)), 0, 2, 0x11, 1, 3, 0x11, 1});
    for (int t = 0; t < 2; t++) {
        segment(0xC4, 17 + 12);
        o.push_back((uint8_t)t);
        o.insert(o.end(), kDcCounts[t], kDcCounts[t] + 16);
        o.insert(o.end(), kDcValues, kDcValues + 12);
        segment(0xC4, 17 + 162);
        o.push_back((uint8_t)(0x10 | t));
        o.insert(o.end(), kAcCounts[t], kAcCounts[t] + 16);
        o.insert(o.end(), kAcValues[t], kAcValues[t] + 162);
    }
    segment(0xDA, 10);
    o.insert(o.end(), {3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0});
    return o;
}

} // namespace ssdv
} // namespace dect2
