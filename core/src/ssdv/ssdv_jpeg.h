// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The parts of baseline JPEG (ITU-T T.81) that SSDV needs at the level of quantised coefficients: a bit reader and writer, the standard
// Huffman tables of Annex K, the quantisation tables of the eight SSDV quality levels, a parser for a source picture and the file headers.
// Blocks are in zigzag order throughout.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace ssdv {

using Block = std::array<int, 64>;

// Luminance sampling factors of the SSDV subsampling modes 0 .. 3; chrominance is always 1 x 1
inline int lumaH(int mode) { return mode == 0 || mode == 2 ? 2 : 1; }
inline int lumaV(int mode) { return mode == 0 || mode == 1 ? 2 : 1; }

struct BitReader {
    const uint8_t* data = nullptr;
    size_t bytes = 0, pos = 0;   // pos in bits
    bool ok = true;              // false after reading past the end or an unknown code
    int bits(int n);
};

struct BitWriter {
    std::vector<uint8_t> out;
    uint32_t acc = 0;
    int n = 0;                   // bits waiting in acc
    bool stuff = false;          // a 0x00 after every 0xFF (a JPEG file; SSDV payloads have none)
    void put(uint32_t v, int len);
    void align();                // pad with ones to a byte boundary
};

class Huffman {
public:
    bool build(const uint8_t* counts, const uint8_t* values, int nValues);   // counts: codes of length 1 .. 16
    int decode(BitReader& r) const;                                          // the symbol, -1 on a bad code
    void encode(BitWriter& w, int symbol) const { w.put(code_[symbol], len_[symbol]); }
private:
    std::array<int, 17> first_{}, count_{}, index_{};
    std::array<uint8_t, 256> values_{}, len_{};
    std::array<uint16_t, 256> code_{};
};

struct Tables { const Huffman* dc; const Huffman* ac; };
Tables standardTables(bool chroma);

// One block. diff / dc is the DC difference, the AC terms are the levels themselves.
bool readBlock(BitReader& r, const Huffman& dc, const Huffman& ac, Block& b);
void writeBlock(BitWriter& w, const Tables& t, const Block& b);

std::array<uint8_t, 64> quantTable(int quality, bool chroma);   // quality 0 .. 7

struct Source {
    int width = 0, height = 0, mode = 0;
    std::vector<Block> blocks;   // per MCU: the luminance blocks, Cb, Cr; dequantised, DC absolute
};
bool readJpeg(const uint8_t* data, size_t n, Source& out);   // baseline, three components, one scan, width and height 16 .. 4080 in steps of 16

std::vector<uint8_t> jpegHeaders(int width, int height, int mode, int quality);   // SOI up to and including the scan header

} // namespace ssdv
} // namespace dect2
