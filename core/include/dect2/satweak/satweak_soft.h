// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weak-signal tools for the satellite downlinks with no error correction (FY-2 S-VISSR, GOES GVAR, GOES sensor data).
// Such a link cannot be repaired: at an Es/N0 of 3 dB about 4 % of its bits arrive wrong whatever the receiver does. Three things
// still help a great deal:
//   * the long known pattern in front of every block (10000 symbols) is found by correlation, far below the level of any picture;
//   * the noise and amplitude are measured on that pattern, so every symbol comes with how much it can be trusted;
//   * a weather picture changes slowly from pixel to pixel. Each pixel is chosen from all values it can have, weighted by what the
//     symbols say and by what its neighbours say. Where the symbols are clear they decide alone; where they are noise the
//     neighbours do.
#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

namespace dect2::satweak {

// Soft symbols (one real value per BPSK symbol, after carrier and timing) kept by their number from the start
class SoftStream {
public:
    void clear() { v_.clear(); base_ = 0; }
    void push(float x) { v_.push_back(x); }
    int64_t begin() const { return base_; }
    int64_t end() const { return base_ + (int64_t)v_.size(); }
    const float* at(int64_t i) const { return v_.data() + (i - base_); }   // i in [begin(), end())
    // drop what lies before `keepFrom`, when enough has gathered to be worth moving the rest
    void trim(int64_t keepFrom);

private:
    std::vector<float> v_;
    int64_t base_ = 0;
};

// Finds a long known +-1 pattern in a SoftStream. The sign of the whole pattern is ignored (a Costas loop's 180 degrees).
class SoftSync {
public:
    struct Hit {
        int64_t at = 0;        // number of the pattern's first symbol
        float score = 0;       // correlation, 0 .. 1
        float amp = 0;         // symbol amplitude measured on the pattern
        float noise = 1;       // noise variance (of the real part) measured on the pattern
        // multiply a symbol by this to get its half log-likelihood ratio
        float scale() const { return amp / (noise > 1e-12f ? noise : 1e-12f); }
    };
    void configure(const std::vector<float>& pattern, float sigmas = 6.f);
    void reset(int64_t from = 0) { next_ = from; last_ = -1; ref_ = 0; }
    // searches what has arrived since the last call; hits come in order
    void scan(const SoftStream& s, std::vector<Hit>& out);
    int length() const { return (int)pat_.size(); }

private:
    std::vector<float> pat_, specRe_, specIm_;
    int log2n_ = 0, n_ = 0;
    float thr_ = 1, ref_ = 0;                 // ref_: what a real hit has scored lately
    int64_t next_ = 0, last_ = -1;
};

// the pattern of a differentially coded bit sequence: the level changes on a 1 (NRZ-M), or on a 0 when `changeOnZero` (NRZ-S)
std::vector<float> differentialPattern(const std::vector<uint8_t>& bits, bool changeOnZero);

// One picture row waiting to be estimated: `bits` of every pixel, most significant first
struct SoftRow {
    int bits = 8, width = 0;
    std::vector<float> h;           // width * (bits + 1): half LLRs of the symbol before the word and of the word's symbols
    std::vector<uint8_t> flip;      // per pixel: the bits of the value that are sent inverted (scrambler, NRZ-S, inverted samples)
};

// An empty row (every pixel unknown), and one pixel of it: sym points at the symbol of the word's first bit (sym[-1] must exist) and
// mask at that bit's inversion. fillRow() below does this for words at a fixed distance.
void initRow(SoftRow& r, int width, int bits);
void setPixel(SoftRow& r, int x, const float* sym, const uint8_t* mask, float scale, bool invertValue = false);

// Fills a row from a block's soft symbols. sym[k] is the symbol of data bit k (sym[-1] must exist), nsym the number of usable data
// bits, mask[k] 1 where bit k of the block is inverted on the way (scrambler or the code), scale as SoftSync::Hit::scale().
// Pixel x starts at data bit first + x * stride and its top `bits` bits are used. Pixels beyond nsym are left as unknown.
void fillRow(SoftRow& r, const float* sym, size_t nsym, const uint8_t* mask, size_t first, size_t stride, int width, int bits, float scale, bool invertValue = false);

// Estimates a row. up / down: the neighbouring rows' pixels (or null); cur: an earlier estimate of this row, for left and right
// (or null). Pixels come out 8 bits wide whatever `bits` is.
void estimateRow(const SoftRow& r, const uint8_t* up, const uint8_t* down, const uint8_t* cur, uint8_t* out);

// A channel's rows as they arrive. A row is shown as soon as it is there (from the row above and its own symbols) and once more
// when the row below it has come.
class SoftPlane {
public:
    void reset() { prevY_ = -1000000; prevPix_.clear(); beforePix_.clear(); prevRow_ = SoftRow(); }
    struct Out { int y = 0; std::vector<uint8_t> pix; };
    // returns the rows that changed: the new one, and the one above it when it was held back
    std::vector<Out> push(int y, SoftRow&& r);

private:
    SoftRow prevRow_;
    std::vector<uint8_t> prevPix_, beforePix_;
    int prevY_ = -1000000, beforeY_ = -1000000;
};

// Averages blocks of fx x fy pixels of the rows as they come (and again when a row is refined): the reduced pictures
class Reducer {
public:
    void configure(int fx, int fy) { fx_ = fx; fy_ = fy; groups_.clear(); }
    void reset() { groups_.clear(); }
    // returns the reduced row number; out receives its pixels (width / fx)
    int push(int y, const std::vector<uint8_t>& row, std::vector<uint8_t>& out);

private:
    struct Group { int k = -1; std::vector<std::vector<uint8_t>> rows; };
    int fx_ = 2, fy_ = 2;
    std::deque<Group> groups_;
};

// Half log-likelihood ratio of a data bit of a differentially coded stream (positive: the bit is 1). sym points at its symbol.
inline float diffBit(const float* sym, float scale, bool inverted) {
    const float a = sym[-1] * scale, b = sym[0] * scale;
    const float m = (a < 0 ? -a : a) < (b < 0 ? -b : b) ? (a < 0 ? -a : a) : (b < 0 ? -b : b);
    const float v = (a < 0) != (b < 0) ? m : -m;   // a change of level is a 1
    return inverted ? -v : v;
}

// A number that goes up by one every block (the scan line counter), read through noise: every possible difference between the number
// and the block count keeps a score, so a few blocks together settle it even when no single one can be read.
class CounterTracker {
public:
    void configure(int bits, int maxValue);
    void reset();
    // llr: `bits` half LLRs, most significant first; blockNo counts the blocks (or scans) the number goes up with. Returns the value.
    int update(int64_t blockNo, const float* llr);
    // how far the best choice is ahead of the second one (half LLR units); small: not settled yet
    float margin() const { return margin_; }

private:
    int bits_ = 12, max_ = 2501;
    std::vector<float> score_;
    float margin_ = 0;
};

} // namespace dect2::satweak
