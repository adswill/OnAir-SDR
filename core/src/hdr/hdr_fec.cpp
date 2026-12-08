// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio channel coding (see hdr_fec.h). Section and figure numbers: SY_IDD_1011s Rev. G (FM) and SY_IDD_1012s Rev. G (AM).
#include "dect2/hdr/hdr_fec.h"
#include <algorithm>

namespace dect2 { namespace hdr {

// 1011s 8.2: an 11-stage register, P(x) = 1 + x^9 + x^11, preset to 0111 1111 111 for each transfer frame
void scramble(uint8_t* bits, size_t n) {
    unsigned reg = 0x3FF;   // bit 10 is the leftmost stage of the preset
    for (size_t i = 0; i < n; i++) {
        const unsigned s = (reg ^ (reg >> 9)) & 1u;   // s[m] = s[m-11] ^ s[m-2]
        reg = (reg >> 1) | (s << 10);
        bits[i] = (uint8_t)(bits[i] ^ s);
    }
}

const ConvCode kCodeFm = {7, {0133, 0171, 0165}};
const ConvCode kCodeE1 = {9, {0561, 0657, 0711}};
const ConvCode kCodeE2 = {9, {0561, 0753, 0711}};

// puncture matrices read column by column
const uint8_t kPunct25[6] = {1, 1, 1, 1, 1, 0};
const uint8_t kPunctE1[15] = {1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 1, 1, 1, 1, 1};
const uint8_t kPunctE2[6] = {1, 0, 1, 1, 0, 0};
const uint8_t kPunctP3[6] = {1, 0, 1, 1, 0, 1};

namespace {

int parity(unsigned v) {
    int p = 0;
    for (; v; v &= v - 1) p ^= 1;
    return p;
}

// the three output bits (g0 in bit 0) of a register whose top bit is the newest input
unsigned branch(const ConvCode& c, unsigned reg) {
    return (unsigned)(parity(reg & c.gen[0]) | parity(reg & c.gen[1]) << 1 | parity(reg & c.gen[2]) << 2);
}

}

void convEncode(const ConvCode& c, const uint8_t* bits, size_t n, uint8_t* out) {
    if (!n) return;
    const int mem = c.k - 1;
    unsigned state = 0;   // the newest bit on top
    for (int i = mem; i > 0; i--) state = (state >> 1) | (unsigned)bits[n - 1 - (size_t)(i - 1) % n] << (mem - 1);
    for (size_t i = 0; i < n; i++) {
        const unsigned reg = state | (unsigned)bits[i] << mem;
        const unsigned o = branch(c, reg);
        for (int m = 0; m < 3; m++) out[3 * i + (size_t)m] = (uint8_t)((o >> m) & 1u);
        state = reg >> 1;
    }
}

// Tail biting is handled by running the trellis over the word with a stretch of its own end in front and of its start behind, from all
// states alike, and keeping only the middle.
void Viterbi::decode(const ConvCode& c, const float* soft, size_t n, uint8_t* out) {
    if (!n) return;
    const int mem = c.k - 1;
    const unsigned ns = 1u << mem, half = ns >> 1;
    const size_t wrap = (size_t)c.k * 14, total = n + 2 * wrap;
    const size_t words = (ns + 63) / 64;
    std::vector<uint8_t> tab(2 * ns);
    for (unsigned r = 0; r < 2 * ns; r++) tab[r] = (uint8_t)branch(c, r);
    m0_.assign(ns, 0.f);
    m1_.assign(ns, 0.f);
    dec_.assign(total * words, 0);
    const size_t first = (n - wrap % n) % n;   // word index of trellis step 0
    for (size_t t = 0, i = first; t < total; t++, i = i + 1 == n ? 0 : i + 1) {
        const float* s = soft + 3 * i;
        float bm[8];
        for (int o = 0; o < 8; o++) bm[o] = ((o & 1) ? s[0] : -s[0]) + ((o & 2) ? s[1] : -s[1]) + ((o & 4) ? s[2] : -s[2]);
        uint64_t* d = &dec_[t * words];
        float best = -1e30f;
        for (unsigned to = 0; to < ns; to++) {
            // `to` holds the input bit on top; its two predecessors differ in the oldest bit
            const unsigned in = to >= half ? 1u : 0u;
            const unsigned from = (to << 1) & (ns - 1);
            const float a = m0_[from] + bm[tab[from | in << mem]];
            const float b = m0_[from | 1] + bm[tab[from | 1 | in << mem]];
            if (b > a) { m1_[to] = b; d[to >> 6] |= 1ull << (to & 63); }
            else m1_[to] = a;
            best = std::max(best, m1_[to]);
        }
        for (unsigned to = 0; to < ns; to++) m1_[to] -= best;
        m0_.swap(m1_);
    }
    unsigned state = (unsigned)(std::max_element(m0_.begin(), m0_.end()) - m0_.begin());
    for (size_t t = total; t-- > 0;) {
        if (t >= wrap && t < wrap + n) out[t - wrap] = (uint8_t)(state >> (mem - 1));
        const unsigned old = (unsigned)(dec_[t * words + (state >> 6)] >> (state & 63)) & 1u;
        state = ((state << 1) & (ns - 1)) | old;
    }
}

int reencodeErrors(const ConvCode& c, const float* soft, const uint8_t* bits, size_t n, int* counted) {
    std::vector<uint8_t> e(3 * n);
    convEncode(c, bits, n, e.data());
    int errors = 0, total = 0;
    for (size_t i = 0; i < e.size(); i++) {
        if (soft[i] == 0.f) continue;
        total++;
        errors += (soft[i] > 0.f) != (e[i] != 0);
    }
    if (counted) *counted = total;
    return errors;
}

// ---------------------------------------------------------------- FM interleavers (1011s 10.2, 10.4)

namespace {

constexpr int kPmPartitions = 20, kPmColumns = 36, kPmBlocks = 16;
constexpr int kPmOrder[kPmPartitions] = {10, 2, 18, 6, 14, 8, 16, 0, 12, 4, 11, 3, 19, 7, 15, 9, 17, 1, 13, 5};

// the place of element k of a partition's interleaver block, as an offset into the 32 x 720 block
int pmElement(int partition, int k) {
    const int row = (k * 11) % 32, col = (k * 11 + k / (32 * 9)) % kPmColumns;
    return row * (kPmPartitions * kPmColumns) + partition * kPmColumns + col;
}

}

// Interleaver I (10.2.3) with M = 1
const std::vector<int>& fmP1Pos() {
    static const std::vector<int> table = [] {
        std::vector<int> t((size_t)kP1EncFm);
        for (int i = 0; i < kP1EncFm; i++) {
            const int partition = kPmOrder[i % kPmPartitions];
            const int block = (i / kPmPartitions + partition * 7) % kPmBlocks;
            t[(size_t)i] = block * kPmBlock + pmElement(partition, i / (kPmPartitions * kPmBlocks));
        }
        return t;
    }();
    return table;
}

// Interleaver II (10.2.4): the same places in every block, in the holes Interleaver I leaves
const std::vector<int>& fmPidsPos() {
    static const std::vector<int> table = [] {
        std::vector<int> t((size_t)kPidsEncFm);
        for (int i = 0; i < kPidsEncFm; i++) {
            const int k = (i / kPmPartitions) % (kPidsEncFm / kPmPartitions) + kP1EncFm / (kPmPartitions * kPmBlocks);
            t[(size_t)i] = pmElement(kPmOrder[i % kPmPartitions], k);
        }
        return t;
    }();
    return table;
}

namespace {

// Interleaver IV (10.2.6) for MP2 and MP3. Bit i of the coded stream is written to a matrix of N places that is read out in order, so
// it leaves delay[i] bits later. The delays repeat every transfer frame (b bits), which lets the receiver start at any frame.
std::vector<int> pxDelays(int frameLen) {
    const int b = 2 * frameLen;                     // bits per transfer frame
    const int J = frameLen == kP3LenMp2 ? 2 : 4;    // partitions (table 10-15)
    const int M = frameLen == kP3LenMp2 ? 4 : 2;
    const int C = 36, B = 32, blockBits = 32 * C, N = B * blockBits * J;
    std::vector<int> count((size_t)J, 0), delay((size_t)b);
    for (int i = 0; i < b; i++) {
        const int partition = ((i + 2 * (M / 4)) / M) % J;
        const int pt = count[(size_t)partition]++;
        int block = (pt + partition * 7 - (blockBits - 1) * (pt / blockBits)) % B;
        if (block < 0) block += B;
        const int row = ((11 * pt) % blockBits) / C, col = (pt * 11) % C;
        const int address = (block * 32 + row) * (J * C) + partition * C + col;
        delay[(size_t)i] = ((address - i) % N + N) % N;
    }
    return delay;
}

// how many frames after its own a frame's last bit leaves
int pxDepth(const std::vector<int>& delay) {
    const int b = (int)delay.size();
    int depth = 0;
    for (int i = 0; i < b; i++) depth = std::max(depth, (i + delay[(size_t)i]) / b);
    return depth;
}

}

void PxDeinterleaver::reset(int frameLen) {
    len_ = frameLen;
    delay_ = pxDelays(frameLen);
    n_ = pxDepth(delay_) + 1;
    i_ = 0;
    ready_ = false;
    mem_.assign((size_t)n_ * delay_.size(), 0.f);
}

bool PxDeinterleaver::push(const float* in, std::vector<float>& out) {
    const int b = 2 * len_;
    if (!b) return false;
    std::copy(in, in + b, mem_.begin() + (std::ptrdiff_t)i_ * b);
    i_ = (i_ + 1) % n_;          // now the oldest frame held
    if (i_ == 0) ready_ = true;
    if (!ready_) return false;
    out.assign((size_t)3 * (size_t)len_, 0.f);
    int k = 0;
    for (size_t m = 0; m < out.size(); m++) {
        if (!kPunctP3[m % 6]) continue;
        const int t = k + delay_[(size_t)k];
        out[m] = mem_[(size_t)((i_ + t / b) % n_) * (size_t)b + (size_t)(t % b)];
        k++;
    }
    return true;
}

void PxInterleaver::reset(int frameLen) {
    len_ = frameLen;
    delay_ = pxDelays(frameLen);
    n_ = pxDepth(delay_) + 1;
    added_ = sent_ = 0;
    ring_.assign((size_t)n_ * delay_.size(), 0);
}

// Frame number f is the one the receiver completes with call number f
bool PxInterleaver::wantsFrame() const { return added_ < sent_ + n_; }

void PxInterleaver::addFrame(const uint8_t* kept) {
    const int b = 2 * len_;
    for (int k = 0; k < b; k++) {
        const int t = k + delay_[(size_t)k];
        const int64_t call = added_ - (n_ - 1) + t / b;
        if (call >= sent_) ring_[(size_t)(call % n_) * (size_t)b + (size_t)(t % b)] = kept[k];
    }
    added_++;
}

void PxInterleaver::call(uint8_t* out) {
    const int b = 2 * len_;
    const auto from = ring_.begin() + (std::ptrdiff_t)(sent_ % n_) * b;
    std::copy(from, from + b, out);
    std::fill(from, from + b, (uint8_t)0);
    sent_++;
}

// ---------------------------------------------------------------- AM interleavers (1012s 10.3, 10.4, figures 10-4 and 10-5)

const int kBlDelay[3] = {2, 1, 5}, kMlDelay[3] = {11, 6, 7}, kBuDelay[3] = {10, 8, 9}, kMuDelay[3] = {4, 3, 0};
const int kElDelay[2] = {0, 1}, kEuDelay[4] = {2, 3, 5, 4};
const int kPidsIlDelay[12] = {0, 1, 12, 13, 6, 5, 18, 17, 11, 7, 23, 19};
const int kPidsIuDelay[12] = {2, 4, 14, 16, 3, 8, 15, 20, 9, 10, 21, 22};

namespace {

// element k (0 .. 749) of interleaver block b, with bit p of its word
AmBit amBit(int b, int k, int p) {
    const int col = (9 * k) % kAmCols;
    const int row = (11 * col + 16 * (k / kAmCols) + 11 * (k / (2 * kAmCols))) % 32;
    return AmBit{(b * 32 + row) * kAmCols + col, p};
}

int pidsRow(int k) { return (11 * (k + k / 15) + 3) % 32; }

}

const AmMaps& amMaps() {
    static const AmMaps maps = [] {
        AmMaps m;
        for (int n = 0; n < 18000; n++) {
            m.bl.push_back(amBit(n / 2250, (n + n / 750 + 1) % 750, n % 3));
            m.ml.push_back(amBit((3 * n + 3) % 8, (n + n / 3000 + 3) % 750, 3 + n % 3));
            m.bu.push_back(amBit(n / 2250, (n + n / 750) % 750, n % 3));
            m.mu.push_back(amBit((3 * n) % 8, (n + n / 3000 + 2) % 750, 3 + n % 3));
        }
        for (int n = 0; n < 12000; n++) m.el.push_back(amBit((3 * n + n / 3000) % 8, (n + n / 6000) % 750, n % 2));
        for (int n = 0; n < 24000; n++) m.eu.push_back(amBit((3 * n + n / 3000 + 2 * (n / 12000)) % 8, (n + n / 6000) % 750, n % 4));
        for (int n = 0; n < 120; n++) {
            m.pidsRowL.push_back(pidsRow((n + n / 60 + 11) % 30));
            m.pidsRowU.push_back(pidsRow((n + n / 60) % 30));
            m.pidsBitL.push_back(n % 4);
            m.pidsBitU.push_back(n % 4);
        }
        for (int c = 0; c < kAmCols; c++) m.trainRow[c] = {(5 + 11 * c) % 32, (21 + 11 * c) % 32};
        return m;
    }();
    return maps;
}

}} // namespace dect2::hdr
