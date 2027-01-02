// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-C2 bit-interleaved coding and modulation of the PLPs (EN 302 769 clause 6): the FEC dimensions (tables 3(a) / 3(b)), the LDPC codes
// (DVB-T2's tables for 2/3 .. 5/6, DVB-S2's for 8/9 and 9/10: the annexes A and B of EN 302 769 list the same accumulator addresses), the
// BCH codes, the bit interleaver with the demultiplexer (tables 6, 7 and 10) and the QAM mapping (DVB-T2's unrotated constellations for
// 16 / 64 / 256-QAM; 1024-QAM and 4096-QAM, which DVB-T2 does not have, are built here from the rule of tables 12(j) - 12(m)).
#include "dect2/dvbc2/dvbc2.h"
#include "dect2/t2/t2fec_tables.h"
#include "dect2/dsp/ldpc.h"
#include "dect2/common/stage_prof.h"
#include "../dvbs/dvbs_ldpc_tables.h"
#include "../dvbs/dvbs_s2hard.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>

namespace dect2 {
namespace dvbc2 {

namespace {
// kLdpc, kBch, t per PLP_COD 1 .. 5
const int kNormalK[6] = {0, 43200, 48600, 51840, 54000, 58320};
const int kNormalKbch[6] = {0, 43040, 48408, 51648, 53840, 58192};
const int kNormalT[6] = {0, 10, 12, 12, 10, 8};
const int kShortK[6] = {0, 10800, 11880, 12600, 13320, 14400};
const int kShortKbch[6] = {0, 10632, 11712, 12432, 13152, 14232};
const int kXfecShort[8] = {900, 4050, 2700, 2025, 1620, 1350, 1158, 1013};
const int kXfecNormal[8] = {900, 16200, 10800, 8100, 6480, 5400, 4629, 4050};

// 1024-QAM and 4096-QAM bit interleaver (tables 6, 7(a), 7(b)) and demultiplexer (tables 10(a) / 10(b), the same for every code rate).
// The demultiplexer tables are stored as DVB-T2's are: entry e is the input bit number d_i mod N_substreams that becomes output bit e.
const int kTwist1024n[20] = {0, 1, 3, 4, 5, 6, 6, 9, 13, 14, 14, 16, 21, 21, 23, 25, 25, 26, 28, 30};
const int kTwist1024s[20] = {0, 0, 0, 2, 2, 2, 2, 2, 5, 5, 5, 5, 5, 7, 7, 7, 7, 8, 8, 10};
const int kTwist4096n[12] = {0, 0, 2, 2, 3, 4, 4, 5, 5, 7, 8, 9};
const int kTwist4096s[24] = {0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 7, 9, 9, 9, 10, 10, 10, 10, 10, 11};
// table 10, d_i mod N_substreams -> e
const int kDemux1024n[20] = {8, 16, 7, 19, 4, 15, 3, 12, 0, 11, 10, 9, 13, 2, 14, 5, 17, 6, 18, 1};
const int kDemux1024s[20] = {8, 3, 7, 10, 19, 4, 9, 5, 17, 6, 14, 11, 2, 18, 16, 15, 0, 1, 13, 12};
const int kDemux4096n[12] = {8, 0, 6, 1, 4, 5, 2, 3, 7, 10, 11, 9};
const int kDemux4096s[24] = {10, 15, 4, 19, 21, 16, 23, 18, 11, 14, 22, 5, 6, 17, 13, 20, 1, 3, 9, 2, 7, 8, 12, 0};
template <int N> std::vector<int> invert(const int (&t)[N]) { std::vector<int> v(N); for (int i = 0; i < N; i++) v[(size_t)t[i]] = i; return v; }

int bitsPerAxis(int mod) { return mod + 1; }
// gray code inverse
unsigned grayInverse(unsigned g) { unsigned b = 0; for (; g; g >>= 1) b ^= g; return b; }
} // namespace

// Tables 12(h) - 12(m): the real part takes the even label bits y0, y2, ..., the imaginary part the odd ones; on each axis the first bit is
// the sign (1 = negative) and the others are the reflected Gray code of the distance from the outermost point, so that with n bits per axis
// (M = 2^n levels) the level is +-(M - 1 - 2 ginv(rest)). This gives DVB-T2's 16 / 64 / 256-QAM tables exactly (the tests compare them).
float axisLevel(int n, unsigned bits) {
    const unsigned M = 1u << n;
    const unsigned sign = bits >> (n - 1) & 1u, rest = bits & ((1u << (n - 1)) - 1u);
    const float mag = (float)(M - 1u - 2u * grayInverse(rest));
    return sign ? -mag : mag;
}
cf32 cellPoint(int mod, unsigned label) {
    if (mod >= 0 && mod <= 3) return qamPoint(mod, false, label);
    const int n = bitsPerAxis(mod), M = 2 * n;
    unsigned re = 0, im = 0;
    for (int b = 0; b < M; b++) { const unsigned bit = label >> (M - 1 - b) & 1u; if (b & 1) im = im << 1 | bit; else re = re << 1 | bit; }
    const float norm = 1.f / std::sqrt(mod == 4 ? 682.f : 2730.f);   // table 13
    return cf32(axisLevel(n, re) * norm, axisLevel(n, im) * norm);
}

namespace {
// Max-log LLRs (positive = bit 0) of a block, each written to its place `map` in the code word. An axis has 2^N equally spaced levels, and the
// difference of the squared distances to the nearest levels with a bit 1 and with it 0 is a straight line between any two neighbouring decision
// thresholds: one line per level and bit, all bits of an axis from one table row.
typedef float V4 __attribute__((vector_size(16)));
struct AxisLines {
    float a[64][8] = {}, b[64][8] = {};   // [level][bit]: LLR = (a y + b) / (2 n0)
    float inv = 1;                         // 1 / the distance between two levels
    explicit AxisLines(int mod) {
        const int n = bitsPerAxis(mod), L = 1 << n;
        const float norm = std::fabs(cellPoint(mod, 0).real() / axisLevel(n, 0));
        inv = 0.5f / norm;
        for (int i = 0; i < L; i++) {
            const int at = 2 * i + 1 - L;   // the level this row is about
            for (int bit = 0; bit < n; bit++) {
                int best[2] = {4 * L, 4 * L};
                for (int l = 0; l < L; l++) {
                    const int v = (int)axisLevel(n, (unsigned)l), c = l >> (n - 1 - bit) & 1;
                    if (std::abs(v - at) < std::abs(best[c] - at)) best[c] = v;
                }
                a[i][bit] = 2 * norm * (float)(best[0] - best[1]);
                b[i][bit] = norm * norm * (float)(best[1] * best[1] - best[0] * best[0]);
            }
        }
    }
};
template <int N> void demapBlock(const AxisLines& t, const cf32* cells, const float* n0, int nCells, const int* map, float* llr) {
    constexpr int L = 1 << N;
    for (int c = 0; c < nCells; c++, map += 2 * N) {
        const float w = 1.f / std::max(1e-9f, 2 * n0[c]);
        float o[2][8];
        for (int axis = 0; axis < 2; axis++) {
            const float y = axis ? cells[c].imag() : cells[c].real();
            const float u = y * t.inv + (float)(L / 2);
            const int i = u > 0 ? (int)std::min(u, (float)(L - 1)) : 0;
            const V4 wa = V4{} + w * y, wb = V4{} + w;
            for (int k = 0; k < (N > 4 ? 8 : 4); k += 4) {
                V4 a, b;
                std::memcpy(&a, &t.a[i][k], 16); std::memcpy(&b, &t.b[i][k], 16);
                const V4 r = a * wa + b * wb;
                std::memcpy(o[axis] + k, &r, 16);
            }
        }
        for (int b = 0; b < N; b++) { llr[map[2 * b]] = o[0][b]; llr[map[2 * b + 1]] = o[1][b]; }
    }
}
} // namespace

void demapToCodeword(const Fec& f, const cf32* cells, const float* n0, float* llr) {
    static const AxisLines lines[5] = {AxisLines(1), AxisLines(2), AxisLines(3), AxisLines(4), AxisLines(5)};
    const Dims d = dims(f);
    if (!d.ok) return;
    const AxisLines& t = lines[f.mod - 1];
    const int* map = bitMap(f).data();
    switch (f.mod) {
    case 1: return demapBlock<2>(t, cells, n0, d.cells, map, llr);
    case 2: return demapBlock<3>(t, cells, n0, d.cells, map, llr);
    case 3: return demapBlock<4>(t, cells, n0, d.cells, map, llr);
    case 4: return demapBlock<5>(t, cells, n0, d.cells, map, llr);
    default: return demapBlock<6>(t, cells, n0, d.cells, map, llr);
    }
}

Dims dims(const Fec& f) {
    Dims d;
    if (f.mod < 1 || f.mod > 5 || f.cod < 1 || f.cod > 5) return d;
    if (f.fecType) { d.nLdpc = 64800; d.kLdpc = kNormalK[f.cod]; d.kBch = kNormalKbch[f.cod]; d.t = kNormalT[f.cod]; }
    else { d.nLdpc = 16200; d.kLdpc = kShortK[f.cod]; d.kBch = kShortKbch[f.cod]; d.t = 12; }
    d.q = (d.nLdpc - d.kLdpc) / 360;
    d.bitsPerCell = 2 * (f.mod + 1);
    d.cells = d.nLdpc / d.bitsPerCell;
    d.ok = true;
    return d;
}

bool modCodValid(const Fec& f) {
    // tables 11(a) and 11(b) (the same for both FEC frame lengths; the 16K-only rate 1/2 cannot be signalled in PLP_COD)
    if (f.mod < 1 || f.mod > 5) return false;
    switch (f.cod) {
    case 1: return f.mod == 2;                                 // 2/3: 64QAM
    case 2: return f.mod == 3 || f.mod == 4;                   // 3/4: 256QAM, 1024QAM
    case 3: return f.mod == 1 || f.mod == 2 || f.mod == 5;     // 4/5: 16QAM, 64QAM, 4096QAM (new in V1.3.1)
    case 4: return f.mod >= 3;                                 // 5/6: 256QAM, 1024QAM, 4096QAM
    case 5: return true;                                       // 8/9 and 9/10: all
    default: return false;
    }
}

const char* modName(int mod) {
    static const char* const n[] = {"reserved", "16-QAM", "64-QAM", "256-QAM", "1024-QAM", "4096-QAM", "reserved", "reserved"};
    return mod >= 0 && mod < 8 ? n[mod] : "?";
}
const char* codName(int fecType, int cod) {
    static const char* const n[] = {"reserved", "2/3", "3/4", "4/5", "5/6", "9/10", "reserved", "reserved"};
    if (cod == 5 && !fecType) return "8/9";
    return cod >= 0 && cod < 8 ? n[cod] : "?";
}
int xfecFrameCells(int fecType, int mod) {
    if (mod < 0 || mod > 7) return 0;
    return fecType ? kXfecNormal[mod] : kXfecShort[mod];
}

namespace {
const LdpcCode& ldpcCode(const Fec& f) {
    static std::mutex mu;
    static std::map<int, std::unique_ptr<LdpcCode>> cache;
    if (f.cod >= 1 && f.cod <= 4) {   // DVB-T2's tables: PLP_COD 2 .. 5 there
        PlpFec t; t.shortFrame = !f.fecType; t.rate = f.cod + 1;
        t.mod = 1;   // the code does not depend on it, and DVB-T2 has no 1024- and 4096-QAM: it would give (and keep) an empty code
        return ldpcFor(t);
    }
    std::lock_guard<std::mutex> lk(mu);
    const int key = f.fecType;
    auto it = cache.find(key);
    if (it != cache.end()) return *it->second;
    const Dims d = dims(f);
    const dvbs::S2LdpcTable& tab = dvbs::kS2LdpcTables[f.fecType ? 0 : 1][f.fecType ? 10 : 9];   // 9/10 normal, 8/9 short
    std::vector<std::vector<int>> rows;
    const uint16_t* p = tab.data;
    for (int r = 0; r < tab.rows; r++) {
        const int n = *p++;
        rows.emplace_back(p, p + n);
        p += n;
    }
    auto code = std::make_unique<LdpcCode>(d.kLdpc, d.nLdpc, rows);
    const LdpcCode& ref = *code;
    cache[key] = std::move(code);
    return ref;
}
const BchCode& bchCode(const Fec& f) {
    static std::mutex mu;
    static std::map<int, std::unique_ptr<BchCode>> cache;
    const Dims d = dims(f);
    const int key = (f.fecType ? 100 : 0) + d.t;
    std::lock_guard<std::mutex> lk(mu);
    auto it = cache.find(key);
    if (it != cache.end()) return *it->second;
    auto c = std::make_unique<BchCode>(!f.fecType, d.t);
    const BchCode& ref = *c;
    cache[key] = std::move(c);
    return ref;
}
} // namespace

const std::vector<int>& bitMap(const Fec& f) {
    static std::mutex mu;
    static std::map<int, std::unique_ptr<std::vector<int>>> cache;
    std::lock_guard<std::mutex> lk(mu);
    const int key = f.fecType * 100 + f.cod * 10 + f.mod;
    auto it = cache.find(key);
    if (it != cache.end()) return *it->second;
    const Dims d = dims(f);
    auto mapp = std::make_unique<std::vector<int>>(d.nLdpc);
    std::vector<int>& out = *mapp;
    const int N = d.nLdpc, nbch = d.kLdpc, q = d.q;
    // parity interleaver (6.1.3)
    std::vector<int> tu(N);
    for (int k = 0; k < nbch; k++) tu[k] = k;
    for (int t = 0; t < q; t++) for (int s = 0; s < 360; s++) tu[nbch + 360 * t + s] = nbch + q * s + t;
    // column twist (tables 6 and 7) and the demultiplexer (table 10)
    const int* twist; const int* mux; int cols;
    const bool sh = !f.fecType;
    static const std::vector<int> m1024n = invert(kDemux1024n), m1024s = invert(kDemux1024s), m4096n = invert(kDemux4096n), m4096s = invert(kDemux4096s);
    if (f.mod == 4) { twist = sh ? kTwist1024s : kTwist1024n; cols = 20; mux = (sh ? m1024s : m1024n).data(); }
    else if (f.mod == 5) { twist = sh ? kTwist4096s : kTwist4096n; cols = sh ? 24 : 12; mux = (sh ? m4096s : m4096n).data(); }
    else if (f.mod == 1) { twist = sh ? k_twist16s : k_twist16n; cols = 8; mux = k_mux16; }
    else if (f.mod == 2) { twist = sh ? k_twist64s : k_twist64n; cols = 12; mux = k_mux64; }
    else if (!sh) { twist = k_twist256n; cols = 16; mux = f.cod == 1 ? k_mux256_23 : k_mux256; }
    else { twist = k_twist256s; cols = 8; mux = k_mux256s; }
    const int rows = N / cols;
    std::vector<int> tv(N);
    int idx = 0;
    for (int col = 0; col < cols; col++) {
        int offset = twist[col];
        for (int row = 0; row < rows; row++) { tv[offset + rows * col] = tu[idx++]; offset = (offset + 1) % rows; }
    }
    idx = 0;
    for (int j = 0; j < rows; j++) for (int c = 0; c < cols; c++) tu[idx++] = tv[rows * c + j];
    int outp = 0;
    for (int g = 0; g < N / cols; g++) for (int e = 0; e < cols; e++) out[outp++] = tu[g * cols + mux[e]];
    const std::vector<int>& ref = out;
    cache[key] = std::move(mapp);
    return ref;
}

void encodeBlock(const Fec& f, const std::vector<uint8_t>& bb, std::vector<cf32>& cells) {
    const Dims d = dims(f);
    cells.clear();
    if (!d.ok || (int)bb.size() < d.kBch) return;
    std::vector<uint8_t> bits(bb.begin(), bb.begin() + d.kBch);
    const uint8_t* rnd = bbRandomiser();
    for (int i = 0; i < d.kBch; i++) bits[i] ^= rnd[i];
    bchCode(f).encode(bits, d.kBch);
    ldpcCode(f).encode(bits);
    const auto& map = bitMap(f);
    std::vector<uint16_t> lab((size_t)d.cells);
    for (int c = 0; c < d.cells; c++) {
        unsigned l = 0;
        for (int k = 0; k < d.bitsPerCell; k++) l = (l << 1) | bits[(size_t)map[(size_t)c * d.bitsPerCell + k]];
        lab[(size_t)c] = (uint16_t)l;
    }
    if (f.mod >= 4) { cells.resize(lab.size()); for (size_t c = 0; c < lab.size(); c++) cells[c] = cellPoint(f.mod, lab[c]); return; }
    PlpFec t; t.mod = f.mod; t.rotation = false;
    qamMapBlock(t, lab, cells);
}

BlockResult decodeBlock(const Fec& f, const cf32* cells, const float* n0, std::vector<uint8_t>& bb, int maxIter) {
    BlockResult r;
    const Dims d = dims(f);
    bb.clear();
    if (!d.ok) return r;
    DECT2_STAGE_VAR(demap, "dvbc2.demap");
    std::vector<float> llr((size_t)d.nLdpc);
    demapToCodeword(f, cells, n0, llr.data());
    demap.stop();
    std::vector<uint8_t> hard;
    const LdpcCode& code = ldpcCode(f);
    DECT2_STAGE_VAR(ldpc, "dvbc2.ldpc");
    // The LLRs of the most significant bits run to hundreds of times those of the least significant ones, where the errors are. The 8-bit decoder
    // scales by the mean magnitude, which would round the latter to nothing. For it no bit counts more than four times what a cell on a level says
    // about its nearest neighbour. (Not a fixed LLR: the noise is known only roughly after a start.)
    double w = 0;
    for (int c = 0; c < d.cells; c++) w += 1 / std::max(1e-9f, 2 * n0[c]);
    const float step = 2 * cellPoint(f.mod, 0).real() / axisLevel(bitsPerAxis(f.mod), 0), top = 4 * step * step * (float)(w / d.cells);
    std::vector<float> even(llr.size());
    for (size_t i = 0; i < llr.size(); i++) even[i] = std::min(top, std::max(-top, llr[i]));
    // a block that stays open is for the float decoder, which gains the last 0.1 dB at the threshold
    int it8 = 0;
    if (!code.decodeFast8(even, std::min(maxIter, 30), hard, &it8, 0.78f, false, false)) t2LdpcDecode(code, llr, maxIter, hard, &r.ldpcIters);
    r.ldpcIters += it8;
    ldpc.stop();
    DECT2_STAGE("dvbc2.bch");
    std::vector<uint8_t> word(hard.begin(), hard.begin() + d.kLdpc);
    // nearly every word is clean, which takes a remainder on packed bits to see: the BCH codes are those of DVB-S2 at the same code rate
    thread_local dvbs::S2HardFrame packed;
    packed.pack(word.data(), d.kLdpc);
    const int s2Rate = f.cod < 5 ? f.cod + 4 : f.fecType ? 10 : 9;   // 2/3 .. 5/6, 8/9, 9/10
    int corr = packed.bchClean(s2Rate, !f.fecType) ? 0 : bchCode(f).decode(word);
    if (corr < 0) {   // second chance with more iterations and another normalisation
        int it2 = 0;
        std::vector<uint8_t> h2;
        t2LdpcDecode(code, llr, 3 * maxIter, h2, &it2, 0.66f);
        std::vector<uint8_t> w2(h2.begin(), h2.begin() + d.kLdpc);
        const int c2 = bchCode(f).decode(w2);
        if (c2 >= 0) { corr = c2; word = std::move(w2); hard = std::move(h2); r.ldpcIters = it2; }
    }
    if (corr < 0) return r;
    r.ok = true;
    r.bchCorrected = corr;
    int errs = 0;
    for (size_t p = 0; p < llr.size(); p++) errs += (int)(llr[p] < 0) ^ (int)hard[p];
    r.preBer = (double)errs / d.nLdpc;
    bb.assign(word.begin(), word.begin() + d.kBch);
    const uint8_t* rnd = bbRandomiser();
    uint8_t* const b = bb.data();   // in a local: a byte written could be the vector's own pointer, for all the compiler knows
    for (int i = 0; i < d.kBch; i++) b[i] ^= rnd[i];
    return r;
}

double blockSeconds(const Fec& f, int dataCellsPerSymbol, int gi) {
    const Dims d = dims(f);
    if (!d.ok || dataCellsPerSymbol <= 0) return 0;
    return (double)d.cells / dataCellsPerSymbol * symbolSeconds(gi);
}

double netBitrate(const Fec& f, double cellsPerSecond) {
    const Dims d = dims(f);
    if (!d.ok) return 0;
    const int npk = (d.kBch - 80) / 1504;
    return cellsPerSecond / d.cells * npk * 188 * 8;
}

} // namespace dvbc2
} // namespace dect2
