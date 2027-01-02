// DVB-S2 and DVB-S2X building blocks, see dvbs_s2.h. Clause numbers refer to ETSI EN 302 307 V1.3.1 unless they name EN 302 307-2 (V1.2.1).
#include "dect2/dvbs/dvbs_s2.h"
#include "dect2/dsp/simd.h"
#include "dvbs_ldpc_tables.h"
#include "dvbs_s2x.h"
#include "dvbs_s2x_tables.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include "dect2/common/mathconst.h"

namespace dect2 {
namespace dvbs {

namespace {
using dect2::math::kPi;
const char* kRateNames[kS2Rates] = {"1/4", "1/3", "2/5", "1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"};
const double kRateValues[kS2Rates] = {1.0 / 4, 1.0 / 3, 2.0 / 5, 1.0 / 2, 3.0 / 5, 2.0 / 3, 3.0 / 4, 4.0 / 5, 5.0 / 6, 8.0 / 9, 9.0 / 10};
// table 5a (normal) and 5b (short): kldpc, kbch, t, and tables 7a / 7b: q
const int kNK[kS2Rates] = {16200, 21600, 25920, 32400, 38880, 43200, 48600, 51840, 54000, 57600, 58320};
const int kNKbch[kS2Rates] = {16008, 21408, 25728, 32208, 38688, 43040, 48408, 51648, 53840, 57472, 58192};
const int kNT[kS2Rates] = {12, 12, 12, 12, 12, 10, 12, 12, 10, 8, 8};
const int kNQ[kS2Rates] = {135, 120, 108, 90, 72, 60, 45, 36, 30, 20, 18};
const int kSK[kS2Rates] = {3240, 5400, 6480, 7200, 9720, 10800, 11880, 12600, 13320, 14400, 0};
const int kSKbch[kS2Rates] = {3072, 5232, 6312, 7032, 9552, 10632, 11712, 12432, 13152, 14232, 0};
const int kSQ[kS2Rates] = {36, 30, 27, 25, 18, 15, 12, 10, 8, 5, 0};

// table 12: MODCOD number -> modulation, rate index
struct McEntry { int mod, rate; };
const McEntry kModcod[29] = {
    {-1, -1},                                                                                                                  // 0: dummy PLFRAME
    {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5}, {0, 6}, {0, 7}, {0, 8}, {0, 9}, {0, 10},                                   // QPSK 1/4 ... 9/10
    {1, 4}, {1, 5}, {1, 6}, {1, 8}, {1, 9}, {1, 10},                                                                           // 8PSK 3/5 2/3 3/4 5/6 8/9 9/10
    {2, 5}, {2, 6}, {2, 7}, {2, 8}, {2, 9}, {2, 10},                                                                           // 16APSK 2/3 ... 9/10
    {3, 6}, {3, 7}, {3, 8}, {3, 9}, {3, 10},                                                                                   // 32APSK 3/4 ... 9/10
};

// The LDPC code of an S2X MODCOD: its annex B / C table (nullptr: a DVB-S2 code)
const S2xLdpcTable* s2xLdpcTable(const S2xModcod& m) {
    if (!m.table) return nullptr;
    for (int i = 0; i < kS2xLdpcTableCount; i++) if (strcmp(kS2xLdpcTables[i].id, m.table) == 0) return &kS2xLdpcTables[i];
    return nullptr;
}

// Code dimensions of a rate index and frame size (S2: tables 5a and 5b; S2X: EN 302 307-2 tables 4 and 6, or the S2 code it names). False when
// there is no such code.
bool codeDims(int rate, bool shortFrame, int& n, int& k, int& kbch, int& t) {
    if (const S2xModcod* m = s2xModcod(rate)) {
        if (m->shortFrame != shortFrame) return false;
        if (!m->table) return codeDims(m->s2rate, shortFrame, n, k, kbch, t);
        const S2xLdpcTable* lt = s2xLdpcTable(*m);
        if (!lt) return false;
        n = lt->nldpc; k = lt->kldpc; t = 12;
        kbch = k - (shortFrame ? 168 : 192);            // BCH with t = 12: 192 parity bits (normal), 168 (short), tables 4 and 6
        return true;
    }
    if (rate < 0 || rate >= kS2Rates) return false;
    if (shortFrame) {
        if (kSK[rate] == 0) return false;
        n = 16200; k = kSK[rate]; kbch = kSKbch[rate]; t = 12;
    } else {
        n = 64800; k = kNK[rate]; kbch = kNKbch[rate]; t = kNT[rate];
    }
    return true;
}

// bits of the XFECFRAME: 128APSK pads the code word with 6 bits and the interleaver output with 84 (EN 302 307-2 clauses 5.3.2.2 and 5.3.3), which
// makes 9 270 symbols, 103 slots (table 16)
int xfecBits(int mod, int nldpc) { return mod == k128apsk ? nldpc + 6 + 84 : nldpc; }
} // namespace

const char* s2RateName(int rate) {
    if (const S2xModcod* m = s2xModcod(rate)) return m->rate;
    return rate >= 0 && rate < kS2Rates ? kRateNames[rate] : "?";
}
double s2RateValue(int rate) {
    if (const S2xModcod* m = s2xModcod(rate)) {
        int n, k, kb, t;
        return codeDims(rate, m->shortFrame, n, k, kb, t) ? (double)k / n : 0;
    }
    return rate >= 0 && rate < kS2Rates ? kRateValues[rate] : 0;
}
const char* s2ModName(int mod) {
    static const char* n[kS2Mods] = {"QPSK", "8PSK", "16APSK", "32APSK", "64APSK", "128APSK", "256APSK"};
    return mod >= 0 && mod < kS2Mods ? n[mod] : "?";
}
const char* s2ModNameFor(int mod, int rate) {
    const S2xModcod* m = s2xModcod(rate);
    return m && m->mod == mod ? m->modName : s2ModName(mod);
}
int s2xRateCount(int mod, bool shortFrame) {
    int c = 0;
    for (int i = 0; i < kS2xModcods; i++) { const S2xModcod* m = s2xModcod(kS2Rates + i); if (m->mod == mod && m->shortFrame == shortFrame) c++; }
    return c;
}
int s2xRate(int mod, bool shortFrame, int nth) {
    for (int i = 0; i < kS2xModcods; i++) {
        const S2xModcod* m = s2xModcod(kS2Rates + i);
        if (m->mod == mod && m->shortFrame == shortFrame && nth-- == 0) return kS2Rates + i;
    }
    return -1;
}
const char* s2xCodeName(int rate) { const S2xModcod* m = s2xModcod(rate); return m ? m->code : ""; }
int s2RateFromName(int mod, const char* name, bool shortFrame) {
    if (!name) return -1;
    for (int r = 0; r < kS2Rates + kS2xModcods; r++)
        if (strcmp(s2RateName(r), name) == 0 && s2Dims(mod, r, shortFrame).ok) return r;
    return -1;
}

double s2QefEsN0(int mod, int rate, bool shortFrame) {
    // table 13 of EN 302 307-1, normal FECFRAME; 0 = not a MODCOD
    static const double q[4][kS2Rates] = {
        {-2.35, -1.24, -0.30, 1.00, 2.23, 3.10, 4.03, 4.68, 5.18, 6.20, 6.42},
        {0, 0, 0, 0, 5.50, 6.62, 7.91, 0, 9.35, 10.69, 10.98},
        {0, 0, 0, 0, 0, 8.97, 10.21, 11.03, 11.61, 12.89, 13.13},
        {0, 0, 0, 0, 0, 0, 12.73, 13.64, 14.28, 15.69, 16.05}};
    if (const S2xModcod* m = s2xModcod(rate)) return m->mod == mod && m->shortFrame == shortFrame ? m->esn0 : 99;
    if (mod < 0 || mod > 3 || rate < 0 || rate >= kS2Rates || s2Modcod(mod, rate) < 0) return 99;
    if (shortFrame && rate == 10) return 99;
    return q[mod][rate] + (shortFrame ? 0.25 : 0.0);
}

int s2Modcod(int mod, int rate) {
    if (const S2xModcod* m = s2xModcod(rate)) return m->mod == mod ? m->pls >> 1 : -1;
    for (int i = 1; i < 29; i++) if (kModcod[i].mod == mod && kModcod[i].rate == rate) return i;
    return -1;
}
bool s2ModcodSplit(int modcod, int& mod, int& rate) {
    if (s2ModcodIsS2x(modcod)) {
        const S2xModcod* m = s2xModcodByPls(modcod << 1);
        if (!m) return false;
        mod = m->mod; rate = kS2Rates + (int)(m - s2xModcod(kS2Rates));
        return true;
    }
    if (modcod < 1 || modcod > 28) return false;
    mod = kModcod[modcod].mod; rate = kModcod[modcod].rate;
    return true;
}

S2Dims s2Dims(int mod, int rate, bool shortFrame) {
    S2Dims d;
    if (mod < 0 || mod >= kS2Mods || s2Modcod(mod, rate) < 0) return d;
    if (!codeDims(rate, shortFrame, d.nldpc, d.kldpc, d.kbch, d.t)) return d;
    d.q = (d.nldpc - d.kldpc) / 360;
    d.bitsPerSym = mod + 2;
    d.xfecSymbols = xfecBits(mod, d.nldpc) / d.bitsPerSym;
    d.slots = d.xfecSymbols / 90;
    d.ok = true;
    return d;
}

int s2FrameSymbols(int mod, bool shortFrame, bool pilots) {
    const int bps = mod + 2;
    const int xs = xfecBits(mod, shortFrame ? 16200 : 64800) / bps;
    const int slots = xs / 90;
    return 90 * (slots + 1) + (pilots ? 36 * ((slots - 1) / 16) : 0);
}

// ============================================================================ codes
const LdpcCode& s2Ldpc(int rate, bool shortFrame) {
    static std::mutex mu;
    static std::map<int, LdpcCode*> cache;
    std::lock_guard<std::mutex> lk(mu);
    // S2X MODCODs that use a DVB-S2 code share it; the others are keyed by their annex table
    const S2xModcod* m = s2xModcod(rate);
    if (m && !m->table) { rate = m->s2rate; m = nullptr; }
    const S2xLdpcTable* xt = m ? s2xLdpcTable(*m) : nullptr;
    const int key = xt ? 1000 + (int)(xt - kS2xLdpcTables) : (shortFrame ? 100 : 0) + rate;
    auto it = cache.find(key);
    if (it != cache.end()) return *it->second;
    const uint16_t* p = xt ? xt->data : kS2LdpcTables[shortFrame ? 1 : 0][rate].data;
    const int nrows = xt ? xt->rows : kS2LdpcTables[shortFrame ? 1 : 0][rate].rows;
    std::vector<std::vector<int>> rows;
    for (int r = 0; r < nrows; r++) {
        const int n = *p++;
        rows.emplace_back(p, p + n);
        p += n;
    }
    const int k = xt ? xt->kldpc : shortFrame ? kSK[rate] : kNK[rate];
    auto* c = new LdpcCode(k, xt ? xt->nldpc : shortFrame ? 16200 : 64800, rows);
    cache[key] = c;
    return *c;
}

float s2LdpcAlpha(int mod, int rate, bool shortFrame) {
    // For the decoder with the two-minimum correction (LdpcCode::decodeFast with boxCorr, what the receiver runs). Measured per MODCOD on an ideal
    // channel (random code words, the bit interleaver and mapper, AWGN, the max-log demapper, layered decoding, 50 iterations, the same noisy
    // frames for every factor 0.76 .. 0.94): the fewest failed frames, smoothed over neighbouring factors, 0.2 and 0.05 dB below the Es/N0 of
    // table 13 (short frames 0.35 / 0.2 dB below table 13 + 0.25; S2X 0.1 below and 0.05 above table 20). Most MODCODs want 0.84..0.88; QPSK 3/5
    // wants 0.78, the low rates 0.90..0.94. With plain normalised min-sum the factor mattered far more (QPSK 3/5 0.75, 32APSK 4/5 0.76, the S2X
    // codes 0.72..0.80) and the old per-rate table cost 0.1 to 0.5 dB.
    // Rows QPSK, 8PSK, 16APSK, 32APSK; columns 1/4 .. 9/10 (0: not a MODCOD, the QPSK value is used).
    static const float n[4][kS2Rates] = {
        {0.94f, 0.94f, 0.90f, 0.86f, 0.78f, 0.90f, 0.86f, 0.86f, 0.90f, 0.86f, 0.86f},
        {0, 0, 0, 0, 0.88f, 0.86f, 0.86f, 0, 0.82f, 0.86f, 0.86f},
        {0, 0, 0, 0, 0, 0.88f, 0.86f, 0.86f, 0.84f, 0.84f, 0.84f},
        {0, 0, 0, 0, 0, 0, 0.84f, 0.78f, 0.80f, 0.86f, 0.86f}};
    static const float s[4][kS2Rates] = {
        {0.94f, 0.94f, 0.90f, 0.86f, 0.78f, 0.92f, 0.86f, 0.86f, 0.90f, 0.86f, 0},
        {0, 0, 0, 0, 0.88f, 0.88f, 0.86f, 0, 0.86f, 0.84f, 0},
        {0, 0, 0, 0, 0, 0.86f, 0.88f, 0.86f, 0.88f, 0.86f, 0},
        {0, 0, 0, 0, 0, 0, 0.90f, 0.90f, 0.88f, 0.86f, 0}};
    // S2X MODCODs in the order of table 17a (the rate index minus kS2Rates): 38 normal frame ones, then 17 short frame ones
    static const float x[kS2xModcods] = {
        0.92f, 0.88f, 0.84f, 0.84f, 0.78f, 0.80f, 0.86f, 0.86f,                                                   // QPSK, 8APSK, 8PSK
        0.88f, 0.82f, 0.84f, 0.88f, 0.82f, 0.88f, 0.84f, 0.86f, 0.86f, 0.86f, 0.80f, 0.78f, 0.78f,                // 16APSK
        0.86f, 0.82f, 0.82f, 0.76f,                                                                               // 32APSK
        0.82f, 0.82f, 0.86f, 0.82f, 0.84f,                                                                        // 64APSK
        0.84f, 0.78f,                                                                                             // 128APSK
        0.90f, 0.86f, 0.84f, 0.80f, 0.86f, 0.86f,                                                                 // 256APSK
        0.94f, 0.92f, 0.92f, 0.82f, 0.80f, 0.86f,                                                                 // short: QPSK
        0.92f, 0.88f, 0.86f, 0.82f,                                                                               // 8PSK
        0.90f, 0.86f, 0.86f, 0.86f, 0.86f,                                                                        // 16APSK
        0.86f, 0.86f};                                                                                            // 32APSK
    if (s2IsS2x(rate)) return x[rate - kS2Rates];
    if (rate < 0 || rate >= kS2Rates) return 0.85f;
    const float (&t)[4][kS2Rates] = shortFrame ? s : n;
    const float v = mod >= 0 && mod < 4 ? t[mod][rate] : 0.f;
    return v > 0 ? v : (t[0][rate] > 0 ? t[0][rate] : 0.85f);
}

const BchCode& s2Bch(int rate, bool shortFrame) {
    static std::mutex mu;
    static std::map<int, BchCode*> cache;
    std::lock_guard<std::mutex> lk(mu);
    int n = 0, k = 0, kb = 0, t = 12;
    codeDims(rate, shortFrame, n, k, kb, t);
    const int key = (shortFrame ? 100 : 0) + t;
    auto it = cache.find(key);
    if (it != cache.end()) return *it->second;
    auto* c = new BchCode(shortFrame, t);
    cache[key] = c;
    return *c;
}

void s2EncodeFec(const std::vector<uint8_t>& bb, int rate, bool shortFrame, std::vector<uint8_t>& fec) {
    int n = 0, k = 0, kbch = 0, t = 0;
    codeDims(rate, shortFrame, n, k, kbch, t);
    fec.assign(bb.begin(), bb.begin() + kbch);
    s2Bch(rate, shortFrame).encode(fec, kbch);
    s2Ldpc(rate, shortFrame).encode(fec);
}

int s2BchDecode(const uint8_t* hard, int rate, bool shortFrame, std::vector<uint8_t>& bb) {
    int n = 0, kldpc = 0, kbch = 0, t = 0;
    codeDims(rate, shortFrame, n, kldpc, kbch, t);
    std::vector<uint8_t> w(hard, hard + kldpc);
    const int r = s2Bch(rate, shortFrame).decode(w);
    bb.assign(w.begin(), w.begin() + kbch);
    return r;
}

// ============================================================================ bit interleaver
void s2InterleavePattern(int mod, int rate, int cols[8]) {
    const int m = mod + 2;
    for (int j = 0; j < m; j++) cols[j] = j;
    if (const S2xModcod* x = s2xModcod(rate)) {
        // EN 302 307-2 tables 9a and 9b: digit j of the pattern is the column read out j-th
        if ((int)strlen(x->il) == m) for (int j = 0; j < m; j++) cols[j] = x->il[j] - '0';
        return;
    }
    // 8PSK with rate 3/5: the MSB of the BBHEADER is read out third (figure 8): columns are read in the order 3, 2, 1
    if (mod == k8psk && rate == 4) { cols[0] = 2; cols[1] = 1; cols[2] = 0; }
}

void s2BitInterleave(const std::vector<uint8_t>& in, int mod, int rate, std::vector<uint8_t>& out) {
    const int m = mod + 2, n = (int)in.size();
    if (mod == kQpsk) { out = in; return; }
    // 128APSK: 6 zeros after the code word go through the interleaver, 84 ones follow it (EN 302 307-2 clauses 5.3.2.2 and 5.3.3)
    const int nw = mod == k128apsk ? n + 6 : n;
    out.assign((size_t)xfecBits(mod, n), 1);
    int cols[8];
    s2InterleavePattern(mod, rate, cols);
    const int R = nw / m;
    for (int row = 0; row < R; row++)
        for (int j = 0; j < m; j++) {
            const int s = cols[j] * R + row;
            out[(size_t)row * m + j] = s < n ? in[(size_t)s] : 0;
        }
}

void s2BitDeinterleaveLlr(const float* in, int n, int mod, int rate, float* out) {
    const int m = mod + 2;
    if (mod == kQpsk) { memcpy(out, in, sizeof(float) * n); return; }
    const int nw = mod == k128apsk ? n + 6 : n;
    int cols[8];
    s2InterleavePattern(mod, rate, cols);
    const int R = nw / m;
    for (int row = 0; row < R; row++)
        for (int j = 0; j < m; j++) {
            const int d = cols[j] * R + row;
            if (d < n) out[(size_t)d] = in[(size_t)row * m + j];
        }
}

// ============================================================================ constellations
namespace {
// ring ratios, tables 9 and 10
double gamma16(int rate) {
    switch (rate) { case 5: return 3.15; case 6: return 2.85; case 7: return 2.75; case 8: return 2.70; case 9: return 2.60; default: return 2.57; }
}
void gamma32(int rate, double& g1, double& g2) {
    switch (rate) {
    case 6: g1 = 2.84; g2 = 5.27; break;
    case 7: g1 = 2.72; g2 = 4.87; break;
    case 8: g1 = 2.64; g2 = 4.64; break;
    case 9: g1 = 2.54; g2 = 4.33; break;
    default: g1 = 2.53; g2 = 4.30; break;
    }
}
cf32 polar(double r, double deg) { const double a = deg * kPi / 180.0; return cf32((float)(r * std::cos(a)), (float)(r * std::sin(a))); }

// Label, ring (0 = innermost) and angle in degrees of every point, read from the constellation figures of the specification
// (figures 11 and 12: the position of each marker in the drawing, matched to its label).
struct ApskPoint { const char* label; int ring; double deg; };
const ApskPoint k16Points[16] = {
    {"1100", 0, 45}, {"1110", 0, 135}, {"1111", 0, 225}, {"1101", 0, 315},
    {"0100", 1, 15}, {"0000", 1, 45}, {"1000", 1, 75}, {"1010", 1, 105}, {"0010", 1, 135}, {"0110", 1, 165},
    {"0111", 1, 195}, {"0011", 1, 225}, {"1011", 1, 255}, {"1001", 1, 285}, {"0001", 1, 315}, {"0101", 1, 345},
};
const ApskPoint k32Points[32] = {
    {"10001", 0, 45}, {"10101", 0, 135}, {"10111", 0, 225}, {"10011", 0, 315},
    {"10000", 1, 15}, {"00000", 1, 45}, {"00001", 1, 75}, {"00101", 1, 105}, {"00100", 1, 135}, {"10100", 1, 165},
    {"10110", 1, 195}, {"00110", 1, 225}, {"00111", 1, 255}, {"00011", 1, 285}, {"00010", 1, 315}, {"10010", 1, 345},
    {"11000", 2, 0}, {"01000", 2, 22.5}, {"11001", 2, 45}, {"01001", 2, 67.5}, {"01101", 2, 90}, {"11101", 2, 112.5},
    {"01100", 2, 135}, {"11100", 2, 157.5}, {"11110", 2, 180}, {"01110", 2, 202.5}, {"11111", 2, 225}, {"01111", 2, 247.5},
    {"01011", 2, 270}, {"11011", 2, 292.5}, {"01010", 2, 315}, {"11010", 2, 337.5},
};

void buildConstellation(int mod, int rate, std::vector<cf32>& pts) {
    if (const S2xModcod* x = s2xModcod(rate)) {
        if (x->shape == kSh412) {
            // 4+12APSK: the DVB-S2 16APSK labels with the ring ratio of EN 302 307-2 tables 11a and 11b
            const double g = x->g[0], r1 = 2.0 / std::sqrt(1 + 3 * g * g), rr[2] = {r1, g * r1};
            pts.assign(16, cf32());
            for (const ApskPoint& p : k16Points) pts[strtol(p.label, nullptr, 2)] = polar(rr[p.ring], p.deg);
            return;
        }
        if (x->shape != kShS2) { s2xBuildConstellation(*x, pts); return; }
    }
    if (mod == kQpsk) {
        pts.assign(4, cf32());
        for (int l = 0; l < 4; l++) pts[l] = cf32((1 - 2 * (l >> 1)) * dect2::math::k1OverSqrt2f, (1 - 2 * (l & 1)) * dect2::math::k1OverSqrt2f);   // figure 9: I = MSB, 0 -> positive
    } else if (mod == k8psk) {
        // figure 10 (angle of each label in degrees)
        static const int ang[8] = {45, 0, 180, 225, 90, 315, 135, 270};
        pts.assign(8, cf32());
        for (int l = 0; l < 8; l++) pts[l] = polar(1.0, ang[l]);
    } else if (mod == k16apsk) {
        const double g = gamma16(rate);
        const double r1 = 2.0 / std::sqrt(1 + 3 * g * g), rr[2] = {r1, g * r1};    // [R1]^2 + 3 [R2]^2 = 4
        pts.assign(16, cf32());
        for (const ApskPoint& p : k16Points) pts[strtol(p.label, nullptr, 2)] = polar(rr[p.ring], p.deg);
    } else {
        double g1, g2;
        gamma32(rate, g1, g2);
        const double r1 = std::sqrt(8.0 / (1 + 3 * g1 * g1 + 4 * g2 * g2)), rr[3] = {r1, g1 * r1, g2 * r1};   // [R1]^2 + 3 [R2]^2 + 4 [R3]^2 = 8
        pts.assign(32, cf32());
        for (const ApskPoint& p : k32Points) pts[strtol(p.label, nullptr, 2)] = polar(rr[p.ring], p.deg);
    }
}
} // namespace

int s2ConstellationSize(int mod) { return 1 << (mod + 2); }

const cf32* s2Constellation(int mod, int rate) {
    static std::mutex mu;
    static std::map<int, std::vector<cf32>*> cache;
    std::lock_guard<std::mutex> lk(mu);
    const int key = mod < 2 && !s2IsS2x(rate) ? mod * 1000 : mod * 1000 + rate;
    auto it = cache.find(key);
    if (it != cache.end()) return it->second->data();
    auto* v = new std::vector<cf32>();
    buildConstellation(mod, rate, *v);
    cache[key] = v;
    return v->data();
}

void s2MapBits(const uint8_t* bits, int nbits, int mod, int rate, cf32* out) {
    const int m = mod + 2;
    const cf32* c = s2Constellation(mod, rate);
    for (int i = 0; i < nbits / m; i++) {
        unsigned l = 0;
        for (int j = 0; j < m; j++) l = (l << 1) | (bits[(size_t)i * m + j] & 1);
        out[i] = c[l];
    }
}

// ============================================================================ soft demapper
// 4, 8 or 16 symbols at a time. The LLRs of a label bit go straight into the column of the bit interleaver it was read from, so there is no second
// pass to put them into code word order.
#define DEMAP_BODY inline __attribute__((always_inline))
namespace {
#if defined(DECT2_X86_DISPATCH)
static bool cpuHasAvx512f() {
    static const bool has = []() {
        __builtin_cpu_init();
        return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("avx512vl");
    }();
    return has;
}
#endif

struct DemapPoints { float re[256], im[256], w; };       // the constellation and 1 / (2 sigma^2)
struct DemapColumns { float* at[8]; int rows[8]; };      // where the LLRs of label bit j go, and how many of them there are

// The vectors, and N symbols split into the two axes. (Vectors go into functions by reference: how they are passed by value depends on the processor.)
struct Demap4 {
    static constexpr int N = 4;
    typedef float V __attribute__((vector_size(16)));
    static DEMAP_BODY void load(const float* p, V& re, V& im) {
        V a, b;
        std::memcpy(&a, p, sizeof a); std::memcpy(&b, p + N, sizeof b);
        re = __builtin_shufflevector(a, b, 0, 2, 4, 6); im = __builtin_shufflevector(a, b, 1, 3, 5, 7);
    }
};
#if defined(DECT2_X86_DISPATCH)
struct Demap8 {
    static constexpr int N = 8;
    typedef float V __attribute__((vector_size(32)));
    static DEMAP_BODY void load(const float* p, V& re, V& im) {
        V a, b;
        std::memcpy(&a, p, sizeof a); std::memcpy(&b, p + N, sizeof b);
        re = __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14); im = __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15);
    }
};
struct Demap16 {
    static constexpr int N = 16;
    typedef float V __attribute__((vector_size(64)));
    static DEMAP_BODY void load(const float* p, V& re, V& im) {
        V a, b;
        std::memcpy(&a, p, sizeof a); std::memcpy(&b, p + N, sizeof b);
        re = __builtin_shufflevector(a, b, 0, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 22, 24, 26, 28, 30);
        im = __builtin_shufflevector(a, b, 1, 3, 5, 7, 9, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 31);
    }
};
#endif
template <class V> DEMAP_BODY void least(V& o, const V& a, const V& b) { o = b < a ? b : a; }
template <class V> DEMAP_BODY void most(V& o, const V& a, const V& b) { o = a < b ? b : a; }
template <class V> DEMAP_BODY void distance(V& o, const V& yr, const V& yi, const DemapPoints& c, int p) {
    const V a = yr - c.re[p], b = yi - c.im[p];
    o = a * a + b * b;
}

// 8PSK, max-log. All points are equally far out, so the difference of two squared distances is twice the difference of two projections of the symbol
// on the points, and the eight projections are p, q, r, t and their negatives. The points with bit 1 clear are at 45, 0, 90 and -45 degrees, those
// with it set opposite to them: the largest projection of the one half plus the smallest one is the difference between the halves. Bit 2 likewise.
struct Demap8psk {
    static constexpr int kBits = 3;
    template <class V>
    static DEMAP_BODY void sides(V& o, const V& a, const V& b, const V& c, const V& d, float w) {
        V m0, m1, l0, l1;
        most(m0, a, b); most(m1, c, d); most(m0, m0, m1);
        least(l0, a, b); least(l1, c, d); least(l0, l0, l1);
        o = (m0 + l0) * w;
    }
    template <class V>
    static DEMAP_BODY void block(const V& p, const V& q, const DemapPoints& c, V* llr) {
        const float w = 2.f * c.w;
        const V r = (p + q) * dect2::math::k1OverSqrt2f, t = (p - q) * dect2::math::k1OverSqrt2f, np = -p, nt = -t;
        V ap, ar, aq, at;
        most(ap, p, np); most(ar, r, V(-r)); most(aq, q, V(-q)); most(at, t, nt);
        most(ap, ap, ar); most(aq, aq, at);
        llr[0] = (ap - aq) * w;
        sides(llr[1], p, q, r, t, w);
        sides(llr[2], np, q, r, nt, w);
    }
};

// Any constellation, max-log: for each bit the smallest squared distance among the points with that bit 1 minus the smallest among those with it 0.
// The label is cut in two halves. A point counts towards the smallest distance of its upper half and of its lower half, and each bit then looks only
// at the values of the half it is in. A minimum does not depend on the order, so the values are those of the plain loop over all points per bit.
template <int M>
struct DemapMaxLog {
    static constexpr int kBits = M;
    template <int K, class V>          // K bits, the smallest distance for each of their values
    static DEMAP_BODY void bits(const V* d, float w, V* llr) {
        for (int b = 0; b < K; b++) {
            V m[2] = {V{} + 1e30f, V{} + 1e30f};
            for (int v = 0; v < 1 << K; v++) { V& o = m[(v >> (K - 1 - b)) & 1]; least(o, o, d[v]); }
            llr[b] = (m[1] - m[0]) * w;
        }
    }
    template <class V>
    static DEMAP_BODY void block(const V& yr, const V& yi, const DemapPoints& c, V* llr) {
        constexpr int H = M / 2, L = M - H;
        V up[1 << H], lo[1 << L];
        for (V& v : lo) v = V{} + 1e30f;
        for (int u = 0; u < 1 << H; u++) {
            V m = V{} + 1e30f;
            for (int l = 0; l < 1 << L; l++) {
                V d;
                distance(d, yr, yi, c, u << L | l);
                least(m, m, d);
                least(lo[l], lo[l], d);
            }
            up[u] = m;
        }
        bits<H>(up, c.w, llr);
        bits<L>(lo, c.w, llr + H);
    }
};

// 2-minimum Jacobian Log-MAP for 16APSK: the two smallest distances of each half instead of the smallest one alone.
// Eliminates the 4-inner vs 12-outer Max-Log bias at full SIMD speed (zero exp/log/div).
// The label is cut in two halves of two bits, as above: the two smallest of a set are the two smallest among those of its parts.
struct Demap16LogMap {
    static constexpr int kBits = 4;
    template <class V> struct Two { V a, b; };     // a <= b
    template <class V>
    static DEMAP_BODY void merge(Two<V>& o, const Two<V>& x, const Two<V>& y) {
        V m, l;
        most(m, x.a, y.a); least(l, x.b, y.b);
        least(o.a, x.a, y.a); least(o.b, m, l);
    }
    template <class V>
    static DEMAP_BODY void four(Two<V>& o, const V& d0, const V& d1, const V& d2, const V& d3) {
        Two<V> x, y;
        least(x.a, d0, d1); most(x.b, d0, d1);
        least(y.a, d2, d3); most(y.b, d2, d3);
        merge(o, x, y);
    }
    template <class V>
    static DEMAP_BODY void jac(V& o, const V& x) {
        // Piecewise-linear convex envelope of log(1 + exp(-x)) for x >= 0 (max err < 0.018)
        const V a = 0.693147f - 0.41f * x;
        const V b = 0.465f - 0.175f * x;
        const V c = 0.195f - 0.048f * x;
        most(o, b, c); most(o, a, o); most(o, V{}, o);
    }
    template <class V>
    static DEMAP_BODY void bit(V& llr, const Two<V>& z0, const Two<V>& z1, const Two<V>& o0, const Two<V>& o1, float w) {
        Two<V> m0, m1;
        merge(m0, z0, z1);
        merge(m1, o0, o1);
        V c0, c1;
        jac(c0, V((m0.b - m0.a) * w));
        jac(c1, V((m1.b - m1.a) * w));
        llr = (m1.a - m0.a) * w + (c0 - c1);
    }
    template <class V>
    static DEMAP_BODY void block(const V& yr, const V& yi, const DemapPoints& c, V* llr) {
        V d[16];
        for (int p = 0; p < 16; p++) distance(d[p], yr, yi, c, p);
        Two<V> up[4], lo[4];
        for (int v = 0; v < 4; v++) {
            four(up[v], d[4 * v], d[4 * v + 1], d[4 * v + 2], d[4 * v + 3]);
            four(lo[v], d[v], d[v + 4], d[v + 8], d[v + 12]);
        }
        bit(llr[0], up[0], up[1], up[2], up[3], c.w);
        bit(llr[1], up[0], up[2], up[1], up[3], c.w);
        bit(llr[2], lo[0], lo[1], lo[2], lo[3], c.w);
        bit(llr[3], lo[0], lo[2], lo[1], lo[3], c.w);
    }
};

template <class K, class S>
DEMAP_BODY void demapBody(const cf32* sym, int n, const DemapPoints& c, const DemapColumns& out) {
    constexpr int N = S::N;
    typedef typename S::V V;
    cf32 last[N];
    for (int i = 0; i < n; i += N) {
        const cf32* x = sym + i;
        if (i + N > n) { for (int l = 0; l < N; l++) last[l] = sym[std::min(i + l, n - 1)]; x = last; }
        V yr, yi, llr[K::kBits];
        S::load(reinterpret_cast<const float*>(x), yr, yi);
        K::block(yr, yi, c, llr);
        const auto out0 = (yr == 0.f) & (yi == 0.f);        // taken out: nothing is known about its bits
        for (int b = 0; b < K::kBits; b++) {
            const V v = out0 ? V{} : llr[b];
            const int left = out.rows[b] - i;
            if (left >= N) std::memcpy(out.at[b] + i, &v, sizeof v);
            else if (left > 0) std::memcpy(out.at[b] + i, &v, sizeof(float) * (size_t)left);
        }
    }
}
#if defined(DECT2_X86_DISPATCH)
// the same body compiled for AVX2 / AVX-512F
template <class K>
__attribute__((target("avx2"))) void demapAvx2(const cf32* sym, int n, const DemapPoints& c, const DemapColumns& out) { demapBody<K, Demap8>(sym, n, c, out); }
template <class K>
__attribute__((target("avx512f,avx512vl"))) void demapAvx512(const cf32* sym, int n, const DemapPoints& c, const DemapColumns& out) { demapBody<K, Demap16>(sym, n, c, out); }
#endif
template <class K>
void demapWith(const cf32* sym, int n, const DemapPoints& c, const DemapColumns& out) {
#if defined(DECT2_X86_DISPATCH)
    if (cpuHasAvx512f()) { demapAvx512<K>(sym, n, c, out); return; }
    if (::dect2::cpuHasAvx2()) { demapAvx2<K>(sym, n, c, out); return; }
#endif
    demapBody<K, Demap4>(sym, n, c, out);
}

void demapQpsk(const cf32* sym, int n, float w, float* llr) {
    const float k = 4.f * dect2::math::k1OverSqrt2f * w;   // (|y-s1|^2 - |y-s0|^2) / (2 sigma^2) = 4 a y w with a = 1/sqrt(2)
    for (int i = 0; i < n; i++) { llr[2 * i] = k * sym[i].real(); llr[2 * i + 1] = k * sym[i].imag(); }
}

// all but QPSK
void demapColumns(const cf32* sym, int n, int mod, int rate, float w, const DemapColumns& out) {
    const cf32* c = s2Constellation(mod, rate);
    DemapPoints pt;
    pt.w = w;
    for (int p = 0; p < s2ConstellationSize(mod); p++) { pt.re[p] = c[p].real(); pt.im[p] = c[p].imag(); }
    switch (mod) {
    case k8psk: {
        const S2xModcod* x = s2xModcod(rate);
        if (x && x->shape != kShS2) demapWith<DemapMaxLog<3>>(sym, n, pt, out);     // 8APSK
        else demapWith<Demap8psk>(sym, n, pt, out);
        return;
    }
    case k16apsk: demapWith<Demap16LogMap>(sym, n, pt, out); return;
    case k32apsk: demapWith<DemapMaxLog<5>>(sym, n, pt, out); return;
    case k64apsk: demapWith<DemapMaxLog<6>>(sym, n, pt, out); return;
    case k128apsk: demapWith<DemapMaxLog<7>>(sym, n, pt, out); return;
    default: demapWith<DemapMaxLog<8>>(sym, n, pt, out); return;
    }
}
float demapWeight(float sigma2) { return 1.f / (2.f * std::max(sigma2, 1e-6f)); }
} // namespace
#undef DEMAP_BODY

void s2Demap(const cf32* sym, int n, int mod, int rate, float sigma2, float* llr) {
    if (mod == kQpsk) { demapQpsk(sym, n, demapWeight(sigma2), llr); return; }
    const int m = mod + 2;
    std::vector<float> byBit((size_t)n * m);
    DemapColumns out;
    for (int j = 0; j < m; j++) { out.at[j] = byBit.data() + (size_t)j * n; out.rows[j] = n; }
    demapColumns(sym, n, mod, rate, demapWeight(sigma2), out);
    for (int i = 0; i < n; i++) for (int j = 0; j < m; j++) llr[(size_t)i * m + j] = out.at[j][i];
}

void s2DemapCodeword(const cf32* sym, int nldpc, int mod, int rate, float sigma2, float* llr) {
    const int m = mod + 2;
    if (mod == kQpsk) { demapQpsk(sym, nldpc / m, demapWeight(sigma2), llr); return; }
    const int rows = (mod == k128apsk ? nldpc + 6 : nldpc) / m;     // 128APSK: 6 bits of padding end the last column, the symbols after the rows carry none
    int cols[8];
    s2InterleavePattern(mod, rate, cols);
    DemapColumns out;
    for (int j = 0; j < m; j++) { out.at[j] = llr + (size_t)cols[j] * rows; out.rows[j] = std::min(rows, nldpc - cols[j] * rows); }
    demapColumns(sym, rows, mod, rate, demapWeight(sigma2), out);
}

// ============================================================================ BBHEADER
uint8_t s2Crc8(const uint8_t* bytes, int n) {
    // eight bytes at a time: t[k][b] is the remainder of byte b with k bytes behind it (every packet of a 50 Mbit/s carrier passes here)
    static const auto t = [] {
        std::array<std::array<uint8_t, 256>, 8> a{};
        for (int b = 0; b < 256; b++) {
            int c = b;
            for (int i = 0; i < 8; i++) c = (c & 0x80) ? ((c << 1) ^ 0xD5) & 0xFF : c << 1;
            a[0][(size_t)b] = (uint8_t)c;
        }
        for (size_t k = 1; k < 8; k++) for (size_t b = 0; b < 256; b++) a[k][b] = a[0][a[k - 1][b]];
        return a;
    }();
    uint8_t crc = 0;
    for (; n >= 8; n -= 8, bytes += 8)
        crc = (uint8_t)(t[7][bytes[0] ^ crc] ^ t[6][bytes[1]] ^ t[5][bytes[2]] ^ t[4][bytes[3]] ^ t[3][bytes[4]] ^ t[2][bytes[5]] ^ t[1][bytes[6]] ^ t[0][bytes[7]]);
    for (; n > 0; n--) crc = t[0][crc ^ *bytes++];
    return crc;
}

void s2BuildBbHeader(const S2BbHeader& h, uint8_t* bits) {
    uint8_t by[10];
    by[0] = (uint8_t)((h.tsGs & 3) << 6 | (h.sis ? 1 : 0) << 5 | (h.ccm ? 1 : 0) << 4 | (h.issyi ? 1 : 0) << 3 | (h.npd ? 1 : 0) << 2 | (h.ro & 3));
    by[1] = (uint8_t)h.isi;
    by[2] = (uint8_t)(h.upl >> 8); by[3] = (uint8_t)h.upl;
    by[4] = (uint8_t)(h.dfl >> 8); by[5] = (uint8_t)h.dfl;
    by[6] = (uint8_t)h.sync;
    by[7] = (uint8_t)(h.syncd >> 8); by[8] = (uint8_t)h.syncd;
    by[9] = (uint8_t)(s2Crc8(by, 9) ^ (h.hem ? 1 : 0));
    for (int i = 0; i < 80; i++) bits[i] = (by[i >> 3] >> (7 - (i & 7))) & 1;
}

bool s2ParseBbHeader(const uint8_t* bits, S2BbHeader& h) {
    uint8_t by[10] = {};
    for (int i = 0; i < 80; i++) by[i >> 3] |= (uint8_t)((bits[i] & 1) << (7 - (i & 7)));
    const uint8_t crc = s2Crc8(by, 9);
    h.crcOk = crc == by[9] || (uint8_t)(crc ^ 1) == by[9];
    h.hem = crc != by[9] && h.crcOk;
    h.tsGs = by[0] >> 6; h.sis = (by[0] >> 5) & 1; h.ccm = (by[0] >> 4) & 1; h.issyi = (by[0] >> 3) & 1; h.npd = (by[0] >> 2) & 1; h.ro = by[0] & 3;
    h.isi = by[1];
    h.upl = by[2] << 8 | by[3]; h.dfl = by[4] << 8 | by[5]; h.sync = by[6]; h.syncd = by[7] << 8 | by[8];
    return h.crcOk;
}

void s2BbScramble(uint8_t* bits, int n) {
    // clause 5.2.2, figure 5: 15-stage register loaded with 100101010000000, feedback = stage 14 xor stage 15 into stage 1,
    // the feedback bit is the PRBS bit
    static const std::vector<uint8_t> prbs = [] {
        std::vector<uint8_t> v(64800);
        unsigned s[16];                                      // s[1] .. s[15]
        const char* init = "100101010000000";
        for (int i = 0; i < 15; i++) s[i + 1] = init[i] - '0';
        for (size_t i = 0; i < v.size(); i++) {
            const unsigned fb = s[14] ^ s[15];
            v[i] = (uint8_t)fb;
            for (int k = 15; k > 1; k--) s[k] = s[k - 1];
            s[1] = fb;
        }
        return v;
    }();
    for (int i = 0; i < n && i < 64800; i++) bits[i] ^= prbs[i];
}

// ============================================================================ PL signalling
namespace {
// Generator matrix of the (32,6) code of clause 5.5.2.4 (figure 13b), first transmitted bit = bit 31: the rows of the first order Reed-Muller code
// in natural order (Walsh functions), as printed in TR 102 376-1 annex B.1 and used by the open source transmitters and receivers that work with
// real satellites (gr-dtv, gr-dvbs2rx). The text layer of figure 13b in the EN pdf gives other rows (a column permuted code): not used, it would
// not decode real signals. The S2X code adds the row 0x90AC2DDD for b0 (EN 302 307-2 figure 20, from gr-dtv; its distance of 12 to the code
// is the best possible for a row on 32 bits, which tests/test_dvbs_s2fec.cpp checks). Rows for b0, b1, ..., b6.
const uint32_t kPlsG[7] = {0x90AC2DDDu, 0x55555555u, 0x33333333u, 0x0F0F0F0Fu, 0x00FF00FFu, 0x0000FFFFu, 0xFFFFFFFFu};
const uint64_t kPlsScramble = 0x719D83C953422DFAull;     // clause 5.5.2.4: 0111000110011101100000111100100101010011010000100010110111111010

// pi/2 BPSK symbol of PLS bit k (header position 26 + k) of a code value: after the SOF an S2X header (b0 = 1) is turned by 90 degrees
// (EN 302 307-2 clause 5.5.2: I = -Q on the odd positions, I = Q on the even ones, both with the sign of S2 turned)
cf32 plsSymbol(int code, int k, int bit) {
    const cf32 s = s2Bpsk(26 + k, bit);
    return code >= 128 ? cf32(-s.imag(), s.real()) : s;
}

struct PlsTables {
    cf32 sym[256][64];
    PlsTables() {
        for (int p = 0; p < 256; p++) {
            int mc; bool sh, pil;
            s2PlsSplit(p, mc, sh, pil);
            const uint64_t code = s2PlsCode(mc, sh, pil);
            for (int k = 0; k < 64; k++) sym[p][k] = plsSymbol(p, k, (int)((code >> (63 - k)) & 1));
        }
    }
};
const PlsTables& plsTables() { static PlsTables t; return t; }
} // namespace

int s2PlsValue(int modcod, bool shortFrame, bool pilots) {
    if (s2ModcodIsS2x(modcod)) return modcod << 1 | (pilots ? 1 : 0);
    return (modcod & 31) << 2 | (shortFrame ? 2 : 0) | (pilots ? 1 : 0);
}

void s2PlsSplit(int code, int& modcod, bool& shortFrame, bool& pilots) {
    code &= 255;
    pilots = code & 1;
    if (code >= 128) {
        modcod = code >> 1;
        const S2xModcod* m = s2xModcodByPls(code);
        shortFrame = m && m->shortFrame;
    } else {
        modcod = code >> 2;
        shortFrame = (code >> 1) & 1;
    }
}

int s2PlsKind(int code) {
    if (code < 0 || code > 255) return -1;
    if (code >= 128) return s2xModcodByPls(code) ? 0 : s2xSpecialFrameSymbols(code) > 0 ? 2 : -1;
    int mc, mod, rate; bool sh, pil;
    s2PlsSplit(code, mc, sh, pil);
    if (mc == 0) return 1;
    return s2ModcodSplit(mc, mod, rate) && s2Dims(mod, rate, sh).ok ? 0 : -1;
}

int s2PlsFrameSymbols(int code) {
    const int kind = s2PlsKind(code);
    if (kind < 0) return 0;
    if (kind == 1) return 90 + 36 * 90;
    if (kind == 2) return s2xSpecialFrameSymbols(code);
    int mc, mod, rate; bool sh, pil;
    s2PlsSplit(code, mc, sh, pil);
    s2ModcodSplit(mc, mod, rate);
    return s2FrameSymbols(s2Dims(mod, rate, sh), pil);
}

uint64_t s2PlsCode(int modcod, bool shortFrame, bool pilots) {
    // EN 302 307-2 clause 5.5.2.4: b0 .. b6 through the (32,7) code (S2: b0 = 0, b1..b5 = MODCOD, b6 = short FECFRAME), b7 (pilots) is the XOR of
    // every second bit
    const int v = s2PlsValue(modcod, shortFrame, pilots);
    uint32_t c = 0;
    for (int i = 0; i < 7; i++) if ((v >> (7 - i)) & 1) c ^= kPlsG[i];
    uint64_t w = 0;
    for (int k = 0; k < 32; k++) {
        const uint64_t y = (c >> (31 - k)) & 1;
        w = (w << 1) | y;
        w = (w << 1) | (y ^ (uint64_t)(v & 1));
    }
    return w ^ kPlsScramble;
}

const cf32* s2SofSymbols() {
    static const std::vector<cf32> s = [] {
        std::vector<cf32> v(26);
        for (int j = 0; j < 26; j++) v[j] = s2Bpsk(j, (int)((kSof >> (25 - j)) & 1));
        return v;
    }();
    return s.data();
}

void s2PlHeader(int modcod, bool shortFrame, bool pilots, cf32* out) {
    const cf32* sof = s2SofSymbols();
    for (int j = 0; j < 26; j++) out[j] = sof[j];
    const uint64_t w = s2PlsCode(modcod, shortFrame, pilots);
    const int v = s2PlsValue(modcod, shortFrame, pilots);
    for (int k = 0; k < 64; k++) out[26 + k] = plsSymbol(v, k, (int)((w >> (63 - k)) & 1));
}

PlsResult s2PlsDecode(const cf32* sym) {
    const PlsTables& T = plsTables();
    float best = -1e30f, second = -1e30f;
    int bi = 0;
    for (int p = 0; p < 256; p++) {
        float s = 0;
        for (int k = 0; k < 64; k++) s += sym[k].real() * T.sym[p][k].real() + sym[k].imag() * T.sym[p][k].imag();
        s /= 64.f;
        if (s > best) { second = best; best = s; bi = p; }
        else if (s > second) second = s;
    }
    PlsResult r;
    s2PlsSplit(bi, r.modcod, r.shortFrame, r.pilots);
    r.code = bi; r.score = best; r.second = second;
    return r;
}

float s2PlsScore(const cf32* sym, int modcod, bool shortFrame, bool pilots) {
    const PlsTables& T = plsTables();
    const int p = s2PlsValue(modcod, shortFrame, pilots);
    float s = 0;
    for (int k = 0; k < 64; k++) s += sym[k].real() * T.sym[p][k].real() + sym[k].imag() * T.sym[p][k].imag();
    return s / 64.f;
}

// ============================================================================ PL scrambling
namespace {
constexpr int kPlGoldN = (1 << 18) - 1;   // 262143

struct PlGoldTables {
    std::vector<uint8_t> xs, ys;
    std::vector<uint32_t> xStatePos;       // lazily built on first non-zero Gold code search
    std::mutex mu;

    void ensureXy() {
        if (!xs.empty()) return;
        xs.assign(kPlGoldN, 0); ys.assign(kPlGoldN, 0);
        xs[0] = 1;                                           // x(0) = 1, x(1..17) = 0
        for (int i = 0; i < 18; i++) ys[i] = 1;              // y(0..17) = 1
        for (int i = 0; i + 18 < kPlGoldN; i++) {
            xs[i + 18] = xs[i + 7] ^ xs[i];
            ys[i + 18] = ys[i + 10] ^ ys[i + 7] ^ ys[i + 5] ^ ys[i];
        }
    }

    void ensureStatePos() {
        ensureXy();
        if (!xStatePos.empty()) return;
        xStatePos.assign(1u << 18, 0);
        uint32_t state = 0;
        for (int m = 0; m < 18; m++) state |= (uint32_t)xs[(size_t)m] << m;
        for (int pos = 0; pos < kPlGoldN; pos++) {
            xStatePos[state] = (uint32_t)pos;
            state = (state >> 1) | ((uint32_t)xs[(size_t)((pos + 18) % kPlGoldN)] << 17);
        }
    }
};

PlGoldTables& plGoldTables() {
    static PlGoldTables t;
    return t;
}
} // namespace

const std::vector<uint8_t>& s2ScramblingRn(int n) {
    static std::map<int, std::vector<uint8_t>*> cache;   // never freed: callers keep references
    auto& tbl = plGoldTables();
    std::lock_guard<std::mutex> lk(tbl.mu);
    tbl.ensureXy();
    auto it = cache.find(n);
    if (it != cache.end()) return *it->second;
    auto* v = new std::vector<uint8_t>(66420);
    auto z = [&](long i) { return (uint8_t)(tbl.xs[(size_t)((i + n) % kPlGoldN)] ^ tbl.ys[(size_t)(i % kPlGoldN)]); };
    for (long i = 0; i < 66420; i++) (*v)[i] = (uint8_t)(2 * z((i + 131072) % kPlGoldN) + z(i));
    cache[n] = v;
    return *v;
}

int s2GoldFromRoot(int root) {
    if (root <= 0 || root > 0x3FFFF) return -1;
    auto& tbl = plGoldTables();
    std::lock_guard<std::mutex> lk(tbl.mu);
    tbl.ensureStatePos();
    return (int)tbl.xStatePos[(size_t)root];
}

int s2DetectPlCodeFromPilots(const cf32* frame, int frameLen, double w) {
    if (!frame || frameLen < 90 + 1440 + 36) return -1;
    int nBlocks = 0;
    while (90 + 1440 + nBlocks * 1476 + 36 <= frameLen) nBlocks++;
    if (nBlocks <= 0) return -1;

    // Pre-derotate each 36-symbol pilot block by w*k and conj(kPilot) = (1 - j) / sqrt(2).
    const cf32 conjPilot(dect2::math::k1OverSqrt2f, -dect2::math::k1OverSqrt2f);
    cf32 rot[36];
    for (int k = 0; k < 36; k++) rot[k] = std::polar(1.0f, (float)(-w * k)) * conjPilot;
    std::vector<std::array<cf32, 36>> u((size_t)nBlocks);
    std::vector<double> normSum((size_t)nBlocks, 0.0);
    for (int b = 0; b < nBlocks; b++) {
        const int off = 90 + 1440 + b * 1476;
        double ns = 0.0;
        for (int k = 0; k < 36; k++) {
            const cf32 v = frame[off + k] * rot[k];
            u[(size_t)b][(size_t)k] = v;
            ns += (double)math::mag(v);
        }
        normSum[(size_t)b] = ns;
    }

    auto& tbl = plGoldTables();
    {
        std::lock_guard<std::mutex> lk(tbl.mu);
        tbl.ensureXy();
    }
    const uint8_t* xs = tbl.xs.data();
    const uint8_t* ys = tbl.ys.data();

    auto evalCode = [&](int cand) -> double {
        double num = 0.0, den = 0.0;
        for (int b = 0; b < nBlocks; b++) {
            const int base = 1440 + b * 1476;
            cf32 acc(0.f, 0.f);
            for (int k = 0; k < 36; k++) {
                const int idx = base + k;
                const int r0 = xs[(idx + cand) % kPlGoldN] ^ ys[idx % kPlGoldN];
                const int r1 = xs[(idx + 131072 + cand) % kPlGoldN] ^ ys[(idx + 131072) % kPlGoldN];
                const int r = (r1 << 1) | r0;
                acc += s2RotateByR(u[(size_t)b][(size_t)k], (4 - r) & 3);
            }
            num += (double)math::mag(acc);
            den += normSum[(size_t)b];
        }
        return den > 0.0 ? num / den : 0.0;
    };

    // Fast path for the default Gold code n = 0.
    const double score0 = evalCode(0);
    if (score0 > 0.55) return 0;

    {
        std::lock_guard<std::mutex> lk(tbl.mu);
        tbl.ensureStatePos();
    }
    const uint32_t* xStatePos = tbl.xStatePos.data();

    // Recover candidate Gold codes from 18-bit x-LFSR windows across pilot blocks.
    const int useBlocks = std::min(nBlocks, 12);
    std::vector<int> votes;
    votes.reserve((size_t)useBlocks * 4 * 2 * 19);
    for (int b = 0; b < useBlocks; b++) {
        const auto& ub = u[(size_t)b];
        cf32 p4(0.f, 0.f);
        for (int k = 0; k < 36; k++) { const cf32 z2 = ub[(size_t)k] * ub[(size_t)k]; p4 += z2 * z2; }
        const float phi = math::mag(p4) > 1e-12f ? 0.25f * std::arg(p4) : 0.f;
        const cf32 derot = std::polar(1.0f, -phi);
        int rRaw[36];
        for (int k = 0; k < 36; k++) {
            const cf32 v = ub[(size_t)k] * derot;
            const float re = v.real(), im = v.imag();
            if (std::fabs(re) >= std::fabs(im)) rRaw[k] = re >= 0.f ? 0 : 2;
            else                                rRaw[k] = im >= 0.f ? 1 : 3;
        }
        const int base = 1440 + b * 1476;
        for (int q = 0; q < 4; q++) {
            uint8_t x0[36], x1[36];
            for (int k = 0; k < 36; k++) {
                const int r = (rRaw[k] + q) & 3;
                const int idx = base + k;
                x0[k] = (uint8_t)((r & 1) ^ ys[idx % kPlGoldN]);
                x1[k] = (uint8_t)(((r >> 1) & 1) ^ ys[(idx + 131072) % kPlGoldN]);
            }
            for (int half = 0; half < 2; half++) {
                const uint8_t* xh = half == 0 ? x0 : x1;
                const int baseOff = half == 0 ? base : (base + 131072) % kPlGoldN;
                uint32_t st = 0;
                for (int m = 0; m < 18; m++) st |= (uint32_t)xh[m] << m;
                for (int k = 0; k <= 18; k++) {
                    if (st != 0) {
                        const int pos = (int)xStatePos[st];
                        int cand = (pos - ((baseOff + k) % kPlGoldN) + kPlGoldN) % kPlGoldN;
                        if (cand < kPlGoldN - 1) votes.push_back(cand);   // valid Gold code 0..262141
                    }
                    if (k < 18) st = (st >> 1) | ((uint32_t)xh[k + 18] << 17);
                }
            }
        }
    }
    if (votes.empty()) return -1;
    std::sort(votes.begin(), votes.end());
    std::vector<std::pair<int, int>> ranked;
    for (size_t i = 0; i < votes.size(); ) {
        size_t j = i + 1;
        while (j < votes.size() && votes[j] == votes[i]) j++;
        ranked.push_back({(int)(j - i), votes[i]});
        i = j;
    }
    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first > b.first; });

    int bestCand = -1;
    double bestScore = score0;
    const size_t nCheck = std::min<size_t>(ranked.size(), 16);
    for (size_t i = 0; i < nCheck; i++) {
        const int cand = ranked[i].second;
        if (cand == 0) continue;
        const double sc = evalCode(cand);
        if (sc > bestScore) { bestScore = sc; bestCand = cand; }
    }
    if (bestCand >= 0 && bestScore > 0.55 && bestScore > score0 + 0.15) return bestCand;
    return -1;
}

} // namespace dvbs
} // namespace dect2
