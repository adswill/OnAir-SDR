// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// BeiDou B1C: ranging codes, B-CNAV1 coding and fields, and a test signal (see gnss_b1c.h). The ICD tables are in gnss_b1c_tables.inc.
#include "dect2/gnss/gnss_b1c.h"
#include "dect2/common/bits.h"
#include "dect2/gnss/gnss_msg.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace dect2 {

namespace {
#include "gnss_b1c_tables.inc"

// ------------------------------------------------------------------ Weil codes (ICD 5.2.1)
void legendre(int N, std::vector<uint8_t>& L) {
    L.assign((size_t)N, 0);
    for (int64_t i = 1; i < N; i++) L[(size_t)(i * i % N)] = 1;   // the nonzero quadratic residues are 1, L(0) = 0
}
bool weilCode(int N, int len, int w, int p, uint8_t* out) {
    std::vector<uint8_t> L;
    legendre(N, L);
    for (int n = 0; n < len; n++) {
        const int k = (n + p - 1) % N;
        out[n] = (uint8_t)(L[(size_t)k] ^ L[(size_t)((k + w) % N)]);
    }
    return true;
}

// ------------------------------------------------------------------ subframe 1 (ICD 6.2.2.1)
uint32_t revBits(uint32_t v, int n) {
    uint32_t r = 0;
    for (int i = 0; i < n; i++) r = (r << 1) | ((v >> i) & 1u);
    return r;
}
// the BCH codes of subframe 1 as their shift registers make them: the information bits first, then the register runs on
void lfsr(int N, uint32_t R, uint32_t tap, int n, uint8_t* out) {
    for (int i = 0; i < N; i++) {
        out[i] = (uint8_t)(R & 1u);
        uint32_t x = R & tap, par = 0;
        while (x) { par ^= x & 1u; x >>= 1; }
        R = (par << (n - 1)) | (R >> 1);
    }
}
struct SohTable {
    uint8_t c[200][51];
    SohTable() { for (int s = 0; s < 200; s++) b1cSf1Soh(s, c[s]); }
};
const SohTable& sohTable() { static const SohTable t; return t; }

// ------------------------------------------------------------------ GF(64) and the LDPC codes (ICD 6.2.2)
struct Gf64 {
    uint8_t ex[126] = {};
    uint8_t lg[64] = {};
    Gf64() {
        int x = 1;
        for (int i = 0; i < 63; i++) { ex[i] = (uint8_t)x; lg[x] = (uint8_t)i; x <<= 1; if (x & 64) x ^= 0x43; }   // X^6 + X + 1
        for (int i = 63; i < 126; i++) ex[i] = ex[i - 63];
    }
    uint8_t mul(uint8_t a, uint8_t b) const { return (a && b) ? ex[lg[a] + lg[b]] : (uint8_t)0; }
    uint8_t inv(uint8_t a) const { return ex[(63 - lg[a]) % 63]; }
};
const Gf64& gf() { static const Gf64 g; return g; }

struct Ldpc {
    int m = 0, n = 0;                          // checks and code symbols; the first n - m = m symbols carry the information
    const uint8_t (*idx)[4] = nullptr;
    const uint8_t (*ele)[4] = nullptr;
    std::vector<uint8_t> h2inv;                // the inverse of the parity part of H (columns m .. n-1), m x m
    bool ok = false;
    std::vector<std::vector<int>> varEdges;    // per code symbol: its edges (row * 4 + position)
    Ldpc(int m_, int n_, const uint8_t (*i_)[4], const uint8_t (*e_)[4]) : m(m_), n(n_), idx(i_), ele(e_) {
        const Gf64& g = gf();
        // Gauss-Jordan on [H2 | I]
        std::vector<uint8_t> a((size_t)m * 2 * m, 0);
        auto at = [&](int r, int c) -> uint8_t& { return a[(size_t)r * 2 * m + (size_t)c]; };
        for (int r = 0; r < m; r++) {
            for (int j = 0; j < 4; j++) if (idx[r][j] >= m) at(r, idx[r][j] - m) ^= ele[r][j];
            at(r, m + r) = 1;
        }
        ok = true;
        for (int c = 0; c < m && ok; c++) {
            int piv = -1;
            for (int r = c; r < m; r++) if (at(r, c)) { piv = r; break; }
            if (piv < 0) { ok = false; break; }
            if (piv != c) for (int k = 0; k < 2 * m; k++) std::swap(at(c, k), at(piv, k));
            const uint8_t iv = g.inv(at(c, c));
            for (int k = 0; k < 2 * m; k++) at(c, k) = g.mul(iv, at(c, k));
            for (int r = 0; r < m; r++) {
                if (r == c || !at(r, c)) continue;
                const uint8_t f = at(r, c);
                for (int k = 0; k < 2 * m; k++) at(r, k) ^= g.mul(f, at(c, k));
            }
        }
        h2inv.assign((size_t)m * m, 0);
        for (int r = 0; r < m; r++) for (int c = 0; c < m; c++) h2inv[(size_t)r * m + c] = at(r, m + c);
        varEdges.assign((size_t)n, {});
        for (int r = 0; r < m; r++) for (int j = 0; j < 4; j++) varEdges[idx[r][j]].push_back(r * 4 + j);
    }
};
const Ldpc& ldpcOf(int which) {
    static const Ldpc c2(100, 200, kLdpc2Idx, kLdpc2Ele);
    static const Ldpc c3(44, 88, kLdpc3Idx, kLdpc3Ele);
    return which == 2 ? c2 : c3;
}

void wht64(double* a) {
    for (int h = 1; h < 64; h <<= 1)
        for (int i = 0; i < 64; i += 2 * h)
            for (int j = i; j < i + h; j++) { const double x = a[j], y = a[j + h]; a[j] = x + y; a[j + h] = x - y; }
}

bool syndromeOk(const Ldpc& c, const uint8_t* sym) {
    const Gf64& g = gf();
    for (int r = 0; r < c.m; r++) {
        uint8_t s = 0;
        for (int j = 0; j < 4; j++) s ^= g.mul(c.ele[r][j], sym[c.idx[r][j]]);
        if (s) return false;
    }
    return true;
}

// ------------------------------------------------------------------ bit fields
int64_t getS(const uint8_t* b, int pos, int len) {
    const uint64_t v = bits::getMsb(b, pos, len);
    if ((v >> (len - 1)) & 1u) return (int64_t)v - ((int64_t)1 << len);
    return (int64_t)v;
}
void putBits(uint8_t* b, int pos, int len, int64_t v) {
    const uint64_t u = (uint64_t)v;
    for (int k = 0; k < len; k++) b[pos + k] = (uint8_t)((u >> (len - 1 - k)) & 1u);
}
// a value rounded to its scale, held inside the field (signed or not)
int64_t quant(double v, double scale, int len, bool sgn) {
    int64_t q = (int64_t)std::llround(v / scale);
    const int64_t lo = sgn ? -((int64_t)1 << (len - 1)) : 0, hi = sgn ? ((int64_t)1 << (len - 1)) - 1 : ((int64_t)1 << len) - 1;
    return std::min(hi, std::max(lo, q));
}
double P2(int e) { return std::ldexp(1.0, e); }
} // namespace

// ------------------------------------------------------------------ codes
bool b1cDataChips(int prn, uint8_t* chips) {
    if (prn < 1 || prn > kB1cMaxPrn) return false;
    return weilCode(10243, kB1cLen, kB1cDataW[prn - 1], kB1cDataP[prn - 1], chips);
}
bool b1cPilotChips(int prn, uint8_t* chips) {
    if (prn < 1 || prn > kB1cMaxPrn) return false;
    return weilCode(10243, kB1cLen, kB1cPilotW[prn - 1], kB1cPilotP[prn - 1], chips);
}
bool b1cPilotSecondary(int prn, uint8_t* chips) {
    if (prn < 1 || prn > kB1cMaxPrn) return false;
    return weilCode(3607, kB1cSecLen, kB1cSecW[prn - 1], kB1cSecP[prn - 1], chips);
}

// ------------------------------------------------------------------ B-CNAV1 coding
void b1cSf1Prn(int prn, uint8_t* out21) { lfsr(21, revBits((uint32_t)prn & 0x3Fu, 6), 0x17u, 6, out21); }
void b1cSf1Soh(int soh, uint8_t* out51) { lfsr(51, revBits((uint32_t)soh & 0xFFu, 8), 0x9Fu, 8, out51); }

void b1cSetCrc(uint8_t* bits, int n) { putBits(bits, n - 24, 24, (int64_t)crc24q(bits, n - 24)); }
bool b1cCrcOk(const uint8_t* bits, int n) { return crc24q(bits, n - 24) == (uint32_t)bits::getMsb(bits, n - 24, 24); }

bool b1cLdpcEncode(int which, const uint8_t* info, uint8_t* code) {
    const Ldpc& c = ldpcOf(which);
    if (!c.ok) return false;
    const Gf64& g = gf();
    const int k = c.n - c.m;
    std::vector<uint8_t> v((size_t)c.n, 0), s((size_t)c.m, 0);
    for (int i = 0; i < k; i++) v[(size_t)i] = (uint8_t)bits::getMsb(info, 6 * i, 6);
    // H1 v + H2 p = 0  ->  p = H2^-1 (H1 v)
    for (int r = 0; r < c.m; r++)
        for (int j = 0; j < 4; j++) if (c.idx[r][j] < k) s[(size_t)r] ^= g.mul(c.ele[r][j], v[c.idx[r][j]]);
    for (int r = 0; r < c.m; r++) {
        uint8_t acc = 0;
        for (int q = 0; q < c.m; q++) acc ^= g.mul(c.h2inv[(size_t)r * c.m + q], s[(size_t)q]);
        v[(size_t)(k + r)] = acc;
    }
    for (int i = 0; i < c.n; i++) putBits(code, 6 * i, 6, v[(size_t)i]);
    return true;
}

// Belief propagation over GF(64) (sum-product): the check node convolution is a product in the Walsh-Hadamard domain.
int b1cLdpcDecode(int which, const float* llr, uint8_t* info) {
    const Ldpc& c = ldpcOf(which);
    if (!c.ok) return -1;
    const Gf64& g = gf();
    const int n = c.n, m = c.m, k = n - m, E = 4 * m;
    std::vector<uint8_t> hard((size_t)n, 0), chan((size_t)n, 0);
    std::vector<double> P((size_t)n * 64);
    for (int i = 0; i < n; i++) {
        double lp[64];
        double mx = -1e300;
        uint8_t h = 0;
        for (int j = 0; j < 6; j++) h = (uint8_t)((h << 1) | (llr[6 * i + j] < 0 ? 1 : 0));
        chan[(size_t)i] = hard[(size_t)i] = h;
        for (int a = 0; a < 64; a++) {
            double s = 0;
            for (int j = 0; j < 6; j++) {
                const double L = std::max(-30.0, std::min(30.0, (double)llr[6 * i + j]));
                s += ((a >> (5 - j)) & 1) ? -0.5 * L : 0.5 * L;
            }
            lp[a] = s; mx = std::max(mx, s);
        }
        double sum = 0;
        for (int a = 0; a < 64; a++) { P[(size_t)i * 64 + a] = std::exp(lp[a] - mx); sum += P[(size_t)i * 64 + a]; }
        for (int a = 0; a < 64; a++) P[(size_t)i * 64 + a] /= sum;
    }
    bool ok = syndromeOk(c, hard.data());
    if (!ok) {
        std::vector<double> q((size_t)E * 64), r((size_t)E * 64, 1.0 / 64);
        for (int row = 0; row < m; row++)
            for (int j = 0; j < 4; j++) std::memcpy(&q[(size_t)(row * 4 + j) * 64], &P[(size_t)c.idx[row][j] * 64], 64 * sizeof(double));
        double U[4][64], t[64];
        for (int it = 0; it < 40 && !ok; it++) {
            // checks: the sum of h_j v_j is zero, so h_j v_j is the sum of the others
            for (int row = 0; row < m; row++) {
                for (int j = 0; j < 4; j++) {
                    const uint8_t h = c.ele[row][j];
                    const double* qe = &q[(size_t)(row * 4 + j) * 64];
                    for (int a = 0; a < 64; a++) U[j][g.mul(h, (uint8_t)a)] = qe[a];
                    wht64(U[j]);
                }
                for (int j = 0; j < 4; j++) {
                    for (int a = 0; a < 64; a++) {
                        double p = 1;
                        for (int o = 0; o < 4; o++) if (o != j) p *= U[o][a];
                        t[a] = p;
                    }
                    wht64(t);
                    const uint8_t h = c.ele[row][j];
                    double* re = &r[(size_t)(row * 4 + j) * 64];
                    double sum = 0;
                    for (int a = 0; a < 64; a++) { const double v = std::max(t[g.mul(h, (uint8_t)a)], 0.0); re[a] = v; sum += v; }
                    if (sum > 1e-300) for (int a = 0; a < 64; a++) re[a] /= sum;
                    else for (int a = 0; a < 64; a++) re[a] = 1.0 / 64;
                }
            }
            // symbols
            for (int v = 0; v < n; v++) {
                const std::vector<int>& ed = c.varEdges[(size_t)v];
                const double* pv = &P[(size_t)v * 64];
                double post[64];
                for (int a = 0; a < 64; a++) {
                    double p = pv[a];
                    for (int e : ed) p *= r[(size_t)e * 64 + a];
                    post[a] = p;
                }
                int best = 0;
                for (int a = 1; a < 64; a++) if (post[a] > post[best]) best = a;
                hard[(size_t)v] = (uint8_t)best;
                for (int e : ed) {
                    double* qe = &q[(size_t)e * 64];
                    double sum = 0;
                    for (int a = 0; a < 64; a++) {
                        double p = pv[a];
                        for (int e2 : ed) if (e2 != e) p *= r[(size_t)e2 * 64 + a];
                        qe[a] = p; sum += p;
                    }
                    if (sum > 1e-300) for (int a = 0; a < 64; a++) qe[a] /= sum;
                    else std::memcpy(qe, pv, 64 * sizeof(double));
                }
            }
            ok = syndromeOk(c, hard.data());
        }
    }
    if (!ok) return -1;
    int changed = 0;
    for (int i = 0; i < n; i++) { uint8_t d = (uint8_t)(hard[(size_t)i] ^ chan[(size_t)i]); while (d) { changed += d & 1; d >>= 1; } }
    for (int i = 0; i < k; i++) putBits(info, 6 * i, 6, hard[(size_t)i]);
    return changed;
}

void b1cEncodeFrame(int prn, int soh, const uint8_t* sf2, const uint8_t* sf3, uint8_t* out) {
    b1cSf1Prn(prn, out);
    b1cSf1Soh(soh, out + 21);
    uint8_t c2[1200], c3[528], rows[36][48];
    b1cLdpcEncode(2, sf2, c2);
    b1cLdpcEncode(3, sf3, c3);
    // rows 3i and 3i+1: subframe 2, row 3i+2: subframe 3 (i = 0..10); rows 33..35: the rest of subframe 2. Written by rows, sent by columns.
    for (int i = 0; i < 11; i++) {
        std::memcpy(rows[3 * i], c2 + 96 * i, 48);
        std::memcpy(rows[3 * i + 1], c2 + 96 * i + 48, 48);
        std::memcpy(rows[3 * i + 2], c3 + 48 * i, 48);
    }
    for (int i = 22; i < 25; i++) std::memcpy(rows[i + 11], c2 + 48 * i, 48);
    for (int i = 0; i < 36; i++)
        for (int j = 0; j < 48; j++) out[72 + j * 36 + i] = rows[i][j];
}

void b1cDeinterleave(const float* in, float* sf2, float* sf3) {
    float rows[36][48];
    for (int i = 0; i < 36; i++)
        for (int j = 0; j < 48; j++) rows[i][j] = in[j * 36 + i];
    for (int i = 0; i < 11; i++) {
        std::memcpy(sf2 + 96 * i, rows[3 * i], 48 * sizeof(float));
        std::memcpy(sf2 + 96 * i + 48, rows[3 * i + 1], 48 * sizeof(float));
        std::memcpy(sf3 + 48 * i, rows[3 * i + 2], 48 * sizeof(float));
    }
    for (int i = 22; i < 25; i++) std::memcpy(sf2 + 48 * i, rows[i + 11], 48 * sizeof(float));
}

int b1cMatchSf1(const float* soft, int prn, int maxErr, int maxSohErr, int* soh) {
    if (soh) *soh = -1;
    uint8_t c[21];
    b1cSf1Prn(prn, c);
    double corr = 0;
    for (int i = 0; i < 21; i++) corr += c[i] ? -soft[i] : soft[i];
    if (corr == 0) return 0;
    const int pol = corr > 0 ? 1 : -1;
    int err = 0;
    for (int i = 0; i < 21; i++) err += ((soft[i] * (float)pol < 0) ? 1 : 0) != c[i];
    if (err > maxErr) return 0;
    if (soh) {
        const SohTable& t = sohTable();
        double best = -1e300;
        int bs = -1;
        for (int s = 0; s < 200; s++) {
            double v = 0;
            for (int i = 0; i < 51; i++) v += t.c[s][i] ? -soft[21 + i] : soft[21 + i];
            v *= pol;
            if (v > best) { best = v; bs = s; }
        }
        int e2 = 0;
        for (int i = 0; i < 51; i++) e2 += ((soft[21 + i] * (float)pol < 0) ? 1 : 0) != t.c[bs][i];
        if (e2 <= maxSohErr) *soh = bs;
    }
    return pol;
}

void b1cDecodeFrame(const float* llr, B1cFrame& f) {
    float l2[1200], l3[528];
    b1cDeinterleave(llr + 72, l2, l3);
    f.corrected = 0;
    const int n2 = b1cLdpcDecode(2, l2, f.sf2);
    f.sf2Ok = n2 >= 0 && b1cCrcOk(f.sf2, 600);
    if (n2 > 0) f.corrected += n2;
    const int n3 = b1cLdpcDecode(3, l3, f.sf3);
    f.sf3Ok = n3 >= 0 && b1cCrcOk(f.sf3, 264);
    if (n3 > 0) f.corrected += n3;
}

// ------------------------------------------------------------------ subframe 2 (ICD 6.2.3: Figures 6-8 .. 6-11, Tables 6-6 .. 6-9)
void b1cParseSf2(const uint8_t* b, B1cSf2& s) {
    s.wn = (int)bits::getMsb(b, 0, 13);
    s.how = (int)bits::getMsb(b, 13, 8);
    s.iodc = (int)bits::getMsb(b, 21, 10);
    s.iode = (int)bits::getMsb(b, 31, 8);
    // ephemeris I (203 bits)
    s.toe = (double)bits::getMsb(b, 39, 11) * 300.0;
    s.satType = (int)bits::getMsb(b, 50, 2);
    s.dA = (double)getS(b, 52, 26) * P2(-9);
    s.adot = (double)getS(b, 78, 25) * P2(-21);
    s.dn0 = (double)getS(b, 103, 17) * P2(-44) * kPi;
    s.dn0dot = (double)getS(b, 120, 23) * P2(-57) * kPi;
    s.m0 = (double)getS(b, 143, 33) * P2(-32) * kPi;
    s.e = (double)bits::getMsb(b, 176, 33) * P2(-34);
    s.omega = (double)getS(b, 209, 33) * P2(-32) * kPi;
    // ephemeris II (222 bits)
    s.omega0 = (double)getS(b, 242, 33) * P2(-32) * kPi;
    s.i0 = (double)getS(b, 275, 33) * P2(-32) * kPi;
    s.omegaDot = (double)getS(b, 308, 19) * P2(-44) * kPi;
    s.idot = (double)getS(b, 327, 15) * P2(-44) * kPi;
    s.cis = (double)getS(b, 342, 16) * P2(-30);
    s.cic = (double)getS(b, 358, 16) * P2(-30);
    s.crs = (double)getS(b, 374, 24) * P2(-8);
    s.crc = (double)getS(b, 398, 24) * P2(-8);
    s.cus = (double)getS(b, 422, 21) * P2(-30);
    s.cuc = (double)getS(b, 443, 21) * P2(-30);
    // clock (69 bits) and the group delays
    s.toc = (double)bits::getMsb(b, 464, 11) * 300.0;
    s.a0 = (double)getS(b, 475, 25) * P2(-34);
    s.a1 = (double)getS(b, 500, 22) * P2(-50);
    s.a2 = (double)getS(b, 522, 11) * P2(-66);
    s.tgdB2ap = (double)getS(b, 533, 12) * P2(-34);
    s.iscB1cd = (double)getS(b, 545, 12) * P2(-34);
    s.tgdB1cp = (double)getS(b, 557, 12) * P2(-34);
}

void b1cBuildSf2(const B1cSf2& s, uint8_t* b) {
    std::memset(b, 0, 600);
    putBits(b, 0, 13, s.wn & 0x1FFF);
    putBits(b, 13, 8, s.how & 0xFF);
    putBits(b, 21, 10, s.iodc & 0x3FF);
    putBits(b, 31, 8, s.iode & 0xFF);
    putBits(b, 39, 11, quant(s.toe, 300.0, 11, false));
    putBits(b, 50, 2, s.satType & 3);
    putBits(b, 52, 26, quant(s.dA, P2(-9), 26, true));
    putBits(b, 78, 25, quant(s.adot, P2(-21), 25, true));
    putBits(b, 103, 17, quant(s.dn0, P2(-44) * kPi, 17, true));
    putBits(b, 120, 23, quant(s.dn0dot, P2(-57) * kPi, 23, true));
    putBits(b, 143, 33, quant(s.m0, P2(-32) * kPi, 33, true));
    putBits(b, 176, 33, quant(s.e, P2(-34), 33, false));
    putBits(b, 209, 33, quant(s.omega, P2(-32) * kPi, 33, true));
    putBits(b, 242, 33, quant(s.omega0, P2(-32) * kPi, 33, true));
    putBits(b, 275, 33, quant(s.i0, P2(-32) * kPi, 33, true));
    putBits(b, 308, 19, quant(s.omegaDot, P2(-44) * kPi, 19, true));
    putBits(b, 327, 15, quant(s.idot, P2(-44) * kPi, 15, true));
    putBits(b, 342, 16, quant(s.cis, P2(-30), 16, true));
    putBits(b, 358, 16, quant(s.cic, P2(-30), 16, true));
    putBits(b, 374, 24, quant(s.crs, P2(-8), 24, true));
    putBits(b, 398, 24, quant(s.crc, P2(-8), 24, true));
    putBits(b, 422, 21, quant(s.cus, P2(-30), 21, true));
    putBits(b, 443, 21, quant(s.cuc, P2(-30), 21, true));
    putBits(b, 464, 11, quant(s.toc, 300.0, 11, false));
    putBits(b, 475, 25, quant(s.a0, P2(-34), 25, true));
    putBits(b, 500, 22, quant(s.a1, P2(-50), 22, true));
    putBits(b, 522, 11, quant(s.a2, P2(-66), 11, true));
    putBits(b, 533, 12, quant(s.tgdB2ap, P2(-34), 12, true));
    putBits(b, 545, 12, quant(s.iscB1cd, P2(-34), 12, true));
    putBits(b, 557, 12, quant(s.tgdB1cp, P2(-34), 12, true));
    b1cSetCrc(b, 600);
}

void b1cEphemeris(const B1cSf2& s, int prn, GpsEphemeris& e) {
    e = GpsEphemeris();
    e.prn = prn;
    e.has1 = e.has2 = e.has3 = true;
    e.wn = s.wn;
    e.iodc = s.iodc; e.iode2 = e.iode3 = s.iode;
    e.health = 0;
    e.tgd = s.tgdB1cp;
    e.toc = s.toc; e.af0 = s.a0; e.af1 = s.a1; e.af2 = s.a2;
    e.toe = s.toe;
    const double A0 = (s.satType == 3 ? kB1cArefMeo : kB1cArefIgso) + s.dA;
    e.sqrtA = std::sqrt(std::max(A0, 1.0));
    e.e = s.e; e.m0 = s.m0; e.dn = s.dn0; e.omega0 = s.omega0; e.i0 = s.i0; e.omega = s.omega; e.omegaDot = s.omegaDot; e.idot = s.idot;
    e.cuc = s.cuc; e.cus = s.cus; e.crc = s.crc; e.crs = s.crs; e.cic = s.cic; e.cis = s.cis;
    e.adot = s.adot; e.dnDot = s.dn0dot;
    e.beidou = true;
    e.geo = s.satType == 1;
}

// ------------------------------------------------------------------ subframe 3 (ICD 6.2.4)
void b1cParseSf3(const uint8_t* b, B1cSf3& s) {
    s = B1cSf3();
    s.pageType = (int)bits::getMsb(b, 0, 6);
    if (s.pageType != 1) return;
    s.health = (int)bits::getMsb(b, 6, 2);
    s.dif = (int)bits::getMsb(b, 8, 1); s.sif = (int)bits::getMsb(b, 9, 1); s.aif = (int)bits::getMsb(b, 10, 1);
    s.sismai = (int)bits::getMsb(b, 11, 4);
    // BDT - UTC after the SISAI fields (42 bits) and the BDGIM parameters (74 bits)
    const int u = 116;
    s.a0utc = (double)getS(b, u, 16) * P2(-35);
    s.a1utc = (double)getS(b, u + 16, 13) * P2(-51);
    s.dtls = (int)getS(b, u + 36, 8);
    s.tot = (double)bits::getMsb(b, u + 44, 16) * 16.0;
    s.wnot = (int)bits::getMsb(b, u + 60, 13);
    s.wnlsf = (int)bits::getMsb(b, u + 73, 13);
    s.dn = (int)bits::getMsb(b, u + 86, 3);
    s.dtlsf = (int)getS(b, u + 89, 8);
    s.utcValid = true;
}

void b1cBuildSf3Page1(const B1cSf3& s, uint8_t* b) {
    std::memset(b, 0, 264);
    putBits(b, 0, 6, 1);
    putBits(b, 6, 2, s.health < 0 ? 0 : s.health);
    putBits(b, 8, 1, s.dif); putBits(b, 9, 1, s.sif); putBits(b, 10, 1, s.aif);
    putBits(b, 11, 4, s.sismai);
    const int u = 116;
    putBits(b, u, 16, quant(s.a0utc, P2(-35), 16, true));
    putBits(b, u + 16, 13, quant(s.a1utc, P2(-51), 13, true));
    putBits(b, u + 36, 8, s.dtls);
    putBits(b, u + 44, 16, quant(s.tot, 16.0, 16, false));
    putBits(b, u + 60, 13, s.wnot & 0x1FFF);
    putBits(b, u + 73, 13, s.wnlsf & 0x1FFF);
    putBits(b, u + 86, 3, s.dn & 7);
    putBits(b, u + 89, 8, s.dtlsf);
    b1cSetCrc(b, 264);
}

// ------------------------------------------------------------------ the test signal
void B1cSim::init(double fs, double offsetHz, const std::vector<B1cSimSat>& sats, uint32_t seed) {
    fs_ = fs; off_ = offsetHz; sats_ = sats; n0_ = 0;
    rng_.seed(seed);
    pilot_.assign(sats_.size(), {}); data_.assign(sats_.size(), {}); sec_.assign(sats_.size(), {});
    for (size_t i = 0; i < sats_.size(); i++) {
        uint8_t c[kB1cLen], d[kB1cLen], s2[kB1cSecLen];
        b1cPilotChips(sats_[i].prn, c); b1cDataChips(sats_[i].prn, d); b1cPilotSecondary(sats_[i].prn, s2);
        pilot_[i].resize(kB1cLen); data_[i].resize(kB1cLen); sec_[i].resize(kB1cSecLen);
        for (int k = 0; k < kB1cLen; k++) { pilot_[i][(size_t)k] = (int8_t)(c[k] ? -1 : 1); data_[i][(size_t)k] = (int8_t)(d[k] ? -1 : 1); }
        for (int k = 0; k < kB1cSecLen; k++) sec_[i][(size_t)k] = (int8_t)(s2[k] ? -1 : 1);
    }
}

void B1cSim::generate(cf32* out, size_t n) {
    for (size_t i = 0; i < n; i++) out[i] = cf32(nd_(rng_), nd_(rng_));
    const double kPilotAmp = std::sqrt(3.0) / 2.0 * std::sqrt(29.0 / 33.0);   // the BOC(6,1) part of the pilot lies outside the band and is left out
    for (size_t si = 0; si < sats_.size(); si++) {
        const B1cSimSat& s = sats_[si];
        const double a = std::sqrt(std::pow(10.0, s.cn0 / 10.0) * 2.0 / fs_);
        const double fc = off_ + s.dopplerHz;
        const double chipStep = kB1cChipRate * (1.0 + s.dopplerHz / 1575.42e6) / fs_;
        // the carrier: exact at the start of the block, then turned sample by sample
        double cyc = fc * (double)n0_ / fs_ + s.phase0 / (2.0 * kPi);
        cyc -= std::floor(cyc);
        double cr = std::cos(2 * kPi * cyc), ci = std::sin(2 * kPi * cyc);
        const double dr = std::cos(2 * kPi * fc / fs_), di = std::sin(2 * kPi * fc / fs_);
        const int64_t S = (int64_t)s.symbols.size();
        const int8_t* pc = pilot_[si].data();
        const int8_t* dc = data_[si].data();
        const int8_t* sc = sec_[si].data();
        double chipPos = (double)n0_ * chipStep - s.delayChips;
        for (size_t i = 0; i < n; i++) {
            const double ep = std::floor(chipPos / kB1cLen);
            const double within = chipPos - ep * kB1cLen;
            int chip = (int)within;
            if (chip >= kB1cLen) chip = kB1cLen - 1;
            const int boc = (within - chip) < 0.5 ? 1 : -1;
            const int64_t e = (int64_t)ep;
            const int sym = S > 0 ? s.symbols[(size_t)(((e % S) + S) % S)] : 0;
            const int secChip = sc[((e % kB1cSecLen) + kB1cSecLen) % kB1cSecLen];
            const double dv = 0.5 * (sym ? -1.0 : 1.0) * dc[chip] * boc;
            const double pv = kPilotAmp * secChip * pc[chip] * boc;
            // baseband: data on I, pilot on Q
            const double br = a * dv, bi = a * pv;
            out[i] += cf32((float)(br * cr - bi * ci), (float)(br * ci + bi * cr));
            const double nr = cr * dr - ci * di;
            ci = cr * di + ci * dr; cr = nr;
            chipPos += chipStep;
        }
    }
    n0_ += (int64_t)n;
}

} // namespace dect2
