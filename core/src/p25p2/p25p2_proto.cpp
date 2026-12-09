// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// P25 Phase 2 protocol pieces (see p25p2_proto.h for what is established and what is this program's own layout).
#include "dect2/p25p2/p25p2_proto.h"
#include "dect2/p25/p25_proto.h"
#include <cstdio>
#include <cstring>

namespace dect2 {
namespace p25p2 {

namespace {
// I-ISCH: a (40,9,16) code that is affine in the 7 information bits
constexpr uint64_t kIschBase = 0x184229D461ULL;
constexpr uint64_t kIschGen[7] = {0x343D8597ULL, 0x58CBAA4EULL, 0x9DA3A171ULL, 0x9048D9B72ULL, 0x20807F7FFULL, 0xC00DED18EULL, 0x100F4B1758ULL};
// DUID code words (8,4), indexed by DUID: high nibble the DUID, low nibble the parity
constexpr uint8_t kDuidWords[16] = {0x00, 0x17, 0x2E, 0x39, 0x4B, 0x5C, 0x65, 0x72, 0x8D, 0x9A, 0xA3, 0xB4, 0xC6, 0xD1, 0xE8, 0xFF};
// Voice frame bit order as sent: the row (C0..C3) of each sent bit and the columns each row uses in turn
constexpr uint8_t kRowOfBit[72] = {
    0, 0, 1, 2,  0, 0, 1, 2,  0, 0, 1, 2,  0, 0, 1, 2,
    0, 0, 1, 3,  0, 0, 1, 3,
    0, 1, 1, 3,  0, 1, 1, 3,  0, 1, 1, 3,  0, 1, 1, 3,  0, 1, 1, 3,
    0, 1, 2, 3,  0, 1, 2, 3,  0, 1, 2, 3,  0, 1, 2, 3,  0, 1, 2, 3,  0, 1, 2, 3,  0, 1, 2, 3};
constexpr uint8_t kColsC0[24] = {23, 5, 22, 4, 21, 3, 20, 2, 19, 1, 18, 0, 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6};
constexpr uint8_t kColsC1[23] = {10, 9, 8, 7, 6, 5, 22, 4, 21, 3, 20, 2, 19, 1, 18, 0, 17, 16, 15, 14, 13, 12, 11};
constexpr uint8_t kColsC2[11] = {3, 2, 1, 0, 10, 9, 8, 7, 6, 5, 4};
constexpr uint8_t kColsC3[14] = {13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0};

struct VoiceMap {
    uint8_t row[kVoiceBits], col[kVoiceBits];
    VoiceMap() {
        int used[4] = {0, 0, 0, 0};
        for (int x = 0; x < kVoiceBits; x++) {
            const int r = kRowOfBit[x];
            const int u = used[r]++;
            row[x] = (uint8_t)r;
            col[x] = r == 0 ? kColsC0[u] : r == 1 ? kColsC1[u] : r == 2 ? kColsC2[u] : kColsC3[u];
        }
    }
};
const VoiceMap& voiceMap() { static const VoiceMap m; return m; }

int ones(uint64_t v) { return __builtin_popcountll(v); }
int burstBit(const uint8_t* burst, int p) {          // bit p counted from dibit 20, high bit of a dibit first
    const int d = burst[kIschDibits + (p >> 1)] & 3;
    return (p & 1) ? (d & 1) : (d >> 1);
}
} // namespace

const char* duidName(int d) {
    switch (d) {
        case kDuid4V: return "4V voice";
        case kDuid2V: return "2V voice";
        case kDuidSacch: return "SACCH";
        case kDuidFacch: return "FACCH";
        case kDuidSacchClear: return "SACCH (not scrambled)";
        case kDuidFacchClear: return "FACCH (not scrambled)";
        case kDuidLcch: return "LCCH";
        default: return "unknown";
    }
}

void ischSync(uint8_t dibits[kIschDibits]) {
    for (int i = 0; i < kIschDibits; i++) dibits[i] = (uint8_t)((kSyncWord >> (38 - 2 * i)) & 3);
}

uint64_t ischValue(const uint8_t dibits[kIschDibits]) {
    uint64_t v = 0;
    for (int i = 0; i < kIschDibits; i++) v = (v << 2) | (dibits[i] & 3);
    return v;
}

int syncDistance(const uint8_t dibits[kIschDibits]) { return ones(ischValue(dibits) ^ kSyncWord); }

uint64_t ischWord(int info) {
    info &= 127;
    uint64_t w = kIschBase;
    for (int k = 0; k < 7; k++)
        if ((info >> k) & 1) w ^= kIschGen[k];
    return w;
}

void ischInfo(int info, uint8_t dibits[kIschDibits]) {
    const uint64_t w = ischWord(info);
    for (int i = 0; i < kIschDibits; i++) dibits[i] = (uint8_t)((w >> (38 - 2 * i)) & 3);
}

int ischDecode(uint64_t v, int* errs) {
    int best = 41, bestInfo = 0;
    for (int info = 0; info < 128; info++) {
        const int d = ones(v ^ ischWord(info));
        if (d < best) { best = d; bestInfo = info; }
    }
    if (errs) *errs = best;
    return best <= 7 ? bestInfo : -1;
}

void scrambleSeq(int wacn, int sysId, int nac, uint8_t seq[kScrambleDibits]) {
    constexpr uint64_t kMask = (1ULL << 44) - 1;
    uint64_t s = ((uint64_t)(wacn & 0xFFFFF) << 24) | ((uint64_t)(sysId & 0xFFF) << 12) | (uint64_t)(nac & 0xFFF);
    for (int i = 0; i < 10; i++) seq[i] = 0;
    for (int i = 10; i < kScrambleDibits; i++) {
        int d = 0;
        for (int k = 0; k < 2; k++) {
            d = (d << 1) | (int)((s >> 43) & 1);
            const uint64_t f = ((s >> 33) ^ (s >> 19) ^ (s >> 14) ^ (s >> 8) ^ (s >> 3) ^ (s >> 43)) & 1;
            s = ((s << 1) | f) & kMask;
        }
        seq[i] = (uint8_t)d;
    }
}

int duidWord(int duid) { return kDuidWords[duid & 15]; }

void duidPut(int duid, uint8_t* burst) {
    const int w = duidWord(duid);
    for (int i = 0; i < 4; i++) burst[kDuidPos[i]] = (uint8_t)((w >> (6 - 2 * i)) & 3);
}

int duidGet(const uint8_t* burst, int* raw) {
    int v = 0;
    for (int i = 0; i < 4; i++) v = (v << 2) | (burst[kDuidPos[i]] & 3);
    if (raw) *raw = v;
    for (int d = 0; d < 16; d++)
        if (ones((uint64_t)(v ^ kDuidWords[d])) <= 1) return d;
    return -1;
}

void ambeGet(const uint8_t* burst, int bitOff, char fr[4][24]) {
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 24; c++) fr[r][c] = 0;
    const VoiceMap& m = voiceMap();
    for (int x = 0; x < kVoiceBits; x++) fr[m.row[x]][m.col[x]] = (char)burstBit(burst, bitOff + x);
}

void ambePut(const char fr[4][24], int bitOff, uint8_t* burst) {
    const VoiceMap& m = voiceMap();
    for (int x = 0; x < kVoiceBits; x++) {
        const int p = bitOff + x;
        const int v = fr[m.row[x]][m.col[x]] & 1;
        uint8_t& d = burst[kIschDibits + (p >> 1)];
        d = (p & 1) ? (uint8_t)((d & 2) | v) : (uint8_t)((d & 1) | (v << 1));
    }
}

namespace {
constexpr int kRowLen[4] = {24, 23, 11, 14};
}

void ambeFlatten(const char fr[4][24], uint8_t bits72[kVoiceBits]) {
    int n = 0;
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < kRowLen[r]; c++) bits72[n++] = (uint8_t)(fr[r][c] & 1);
}

void ambeUnflatten(const uint8_t bits72[kVoiceBits], char fr[4][24]) {
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 24; c++) fr[r][c] = 0;
    int n = 0;
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < kRowLen[r]; c++) fr[r][c] = (char)(bits72[n++] & 1);
}

void hexbitsPut(const uint8_t* hex, int n, uint8_t* dibits) {
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 3; j++) dibits[i * 3 + j] = (uint8_t)((hex[i] >> (4 - 2 * j)) & 3);
}

void hexbitsGet(const uint8_t* dibits, int n, uint8_t* hex) {
    for (int i = 0; i < n; i++)
        hex[i] = (uint8_t)(((dibits[i * 3] & 3) << 4) | ((dibits[i * 3 + 1] & 3) << 2) | (dibits[i * 3 + 2] & 3));
}

void essEncode(int algId, int keyId, const uint8_t mi[9], uint8_t essB[16], uint8_t essA[28]) {
    uint8_t bits[96];
    int n = 0;
    for (int i = 7; i >= 0; i--) bits[n++] = (uint8_t)((algId >> i) & 1);
    for (int i = 15; i >= 0; i--) bits[n++] = (uint8_t)((keyId >> i) & 1);
    for (int b = 0; b < 9; b++)
        for (int i = 7; i >= 0; i--) bits[n++] = (uint8_t)((mi[b] >> i) & 1);
    uint8_t sym[63] = {};
    for (int i = 0; i < 16; i++) {
        int v = 0;
        for (int j = 0; j < 6; j++) v = (v << 1) | bits[i * 6 + j];
        sym[i] = (uint8_t)v;
    }
    p25::rsEncode(sym, 44, 16);
    for (int i = 0; i < 16; i++) essB[i] = sym[i];
    for (int i = 0; i < 28; i++) essA[i] = sym[16 + i];
}

bool essDecode(uint8_t essB[16], const uint8_t essA[28], int* algId, int* keyId, uint8_t mi[9], int* fixed) {
    uint8_t sym[63] = {};
    for (int i = 0; i < 16; i++) sym[i] = essB[i] & 63;
    for (int i = 0; i < 28; i++) sym[16 + i] = essA[i] & 63;
    int errs = 0;
    if (!p25::rsDecode(sym, 44, 16, &errs)) return false;
    if (fixed) *fixed = errs;
    for (int i = 0; i < 16; i++) essB[i] = sym[i];
    int alg = (essB[0] << 2) | (essB[1] >> 4);
    if (alg == 0) alg = kAlgClear;
    *algId = alg;
    *keyId = ((essB[1] & 0x0F) << 12) | (essB[2] << 6) | essB[3];
    for (int g = 0; g < 3; g++) {
        const uint8_t* h = essB + 4 + g * 4;
        mi[g * 3] = (uint8_t)((h[0] << 2) | (h[1] >> 4));
        mi[g * 3 + 1] = (uint8_t)(((h[1] & 15) << 4) | (h[2] >> 2));
        mi[g * 3 + 2] = (uint8_t)(((h[2] & 3) << 6) | h[3]);
    }
    return true;
}

void payloadPut(const uint8_t* dibits, int n, uint8_t* burst) {
    int k = 0;
    for (int i = kIschDibits; i < kBurstDibits && k < n; i++) {
        if (i == kDuidPos[0] || i == kDuidPos[1] || i == kDuidPos[2] || i == kDuidPos[3]) continue;
        burst[i] = dibits[k++];
    }
}

void payloadGet(const uint8_t* burst, uint8_t out[kPayloadDibits]) {
    int k = 0;
    for (int i = kIschDibits; i < kBurstDibits; i++) {
        if (i == kDuidPos[0] || i == kDuidPos[1] || i == kDuidPos[2] || i == kDuidPos[3]) continue;
        out[k++] = burst[i];
    }
}

// ---------------------------------------------------------------- MAC PDU codewords
void macEncode(bool facch, const uint8_t* mac, uint8_t* dibits) {
    const int nBytes = facch ? kFacchMacBytes : kSacchMacBytes;
    const int n = facch ? 52 : 46, k = facch ? 30 : 26;
    uint8_t bits[180] = {};
    for (int i = 0; i < nBytes * 8; i++) bits[i] = (uint8_t)((mac[i >> 3] >> (7 - (i & 7))) & 1);
    const uint16_t crc = p25::crcCcitt(bits, nBytes * 8);
    for (int i = 0; i < 16; i++) bits[nBytes * 8 + i] = (uint8_t)((crc >> (15 - i)) & 1);
    uint8_t sym[63] = {};
    for (int i = 0; i < k; i++) {
        int v = 0;
        for (int b = 0; b < 6; b++) v = (v << 1) | bits[i * 6 + b];
        sym[i] = (uint8_t)v;
    }
    p25::rsEncode(sym, n, k);
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 3; j++) dibits[i * 3 + j] = (uint8_t)((sym[i] >> (4 - 2 * j)) & 3);
}

bool macDecode(bool facch, const uint8_t* dibits, uint8_t* mac, int* corrected) {
    const int nBytes = facch ? kFacchMacBytes : kSacchMacBytes;
    const int n = facch ? 52 : 46, k = facch ? 30 : 26;
    uint8_t sym[63] = {};
    for (int i = 0; i < n; i++) sym[i] = (uint8_t)(((dibits[i * 3] & 3) << 4) | ((dibits[i * 3 + 1] & 3) << 2) | (dibits[i * 3 + 2] & 3));
    int errs = 0;
    if (!p25::rsDecode(sym, n, k, &errs)) return false;
    if (corrected) *corrected = errs;
    uint8_t bits[180];
    for (int i = 0; i < k; i++)
        for (int b = 0; b < 6; b++) bits[i * 6 + b] = (uint8_t)((sym[i] >> (5 - b)) & 1);
    uint16_t crc = 0;
    for (int i = 0; i < 16; i++) crc = (uint16_t)((crc << 1) | bits[nBytes * 8 + i]);
    if (crc != p25::crcCcitt(bits, nBytes * 8)) return false;
    for (int i = 0; i < nBytes; i++) {
        int v = 0;
        for (int b = 0; b < 8; b++) v = (v << 1) | bits[i * 8 + b];
        mac[i] = (uint8_t)v;
    }
    return true;
}


// ---------------------------------------------------------------- MAC PDU codewords as on the air
namespace {
struct Gf64 {
    uint8_t ex[126], lg[64];
    Gf64() {
        int x = 1;
        for (int i = 0; i < 63; i++) { ex[i] = ex[i + 63] = (uint8_t)x; lg[x] = (uint8_t)i; x <<= 1; if (x & 64) x ^= 0x43; }
        lg[0] = 0;
    }
    uint8_t mul(int a, int b) const { return a && b ? ex[lg[a] + lg[b]] : 0; }
    uint8_t inv(int a) const { return ex[63 - lg[a]]; }
};
const Gf64& gf() { static const Gf64 g; return g; }
constexpr int kRoots = 28;
} // namespace

bool rs63Decode(uint8_t sym[63], const int* erasures, int ne, int* errs) {
    const Gf64& G = gf();
    uint8_t r[63];
    for (int i = 0; i < 63; i++) r[i] = sym[i] & 63;
    for (int e = 0; e < ne; e++) r[erasures[e]] = 0;
    uint8_t S[kRoots];   // S[j] = r(alpha^(j+1))
    bool any = false;
    for (int j = 0; j < kRoots; j++) {
        uint8_t acc = 0;
        const uint8_t a = G.ex[j + 1];
        for (int i = 0; i < 63; i++) acc = (uint8_t)(G.mul(acc, a) ^ r[i]);
        S[j] = acc;
        any = any || acc;
    }
    if (errs) *errs = 0;
    if (!any) { memcpy(sym, r, 63); return true; }
    if (ne > kRoots) return false;
    // error + erasure locator (Berlekamp-Massey started from the erasure locator)
    uint8_t lam[kRoots + 2] = {1}, b[kRoots + 2] = {1};
    for (int e = 0; e < ne; e++) {
        const uint8_t X = G.ex[62 - erasures[e]];
        for (int i = kRoots; i >= 1; i--) lam[i] ^= G.mul(lam[i - 1], X);
    }
    memcpy(b, lam, sizeof b);
    int el = ne;
    for (int rr = ne + 1; rr <= kRoots; rr++) {
        uint8_t d = 0;
        for (int i = 0; i < rr; i++) d ^= G.mul(lam[i], S[rr - i - 1]);
        if (!d) { memmove(b + 1, b, kRoots); b[0] = 0; continue; }
        uint8_t t[kRoots + 2];
        t[0] = lam[0];
        for (int i = 0; i < kRoots + 1; i++) t[i + 1] = (uint8_t)(lam[i + 1] ^ G.mul(d, b[i]));
        if (2 * el <= rr + ne - 1) {
            el = rr + ne - el;
            const uint8_t di = G.inv(d);
            for (int i = 0; i <= kRoots; i++) b[i] = G.mul(lam[i], di);
        } else { memmove(b + 1, b, kRoots); b[0] = 0; }
        memcpy(lam, t, sizeof lam);
    }
    int deg = 0;
    for (int i = 0; i <= kRoots; i++) if (lam[i]) deg = i;
    if (deg != el || deg > kRoots) return false;
    // evaluator omega = S * lambda mod x^kRoots
    uint8_t om[kRoots] = {};
    for (int i = 0; i < kRoots; i++)
        for (int j = 0; j <= i && j <= deg; j++) om[i] ^= G.mul(lam[j], S[i - j]);
    int found = 0, corrected = 0;
    for (int pos = 0; pos < 63; pos++) {
        const int xi = (63 - (62 - pos)) % 63;   // log of X^-1 for X = alpha^(62 - pos)
        uint8_t v = 0, xp = 1;
        for (int i = 0; i <= deg; i++) { v ^= G.mul(lam[i], xp); xp = G.mul(xp, G.ex[xi]); }
        if (v) continue;
        found++;
        uint8_t num = 0, den = 0, p1 = 1;
        for (int i = 0; i < kRoots; i++) { num ^= G.mul(om[i], p1); p1 = G.mul(p1, G.ex[xi]); }
        uint8_t p2 = 1;
        for (int i = 1; i <= deg; i += 2) { den ^= G.mul(lam[i], p2); p2 = G.mul(p2, G.mul(G.ex[xi], G.ex[xi])); }
        if (!den) return false;
        r[pos] ^= G.mul(num, G.inv(den));
        bool era = false;
        for (int e = 0; e < ne; e++) era = era || erasures[e] == pos;
        if (!era) corrected++;
    }
    if (found != deg) return false;
    for (int j = 0; j < kRoots; j++) {   // the result must be a codeword
        uint8_t acc = 0;
        const uint8_t a = G.ex[j + 1];
        for (int i = 0; i < 63; i++) acc = (uint8_t)(G.mul(acc, a) ^ r[i]);
        if (acc) return false;
    }
    memcpy(sym, r, 63);
    if (errs) *errs = corrected;
    return true;
}

uint16_t crc12(const uint8_t* bits, int n) {
    static const uint8_t poly[13] = {1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1};
    uint8_t buf[256] = {};
    if (n < 0 || n + 12 > (int)sizeof buf) return 0;
    for (int i = 0; i < n; i++) buf[i] = bits[i] & 1;
    for (int i = 0; i < n; i++)
        if (buf[i]) for (int j = 0; j < 13; j++) buf[i + j] ^= poly[j];
    uint16_t crc = 0;
    for (int i = 0; i < 12; i++) crc = (uint16_t)((crc << 1) | buf[n + i]);
    return (uint16_t)(crc ^ 0xFFF);
}

namespace {
// payload index of the k-th codeword dibit
int airIndex(bool facch, int k) { return facch && k >= 67 ? k + 21 : k; }
}

void macEncodeAir(bool facch, const uint8_t* mac, uint8_t payload[kPayloadDibits]) {
    const int nBytes = facch ? kFacchAirBytes : kSacchAirBytes;
    const int first = facch ? 9 : 5, nData = facch ? 26 : 30, nSent = facch ? 45 : 52;
    uint8_t bits[180] = {};
    for (int i = 0; i < nBytes * 8; i++) bits[i] = (uint8_t)((mac[i >> 3] >> (7 - (i & 7))) & 1);
    const uint16_t crc = crc12(bits, nBytes * 8);
    for (int i = 0; i < 12; i++) bits[nBytes * 8 + i] = (uint8_t)((crc >> (11 - i)) & 1);
    uint8_t sym[63] = {};
    for (int i = 0; i < nData; i++) {
        int v = 0;
        for (int b = 0; b < 6; b++) v = (v << 1) | bits[i * 6 + b];
        sym[first + i] = (uint8_t)v;
    }
    p25::rsEncode(sym, 63, 35);
    memset(payload, 0, kPayloadDibits);
    for (int i = 0; i < nSent; i++)
        for (int j = 0; j < 3; j++) payload[airIndex(facch, i * 3 + j)] = (uint8_t)((sym[first + i] >> (4 - 2 * j)) & 3);
}

bool macDecodeAir(bool facch, const uint8_t payload[kPayloadDibits], uint8_t* mac, int* corrected) {
    const int nBytes = facch ? kFacchAirBytes : kSacchAirBytes;
    const int first = facch ? 9 : 5, nData = facch ? 26 : 30, nSent = facch ? 45 : 52;
    uint8_t rx[63] = {};
    for (int i = 0; i < nSent; i++)
        rx[first + i] = (uint8_t)(((payload[airIndex(facch, i * 3)] & 3) << 4) | ((payload[airIndex(facch, i * 3 + 1)] & 3) << 2) | (payload[airIndex(facch, i * 3 + 2)] & 3));
    // erasures: the punctured parity at the end; first the shortened front symbols are taken as the zeros they are, then (if that fails) as erased too
    for (int attempt = 0; attempt < 2; attempt++) {
        int era[20], ne = 0;
        for (int p = first + nSent; p < 63; p++) era[ne++] = p;
        if (attempt) for (int p = 0; p < first; p++) era[ne++] = p;
        uint8_t sym[63];
        memcpy(sym, rx, 63);
        int errs = 0;
        if (!rs63Decode(sym, era, ne, &errs)) continue;
        uint8_t bits[180];
        for (int i = 0; i < nData; i++)
            for (int b = 0; b < 6; b++) bits[i * 6 + b] = (uint8_t)((sym[first + i] >> (5 - b)) & 1);
        uint16_t crc = 0;
        for (int i = 0; i < 12; i++) crc = (uint16_t)((crc << 1) | bits[nBytes * 8 + i]);
        if (crc != crc12(bits, nBytes * 8)) continue;
        for (int i = 0; i < nBytes; i++) {
            int v = 0;
            for (int b = 0; b < 8; b++) v = (v << 1) | bits[i * 8 + b];
            mac[i] = (uint8_t)v;
        }
        if (corrected) *corrected = errs;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------- MAC PDU
const char* macOpName(int op) {
    switch (op) {
    case kMacSignal: return "MAC_SIGNAL";
    case kMacPtt: return "MAC_PTT";
    case kMacEndPtt: return "MAC_END_PTT";
    case kMacIdle: return "MAC_IDLE";
    case kMacActive: return "MAC_ACTIVE";
    case kMacHangtime: return "MAC_HANGTIME";
    default: return "MAC reserved";
    }
}

const char* macMsgName(int op) {
    switch (op) {
    case kMsgNull: return "Null";
    case kMsgGrpVUser: return "GRP_V_CH_USR";
    case kMsgUuVUser: return "UU_V_CH_USR";
    case kMsgGrpVGrant: return "GRP_V_CH_GRANT";
    case kMsgGrpVGrantUpd: return "GRP_V_CH_GRANT_UPDT";
    case kMsgUuVGrant: return "UU_V_CH_GRANT";
    case kMsgIdenUpVu: return "IDEN_UP_VU";
    case kMsgRfssSts: return "RFSS_STS_BCST";
    case kMsgNetSts: return "NET_STS_BCST";
    case kMsgAdjSts: return "ADJ_STS_BCST";
    case kMsgIdenUp: return "IDEN_UP";
    default: return "unknown";
    }
}

// Lengths (bytes, opcode byte included) of the MAC messages by opcode byte: the two top bits say the family (0 TDMA's own, 1 the abbreviated form of a
// TSBK, 2 manufacturer, 3 the extended / explicit forms). Collected from OP25's message length table (the lengths are facts of the layout).
int macMsgLen(int op) {
    static const struct { uint8_t op, len; } kLen[] = {{0x01, 7}, {0x02, 8}, {0x03, 7}, {0x05, 16}, {0x21, 14}, {0x22, 15}, {0x25, 15}, {0x30, 5}, {0x31, 7}, {0x40, 9}, {0x41, 7}, {0x42, 9}, {0x44, 9}, {0x45, 8}, {0x46, 9}, {0x48, 10}, {0x49, 10}, {0x4A, 9}, {0x4C, 10}, {0x54, 9}, {0x55, 7}, {0x58, 10}, {0x5A, 7}, {0x5C, 10}, {0x5D, 8}, {0x5E, 14}, {0x5F, 7}, {0x60, 9}, {0x61, 9}, {0x64, 9}, {0x67, 9}, {0x68, 10}, {0x6A, 7}, {0x6B, 10}, {0x6C, 10}, {0x6D, 7}, {0x6F, 9}, {0x70, 9}, {0x71, 29}, {0x72, 9}, {0x73, 9}, {0x74, 9}, {0x75, 9}, {0x76, 10}, {0x77, 13}, {0x78, 9}, {0x79, 9}, {0x7A, 9}, {0x7B, 11}, {0x7C, 9}, {0x7D, 9}, {0x80, 8}, {0x83, 7}, {0x84, 11}, {0xA0, 16}, {0xA3, 11}, {0xA4, 13}, {0xA5, 11}, {0xA6, 11}, {0xA7, 11}, {0xA8, 10}, {0xC0, 11}, {0xC3, 8}, {0xC4, 15}, {0xC5, 12}, {0xC6, 15}, {0xC7, 32}, {0xC8, 12}, {0xC9, 12}, {0xCB, 27}, {0xCC, 14}, {0xCD, 29}, {0xCE, 29}, {0xCF, 32}, {0xD6, 9}, {0xD8, 14}, {0xD9, 29}, {0xDA, 11}, {0xDB, 27}, {0xDC, 14}, {0xDE, 40}, {0xDF, 11}, {0xE0, 28}, {0xE3, 14}, {0xE4, 17}, {0xE5, 14}, {0xE8, 16}, {0xE9, 8}, {0xEA, 11}, {0xEC, 13}, {0xED, 19}, {0xF2, 16}, {0xF3, 14}, {0xF6, 12}, {0xF8, 22}, {0xFA, 11}, {0xFB, 13}, {0xFC, 11}, {0xFE, 15}};
    for (const auto& e : kLen) if (e.op == (op & 0xFF)) return e.len;
    return 0;
}

int macMsgLenAt(const uint8_t* m, int avail) {
    if (avail <= 0) return 0;
    const int op = m[0];
    if (op == 0x00) return avail;
    if (avail < 2) return macMsgLen(op);
    if (op == 0x08) return m[1] & 0x3F;
    if (op == 0x11) return (((m[1] & 3) + 1) * 2) + 2;
    if (op == 0x12) return (((m[1] & 3) + 1) * 3) + 2;
    if ((op >> 6) == 2 && avail > 2 && (m[2] & 0x3F)) return m[2] & 0x3F;
    return macMsgLen(op);
}

std::string macRawText(int op, const uint8_t* payload, int n) {
    const char* name = op == 0x08 ? "null avoid zero bias" : "variable length";
    char b[96];
    snprintf(b, sizeof b, "MAC 0x%02X %s, %d bytes, payload 0x", op, name, n);
    std::string s = b;
    for (int i = 0; i < n; i++) { snprintf(b, sizeof b, "%02X", payload[i]); s += b; }
    return s + " (layout not decoded)";
}

namespace {
std::vector<uint8_t> pad(std::vector<uint8_t> v, int n) { v.resize((size_t)n, 0); return v; }
std::vector<uint8_t> argMsg(int op, uint64_t a) {
    std::vector<uint8_t> m(9);
    m[0] = (uint8_t)op;
    for (int i = 0; i < 8; i++) m[1 + i] = (uint8_t)(a >> (56 - 8 * i));
    return m;
}
} // namespace

std::vector<uint8_t> macPtt(int n, int src, int group, int algId, int keyId, const uint8_t* mi) {
    std::vector<uint8_t> v((size_t)kPttLen, 0);
    v[0] = macHeaderByte(kMacPtt, 0);
    v[kPttAlgOff] = (uint8_t)algId;
    put16(&v[kPttKeyOff], (uint32_t)keyId);
    if (mi) for (int i = 0; i < 9; i++) v[(size_t)(kPttMiOff + i)] = mi[i];
    put24(&v[kPttSrcOff], (uint32_t)src);
    put16(&v[kPttGrpOff], (uint32_t)group);
    return pad(v, n);
}

std::vector<uint8_t> macEndPtt(int n, int src, int group, int colorCode) {
    std::vector<uint8_t> v((size_t)kEndLen, 0);
    v[0] = macHeaderByte(kMacEndPtt, 0);
    put16(&v[kEndColorOff], (uint32_t)(colorCode & 0xFFF));
    put24(&v[kEndSrcOff], (uint32_t)src);
    put16(&v[kEndGrpOff], (uint32_t)group);
    return pad(v, n);
}

std::vector<uint8_t> macActive(int n, int svcOpts, int group, int src) {
    std::vector<uint8_t> v(8, 0);
    v[0] = macHeaderByte(kMacActive, 0);
    v[1] = kMsgGrpVUser; v[2] = (uint8_t)svcOpts;
    put16(&v[3], (uint32_t)group); put24(&v[5], (uint32_t)src);
    return pad(v, n);
}

std::vector<uint8_t> macActiveUu(int n, int svcOpts, int target, int src) {
    std::vector<uint8_t> v(9, 0);
    v[0] = macHeaderByte(kMacActive, 0);
    v[1] = kMsgUuVUser; v[2] = (uint8_t)svcOpts;
    put24(&v[3], (uint32_t)target); put24(&v[6], (uint32_t)src);
    return pad(v, n);
}

std::vector<uint8_t> macSignal(int n, const std::vector<std::vector<uint8_t>>& msgs) {
    std::vector<uint8_t> v{macHeaderByte(kMacSignal, 0)};
    for (const auto& m : msgs) v.insert(v.end(), m.begin(), m.end());
    return pad(v, n);
}

std::vector<uint8_t> macIdle(int n) { return pad({macHeaderByte(kMacIdle, 0)}, n); }

std::vector<uint8_t> msgGrpVGrant(int svc, int channel, int group, int src) {
    return argMsg(kMsgGrpVGrant, ((uint64_t)(svc & 0xFF) << 56) | ((uint64_t)(channel & 0xFFFF) << 40) | ((uint64_t)(group & 0xFFFF) << 24) | ((uint64_t)src & 0xFFFFFF));
}
std::vector<uint8_t> msgGrpVGrantUpd(int ch1, int g1, int ch2, int g2) {
    return argMsg(kMsgGrpVGrantUpd, ((uint64_t)(ch1 & 0xFFFF) << 48) | ((uint64_t)(g1 & 0xFFFF) << 32) | ((uint64_t)(ch2 & 0xFFFF) << 16) | (uint64_t)(g2 & 0xFFFF));
}
std::vector<uint8_t> msgUuVGrant(int channel, int target, int src) {
    return argMsg(kMsgUuVGrant, ((uint64_t)(channel & 0xFFFF) << 48) | ((uint64_t)(target & 0xFFFFFF) << 24) | ((uint64_t)src & 0xFFFFFF));
}
std::vector<uint8_t> msgRfssSts(int lra, int sysId, int rfss, int site, int channel, int ssc) {
    return argMsg(kMsgRfssSts, ((uint64_t)(lra & 0xFF) << 56) | ((uint64_t)(sysId & 0xFFF) << 40) | ((uint64_t)(rfss & 0xFF) << 32) | ((uint64_t)(site & 0xFF) << 24) |
                                   ((uint64_t)(channel & 0xFFFF) << 8) | (uint64_t)(ssc & 0xFF));
}
std::vector<uint8_t> msgNetSts(int lra, int wacn, int sysId, int channel, int ssc) {
    return argMsg(kMsgNetSts, ((uint64_t)(lra & 0xFF) << 56) | ((uint64_t)(wacn & 0xFFFFF) << 36) | ((uint64_t)(sysId & 0xFFF) << 24) | ((uint64_t)(channel & 0xFFFF) << 8) | (uint64_t)(ssc & 0xFF));
}
std::vector<uint8_t> msgAdjSts(int lra, int sysId, int rfss, int site, int channel, int ssc) {
    return argMsg(kMsgAdjSts, ((uint64_t)(lra & 0xFF) << 56) | ((uint64_t)(sysId & 0xFFF) << 40) | ((uint64_t)(rfss & 0xFF) << 32) | ((uint64_t)(site & 0xFF) << 24) |
                                   ((uint64_t)(channel & 0xFFFF) << 8) | (uint64_t)(ssc & 0xFF));
}
std::vector<uint8_t> msgIdenUp(int id, int bw125, int txOffset250k, int spacing125, uint32_t base5Hz) {
    return argMsg(kMsgIdenUp, ((uint64_t)(id & 15) << 60) | ((uint64_t)(bw125 & 0x1FF) << 51) | ((uint64_t)(txOffset250k & 0x1FF) << 42) | ((uint64_t)(spacing125 & 0x3FF) << 32) | base5Hz);
}

} // namespace p25p2
} // namespace dect2
