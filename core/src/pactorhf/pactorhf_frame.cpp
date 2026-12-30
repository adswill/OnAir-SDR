// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PACTOR-II data frames: channel coding and compression (see pactorhf_frame.h for the sources and the assumptions).
#include "dect2/pactorhf/pactorhf_frame.h"
#include "dect2/common/bits.h"
#include "dect2/dsp/simd.h"
#include <mutex>
#include <algorithm>
#include <cstring>
#include <map>
#include <utility>

namespace dect2 { namespace pactorhf {

namespace {

const P2Level kLevels[4] = {
    {1, 2, 1, 16, 1, "1"},
    {2, 4, 2, 8, 1, "1"},
    {3, 8, 3, 4, 4, "1011"},
    {4, 16, 4, 2, 14, "10100110101011"},
};
const int kBytesStd[4] = {5, 14, 32, 59};
const int kBytesData[4] = {36, 76, 156, 276};

inline int clampSl(int sl) { return sl < 1 ? 1 : sl > 4 ? 4 : sl; }   // not std::max(1, std::min(4, sl)): that chains references to temporaries

constexpr unsigned kG1 = 0x1EB;   // 111101011
constexpr unsigned kG2 = 0x171;   // 101110001

unsigned rev9(unsigned v) { unsigned r = 0; for (int i = 0; i < 9; i++) if (v & (1u << i)) r |= 1u << (8 - i); return r; }

void masks(const FrameHyp& h, unsigned& m1, unsigned& m2) {
    // register: bit 0 = newest input bit. A polynomial written newest-bit-first has its leftmost digit on the newest bit
    m1 = h.polyRev ? kG1 : rev9(kG1);
    m2 = h.polyRev ? kG2 : rev9(kG2);
}

std::vector<uint8_t> toBits(const std::vector<uint8_t>& b, bool msb) {
    std::vector<uint8_t> o;
    for (uint8_t v : b) for (int i = 0; i < 8; i++) o.push_back((uint8_t)((msb ? v >> (7 - i) : v >> i) & 1));
    return o;
}

// the interleaver permutation of the SCS description: OUTPUT[i] = INPUT[perm[i]]
std::vector<int> permutation(int n, int depth) {
    std::vector<int> p((size_t)n);
    int P = 0, S = 1;
    for (int i = 0; i < n; i++) {
        p[(size_t)i] = P;
        P += depth;
        if (P >= n) P = S++;
    }
    return p;
}

int grayInv(int g) { int v = 0; for (; g; g >>= 1) v ^= g; return v; }

// total coded bits on the air for the level and cycle, and the number of information bits (data + status + CRC + flush)
int infoBits(int sl, bool dm) { return (p2DataBytes(sl, dm) + 3) * 8 + 8; }

bool kept(const P2Level& L, int idx) { return L.punct[idx % L.punctLen] == '1'; }

int airBits(int sl, bool dm) { return p2Pulses(dm) * 2 * p2Level(sl).bps; }

// where coded bit number k (after interleaving, 0 .. N-1) goes: tone and pulse and bit within the symbol
inline void place(int k, int bps, int pulses, bool toneMajor, int& tone, int& pulse, int& j) {
    if (toneMajor) {
        const int half = pulses * bps;
        tone = k / half; const int r = k % half; pulse = r / bps; j = r % bps;
    } else {
        j = k % bps; const int q = k / bps; tone = q & 1; pulse = q >> 1;
    }
}

} // namespace

const P2Level& p2Level(int sl) { return kLevels[clampSl(sl) - 1]; }
int p2DataBytes(int sl, bool dm) { return (dm ? kBytesData : kBytesStd)[clampSl(sl) - 1]; }

const char* dataTypeName(int t) {
    static const char* n[] = {"ASCII", "Huffman", "Huffman (case swapped)", "reserved", "PMC German", "PMC German (case swapped)", "PMC English", "PMC English (case swapped)"};
    return n[t & 7];
}

uint16_t p2Crc(const uint8_t* p, size_t n, bool msbFirst) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        c ^= msbFirst ? (uint16_t)((uint16_t)p[i] << 8) : (uint16_t)p[i];
        for (int k = 0; k < 8; k++) {
            if (msbFirst) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x1021) : (uint16_t)(c << 1);
            else c = (c & 1) ? (uint16_t)((c >> 1) ^ 0x8408) : (uint16_t)(c >> 1);
        }
    }
    return (uint16_t)~c;
}

// ------------------------------------------------------------------------------------------------ compression

namespace {
constexpr size_t kTab = 254;   // entries per table
constexpr int kIdle = 0x1E;

size_t tableBase(int type, int prev) {
    // plain Huffman table 0; after a character with a Markov table, that table (German 1 .. 16 / English 17 .. 32)
    const bool pmc = type >= kPmcDe;
    if (!pmc || prev < 0 || prev > 127) return 0;
    unsigned off = kRefTab[prev];
    if (!off) return 0;
    if (type == kPmcEn || type == kPmcEnSwap) off += 8128;
    return off / 2;
}

int swapCase(int c) { return (c >= 'a' && c <= 'z') ? c - 32 : (c >= 'A' && c <= 'Z') ? c + 32 : c; }

std::string rle(const std::string& in) {
    std::string o;
    for (size_t i = 0; i < in.size(); i++) {
        if ((uint8_t)in[i] == 0x1D && i + 2 < in.size()) {
            const uint8_t code = (uint8_t)in[i + 1], cnt = (uint8_t)in[i + 2];
            const int n = (cnt >= 0x60 && cnt <= 0x7F) ? cnt - 0x60 : cnt;
            if (n >= 1 && n <= 0x60) { o.append((size_t)n, (char)code); i += 2; continue; }
        }
        o.push_back(in[i]);
    }
    return o;
}
} // namespace

std::string p2Decompress(const std::vector<uint8_t>& field, int type) {
    std::string out;
    type &= 7;
    if (type == kAscii || type == kReserved) {
        for (uint8_t b : field) if (b != kIdle) out.push_back((char)b);
        return rle(out);
    }
    const bool swap = type == kHuffmanSwap || type == kPmcDeSwap || type == kPmcEnSwap;
    size_t base = 0;
    unsigned offset = 0;
    for (uint8_t cur : field) {
        for (int j = 0; j < 8; j++) {
            if (cur & 1) offset += 2;
            const size_t idx = base + (offset >> 1);
            if (idx >= 8382) return rle(out);
            offset = kHufTab[idx];
            cur >>= 1;
            if (offset > 767) {
                const int ch = (int)(offset & 0xFF);
                base = tableBase(type, ch);
                if (ch != kIdle) out.push_back((char)(swap ? swapCase(ch) : ch));
                offset = 0;
            }
        }
    }
    return rle(out);
}

namespace {
// code bits of every character in the table starting at `base` (entries): depth-first walk of the decoding tree
struct Codes { std::map<int, std::vector<uint8_t>> c; };
void walk(size_t base, unsigned node, std::vector<uint8_t>& path, Codes& out, int depth) {
    if (depth > 40) return;
    for (int b = 0; b < 2; b++) {
        const size_t idx = base + ((node + (unsigned)b * 2) >> 1);
        if (idx >= 8382) continue;
        const unsigned v = kHufTab[idx];
        path.push_back((uint8_t)b);
        if (v > 767) { if (!out.c.count((int)(v & 0xFF))) out.c[(int)(v & 0xFF)] = path; }
        else walk(base, v, path, out, depth + 1);
        path.pop_back();
    }
}
const Codes& codesFor(size_t base) {
    static std::mutex mu;
    static std::map<size_t, Codes> cache;   // (an entry stays where it is)
    std::lock_guard<std::mutex> lk(mu);
    auto it = cache.find(base);
    if (it != cache.end()) return it->second;
    Codes c; std::vector<uint8_t> path;
    walk(base, 0, path, c, 0);
    return cache[base] = std::move(c);
}
} // namespace

std::vector<uint8_t> p2Compress(const std::string& text, int type, size_t len, size_t* used) {
    type &= 7;
    std::vector<uint8_t> out(len, (uint8_t)kIdle);
    size_t n = 0;
    if (type == kAscii || type == kReserved) {
        for (; n < text.size() && n < len; n++) out[n] = (uint8_t)text[n];
        if (used) *used = n;
        return out;
    }
    const bool swap = type == kHuffmanSwap || type == kPmcDeSwap || type == kPmcEnSwap;
    std::vector<uint8_t> bits;
    size_t base = 0;
    for (; n < text.size(); n++) {
        int ch = (uint8_t)text[n] & 0x7F;
        if (swap) ch = swapCase(ch);
        const auto& cs = codesFor(base);
        auto it = cs.c.find(ch);
        if (it == cs.c.end()) continue;
        if (bits.size() + it->second.size() > len * 8) break;
        bits.insert(bits.end(), it->second.begin(), it->second.end());
        base = tableBase(type, ch);
    }
    // pad with IDLE codes (of the table in force, the decoder is back at the plain Huffman table after each)
    while (bits.size() < len * 8) {
        const auto& cs = codesFor(base);
        auto it = cs.c.find(kIdle);
        if (it == cs.c.end()) break;
        bits.insert(bits.end(), it->second.begin(), it->second.end());
        base = 0;
    }
    std::fill(out.begin(), out.end(), 0);
    for (size_t i = 0; i < len * 8; i++) {
        const uint8_t b = i < bits.size() ? bits[i] : 0;
        if (b) out[i / 8] |= (uint8_t)(1u << (i % 8));
    }
    if (used) *used = n;
    return out;
}

// ------------------------------------------------------------------------------------------------ channel coding

void p2Encode(const std::vector<uint8_t>& field, uint8_t status, int sl, bool dm, const FrameHyp& h, std::vector<uint8_t> tone[2]) {
    const P2Level& L = p2Level(sl);
    std::vector<uint8_t> body = field;
    body.resize((size_t)p2DataBytes(sl, dm), (uint8_t)kIdle);
    body.push_back(status);
    const uint16_t c = p2Crc(body.data(), body.size(), h.crcMsb);
    body.push_back((uint8_t)(c & 0xFF)); body.push_back((uint8_t)(c >> 8));
    std::vector<uint8_t> info = toBits(body, h.msbFirst);
    info.resize(info.size() + 8, 0);   // flush
    unsigned m1, m2; masks(h, m1, m2);
    unsigned reg = 0;
    std::vector<uint8_t> coded;
    int idx = 0;
    for (uint8_t b : info) {
        reg = ((reg << 1) | b) & 0x1FF;
        const uint8_t o[2] = {(uint8_t)bits::parity32(reg & m1), (uint8_t)bits::parity32(reg & m2)};
        for (int k = 0; k < 2; k++, idx++) if (kept(L, idx)) coded.push_back(o[k]);
    }
    const int N = airBits(sl, dm);
    coded.resize((size_t)N, 0);
    const std::vector<int> perm = permutation(N, L.depth);
    std::vector<uint8_t> z((size_t)N);
    for (int i = 0; i < N; i++) z[(size_t)i] = coded[(size_t)perm[(size_t)i]];
    const int pulses = p2Pulses(dm);
    tone[0].assign((size_t)pulses, 0); tone[1].assign((size_t)pulses, 0);
    std::vector<int> val[2] = {std::vector<int>((size_t)pulses, 0), std::vector<int>((size_t)pulses, 0)};
    for (int k = 0; k < N; k++) {
        int t, p, j; place(k, L.bps, pulses, h.toneMajor, t, p, j);
        val[t][(size_t)p] |= z[(size_t)k] << (L.bps - 1 - j);
    }
    for (int t = 0; t < 2; t++) for (int p = 0; p < pulses; p++) {
        const int v = val[t][(size_t)p];
        tone[t][(size_t)p] = (uint8_t)(h.gray ? grayInv(v) : v);
    }
}

namespace {
constexpr int kStates = 256;
constexpr int kFar = 16000;   // a state no path has reached yet (the first 8 steps); the longest packet has 4480 coded bits

// the disagreements of a step's two code bits with the received ones (0, 1 or 2 = erased), index 3 * first + second, for the register values
// 2 i, 2 i + 1, 256 + 2 i and 256 + 2 i + 1
struct Branches {
    int16_t m[9][4][kStates / 2];
    Branches(unsigned m1, unsigned m2) {
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) for (int i = 0; i < kStates / 2; i++) for (int q = 0; q < 4; q++) {
            const unsigned reg = (unsigned)(2 * i + (q & 1) + (q & 2 ? 256 : 0));
            m[3 * a + b][q][i] = (int16_t)((a != 2 && bits::parity32(reg & m1) != a) + (b != 2 && bits::parity32(reg & m2) != b));
        }
    }
};

DECT2_SIMD_BODY int viterbiForwardBody(const uint8_t* r, size_t steps, const Branches& br, uint8_t* dec, int abortPer16) {
    constexpr int H = kStates / 2;
    int16_t metric[2][kStates];
    std::fill(metric[0], metric[0] + kStates, (int16_t)kFar);
    metric[0][0] = 0;
    for (size_t t = 0; t < steps; t++) {
        const int16_t* pm = metric[t & 1];
        int16_t* npm = metric[(t + 1) & 1];
        const auto& m = br.m[3 * r[2 * t] + r[2 * t + 1]];
        int16_t ne[H], no[H], de[H], dn[H];
        // states 2 i and 2 i + 1 are reached from i and from i + 128; the lower one wins a tie
        for (int i = 0; i < H; i++) {
            const int16_t x = (int16_t)(pm[i] + m[0][i]), y = (int16_t)(pm[i + H] + m[2][i]);
            de[i] = y < x; ne[i] = y < x ? y : x;
        }
        for (int i = 0; i < H; i++) {
            const int16_t x = (int16_t)(pm[i] + m[1][i]), y = (int16_t)(pm[i + H] + m[3][i]);
            dn[i] = y < x; no[i] = y < x ? y : x;
        }
        for (int i = 0; i < H; i++) { npm[2 * i] = ne[i]; npm[2 * i + 1] = no[i]; }
        uint8_t* d = dec + t * H;
        for (int i = 0; i < H; i++) d[i] = (uint8_t)(de[i] | (dn[i] << 1));
        if (abortPer16 > 0 && (t & 7) == 7) {
            int16_t best = npm[0];
            for (int i = 1; i < kStates; i++) best = npm[i] < best ? npm[i] : best;
            if (best * 16 > abortPer16 * (int)(t + 1) + 16 * 6) return -1;
        }
    }
    return metric[steps & 1][0];
}
DECT2_AVX2_DISPATCH(int, viterbiForward, (const uint8_t* r, size_t steps, const Branches& br, uint8_t* dec, int abortPer16), (r, steps, br, dec, abortPer16))

// hard-decision Viterbi for the K = 9 rate 1/2 code. r[2*i], r[2*i+1]: received bits of step i, 2 = erased.
// Returns the path metric (corrected errors) or -1 when the best path was abandoned.
int viterbi(const std::vector<uint8_t>& r, size_t steps, const FrameHyp& h, std::vector<uint8_t>& out, int abortPer16) {
    // registers are 9 bits: the state is the previous 8 inputs (bit 0 newest), the new register = (state << 1) | in
    static const Branches branches[2] = {Branches(rev9(kG1), rev9(kG2)), Branches(kG1, kG2)};   // as masks()
    thread_local std::vector<uint8_t> dec;   // per state the bit its best predecessor shifted out, two states a byte
    dec.resize(steps * (kStates / 2));
    const int fin = viterbiForward(r.data(), steps, branches[h.polyRev], dec.data(), abortPer16);
    if (fin < 0) return -1;
    // the stream ends with 8 flush zeros: state 0
    int s = 0;
    out.assign(steps, 0);
    for (size_t t = steps; t-- > 0;) {
        out[t] = (uint8_t)(s & 1);   // input bit that led into state s is bit 0
        const int top = (dec[t * (kStates / 2) + (size_t)(s >> 1)] >> (s & 1)) & 1;
        s = (s >> 1) | (top << 7);
    }
    return fin;
}

// where each coded bit of a packet is on the air: the tone, the pulse and the bit of its label; pulse -1: punctured
struct AirBit { int16_t pulse; uint8_t tone, shift; };

const std::vector<AirBit>& airLayout(int sl, bool dm, bool toneMajor) {
    static const std::vector<std::vector<AirBit>> all = [] {
        std::vector<std::vector<AirBit>> v;
        for (int sl = 1; sl <= 4; sl++) for (int dm = 0; dm < 2; dm++) for (int tm = 0; tm < 2; tm++) {
            const P2Level& L = p2Level(sl);
            const int N = airBits(sl, dm != 0), ib = infoBits(sl, dm != 0);
            const std::vector<int> perm = permutation(N, L.depth);
            std::vector<AirBit> sent((size_t)N);
            for (int k = 0; k < N; k++) {
                int t, p, j; place(k, L.bps, p2Pulses(dm != 0), tm != 0, t, p, j);
                sent[(size_t)perm[(size_t)k]] = {(int16_t)p, (uint8_t)t, (uint8_t)(L.bps - 1 - j)};
            }
            std::vector<AirBit> r((size_t)ib * 2, AirBit{-1, 0, 0});
            size_t src = 0;
            for (int i = 0; i < ib * 2; i++) if (kept(L, i)) { if (src < sent.size()) r[(size_t)i] = sent[src]; src++; }
            v.push_back(std::move(r));
        }
        return v;
    }();
    return all[(size_t)((clampSl(sl) - 1) * 4 + (dm ? 2 : 0) + (toneMajor ? 1 : 0))];
}

// the received coded bits (deinterleaved, punctured places = 2) when the phase-step index of tone t is turned by rot[t]
std::vector<uint8_t> receivedBits(const uint8_t* t0, const uint8_t* t1, int sl, bool dm, const FrameHyp& h, const int rot[2]) {
    const int order = p2Level(sl).order;
    const uint8_t* tn[2] = {t0, t1};
    uint8_t label[2][16];
    for (int t = 0; t < 2; t++) for (int v = 0; v < 16; v++) { const int q = (v + rot[t]) & (order - 1); label[t][v] = (uint8_t)(h.gray ? q ^ (q >> 1) : q); }
    const std::vector<AirBit>& at = airLayout(sl, dm, h.toneMajor);
    std::vector<uint8_t> r(at.size());
    for (size_t i = 0; i < at.size(); i++) {
        const AirBit b = at[i];
        r[i] = b.pulse < 0 ? 2 : (uint8_t)((label[b.tone][tn[b.tone][b.pulse] & 15] >> b.shift) & 1);
    }
    return r;
}

// failed parity checks c1 * g2 + c2 * g1 of an unpunctured stream (zero state before it and after the flush bits): zero without channel errors
int syndromeWeight(const std::vector<uint8_t>& r, unsigned m1, unsigned m2) {
    const size_t steps = r.size() / 2;
    unsigned a = 0, b = 0;
    int w = 0;
    for (size_t t = 0; t < steps + 8; t++) {
        a = ((a << 1) | (t < steps ? r[2 * t] : 0u)) & 0x1FF;
        b = ((b << 1) | (t < steps ? r[2 * t + 1] : 0u)) & 0x1FF;
        w += bits::parity32(a & m2) ^ bits::parity32(b & m1);
    }
    return w;
}

bool decodeBits(const std::vector<uint8_t>& r, int sl, bool dm, const FrameHyp& h, P2Packet& out) {
    const int ib = infoBits(sl, dm);
    std::vector<uint8_t> bits;
    const int errs = viterbi(r, (size_t)ib, h, bits, 5);   // abort when more than about 31 % of the coded bits disagree
    if (errs < 0) return false;
    std::vector<uint8_t> bytes((size_t)ib / 8 - 1);   // the last byte of the information bits is the flush
    for (size_t i = 0; i < bytes.size() * 8; i++) if (bits[i]) bytes[i / 8] |= (uint8_t)(h.msbFirst ? 0x80 >> (i % 8) : 1u << (i % 8));
    const size_t nb = bytes.size();
    const uint16_t rx = (uint16_t)(bytes[nb - 2] | (bytes[nb - 1] << 8));
    if (rx != p2Crc(bytes.data(), nb - 2) && rx != p2Crc(bytes.data(), nb - 2, true)) return false;
    out.ok = true; out.sl = sl; out.dataMode = dm; out.errors = errs;
    out.status = bytes[nb - 3];
    out.seq = out.status & 3; out.type = (out.status >> 2) & 7;
    out.longCycleWanted = out.status & 0x20; out.changeover = out.status & 0x40; out.qrt = out.status & 0x80;
    out.data.assign(bytes.begin(), bytes.begin() + (long)nb - 3);
    out.text = p2Decompress(out.data, out.type);
    return true;
}
} // namespace

bool p2Decode(const uint8_t* t0, const uint8_t* t1, int sl, bool dm, const FrameHyp& h, P2Packet& out) {
    const int none[2] = {0, 0};
    return decodeBits(receivedBits(t0, t1, sl, dm, h, none), sl, dm, h, out);
}

namespace {
// p2Decode for tone streams whose phase-step indices are off by an unknown constant on each tone (SCS sends steps of 45 / 225 degrees, and the
// carrier estimate of the receiver is only good to a multiple of one step). The parity checks rank the rotations, so that the Viterbi decoder
// runs once for a start that holds no packet. A turn of both tones by a half circle differs in the checks only at the two ends of the packet,
// hence the next best ones are decoded too when the checks look like a packet. Punctured levels (3, 4) are decoded unturned.
bool decodeTurned(const uint8_t* t0, const uint8_t* t1, int sl, bool dm, const FrameHyp& h, P2Packet& out) {
    const P2Level& L = p2Level(sl);
    if (L.punctLen != 1) return p2Decode(t0, t1, sl, dm, h, out);
    unsigned m1, m2; masks(h, m1, m2);
    std::vector<std::pair<int, int>> rank;   // (failed checks, rot0 * order + rot1)
    for (int k = 0; k < L.order * L.order; k++) {
        const int rot[2] = {k / L.order, k % L.order};
        rank.push_back({syndromeWeight(receivedBits(t0, t1, sl, dm, h, rot), m1, m2), k});
    }
    std::sort(rank.begin(), rank.end());
    const int checks = infoBits(sl, dm) + 8;
    const size_t tries = rank[0].first * 100 < checks * 40 ? 3 : 1;
    for (size_t i = 0; i < tries; i++) {
        const int rot[2] = {rank[i].second / L.order, rank[i].second % L.order};
        if (decodeBits(receivedBits(t0, t1, sl, dm, h, rot), sl, dm, h, out)) return true;
    }
    return false;
}
} // namespace

std::vector<P2Packet> p2Scan(const std::vector<uint8_t>& t0, const std::vector<uint8_t>& t1, const FrameHyp& h, int levels) {
    std::vector<P2Packet> res;
    const size_t n = std::min(t0.size(), t1.size());
    for (int dm = 0; dm < 2; dm++) {
        const int cyc = p2Cycle(dm), pl = p2Pulses(dm);
        if (n < (size_t)pl) continue;
        // find the start: a packet inside the first cycles that is followed one cycle later by another packet of the same level. A CRC of 16 bits
        // alone lets a wrong start, level or assumption through now and then at poor SNR (many starts are tried); two in a row do not.
        bool locked = false;
        int lockOff = 0, lockSl = 0;
        auto tryAt = [&](size_t s, int sl, int sw, P2Packet& p) {
            return decodeTurned(sw ? &t1[s] : &t0[s], sw ? &t0[s] : &t1[s], sl, dm != 0, h, p);
        };
        for (int o = 0; o < cyc && !locked; o++) {
            for (int sl = 1; sl <= 4 && !locked; sl++) {
                if (!(levels & (1 << (sl - 1)))) continue;
                for (int k = 0; k < 3 && !locked; k++) {
                    const size_t s = (size_t)o + (size_t)k * (size_t)cyc;
                    if (s + (size_t)cyc + (size_t)pl > n) break;
                    for (int sw = 0; sw < 2 && !locked; sw++) {
                        P2Packet p, q;
                        if (tryAt(s, sl, sw, p) && tryAt(s + (size_t)cyc, sl, 1 - sw, q)) { locked = true; lockOff = o; lockSl = sl; }
                    }
                }
            }
        }
        if (!locked) continue;
        for (size_t s = (size_t)lockOff; s + (size_t)pl <= n; s += (size_t)cyc) {
            for (int q = 0; q < 4; q++) {   // the speed level may change from cycle to cycle: the locked one first, then the others
                const int sl = ((lockSl - 1 + q) % 4) + 1;
                if (!(levels & (1 << (sl - 1)))) continue;
                bool got = false;
                for (int sw = 0; sw < 2 && !got; sw++) {
                    P2Packet p;
                    if (tryAt(s, sl, sw, p)) { p.swapped = sw; p.startPulse = (int)s; res.push_back(std::move(p)); got = true; }
                }
                if (got) break;
            }
        }
    }
    std::sort(res.begin(), res.end(), [](const P2Packet& a, const P2Packet& b) { return a.startPulse < b.startPulse; });
    return res;
}

}} // namespace dect2::pactorhf
