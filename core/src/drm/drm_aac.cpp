// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM AAC (clause 5.4.1): the ER AAC frame of DRM (960 transform, side information first, Huffman codeword reordering, virtual codebooks) is read here and
// written again as an ordinary AAC-LC raw data block, which libavcodec then decodes. SBR and PS are not decoded: libavcodec has no SBR for 960 frames, so the
// core signal is what plays.
//
// Layout of a mono frame (found by comparing real streams with the CRC of the audio super frame, which covers the first two parts):
//   side information: ics_info (reserved bit, window_sequence 2, window_shape 1, max_sfb 6, or 4 and scale_factor_grouping 7 for short windows),
//     tns_data_present, pulse_data_present, global_gain 8, section data (5 bit codebooks), scale factor data,
//     length_of_reordered_spectral_data 14, length_of_longest_codeword 6
//   TNS data (when present), then the spectral data of that length in the order of the codeword reordering.
// Codeword reordering: the sorted list of codewords (codebook priority, then spectral position) is cut into segments of the widths of their longest possible
// code words; the first code word of the list sits at the start of its segment (a priority code word), the others fill the segments from the end and from the
// start alternately, set by set, and continue in the next segment when one does not fit.
#include "dect2/drm/drm_aac.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/drm/drm_usac_ext.h"
#include "drm_aac_internal.h"
#include "dect2/common/diag.h"
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/channel_layout.h>
#include <libavutil/error.h>
#include <libavutil/frame.h>
#include <libavutil/mem.h>
}
#include "drm_sbrhf.h"
#include <algorithm>
#include <cstring>
#include <mutex>

namespace dect2 { namespace drm {

using namespace aac;

namespace aac {

const CbInfo& cbInfo(int cb) {
    static const CbInfo t[12] = {
        {0, false, 0, 0, nullptr, nullptr},
        {4, true, 1, 81, kSpecCode1, kSpecBits1}, {4, true, 1, 81, kSpecCode2, kSpecBits2}, {4, false, 2, 81, kSpecCode3, kSpecBits3}, {4, false, 2, 81, kSpecCode4, kSpecBits4},
        {2, true, 4, 81, kSpecCode5, kSpecBits5}, {2, true, 4, 81, kSpecCode6, kSpecBits6}, {2, false, 7, 64, kSpecCode7, kSpecBits7}, {2, false, 7, 64, kSpecCode8, kSpecBits8},
        {2, false, 12, 169, kSpecCode9, kSpecBits9}, {2, false, 12, 169, kSpecCode10, kSpecBits10}, {2, false, 16, 289, kSpecCode11, kSpecBits11},
    };
    return t[cb < 0 || cb > 11 ? 0 : cb];
}

void cbValues(int cb, int idx, int* v) {
    const CbInfo& c = cbInfo(cb);
    const int base = c.isSigned ? 2 * c.lav + 1 : c.lav + 1;
    for (int i = c.dim - 1; i >= 0; i--) { v[i] = idx % base; idx /= base; if (c.isSigned) v[i] -= c.lav; }
}
int cbIndex(int cb, const int* v) {
    const CbInfo& c = cbInfo(cb);
    const int base = c.isSigned ? 2 * c.lav + 1 : c.lav + 1;
    int idx = 0;
    for (int i = 0; i < c.dim; i++) idx = idx * base + (c.isSigned ? v[i] + c.lav : v[i]);
    return idx;
}

void PrefixTable::build(const uint32_t* code, const uint8_t* bits, int n) {
    nodes_.assign(1, Node());
    for (int s = 0; s < n; s++) {
        int cur = 0;
        for (int b = bits[s] - 1; b >= 0; b--) {
            const int bit = (code[s] >> b) & 1;
            if (nodes_[(size_t)cur].child[bit] < 0) { nodes_[(size_t)cur].child[bit] = (int)nodes_.size(); nodes_.push_back(Node()); }
            cur = nodes_[(size_t)cur].child[bit];
        }
        nodes_[(size_t)cur].sym = s;
    }
}
void PrefixTable::build16(const uint16_t* code, const uint8_t* bits, int n) {
    std::vector<uint32_t> c(code, code + n);
    build(c.data(), bits, n);
}
int PrefixTable::find(const uint8_t* b, int n, int* used) const {
    int cur = 0;
    for (int i = 0; i < n; i++) {
        cur = nodes_[(size_t)cur].child[b[i] & 1];
        if (cur < 0) return -2;
        if (nodes_[(size_t)cur].sym >= 0) { *used = i + 1; return nodes_[(size_t)cur].sym; }
    }
    return -1;
}
const PrefixTable& scaleTable() {
    static const PrefixTable t = [] { PrefixTable p; p.build(kScaleCode, kScaleBits, 121); return p; }();
    return t;
}
const PrefixTable& specTable(int cb) {
    static const std::vector<PrefixTable> t = [] {
        std::vector<PrefixTable> v(12);
        for (int c = 1; c <= 11; c++) v[(size_t)c].build16(cbInfo(c).code, cbInfo(c).bits, cbInfo(c).size);
        return v;
    }();
    return t[(size_t)std::max(1, std::min(11, cb))];
}
// longest code word (with its sign bits and escape sequence) of each codebook, with the virtual codebooks 16 to 31 of the VCB11 tool: index = codebook
const int kMaxCwLen[32] = {0, 11, 9, 20, 16, 13, 11, 14, 12, 17, 14, 49, 0, 0, 0, 0, 14, 17, 21, 21, 25, 25, 29, 29, 29, 29, 33, 33, 33, 37, 37, 41};

namespace {
bool goodCbHcr(int thisCb, int secCb) {
    if (!((secCb > 0 && secCb <= 11) || (secCb >= 16 && secCb <= 31))) return false;
    if (thisCb < 11) return secCb == thisCb || secCb == thisCb + 1;
    return secCb == thisCb;
}
} // namespace

// The sorted code word list of the codeword reordering (ISO/IEC 14496-3, HCR): by codebook priority, then by band, then by position.
void hcrSortedList(int numGroups, const int* groupLen, int maxSfb, const int (*sfbCb)[64], const uint16_t* swb, int frameLines, std::vector<HcrCw>& cws) {
    static const int kPre[22] = {11, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, 20, 19, 18, 17, 16, 9, 7, 5, 3, 1};
    cws.clear();
    int spOff[8] = {};
    for (int g = 1; g < numGroups; g++) spOff[g] = spOff[g - 1] + frameLines * groupLen[g - 1];
    for (int pi = 0; pi < 22; pi++) {
        const int thisCb = kPre[pi];
        for (int sfb = 0; sfb < maxSfb; sfb++) {
            const int width0 = swb[sfb + 1] - swb[sfb];
            for (int w = 0; 4 * w < width0; w++) {
                for (int g = 0; g < numGroups; g++) {
                    const int cb = sfbCb[g][sfb];
                    if (!goodCbHcr(thisCb, cb)) continue;
                    const int inc = cb < 5 ? 4 : 2;
                    const int perStep = 4 * groupLen[g] / inc;
                    const int sfbSize = groupLen[g] * width0;
                    for (int k = 0; k < perStep; k++) {
                        if (k + w * perStep >= sfbSize) break;
                        cws.push_back({cb, spOff[g] + groupLen[g] * swb[sfb] + inc * (k + w * perStep)});
                    }
                }
            }
        }
    }
}

const uint16_t* swbLong(int rateHz, int& numSfb) {
    if (rateHz == 12000) { numSfb = 42; return kSwbOffset96016; }
    if (rateHz == 48000) { numSfb = 49; return kSwbOffset96048; }
    numSfb = 46; return kSwbOffset96024;
}
const uint16_t* swbShort(int rateHz, int& numSfb) {
    numSfb = 14;
    if (rateHz == 48000) return kSwbOffset12048;
    numSfb = 15;
    return rateHz == 12000 ? kSwbOffset12016 : kSwbOffset12024;
}

} // namespace aac

namespace {

struct BitIn {
    const uint8_t* p; size_t n; size_t pos = 0; bool bad = false;
    BitIn(const uint8_t* d, size_t bits) : p(d), n(bits) {}
    uint32_t get(int k) {
        uint32_t v = 0;
        for (int i = 0; i < k; i++) {
            if (pos >= n) { bad = true; v <<= 1; continue; }
            v = (v << 1) | ((p[pos >> 3] >> (7 - (pos & 7))) & 1u);
            pos++;
        }
        return v;
    }
    size_t left() const { return n > pos ? n - pos : 0; }
};

struct BitOut {
    std::vector<uint8_t> b; size_t n = 0;
    void put(uint32_t v, int bits) {
        for (int i = bits - 1; i >= 0; i--) {
            if ((n & 7) == 0) b.push_back(0);
            if ((v >> i) & 1u) b.back() |= (uint8_t)(0x80 >> (n & 7));
            n++;
        }
    }
    void bitsFrom(const uint8_t* src, size_t from, size_t to) { for (size_t i = from; i < to; i++) put((src[i >> 3] >> (7 - (i & 7))) & 1u, 1); }
};

struct Sect { int cb = 0, start = 0, end = 0; };

struct Ics {
    int ws = 0, shape = 0, maxSfb = 0, grouping = 0, gg = 0;
    bool tns = false, pulse = false;
    int numGroups = 1, groupLen[8] = {1, 0, 0, 0, 0, 0, 0, 0};
    std::vector<Sect> sect[8];
    std::vector<int> sfSym;           // symbols of the scale factor code in the order of coding
    int L = 0, Lc = 0;
    size_t tnsBegin = 0, tnsEnd = 0;  // bit positions in the frame
    size_t dataBegin = 0;
    bool shortWin() const { return ws == 2; }
    int q[1024] = {};
};

enum Result { kOk = 0, kDamaged, kUnsupported };

// the TNS data of one channel: only its length is needed, the bits are copied
bool skipTns(BitIn& in, bool shortWin) {
    const int nWin = shortWin ? 8 : 1;
    for (int w = 0; w < nWin; w++) {
        const int nFilt = (int)in.get(shortWin ? 1 : 2);
        if (!nFilt) continue;
        const int res = (int)in.get(1);
        for (int f = 0; f < nFilt; f++) {
            in.get(shortWin ? 4 : 6);
            const int order = (int)in.get(shortWin ? 3 : 5);
            if (order) {
                in.get(1);
                const int comp = (int)in.get(1);
                const int cb = res + 3 - comp;
                for (int i = 0; i < order; i++) in.get(cb);
            }
        }
        if (in.bad) return false;
    }
    return !in.bad;
}

// ics_info (everything up to the grouping), shared by both channels of a stereo frame
Result parseIcsInfo(BitIn& in, int rateHz, Ics& s) {
    if (in.get(1) != 0) return kDamaged;                      // ics_reserved_bit
    s.ws = (int)in.get(2);
    s.shape = (int)in.get(1);
    int nLong = 0, nShort = 0;
    swbLong(rateHz, nLong);
    swbShort(rateHz, nShort);
    if (s.shortWin()) {
        s.maxSfb = (int)in.get(4);
        s.grouping = (int)in.get(7);
        s.numGroups = 1; s.groupLen[0] = 1;
        for (int i = 0; i < 7; i++) {
            if ((s.grouping >> (6 - i)) & 1) s.groupLen[s.numGroups - 1]++;
            else s.groupLen[s.numGroups++] = 1;
        }
        if (s.maxSfb > nShort) return kDamaged;
    } else {
        s.maxSfb = (int)in.get(6);
        s.numGroups = 1; s.groupLen[0] = 1;
        if (s.maxSfb > nLong) return kDamaged;
    }
    return in.bad ? kDamaged : kOk;
}

// one channel: tns_present, pulse, global_gain, sections, scale factors, L and Lc. Intensity codebooks (14, 15) belong to the second channel only; 12 and 13
// (reserved, noise substitution) do not occur in DRM.
Result parseChannel(BitIn& in, const uint8_t* d, Ics& s, bool second) {
    s.tns = in.get(1) != 0;
    s.pulse = in.get(1) != 0;
    s.gg = (int)in.get(8);
    const int secBits = s.shortWin() ? 3 : 5, secEsc = (1 << secBits) - 1;
    for (int g = 0; g < s.numGroups; g++) {
        int k = 0;
        while (k < s.maxSfb) {
            Sect sc;
            sc.cb = (int)in.get(5);
            int len = 0, inc;
            // virtual codebooks (VCB11): codebook 11 and 16 to 31 cover one band and no section length is sent
            if (sc.cb == 11 || sc.cb >= 16) len = 1;
            else do { inc = (int)in.get(secBits); len += inc; } while (inc == secEsc && !in.bad);
            sc.start = k; sc.end = k + len;
            if (in.bad || len == 0 || sc.end > s.maxSfb) return kDamaged;
            if (sc.cb == 12 || sc.cb == 13 || ((sc.cb == 14 || sc.cb == 15) && !second)) return kDamaged;
            s.sect[g].push_back(sc);
            k = sc.end;
        }
    }
    // scale factors: one symbol for every band whose codebook is not 0
    for (int g = 0; g < s.numGroups; g++)
        for (const Sect& sc : s.sect[g]) {
            if (sc.cb == 0) continue;
            for (int b = sc.start; b < sc.end; b++) {
                // the codes are at most 19 bits long
                uint8_t tmp[19];
                const size_t avail = std::min<size_t>(19, in.left());
                for (size_t i = 0; i < avail; i++) tmp[i] = (uint8_t)((d[(in.pos + i) >> 3] >> (7 - ((in.pos + i) & 7))) & 1);
                int used = 0;
                const int sym = scaleTable().find(tmp, (int)avail, &used);
                if (sym < 0) return kDamaged;
                in.pos += (size_t)used;
                s.sfSym.push_back(sym);
            }
        }
    s.L = (int)in.get(14);
    s.Lc = (int)in.get(6);
    return in.bad ? kDamaged : kOk;
}

bool hasSpectrum(const Ics& s) {
    for (int g = 0; g < s.numGroups; g++) for (const Sect& sc : s.sect[g]) if (sc.cb && !(sc.cb >= 12 && sc.cb <= 15)) return true;
    return false;
}

Result checkLengths(const Ics& s, size_t bits) {
    if (s.L < 0 || s.dataBegin + (size_t)s.L > bits) return kDamaged;
    if (s.L == 0) { if (hasSpectrum(s)) return kDamaged; }
    else if (s.Lc <= 0) return kDamaged;
    return kOk;
}

// One frame: mono (ics_info, channel) or stereo (ics_info, ms data, channel 1, channel 2, TNS data of both, spectral data of both)
struct Frame {
    int nch = 1;
    Ics ch[2];
    int msMask = 0;
    std::vector<uint8_t> ms;          // ms_used bits (msMask 1)
    size_t crcEnd = 0;                // the CRC covers the bits before this position
};

Result parseFrame(const uint8_t* d, size_t bits, int rateHz, bool stereo, Frame& f) {
    BitIn in(d, bits);
    f.nch = stereo ? 2 : 1;
    Ics& a = f.ch[0];
    Result r = parseIcsInfo(in, rateHz, a);
    if (r != kOk) return r;
    if (stereo) {
        f.msMask = (int)in.get(2);
        if (f.msMask == 3) return kDamaged;
        if (f.msMask == 1) for (int g = 0; g < a.numGroups; g++) for (int b = 0; b < a.maxSfb; b++) f.ms.push_back((uint8_t)in.get(1));
        if (in.bad) return kDamaged;
    }
    r = parseChannel(in, d, a, false);
    if (r != kOk) return r;
    Ics& c2 = f.ch[1];
    if (stereo) {
        c2.ws = a.ws; c2.shape = a.shape; c2.maxSfb = a.maxSfb; c2.grouping = a.grouping; c2.numGroups = a.numGroups;
        for (int g = 0; g < 8; g++) c2.groupLen[g] = a.groupLen[g];
        r = parseChannel(in, d, c2, true);
        if (r != kOk) return r;
    }
    for (int c = 0; c < f.nch; c++) {
        Ics& s = f.ch[c];
        s.tnsBegin = in.pos;
        if (s.tns && !skipTns(in, s.shortWin())) return kDamaged;
        s.tnsEnd = in.pos;
    }
    f.crcEnd = f.ch[f.nch - 1].tnsEnd;
    a.dataBegin = f.crcEnd;
    if (stereo) c2.dataBegin = a.dataBegin + (size_t)std::max(0, a.L);
    for (int c = 0; c < f.nch; c++) if (f.ch[c].pulse) return kUnsupported;
    for (int c = 0; c < f.nch; c++) { r = checkLengths(f.ch[c], bits); if (r != kOk) return r; }
    return kOk;
}

// one coded unit (a pair or a quad with its sign bits and escape sequences) from a bit sequence: values and the number of bits used; -1 not enough bits, -2 invalid
int decodeUnit(int cb, const uint8_t* b, int n, int* v, int* used) {
    const int c = cb >= 16 ? 11 : cb;
    const CbInfo& ci = cbInfo(c);
    int pos = 0;
    const int sym = specTable(c).find(b, std::min(n, 19), &pos);
    if (sym == -1) return -1;
    if (sym < 0) return -2;
    cbValues(c, sym, v);
    if (!ci.isSigned) {
        for (int i = 0; i < ci.dim; i++) {
            if (!v[i]) continue;
            if (pos >= n) return -1;
            if (b[pos++]) v[i] = -v[i];
        }
    }
    if (c == 11) {
        for (int i = 0; i < 2; i++) {
            if (std::abs(v[i]) != 16) continue;
            int nb = 4;
            for (;;) {
                if (pos >= n) return -1;
                if (!b[pos++]) break;
                if (++nb > 12) return -2;
            }
            if (pos + nb > n) return -1;
            int w = 0;
            for (int k = 0; k < nb; k++) w = (w << 1) | b[pos++];
            const int val = (1 << nb) + w;
            v[i] = v[i] < 0 ? -val : val;
        }
    }
    *used = pos;
    return 0;
}

using Cw = HcrCw;

// Codeword reordering. bits: the L bits of the data region (one per byte). Fills s.q. Returns false when the data do not decode (damaged frame).
bool hcrDecode(Ics& s, int rateHz, const uint8_t* bits) {
    int nLong = 0, nShort = 0;
    const uint16_t* swb = s.shortWin() ? swbShort(rateHz, nShort) : swbLong(rateHz, nLong);
    const int nshort = s.shortWin() ? 120 : kFrame;
    // sorted list of code words
    std::vector<Cw> cws;
    int sfbCb[8][64] = {};
    for (int g = 0; g < s.numGroups; g++)
        for (const Sect& sc : s.sect[g]) for (int b = sc.start; b < sc.end; b++) sfbCb[g][b] = sc.cb;
    hcrSortedList(s.numGroups, s.groupLen, s.maxSfb, sfbCb, swb, nshort, cws);
    if (cws.empty()) return true;
    // segments: each starts with a priority code word
    std::vector<std::vector<uint8_t>> seg;
    int bitsRead = 0;
    size_t i = 0;
    for (; i < cws.size(); i++) {
        const int w = std::min(kMaxCwLen[cws[i].cb], s.Lc);
        if (bitsRead + w > s.L) break;
        std::vector<uint8_t> sb(bits + bitsRead, bits + bitsRead + w);
        bitsRead += w;
        int v[4], used = 0;
        if (decodeUnit(cws[i].cb, sb.data(), w, v, &used) != 0) return false;
        for (int k = 0; k < cbInfo(cws[i].cb >= 16 ? 11 : cws[i].cb).dim; k++) s.q[cws[i].sp + k] = v[k];
        std::vector<uint8_t> rest(sb.begin() + used, sb.end());
        std::reverse(rest.begin(), rest.end());
        seg.push_back(std::move(rest));
    }
    if (seg.empty()) return false;
    if (bitsRead < s.L) {                                   // the bits left over belong to the last segment, behind its end
        std::vector<uint8_t> tail(bits + bitsRead, bits + s.L);
        std::reverse(tail.begin(), tail.end());
        tail.insert(tail.end(), seg.back().begin(), seg.back().end());
        seg.back() = std::move(tail);
    }
    const int nSeg = (int)seg.size();
    const size_t nRest = cws.size() - i;
    std::vector<std::vector<uint8_t>> stored(nRest);
    std::vector<uint8_t> done(nRest, 0);
    std::vector<uint8_t> comb;
    const int nSets = (int)(cws.size() / (size_t)nSeg);
    for (int set = 1; set <= nSets; set++) {
        for (int trial = 0; trial < nSeg; trial++) {
            for (int base = 0; base < nSeg; base++) {
                const int sIdx = (trial + base) % nSeg;
                const size_t ci = (size_t)base + (size_t)(set - 1) * (size_t)nSeg;
                if (ci >= nRest) break;
                if (done[ci] || seg[(size_t)sIdx].empty()) continue;
                comb = stored[ci];
                comb.insert(comb.end(), seg[(size_t)sIdx].begin(), seg[(size_t)sIdx].end());
                const Cw& cw = cws[i + ci];
                int v[4], used = 0;
                const int r = decodeUnit(cw.cb, comb.data(), (int)comb.size(), v, &used);
                if (r == 0) {
                    for (int k = 0; k < cbInfo(cw.cb >= 16 ? 11 : cw.cb).dim; k++) s.q[cw.sp + k] = v[k];
                    done[ci] = 1;
                    seg[(size_t)sIdx].assign(comb.begin() + used, comb.end());
                    stored[ci].clear();
                } else if (r == -1) {
                    stored[ci] = comb;
                    seg[(size_t)sIdx].clear();
                } else {
                    return false;
                }
            }
        }
        for (auto& sg : seg) std::reverse(sg.begin(), sg.end());
    }
    for (uint8_t d : done) if (!d) return false;
    return true;
}

// ---------------------------------------------------------------- the ordinary AAC-LC raw data block

void putScale(BitOut& o, int sym) { o.put(kScaleCode[sym], kScaleBits[sym]); }

void putUnit(BitOut& o, int cb, const int* v) {
    const CbInfo& ci = cbInfo(cb);
    int t[4];
    for (int i = 0; i < ci.dim; i++) t[i] = ci.isSigned ? v[i] : std::abs(v[i]);
    int escMark[2] = {0, 0};
    if (cb == 11) for (int i = 0; i < 2; i++) if (t[i] > 15) { escMark[i] = t[i]; t[i] = 16; }
    const int idx = cbIndex(cb, t);
    o.put(ci.code[idx], ci.bits[idx]);
    if (!ci.isSigned) for (int i = 0; i < ci.dim; i++) if (v[i]) o.put(v[i] < 0 ? 1 : 0, 1);
    if (cb == 11) {
        for (int i = 0; i < 2; i++) {
            if (!escMark[i]) continue;
            int nb = 4;
            while ((escMark[i] >> (nb + 1)) != 0) nb++;       // value = 2^nb + word, word < 2^nb
            for (int k = 4; k < nb; k++) o.put(1, 1);
            o.put(0, 1);
            o.put((uint32_t)(escMark[i] - (1 << nb)), nb);
        }
    }
}

void putIcsInfo(BitOut& o, const Ics& s) {
    o.put(0, 1); o.put((uint32_t)s.ws, 2); o.put((uint32_t)s.shape, 1);
    if (s.shortWin()) { o.put((uint32_t)s.maxSfb, 4); o.put((uint32_t)s.grouping, 7); }
    else { o.put((uint32_t)s.maxSfb, 6); o.put(0, 1); }     // predictor_data_present
}

// section data to the end of the channel (everything behind global_gain and, for a single channel, ics_info)
void putChannelBody(BitOut& o, const Ics& s, const uint8_t* frame, int rateHz) {
    const int secBits = s.shortWin() ? 3 : 5, secEsc = (1 << secBits) - 1;
    for (int g = 0; g < s.numGroups; g++)
        for (const Sect& sc : s.sect[g]) {
            o.put((uint32_t)(sc.cb >= 16 ? 11 : sc.cb), 4);
            int len = sc.end - sc.start;
            while (len >= secEsc) { o.put((uint32_t)secEsc, secBits); len -= secEsc; }
            o.put((uint32_t)len, secBits);
        }
    for (int sym : s.sfSym) putScale(o, sym);
    o.put(0, 1);                                            // pulse_data_present
    o.put(s.tns ? 1 : 0, 1);
    if (s.tns) o.bitsFrom(frame, s.tnsBegin, s.tnsEnd);
    o.put(0, 1);                                            // gain_control_data_present
    // spectral data in the order of the standard: the tuples of every section in increasing position (the groups of short windows one after the other)
    int nL = 0, nS = 0;
    const uint16_t* swb = s.shortWin() ? swbShort(rateHz, nS) : swbLong(rateHz, nL);
    const int nshort = s.shortWin() ? 120 : kFrame;
    int spBase = 0;
    for (int g = 0; g < s.numGroups; g++) {
        for (const Sect& sc : s.sect[g]) {
            if (sc.cb == 0 || (sc.cb >= 12 && sc.cb <= 15)) continue;   // no spectral data (zero or intensity bands)
            const int cb = sc.cb >= 16 ? 11 : sc.cb;
            const int dim = cbInfo(cb).dim;
            if (dim <= 0) continue;
            for (int sp = spBase + s.groupLen[g] * swb[sc.start]; sp < spBase + s.groupLen[g] * swb[sc.end]; sp += dim) putUnit(o, cb, s.q + sp);
        }
        spBase += nshort * s.groupLen[g];
    }
}

std::vector<uint8_t> writeRaw(const Frame& f, const uint8_t* frame, int rateHz) {
    BitOut o;
    if (f.nch == 1) {
        const Ics& s = f.ch[0];
        o.put(0, 3);                                        // ID_SCE
        o.put(0, 4);                                        // element_instance_tag
        o.put((uint32_t)s.gg, 8);
        putIcsInfo(o, s);
        putChannelBody(o, s, frame, rateHz);
    } else {
        o.put(1, 3);                                        // ID_CPE
        o.put(0, 4);                                        // element_instance_tag
        o.put(1, 1);                                        // common_window
        putIcsInfo(o, f.ch[0]);
        o.put((uint32_t)f.msMask, 2);
        for (uint8_t m : f.ms) o.put(m, 1);
        for (int c = 0; c < 2; c++) {
            o.put((uint32_t)f.ch[c].gg, 8);
            putChannelBody(o, f.ch[c], frame, rateHz);
        }
    }
    o.put(7, 3);                                            // ID_END
    return o.b;
}

} // namespace

namespace aac {
// A DRM AAC frame (mono or stereo) to an ordinary AAC-LC raw data block. status: 0 ok, 1 damaged, 2 uses a tool that is not decoded (pulse data).
std::vector<uint8_t> frameToRaw(const uint8_t* data, int len, uint8_t crc, int rateHz, bool stereo, int& status) {
    status = 1;
    if (len < 4) return {};
    auto f = std::make_unique<Frame>();
    const Result r = parseFrame(data, (size_t)len * 8, rateHz, stereo, *f);
    if (r == kDamaged) { DIAG_DEBUG_EVERY(118817, 5, "The side information of a DRM AAC frame is damaged, so the frame is replaced by a faded gap."); return {}; }
    // the CRC of the super frame covers the side information and the TNS data
    {
        std::vector<uint8_t> b(f->crcEnd);
        for (size_t i = 0; i < f->crcEnd; i++) b[i] = (uint8_t)((data[i >> 3] >> (7 - (i & 7))) & 1);
        if (crc8(b.data(), b.size()) != crc) { DIAG_DEBUG_EVERY(949144, 5, "A DRM AAC frame failed the CRC-8 of the audio super frame over its side information, so the frame is replaced by a faded gap."); return {}; }
    }
    if (r == kUnsupported) { DIAG_DEBUG_EVERY(788338, 5, "A DRM AAC frame uses a coding tool OnAir SDR does not decode, so the frame is replaced by silence."); status = 2; return {}; }
    std::vector<uint8_t> bits;
    for (int c = 0; c < f->nch; c++) {
        Ics& s = f->ch[c];
        bits.resize((size_t)s.L);
        for (int i = 0; i < s.L; i++) { const size_t p = s.dataBegin + (size_t)i; bits[(size_t)i] = (uint8_t)((data[p >> 3] >> (7 - (p & 7))) & 1); }
        if (!hcrDecode(s, rateHz, bits.data())) { DIAG_DEBUG_EVERY(570149, 5, "The Huffman codeword reordering of a DRM AAC frame could not be decoded, so the frame is replaced by a faded gap."); return {}; }
    }
    status = 0;
    return writeRaw(*f, data, rateHz);
}
} // namespace aac

// ---------------------------------------------------------------- the decoder

struct AacCoreDecoder::Impl {
    bool sbrOn = false, psOn = false, hdrOk = false;
    sbr::Header hdr; sbr::Tables tab; sbr::Data sdata; sbr::Chain chain[2];
    int rate = 0;
    bool stereo = false;
    AVCodecContext* ctx = nullptr;
    AVFrame* frame = nullptr;
    AVPacket* pkt = nullptr;
    uint64_t unsupported = 0, damaged = 0, decoded = 0;
    std::string lastError;
    std::vector<uint8_t> bits;
    std::vector<float> last;          // the last good frame, for the fade out when the next one is lost
    bool prevOk = false;
    bool fades = true;
    // No libavcodec AAC decoder in the build (Android): the platform decoder registered for xHE-AAC (drm_usac_ext.h, MediaCodec) decodes the AAC-LC raw
    // blocks instead (#516, #638). It answers with a delay of a frame or so, so its output goes through a queue that gives exactly one frame per call.
    std::shared_ptr<UsacExternalDecoder> ext;
    std::vector<float> fifo;
    bool extPrimed = false;

    ~Impl() { close(); }
    void close() {
        if (ext) { ext->close(); ext.reset(); }
        fifo.clear(); extPrimed = false;
        if (ctx) avcodec_free_context(&ctx);
        if (frame) av_frame_free(&frame);
        if (pkt) av_packet_free(&pkt);
    }
    bool open() {
        close();
        // AudioSpecificConfig: AAC-LC, core rate, mono or stereo, 960 samples per frame
        BitOut a;
        a.put(2, 5);
        a.put(rate == 12000 ? 9u : rate == 48000 ? 3u : 6u, 4);
        a.put(stereo ? 2u : 1u, 4);
        a.put(1, 1); a.put(0, 1); a.put(0, 1);
        const AVCodec* codec = avcodec_find_decoder(AV_CODEC_ID_AAC);
        if (!codec) {
            std::shared_ptr<UsacExternalDecoder> e = usac_ext::shared();
            std::string why;
            if (e && e->open(a.b, rate, stereo ? 2 : 1, why)) { ext = e; return true; }
            DIAG_DEBUG(557861, "This build has no FFmpeg AAC decoder and no platform AAC decoder took the stream, so the DRM AAC core decoder cannot start.");
            lastError = e ? (why.empty() ? "the phone's AAC decoder would not open" : why) : "no AAC decoder in this build";
            return false;
        }
        ctx = avcodec_alloc_context3(codec);
        ctx->log_level_offset = 24;
        ctx->extradata = (uint8_t*)av_mallocz(a.b.size() + AV_INPUT_BUFFER_PADDING_SIZE);
        std::memcpy(ctx->extradata, a.b.data(), a.b.size());
        ctx->extradata_size = (int)a.b.size();
        if (avcodec_open2(ctx, codec, nullptr) < 0) { DIAG_DEBUG(862679, "The FFmpeg AAC decoder did not open for a %d Hz DRM AAC core, so this service stays silent.", rate); avcodec_free_context(&ctx); lastError = "the AAC decoder would not open"; return false; }
        frame = av_frame_alloc();
        pkt = av_packet_alloc();
        return true;
    }
};

AacCoreDecoder::AacCoreDecoder() : p_(std::make_unique<Impl>()) {}
AacCoreDecoder::~AacCoreDecoder() = default;

bool AacCoreDecoder::configure(int rateHz, bool stereo, std::string* why) {
    Impl& d = *p_;
    d.rate = rateHz; d.stereo = stereo;
    d.unsupported = d.damaged = d.decoded = 0;
    if (rateHz != 12000 && rateHz != 24000 && rateHz != 48000) { DIAG(645836, "The DRM AAC core rate of %d Hz is not supported (only 12000, 24000 and 48000 Hz are), so this service stays silent.", rateHz); if (why) *why = "AAC core rate not supported"; return false; }
    if (!d.open()) { if (why) *why = d.lastError; return false; }
    d.hdrOk = false; d.sdata.reset();
    for (int c = 0; c < 2; c++) { d.chain[c].reset(); d.chain[c].setRate(2 * rateHz); }
    return true;
}
bool AacCoreDecoder::open() const { return p_->ctx != nullptr || p_->ext != nullptr; }
int AacCoreDecoder::rateHz() const { return p_->rate; }
uint64_t AacCoreDecoder::framesDamaged() const { return p_->damaged; }
uint64_t AacCoreDecoder::framesUnsupported() const { return p_->unsupported; }
uint64_t AacCoreDecoder::framesDecoded() const { return p_->decoded; }
void AacCoreDecoder::setLossFades(bool on) { p_->fades = on; }
void AacCoreDecoder::setSbr(bool on) { p_->sbrOn = on; }
int AacCoreDecoder::outputFactor() const { return p_->sbrOn ? 2 : 1; }
void AacCoreDecoder::setPs(bool on) { p_->psOn = on; }
int AacCoreDecoder::outputChannels() const { return (p_->stereo || (p_->sbrOn && p_->psOn)) ? 2 : 1; }
void AacCoreDecoder::reset() { p_->chain[0].reset(); p_->chain[1].reset(); p_->chain[0].setRate(2 * p_->rate); p_->chain[1].setRate(2 * p_->rate); if (p_->ctx) avcodec_flush_buffers(p_->ctx); if (p_->ext) { p_->ext->flush(); p_->fifo.clear(); } p_->prevOk = false; }
void AacCoreDecoder::release() { p_->close(); }

AacFrameStatus AacCoreDecoder::frameCore(const uint8_t* data, int len, uint8_t crc, std::vector<float>& out) {
    Impl& d = *p_;
    const size_t start = out.size();
    const size_t nch = d.stereo ? 2 : 1;
    const size_t fs = (size_t)kFrame * nch;             // floats of one frame, interleaved
    // a frame that is lost: the last good one fades out over the frame, later ones are silent; the first good frame after a loss fades in
    // (its overlap with the missing frame is wrong)
    auto lost = [&](AacFrameStatus st) {
        out.resize(start + fs, 0.f);
        if (d.fades && d.prevOk && d.last.size() == fs)
            for (size_t k = 0; k < fs; k++) out[start + k] = d.last[k] * (1.f - (float)(k / nch) / kFrame);
        d.prevOk = false;
        if (d.ctx) avcodec_flush_buffers(d.ctx);
        if (d.ext) { d.ext->flush(); d.fifo.clear(); }
        return st;
    };
    if (!d.ctx && !d.ext) return lost(AacFrameStatus::kDamaged);
    int status = 1;
    const std::vector<uint8_t> raw = aac::frameToRaw(data, len, crc, d.rate, d.stereo, status);
    if (status == 1) { d.damaged++; return lost(AacFrameStatus::kDamaged); }
    if (status == 2) { d.unsupported++; return lost(AacFrameStatus::kUnsupported); }
    if (d.ext) {
        std::vector<int16_t> pcm; int prate = 0, pch = 0;
        const UsacExternalDecoder::Result er = d.ext->decode(raw, pcm, prate, pch);
        if (er == UsacExternalDecoder::Result::kError) { DIAG_DEBUG_EVERY(773541, 5, "The platform AAC decoder refused a DRM AAC frame, so the frame is replaced by a faded gap."); d.damaged++; return lost(AacFrameStatus::kDamaged); }
        if (er == UsacExternalDecoder::Result::kPcm && pch > 0) {
            const size_t n = pcm.size() / (size_t)pch;
            for (size_t i = 0; i < n; i++)
                for (size_t c = 0; c < nch; c++) d.fifo.push_back(pcm[i * (size_t)pch + std::min(c, (size_t)pch - 1)] / 32768.f);
            d.extPrimed = true;
        }
        if (d.fifo.size() > fs * 6) d.fifo.erase(d.fifo.begin(), d.fifo.end() - (ptrdiff_t)(fs * 3));   // never let the delay grow
        if (d.fifo.size() < fs) {                             // still priming, or the decoder is a frame late: silence now, the sound follows
            out.resize(start + fs, 0.f);
            d.prevOk = false;
            return AacFrameStatus::kOk;
        }
        out.insert(out.end(), d.fifo.begin(), d.fifo.begin() + (ptrdiff_t)fs);
        d.fifo.erase(d.fifo.begin(), d.fifo.begin() + (ptrdiff_t)fs);
        d.last.assign(out.begin() + (ptrdiff_t)start, out.end());
        d.prevOk = true;
        d.decoded++;
        return AacFrameStatus::kOk;
    }
    if (av_new_packet(d.pkt, (int)raw.size()) < 0) return lost(AacFrameStatus::kDamaged);
    std::memcpy(d.pkt->data, raw.data(), raw.size());
    const int sr = avcodec_send_packet(d.ctx, d.pkt);
    av_packet_unref(d.pkt);
    if (sr < 0) { DIAG_DEBUG_EVERY(326781, 5, "The FFmpeg AAC decoder rejected a DRM AAC frame (error %d), so the frame is replaced by a faded gap.", sr); d.damaged++; return lost(AacFrameStatus::kDamaged); }
    size_t got = 0;                                         // samples per channel
    while (avcodec_receive_frame(d.ctx, d.frame) == 0) {
        const int n = d.frame->nb_samples;
        const int fch = std::max(1, d.frame->ch_layout.nb_channels);
        out.resize(out.size() + (size_t)n * nch, 0.f);
        const bool planar = d.frame->format == AV_SAMPLE_FMT_FLTP, inter = d.frame->format == AV_SAMPLE_FMT_FLT;
        if (planar || inter)
            for (int i = 0; i < n; i++)
                for (size_t c = 0; c < nch; c++) {
                    const int sc = std::min((int)c, fch - 1);
                    out[start + (got + (size_t)i) * nch + c] = planar ? ((const float*)d.frame->data[sc])[i] : ((const float*)d.frame->data[0])[(size_t)i * (size_t)fch + (size_t)sc];
                }
        got += (size_t)n;
        av_frame_unref(d.frame);
    }
    if (got != (size_t)kFrame) { DIAG_DEBUG_EVERY(133598, 5, "The FFmpeg AAC decoder returned %zu samples for a DRM AAC frame instead of %d, so the frame is replaced by a faded gap.", got, (int)kFrame); out.resize(start); d.damaged++; return lost(AacFrameStatus::kDamaged); }
    if (!d.prevOk && d.fades) for (size_t k = 0; k < fs; k++) out[start + k] *= (float)(k / nch) / kFrame;
    d.last.assign(out.begin() + (ptrdiff_t)start, out.end());
    d.prevOk = true;
    d.decoded++;
    return AacFrameStatus::kOk;
}

AacFrameStatus AacCoreDecoder::frame(const uint8_t* data, int len, uint8_t crc, std::vector<float>& out) {
    Impl& d = *p_;
    if (!d.sbrOn) return frameCore(data, len, crc, out);
    const size_t start = out.size();
    const AacFrameStatus st = frameCore(data, len, crc, out);
    const size_t nch = d.stereo ? 2 : 1, fs = (size_t)kFrame * nch;
    if (out.size() != start + fs) return st;
    // the SBR part at the end of the frame: CRC byte, bs_header_flag, optional sbr_header, sbr_data
    bool have = false;
    if (st == AacFrameStatus::kOk && data && len > 2) {
        sbr::ReverseBits in(data, len);
        const uint32_t cb = in.get(8); (void)cb;
        const int flag = (int)in.get(1);
        bool ok = !in.bad();
        if (ok && flag) {
            sbr::Header nh;
            if (sbr::parseHeader(in, nh) && !in.bad()) {
                if (!d.hdrOk || std::memcmp(&nh, &d.hdr, sizeof nh) != 0) {
                    sbr::Tables nt;
                    if (sbr::makeTables(2 * d.rate, nh, nt)) { d.hdr = nh; d.tab = nt; d.hdrOk = true; d.sdata.reset(); } else { ok = false; d.hdrOk = false; }
                }
            } else ok = false;
        }
        if (ok && d.hdrOk && sbr::parseData(in, d.tab, d.hdr, d.stereo, d.sdata) && !in.bad() && in.pos() > 8 && sbr::crcOk(data, len, in.pos() - 8)) have = true;
        else d.sdata.reset();
    }
    std::vector<float> core((size_t)kFrame), res(fs * 2);
    sbr::Dequant dq;
    if (have) sbr::dequant(d.sdata, d.tab, dq);
    if (d.psOn && nch == 1) {                                // parametric stereo: one mono SBR channel becomes left and right
        std::vector<float> l((size_t)kFrame * 2), r((size_t)kFrame * 2);
        for (size_t i = 0; i < (size_t)kFrame; i++) core[i] = out[start + i];
        d.chain[0].processPs(core.data(), d.hdrOk ? &d.tab : nullptr, d.hdrOk ? &d.hdr : nullptr, have ? &d.sdata.ch[0] : nullptr, dq.env[0], dq.noise[0],
                             d.sdata.ps.start ? &d.sdata.ps : nullptr, l.data(), r.data());
        out.resize(start);
        for (size_t i = 0; i < (size_t)kFrame * 2; i++) { out.push_back(l[i]); out.push_back(r[i]); }
        return st;
    }
    for (size_t c = 0; c < nch; c++) {
        for (size_t i = 0; i < (size_t)kFrame; i++) core[i] = out[start + i * nch + c];
        std::vector<float> o((size_t)kFrame * 2);
        d.chain[c].process(core.data(), d.hdrOk ? &d.tab : nullptr, d.hdrOk ? &d.hdr : nullptr, have ? &d.sdata.ch[c] : nullptr, dq.env[c], dq.noise[c], o.data());
        for (size_t i = 0; i < (size_t)kFrame * 2; i++) res[i * nch + c] = o[i];
    }
    out.resize(start);
    out.insert(out.end(), res.begin(), res.end());
    return st;
}

} } // namespace dect2::drm
