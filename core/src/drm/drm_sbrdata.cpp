// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM SBR, second part: sbr_data of ISO/IEC 14496-3 4.6.18.3 (grid, delta coding flags, inverse filtering, envelope and noise floor with their Huffman
// codes, sinusoidal coding, extension) for the 960 sample frame (numTimeSlots 15). Our own parser; the Huffman tables are data in drm_sbrtab.cpp.
#include "drm_sbr.h"
#include <cstring>

namespace dect2 { namespace drm { namespace sbr {

namespace {

struct Ent { uint32_t code; int len; int sym; };
struct HuffSet {
    std::vector<Ent> e;
    int maxLen = 0;
    HuffSet(const uint8_t (*tab)[2], int count, int offset) {
        uint64_t code = 0;                                   // left justified in 32 bits: each entry adds 2^-length
        for (int i = 0; i < count; i++) {
            const int len = tab[i][1];
            e.push_back({(uint32_t)(code >> (32 - len)), len, (int)tab[i][0] + offset});
            code += (uint64_t)1 << (32 - len);
            if (len > maxLen) maxLen = len;
        }
    }
};
const HuffSet& set(int idx) {
    static const std::vector<HuffSet> all = [] {
        std::vector<HuffSet> v; const uint8_t (*tab)[2] = kSbrHuffTab;
        for (int i = 0; i < 10; i++) { v.emplace_back(tab, kSbrHuffCount[i], kSbrHuffOffset[i]); tab += kSbrHuffCount[i]; }
        return v;
    }();
    return all[(size_t)idx];
}

const int kCeilLog2[kMaxEnv + 1] = {0, 1, 2, 2, 3, 3};     // bits of bs_pointer: ceil(log2(numEnv + 1))

bool bad(const ReverseBits& in) { return in.bad(); }

bool readGrid(ReverseBits& in, const Header& h, Channel& c) {
    const int numEnvOld = c.numEnv;
    c.freqRes[0] = c.freqRes[numEnvOld];
    c.tEnvPrevEnd = c.tEnv[numEnvOld];
    c.ampRes = h.ampRes;
    int trail = kNumTimeSlots, ptr = 0, numEnv = 0;
    const int cls = (int)in.get(2);
    switch (cls) {
    case FIXFIX: {
        numEnv = 1 << in.get(2);
        if (numEnv > kMaxEnv) return false;
        if (numEnv == 1) c.ampRes = 0;
        const int step = (kNumTimeSlots + (numEnv >> 1)) / numEnv;
        c.tEnv[0] = 0; c.tEnv[numEnv] = trail;
        for (int i = 1; i < numEnv; i++) c.tEnv[i] = c.tEnv[i - 1] + step;
        c.freqRes[1] = (int)in.get(1);
        for (int i = 2; i <= numEnv; i++) c.freqRes[i] = c.freqRes[1];
        break;
    }
    case FIXVAR: {
        trail += (int)in.get(2);
        const int rel = (int)in.get(2);
        numEnv = rel + 1;
        c.tEnv[0] = 0; c.tEnv[numEnv] = trail;
        for (int i = 0; i < rel; i++) c.tEnv[numEnv - 1 - i] = c.tEnv[numEnv - i] - 2 * (int)in.get(2) - 2;
        ptr = (int)in.get(kCeilLog2[numEnv]);
        for (int i = 0; i < numEnv; i++) c.freqRes[numEnv - i] = (int)in.get(1);
        break;
    }
    case VARFIX: {
        c.tEnv[0] = (int)in.get(2);
        const int rel = (int)in.get(2);
        numEnv = rel + 1;
        c.tEnv[numEnv] = trail;
        for (int i = 0; i < rel; i++) c.tEnv[i + 1] = c.tEnv[i] + 2 * (int)in.get(2) + 2;
        ptr = (int)in.get(kCeilLog2[numEnv]);
        for (int i = 1; i <= numEnv; i++) c.freqRes[i] = (int)in.get(1);
        break;
    }
    default: {                                   // VARVAR
        c.tEnv[0] = (int)in.get(2);
        trail += (int)in.get(2);
        const int lead = (int)in.get(2), rel = (int)in.get(2);
        numEnv = lead + rel + 1;
        if (numEnv > kMaxEnv) return false;
        c.tEnv[numEnv] = trail;
        for (int i = 0; i < lead; i++) c.tEnv[i + 1] = c.tEnv[i] + 2 * (int)in.get(2) + 2;
        for (int i = 0; i < rel; i++) c.tEnv[numEnv - 1 - i] = c.tEnv[numEnv - i] - 2 * (int)in.get(2) - 2;
        ptr = (int)in.get(kCeilLog2[numEnv]);
        for (int i = 1; i <= numEnv; i++) c.freqRes[i] = (int)in.get(1);
        break;
    }
    }
    if (bad(in)) return false;
    c.frameClass = cls; c.numEnv = numEnv; c.pointer = ptr;
    if (ptr > numEnv + 1) return false;
    for (int i = 1; i <= numEnv; i++) if (c.tEnv[i - 1] >= c.tEnv[i]) return false;
    c.numNoise = (numEnv > 1) ? 2 : 1;
    c.tNoise[0] = c.tEnv[0]; c.tNoise[c.numNoise] = c.tEnv[numEnv];
    if (c.numNoise > 1) {
        int idx;
        if (cls == FIXFIX) idx = numEnv >> 1;
        else if (cls & 1) idx = numEnv - (ptr - 1 > 1 ? ptr - 1 : 1);
        else idx = ptr == 0 ? 1 : (ptr == 1 ? numEnv - 1 : ptr - 1);
        c.tNoise[1] = c.tEnv[idx];
    }
    const int oldA = c.lA;
    c.lAPrev = (oldA != numEnvOld) ? -1 : 0;
    c.lA = -1;
    if ((cls & 1) && ptr) c.lA = numEnv + 1 - ptr;
    else if (cls == VARFIX && ptr > 1) c.lA = ptr - 1;
    return true;
}

void copyGrid(const Channel& a, Channel& b) {
    b.frameClass = a.frameClass; b.numEnv = a.numEnv; b.numNoise = a.numNoise; b.ampRes = a.ampRes; b.pointer = a.pointer;
    for (int i = 0; i <= kMaxEnv; i++) { b.tEnv[i] = a.tEnv[i]; b.freqRes[i] = a.freqRes[i]; }
    for (int i = 0; i < 3; i++) b.tNoise[i] = a.tNoise[i];
    b.tEnvPrevEnd = a.tEnvPrevEnd; b.lA = a.lA; b.lAPrev = a.lAPrev;
}

void readDtdf(ReverseBits& in, Channel& c) {
    for (int i = 0; i < c.numEnv; i++) c.dfEnv[i] = (int)in.get(1);
    for (int i = 0; i < c.numNoise; i++) c.dfNoise[i] = (int)in.get(1);
}

void readInvf(ReverseBits& in, int nq, Channel& c) {
    for (int i = 0; i < kMaxNoise; i++) c.invfPrev[i] = c.invf[i];
    for (int i = 0; i < nq; i++) c.invf[i] = (int)in.get(2);
}

bool readEnvelope(ReverseBits& in, const Tables& t, bool coupled, int chIdx, Channel& c) {
    const bool bal = coupled && chIdx == 1;                  // the second channel of a coupled pair carries the balance
    const int delta = bal ? 2 : 1, odd = t.nHigh & 1;
    int tt, ft, startBits;
    if (bal) { tt = c.ampRes ? 6 : 2; ft = c.ampRes ? 7 : 3; startBits = c.ampRes ? 5 : 6; }
    else     { tt = c.ampRes ? 4 : 0; ft = c.ampRes ? 5 : 1; startBits = c.ampRes ? 6 : 7; }
    for (int i = 0; i < c.numEnv; i++) {
        const int fr = c.freqRes[i + 1], n = fr ? t.nHigh : t.nLow;
        int* cur = c.env[i + 1];
        const int* prev = c.env[i];
        if (c.dfEnv[i]) {
            const int pfr = c.freqRes[i];
            for (int j = 0; j < n; j++) {
                int k = j;
                if (fr != pfr) k = fr ? ((j + odd) >> 1) : (j ? 2 * j - odd : 0);     // same band of the previous envelope's resolution
                int v;
                if (!huffDecode(in, tt, v)) return false;
                cur[j] = prev[k] + delta * v;
                if (cur[j] < 0 || cur[j] > 127) return false;
            }
        } else {
            cur[0] = delta * (int)in.get(startBits);
            for (int j = 1; j < n; j++) {
                int v;
                if (!huffDecode(in, ft, v)) return false;
                cur[j] = cur[j - 1] + delta * v;
                if (cur[j] < 0 || cur[j] > 127) return false;
            }
        }
        if (bad(in)) return false;
    }
    for (int j = 0; j < kMaxBands; j++) c.env[0][j] = c.env[c.numEnv][j];
    return true;
}

bool readNoise(ReverseBits& in, const Tables& t, bool coupled, int chIdx, Channel& c) {
    const bool bal = coupled && chIdx == 1;
    const int delta = bal ? 2 : 1, tt = bal ? 9 : 8, ft = bal ? 7 : 5;
    for (int i = 0; i < c.numNoise; i++) {
        int* cur = c.noise[i + 1];
        const int* prev = c.noise[i];
        if (c.dfNoise[i]) {
            for (int j = 0; j < t.nNoise; j++) {
                int v;
                if (!huffDecode(in, tt, v)) return false;
                cur[j] = prev[j] + delta * v;
                if (cur[j] < 0 || cur[j] > 30) return false;
            }
        } else {
            cur[0] = delta * (int)in.get(5);
            for (int j = 1; j < t.nNoise; j++) {
                int v;
                if (!huffDecode(in, ft, v)) return false;
                cur[j] = cur[j - 1] + delta * v;
                if (cur[j] < 0 || cur[j] > 30) return false;
            }
        }
        if (bad(in)) return false;
    }
    for (int j = 0; j < kMaxNoise; j++) c.noise[0][j] = c.noise[c.numNoise][j];
    return true;
}

void readHarmonic(ReverseBits& in, const Tables& t, Channel& c) {
    c.addHarmonicFlag = in.get(1) != 0;
    if (c.addHarmonicFlag) for (int i = 0; i < t.nHigh; i++) c.addHarmonic[i] = (uint8_t)in.get(1);
}

bool parseBody(ReverseBits& in, const Tables& t, const Header& h, bool pair, Data& d) {
    d.pair = pair; d.ps.present = false;
    if (pair) {
        if (in.get(1)) in.get(8);                            // bs_data_extra, bs_reserved
        d.coupling = in.get(1) != 0;
        if (d.coupling) {
            if (!readGrid(in, h, d.ch[0])) return false;
            copyGrid(d.ch[0], d.ch[1]);
            readDtdf(in, d.ch[0]); readDtdf(in, d.ch[1]);
            readInvf(in, t.nNoise, d.ch[0]);
            for (int i = 0; i < kMaxNoise; i++) { d.ch[1].invfPrev[i] = d.ch[1].invf[i]; d.ch[1].invf[i] = d.ch[0].invf[i]; }
            if (!readEnvelope(in, t, true, 0, d.ch[0]) || !readNoise(in, t, true, 0, d.ch[0])) return false;
            if (!readEnvelope(in, t, true, 1, d.ch[1]) || !readNoise(in, t, true, 1, d.ch[1])) return false;
        } else {
            if (!readGrid(in, h, d.ch[0]) || !readGrid(in, h, d.ch[1])) return false;
            readDtdf(in, d.ch[0]); readDtdf(in, d.ch[1]);
            readInvf(in, t.nNoise, d.ch[0]); readInvf(in, t.nNoise, d.ch[1]);
            if (!readEnvelope(in, t, false, 0, d.ch[0]) || !readEnvelope(in, t, false, 1, d.ch[1])) return false;
            if (!readNoise(in, t, false, 0, d.ch[0]) || !readNoise(in, t, false, 1, d.ch[1])) return false;
        }
        readHarmonic(in, t, d.ch[0]); readHarmonic(in, t, d.ch[1]);
    } else {
        d.coupling = false;
        if (in.get(1)) in.get(4);                            // bs_data_extra, bs_reserved
        if (!readGrid(in, h, d.ch[0])) return false;
        readDtdf(in, d.ch[0]);
        readInvf(in, t.nNoise, d.ch[0]);
        if (!readEnvelope(in, t, false, 0, d.ch[0]) || !readNoise(in, t, false, 0, d.ch[0])) return false;
        readHarmonic(in, t, d.ch[0]);
    }
    if (bad(in)) return false;
    if (in.get(1)) {                                         // bs_extended_data
        int size = (int)in.get(4);
        if (size == 15) size += (int)in.get(8);
        int left = size * 8;
        while (left > 7) {
            left -= 2;
            const int id = (int)in.get(2);
            if (id == 2) left -= psParse(in, left, d.ps);
            else { for (int i = 0; i < left; i++) in.get(1); left = 0; }     // reserved: skip the fill bits
        }
        if (left < 0) return false;
        for (int i = 0; i < left; i++) in.get(1);
    }
    return !in.bad();
}

} // namespace

bool huffDecode(ReverseBits& in, int table, int& value) {
    if (table < 0 || table > 9) return false;
    const HuffSet& s = set(table);
    uint32_t code = 0;
    for (int len = 1; len <= s.maxLen; len++) {
        code = (code << 1) | in.get(1);
        if (in.bad()) return false;
        for (const Ent& e : s.e) if (e.len == len && e.code == code) { value = e.sym; return true; }
    }
    return false;
}

bool huffCode(int table, int value, uint32_t& code, int& len) {
    if (table < 0 || table > 9) return false;
    for (const Ent& e : set(table).e) if (e.sym == value) { code = e.code; len = e.len; return true; }
    return false;
}

namespace {
const HuffSet& psSet(int idx) {
    static const std::vector<HuffSet> all = [] {
        std::vector<HuffSet> v; const uint8_t (*tab)[2] = kPsHuffTab;
        for (int i = 0; i < 10; i++) { v.emplace_back(tab, kPsHuffCount[i], kPsHuffOffset[i]); tab += kPsHuffCount[i]; }
        return v;
    }();
    return all[(size_t)idx];
}
}

bool psHuffDecode(ReverseBits& in, int table, int& value) {
    if (table < 0 || table > 9) return false;
    const HuffSet& s = psSet(table);
    uint32_t code = 0;
    for (int len = 1; len <= s.maxLen; len++) {
        code = (code << 1) | in.get(1);
        if (in.bad()) return false;
        for (const Ent& e : s.e) if (e.len == len && e.code == code) { value = e.sym; return true; }
    }
    return false;
}

bool psHuffCode(int table, int value, uint32_t& code, int& len) {
    if (table < 0 || table > 9) return false;
    for (const Ent& e : psSet(table).e) if (e.sym == value) { code = e.code; len = e.len; return true; }
    return false;
}

int psParse(ReverseBits& in, int bits, PsData& ps) {
    const size_t p0 = in.pos();
    auto rest = [&]() { while ((int)(in.pos() - p0) < bits && !in.bad()) in.get(1); return bits; };
    auto fail = [&]() { ps.start = false; ps.present = false; std::memset(ps.iid, 0, sizeof ps.iid); std::memset(ps.icc, 0, sizeof ps.icc); return rest(); };
    static const int nrPar[6] = {10, 20, 34, 10, 20, 34};
    const bool header = in.get(1) != 0;
    if (header) {
        ps.enableIid = in.get(1) != 0;
        if (ps.enableIid) { ps.iidMode = (int)in.get(3); if (ps.iidMode > 5) return fail(); ps.nrIid = nrPar[ps.iidMode]; ps.iidQuant = ps.iidMode > 2; }
        ps.enableIcc = in.get(1) != 0;
        if (ps.enableIcc) { ps.iccMode = (int)in.get(3); if (ps.iccMode > 5) return fail(); ps.nrIcc = nrPar[ps.iccMode]; }
        ps.enableExt = in.get(1) != 0;
    }
    static const int nenv[2][4] = {{0, 1, 2, 4}, {1, 2, 3, 4}};
    ps.frameClass = (int)in.get(1);
    ps.numEnvOld = ps.numEnv;
    ps.numEnv = nenv[ps.frameClass][in.get(2)];
    ps.border[0] = -1;
    if (ps.frameClass) {
        for (int e = 1; e <= ps.numEnv; e++) {
            ps.border[e] = (int)in.get(5);
            if (ps.border[e] < ps.border[e - 1] || ps.border[e] > kQmfSlots - 1) return fail();
        }
    } else {
        const int lg = ps.numEnv == 4 ? 2 : ps.numEnv == 2 ? 1 : 0;
        for (int e = 1; e <= ps.numEnv; e++) ps.border[e] = ((e * kQmfSlots) >> lg) - 1;
    }
    auto readPar = [&](int8_t (*par)[kMaxPsPar], int num, int e, int dt, int table, int limLo, int limHi) {
        int val = 0;
        const int ep = e ? e - 1 : (ps.numEnvOld - 1 > 0 ? ps.numEnvOld - 1 : 0);
        for (int b = 0; b < num; b++) {
            int d = 0;
            if (!psHuffDecode(in, table, d)) return false;
            val = dt ? par[ep][b] + d : val + d;
            if (val < limLo || val > limHi) return false;
            par[e][b] = (int8_t)val;
        }
        return true;
    };
    if (ps.enableIid) {
        static const int tabs[4] = {2, 0, 3, 1};              // df0 df1 dt0 dt1 for 2 * dt + quant
        for (int e = 0; e < ps.numEnv; e++) {
            const int dt = (int)in.get(1);
            if (!readPar(ps.iid, ps.nrIid, e, dt, tabs[2 * dt + ps.iidQuant], -(7 + 8 * ps.iidQuant), 7 + 8 * ps.iidQuant)) return fail();
        }
    } else std::memset(ps.iid, 0, sizeof ps.iid);
    if (ps.enableIcc) {
        for (int e = 0; e < ps.numEnv; e++) {
            const int dt = (int)in.get(1);
            if (!readPar(ps.icc, ps.nrIcc, e, dt, dt ? 5 : 4, 0, 7)) return fail();
        }
    } else std::memset(ps.icc, 0, sizeof ps.icc);
    if (ps.enableExt) {                                      // extension data (IPD/OPD) is not used by the baseline decoder: skip it
        int cnt = (int)in.get(4);
        if (cnt == 15) cnt += (int)in.get(8);
        for (int i = 0; i < cnt * 8; i++) in.get(1);
    }
    if (in.bad() || (int)(in.pos() - p0) > bits) return fail();
    if (!ps.numEnv || ps.border[ps.numEnv] < kQmfSlots - 1) {   // the last envelope must reach the end of the frame: repeat the previous one
        const int source = ps.numEnv ? ps.numEnv - 1 : ps.numEnvOld - 1;
        if (source >= 0 && source != ps.numEnv) {
            std::memcpy(ps.iid[ps.numEnv], ps.iid[source], sizeof ps.iid[0]);
            std::memcpy(ps.icc[ps.numEnv], ps.icc[source], sizeof ps.icc[0]);
        }
        ps.numEnv++;
        ps.border[ps.numEnv] = kQmfSlots - 1;
    }
    if (header) ps.start = true;
    ps.present = true;
    return (int)(in.pos() - p0);
}

bool parseData(ReverseBits& in, const Tables& t, const Header& h, bool pair, Data& d) {
    if (t.nHigh > kMaxBands || t.nLow > kMaxBands || t.nNoise > kMaxNoise || t.nNoise < 1 || t.nLow < 1) { d.reset(); return false; }
    if (!parseBody(in, t, h, pair, d)) { d.reset(); return false; }
    return true;
}

}}} // namespace dect2::drm::sbr
