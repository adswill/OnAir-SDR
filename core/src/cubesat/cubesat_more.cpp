// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// See cubesat_more.h.
#include "dect2/cubesat/cubesat_more.h"
#include <cstdio>
#include <algorithm>
#include <array>
#include <cstring>
#include "cubesat_viterbi.h"
#include "dect2/cubesat/cubesat_proto.h"
#include "dect2/mobitex/mobitex_fec.h"

namespace dect2 {
namespace cubesat {

namespace {

int ones(uint64_t v) {
    int n = 0;
    for (; v; v &= v - 1) n++;
    return n;
}

void putBits(std::vector<uint8_t>& bits, const uint8_t* d, size_t n) {
    for (size_t i = 0; i < n; i++)
        for (int k = 7; k >= 0; k--) bits.push_back((uint8_t)((d[i] >> k) & 1));
}

std::vector<uint8_t> packBits(const uint8_t* bits, size_t nbits) {
    std::vector<uint8_t> b((nbits + 7) / 8, 0);
    for (size_t i = 0; i < nbits; i++)
        if (bits[i]) b[i / 8] |= (uint8_t)(0x80 >> (i % 8));
    return b;
}

void putWord(std::vector<uint8_t>& v, uint64_t w, int bytes) {
    for (int k = bytes - 1; k >= 0; k--) v.push_back((uint8_t)(w >> (8 * k)));
}

// ---------------------------------------------------------------- GF(2^8), 0x187

struct Field {
    uint8_t exp[255], log[256] = {};
    Field() {
        int x = 1;
        for (int i = 0; i < 255; i++) {
            exp[i] = (uint8_t)x;
            log[x] = (uint8_t)i;
            x <<= 1;
            if (x & 0x100) x ^= 0x187;
        }
    }
    uint8_t mul(uint8_t a, uint8_t b) const { return a && b ? exp[(log[a] + log[b]) % 255] : 0; }
    uint8_t div(uint8_t a, uint8_t b) const { return a && b ? exp[(log[a] + 255 - log[b]) % 255] : 0; }
    uint8_t pow(int e) const { return exp[((e % 255) + 255) % 255]; }
};
const Field& field() { static const Field f; return f; }

constexpr int kFirstRoot = 112, kRootStep = 11;

bool syndromes(const uint8_t* c, size_t n, int nroots, uint8_t* s) {
    const Field& g = field();
    bool any = false;
    for (int i = 0; i < nroots; i++) {
        const uint8_t x = g.pow(kRootStep * (kFirstRoot + i));
        uint8_t v = 0;
        for (size_t k = 0; k < n; k++) v = (uint8_t)(g.mul(v, x) ^ c[k]);
        s[i] = v;
        any = any || v;
    }
    return any;
}

} // namespace

void rsParityN(const uint8_t* data, size_t n, int nroots, uint8_t* parity) {
    if (nroots <= 0 || nroots > 254) return;
    const Field& g = field();
    std::vector<uint8_t> gen(1, 1);                 // highest power first
    for (int i = 0; i < nroots; i++) {
        const uint8_t root = g.pow(kRootStep * (kFirstRoot + i));
        gen.push_back(0);
        for (size_t k = gen.size() - 1; k > 0; k--) gen[k] ^= g.mul(gen[k - 1], root);
    }
    std::memset(parity, 0, (size_t)nroots);
    for (size_t i = 0; i < n; i++) {
        const uint8_t fb = (uint8_t)(data[i] ^ parity[0]);
        for (int k = 0; k < nroots; k++) parity[k] = (uint8_t)((k + 1 < nroots ? parity[k + 1] : 0) ^ g.mul(fb, gen[(size_t)k + 1]));
    }
}

int rsDecodeN(uint8_t* block, size_t n, int nroots) {
    if (nroots <= 0 || nroots > 254 || n <= (size_t)nroots || n > 255) return -1;
    const Field& g = field();
    uint8_t s[256];
    if (!syndromes(block, n, nroots, s)) return 0;
    // Berlekamp-Massey: the error locator, lowest power first
    std::array<uint8_t, 256> lam{}, prev{};
    lam[0] = prev[0] = 1;
    int len = 0, shift = 1;
    uint8_t last = 1;
    for (int r = 0; r < nroots; r++) {
        uint8_t d = s[r];
        for (int i = 1; i <= len; i++) d ^= g.mul(lam[(size_t)i], s[r - i]);
        if (!d) { shift++; continue; }
        const std::array<uint8_t, 256> old = lam;
        const uint8_t scale = g.div(d, last);
        for (int i = 0; i + shift <= nroots; i++) lam[(size_t)(i + shift)] ^= g.mul(scale, prev[(size_t)i]);
        if (2 * len <= r) { len = r + 1 - len; prev = old; last = d; shift = 1; }
        else shift++;
    }
    if (2 * len > nroots) return -1;
    std::array<uint8_t, 256> omega{};
    for (int i = 0; i < nroots; i++)
        for (int k = 0; k <= std::min(i, len); k++) omega[(size_t)i] ^= g.mul(lam[(size_t)k], s[i - k]);
    std::vector<uint8_t> fixed(block, block + n);
    int found = 0;
    for (size_t p = 0; p < n; p++) {                // p: the power of x the byte stands at
        const uint8_t inv = g.pow(-kRootStep * (int)p);
        uint8_t value = 0, num = 0, den = 0, x = 1;
        for (int i = 0; i < nroots; i++) {
            if (i <= len) value ^= g.mul(lam[(size_t)i], x);
            num ^= g.mul(omega[(size_t)i], x);
            if (i + 1 <= len && !(i & 1)) den ^= g.mul(lam[(size_t)i + 1], x);
            x = g.mul(x, inv);
        }
        if (value) continue;
        if (!den) return -1;
        found++;
        fixed[n - 1 - p] ^= g.mul(g.pow(kRootStep * (int)p * (1 - kFirstRoot)), g.div(num, den));
    }
    if (found != len || syndromes(fixed.data(), n, nroots, s)) return -1;
    std::copy(fixed.begin(), fixed.end(), block);
    return found;
}

uint16_t crc16X25(const uint8_t* d, size_t n) { return mobitex::crc16X25(d, n); }
uint16_t crc16Xmodem(const uint8_t* d, size_t n) { return mobitex::crc16Xmodem(d, n); }

// ---------------------------------------------------------------- convolutional code

std::vector<uint8_t> convEncode(const std::vector<uint8_t>& bits, int kind, uint32_t* state) {
    uint32_t s = state ? *state & 63u : 0u;
    std::vector<uint8_t> out;
    out.reserve(bits.size() * 2);
    for (uint8_t b : bits) {
        const unsigned reg = (s << 1) | (b & 1u);
        const int sym = k7::symbols(kind, reg);
        out.push_back((uint8_t)(sym >> 1));
        out.push_back((uint8_t)(sym & 1));
        s = reg & 63u;
    }
    if (state) *state = s;
    return out;
}

bool convViterbi(const float* soft, size_t n, int kind, bool terminated, std::vector<uint8_t>& bits) {
    return k7::decode(soft, n, kind, terminated, bits);
}

namespace { constexpr size_t kTraceback = 96, kChunk = 32; }

struct ConvStream::State {
    int kind = ConvCcsds;
    k7::Trellis trellis;
    std::array<uint64_t, kTraceback + kChunk> dec{};
    size_t n = 0;                                   // pending steps, oldest at dec[0]
    void trace(uint8_t* bits) const {
        unsigned s = trellis.best();
        for (size_t i = n; i-- > 0;) { bits[i] = (uint8_t)(s & 1u); s = k7::previous(s, dec[i]); }
    }
};

ConvStream::ConvStream(int kind) : s_(new State) { setKind(kind); }
ConvStream::~ConvStream() = default;
void ConvStream::setKind(int kind) { s_->kind = kind; reset(); }
void ConvStream::reset() {
    s_->trellis.reset(s_->kind);
    s_->n = 0;
    out_.clear();
}
void ConvStream::push(float a, float b) {
    s_->dec[s_->n++] = s_->trellis.step(a, b);
    if (s_->n < s_->dec.size()) return;
    uint8_t bits[kTraceback + kChunk];
    s_->trace(bits);
    out_.insert(out_.end(), bits, bits + kChunk);
    std::copy(s_->dec.begin() + kChunk, s_->dec.end(), s_->dec.begin());
    s_->n -= kChunk;
}
size_t ConvStream::pending() const { return s_->n; }
void ConvStream::peek(std::vector<uint8_t>& bits) const {
    bits.resize(s_->n);
    if (s_->n) s_->trace(bits.data());
}

// ---------------------------------------------------------------- U482C
// As the AX100 Golay convention: the length counts the (Reed-Solomon coded) block before the convolutional code.

namespace {

size_t u482cAirBytes(size_t len, int flags) { return flags & kU482cConv ? ((len * 8 + 6) * 2 + 7) / 8 : len; }

bool u482cField(const uint8_t* d, size_t& len, int& flags, int* errs) {
    const int v = golayDecode((uint32_t)((d[0] << 16) | (d[1] << 8) | d[2]), errs);
    if (v < 0) return false;
    len = (size_t)(v & 0xFF);
    flags = v & (kU482cConv | kU482cScrambler | kU482cRs);
    return len > (flags & kU482cRs ? (size_t)kRsParity : 0);
}

} // namespace

std::vector<uint8_t> u482cEncode(const std::vector<uint8_t>& packet, int flags) {
    flags &= kU482cConv | kU482cScrambler | kU482cRs;
    const size_t max = flags & kU482cRs ? (size_t)kRsMaxData : 255;
    std::vector<uint8_t> b(packet.begin(), packet.begin() + (ptrdiff_t)std::min(packet.size(), max));
    if (flags & kU482cRs) {
        uint8_t par[kRsParity];
        rsParity(b.data(), b.size(), par);
        b.insert(b.end(), par, par + kRsParity);
    }
    const size_t len = b.size();
    if (flags & kU482cScrambler) ccsdsRandomize(b.data(), b.size());
    if (flags & kU482cConv) {
        std::vector<uint8_t> bits;
        putBits(bits, b.data(), b.size());
        bits.insert(bits.end(), 6, 0);
        const std::vector<uint8_t> sym = convEncode(bits, ConvU482c);
        b = packBits(sym.data(), sym.size());
    }
    std::vector<uint8_t> v;
    putWord(v, kSyncU482c, 4);
    putWord(v, golayEncode((uint32_t)(len & 0xFF) | (uint32_t)flags), 3);
    v.insert(v.end(), b.begin(), b.end());
    return v;
}

namespace {

// block: the len bytes after any convolutional code
bool u482cBlock(std::vector<uint8_t>& block, int flags, std::vector<uint8_t>& packet, int& rsErr) {
    rsErr = -1;
    if (flags & kU482cScrambler) ccsdsRandomize(block.data(), block.size());
    if (flags & kU482cRs) {
        rsErr = rsDecode(block.data(), block.size());
        if (rsErr < 0) return false;
        block.resize(block.size() - kRsParity);
    }
    packet = block;
    return true;
}

bool u482cSoft(const float* soft, size_t len, int flags, std::vector<uint8_t>& packet, int& rsErr) {
    std::vector<uint8_t> bits;
    if (flags & kU482cConv) {
        if (!convViterbi(soft, (len * 8 + 6) * 2, ConvU482c, true, bits)) return false;
    } else {
        bits.resize(len * 8);
        for (size_t i = 0; i < bits.size(); i++) bits[i] = soft[i] > 0.f;
    }
    std::vector<uint8_t> block = packBits(bits.data(), len * 8);
    return u482cBlock(block, flags, packet, rsErr);
}

} // namespace

bool u482cDecode(const uint8_t* afterSync, size_t n, std::vector<uint8_t>& packet, int& rsErr, int& flags) {
    rsErr = -1;
    flags = 0;
    size_t len = 0;
    if (n < 3 || !u482cField(afterSync, len, flags, nullptr)) return false;
    const size_t air = u482cAirBytes(len, flags);
    if (n < 3 + air) return false;
    std::vector<uint8_t> bits;
    putBits(bits, afterSync + 3, air);
    std::vector<float> soft(bits.size());
    for (size_t i = 0; i < bits.size(); i++) soft[i] = bits[i] ? 1.f : -1.f;
    return u482cSoft(soft.data(), len, flags, packet, rsErr);
}

// ---------------------------------------------------------------- CCSDS concatenated

namespace {

bool concatValid(const ConcatParams& p) {
    return p.interleave >= 1 && p.interleave <= 8 && p.frameSize >= 1 && p.frameSize % p.interleave == 0 && p.frameSize / p.interleave <= kRsMaxData;
}

} // namespace

std::vector<uint8_t> ccsdsConcatEncode(const std::vector<uint8_t>& frame, const ConcatParams& p) {
    if (!concatValid(p)) return {};
    const size_t il = (size_t)p.interleave, k = (size_t)p.frameSize / il;
    std::vector<uint8_t> block(frame.begin(), frame.begin() + (ptrdiff_t)std::min(frame.size(), (size_t)p.frameSize));
    block.resize((size_t)p.blockBytes(), 0);
    for (size_t c = 0; c < il; c++) {
        std::vector<uint8_t> d(k);
        for (size_t i = 0; i < k; i++) d[i] = block[i * il + c];
        uint8_t par[kRsParity];
        if (p.dualBasis) rsParityDual(d.data(), k, par);
        else rsParity(d.data(), k, par);
        for (size_t i = 0; i < (size_t)kRsParity; i++) block[(size_t)p.frameSize + i * il + c] = par[i];
    }
    if (p.scrambler) ccsdsRandomize(block.data(), block.size());
    std::vector<uint8_t> air;
    putWord(air, kAsmCcsds, 4);
    air.insert(air.end(), block.begin(), block.end());
    air.insert(air.end(), 4, 0x55);                 // tail for the decoder's traceback
    std::vector<uint8_t> bits;
    putBits(bits, air.data(), air.size());
    if (p.differential)
        for (size_t i = 1; i < bits.size(); i++) bits[i] ^= bits[i - 1];   // NRZ-M
    return convEncode(bits, p.conv);
}

bool ccsdsConcatDecode(const uint8_t* block, const ConcatParams& p, std::vector<uint8_t>& frame, int& rsErr) {
    rsErr = -1;
    if (!concatValid(p)) return false;
    const size_t il = (size_t)p.interleave, n = (size_t)p.blockBytes() / il;
    std::vector<uint8_t> b(block, block + p.blockBytes());
    if (p.scrambler) ccsdsRandomize(b.data(), b.size());
    std::vector<uint8_t> out((size_t)p.frameSize), cw(n);
    int total = 0;
    for (size_t c = 0; c < il; c++) {
        for (size_t i = 0; i < n; i++) cw[i] = b[i * il + c];
        const int e = p.dualBasis ? rsDecodeDual(cw.data(), n) : rsDecode(cw.data(), n);
        if (e < 0) return false;
        total += e;
        for (size_t i = 0; i + kRsParity < n; i++) out[i * il + c] = cw[i];
    }
    frame = std::move(out);
    rsErr = total;
    return true;
}

// ---------------------------------------------------------------- USP

const uint8_t kUspSync[8] = {0x50, 0x72, 0xF6, 0x4B, 0x2D, 0x90, 0xB1, 0xF5};

namespace {

constexpr uint64_t kPlsShort = 0x719D83C953422DFAull, kPlsLong = 0x24C8D69C061778AFull;
constexpr int kUspShort = 48, kUspLong = 223;

int uspDataBytes(const float* pls) {
    float a = 0.f, b = 0.f;
    for (int i = 0; i < kUspPlsBits; i++) {
        a += (kPlsShort >> (63 - i)) & 1u ? pls[i] : -pls[i];
        b += (kPlsLong >> (63 - i)) & 1u ? pls[i] : -pls[i];
    }
    return a > b ? kUspShort : kUspLong;
}

} // namespace

std::vector<uint8_t> uspEncode(const std::vector<uint8_t>& ax25) {
    if (ax25.empty() || ax25.size() > (size_t)kUspLong - 4) return {};
    const int data = ax25.size() + 4 <= (size_t)kUspShort ? kUspShort : kUspLong;
    std::vector<uint8_t> b = {0, 0, (uint8_t)(ax25.size() & 0xFF), (uint8_t)(ax25.size() >> 8)};
    b.insert(b.end(), ax25.begin(), ax25.end());
    b.resize((size_t)data, 0);
    uint8_t par[kRsParity];
    rsParityDual(b.data(), b.size(), par);
    b.insert(b.end(), par, par + kRsParity);
    ccsdsRandomize(b.data(), b.size());
    std::vector<uint8_t> head(kUspSync, kUspSync + 8);
    putWord(head, data == kUspShort ? kPlsShort : kPlsLong, 8);
    std::vector<uint8_t> out, bits;
    putBits(out, head.data(), head.size());
    putBits(bits, b.data(), b.size());
    const std::vector<uint8_t> sym = convEncode(bits, ConvCcsds);
    out.insert(out.end(), sym.begin(), sym.end());
    return out;
}

bool uspDecode(const float* soft, size_t n, std::vector<uint8_t>& ax25, int& rsErr, int* dataLen) {
    rsErr = -1;
    if (n < (size_t)kUspPlsBits) return false;
    const int data = uspDataBytes(soft);
    if (dataLen) *dataLen = data;
    const size_t coded = (size_t)(data + kRsParity) * 16;
    if (n < kUspPlsBits + coded) return false;
    std::vector<uint8_t> bits;
    if (!convViterbi(soft + kUspPlsBits, coded, ConvCcsds, false, bits)) return false;
    std::vector<uint8_t> b = packBits(bits.data(), bits.size());
    ccsdsRandomize(b.data(), b.size());
    const int e = rsDecodeDual(b.data(), b.size());
    if (e < 0) return false;
    const size_t len = (size_t)b[2] | ((size_t)b[3] << 8);
    if (!len || len > (size_t)data - 4) return false;
    ax25.assign(b.begin() + 4, b.begin() + 4 + (ptrdiff_t)len);
    rsErr = e;
    return true;
}

// ---------------------------------------------------------------- NGHam

namespace {

constexpr int kNghamSizes = 7;
const uint32_t kNghamTag[kNghamSizes] = {0x3B49CD, 0x4DDA57, 0x76939A, 0x9BB4AE, 0xA0FD63, 0xD66EF9, 0xED2734};
const int kNghamPayload[kNghamSizes] = {28, 60, 92, 124, 156, 188, 220};
const int kNghamData[kNghamSizes] = {31, 63, 95, 127, 159, 191, 223};
const int kNghamWord[kNghamSizes] = {47, 79, 111, 159, 191, 223, 255};

int nghamSize(const uint8_t* tag) {
    const uint32_t t = ((uint32_t)tag[0] << 16) | ((uint32_t)tag[1] << 8) | tag[2];
    int best = -1, errs = 7;
    for (int i = 0; i < kNghamSizes; i++) {
        const int d = ones(t ^ kNghamTag[i]);
        if (d < errs) { errs = d; best = i; }
    }
    return best;
}

// header + payload + CRC at the start of a derandomised codeword
bool nghamParse(const std::vector<uint8_t>& cw, int size, std::vector<uint8_t>& payload, int* flags) {
    const int len = kNghamPayload[size] - (cw[0] & 0x1F);
    if (len < 0) return false;
    const uint16_t crc = (uint16_t)((cw[(size_t)len + 1] << 8) | cw[(size_t)len + 2]);
    if (crc16X25(cw.data(), (size_t)len + 1) != crc) return false;
    payload.assign(cw.begin() + 1, cw.begin() + 1 + len);
    if (flags) *flags = cw[0] >> 5;
    return true;
}

} // namespace

int nghamCodewordBytes(int sizeIndex) { return sizeIndex >= 0 && sizeIndex < kNghamSizes ? kNghamWord[sizeIndex] : 0; }

std::vector<uint8_t> nghamEncode(const std::vector<uint8_t>& payload, int flags, bool rs) {
    int size = 0;
    while (size < kNghamSizes && payload.size() > (size_t)kNghamPayload[size]) size++;
    if (size == kNghamSizes) return {};
    std::vector<uint8_t> cw = {(uint8_t)(((flags & 7) << 5) | ((kNghamPayload[size] - (int)payload.size()) & 0x1F))};
    cw.insert(cw.end(), payload.begin(), payload.end());
    putWord(cw, crc16X25(cw.data(), cw.size()), 2);
    cw.resize((size_t)kNghamData[size], 0);
    cw.resize((size_t)kNghamWord[size], 0);
    if (rs) rsParityN(cw.data(), (size_t)kNghamData[size], kNghamWord[size] - kNghamData[size], cw.data() + kNghamData[size]);
    ccsdsRandomize(cw.data(), cw.size());
    std::vector<uint8_t> v;
    putWord(v, kSyncNgham, 4);
    putWord(v, kNghamTag[size], 3);
    v.insert(v.end(), cw.begin(), cw.end());
    return v;
}

bool nghamDecode(const uint8_t* afterSync, size_t n, std::vector<uint8_t>& payload, int& rsErr, int* flags) {
    rsErr = -1;
    if (n < 3) return false;
    const int size = nghamSize(afterSync);
    if (size < 0 || n < 3 + (size_t)kNghamWord[size]) return false;
    std::vector<uint8_t> cw(afterSync + 3, afterSync + 3 + kNghamWord[size]);
    ccsdsRandomize(cw.data(), cw.size());
    const int nroots = kNghamWord[size] - kNghamData[size];
    std::vector<uint8_t> fixed = cw;
    const int e = rsDecodeN(fixed.data(), fixed.size(), nroots);
    if (nghamParse(cw, size, payload, flags)) { rsErr = e < 0 ? -1 : 0; return true; }
    if (e < 0 || !nghamParse(fixed, size, payload, flags)) return false;
    rsErr = e;
    return true;
}

// ---------------------------------------------------------------- Mobitex

namespace {

constexpr int kMobitexBlocks = 32, kMobitexData = 18, kMobitexWire = 30;

size_t mobitexHeader(int variant) { return variant == MobitexBeesat1 ? 3 : 11; }

// the XOR sequence, running over all the blocks of one frame
struct Whitener {
    unsigned s = 0x1FF;
    uint8_t byte() {
        uint8_t v = 0;
        for (int k = 0; k < 8; k++) {
            v = (uint8_t)((v << 1) | (s & 1u));
            s = (s >> 1) | ((unsigned)(ones(s & 0x22u) & 1) << 9);
        }
        return v;
    }
};

bool callsignOk(const uint8_t* c) {
    if (crc16Xmodem(c, 6) != (uint16_t)((c[6] << 8) | c[7])) return false;
    return std::all_of(c, c + 6, [](uint8_t v) { return v >= 0x20 && v < 0x7F; });
}

// flips up to depth bits of the callsign and its CRC; the number flipped, or -1
int repairCallsign(uint8_t* c, int depth) {
    if (callsignOk(c)) return 0;
    for (int want = 1; want <= std::min(depth, 2); want++)
        for (int i = 0; i < 64; i++) {
            c[i / 8] ^= (uint8_t)(0x80 >> (i % 8));
            if (want == 1) {
                if (callsignOk(c)) return 1;
            } else {
                for (int j = i + 1; j < 64; j++) {
                    c[j / 8] ^= (uint8_t)(0x80 >> (j % 8));
                    if (callsignOk(c)) return 2;
                    c[j / 8] ^= (uint8_t)(0x80 >> (j % 8));
                }
            }
            c[i / 8] ^= (uint8_t)(0x80 >> (i % 8));
        }
    return -1;
}

// control and callsign; false when the header cannot be a frame's
bool mobitexHead(const uint8_t* d, int variant, int callsignBits, uint8_t* control, uint8_t* call, int& errs) {
    errs = 0;
    for (int i = 0; i < 2; i++) {
        const int nibble = i ? d[2] & 0x0F : d[2] >> 4;
        const int r = mobitex::decode12((d[i] << 4) | nibble, control[i]);
        if (r > 1) return false;
        errs += r;
    }
    if (variant == MobitexBeesat1) return true;
    std::memcpy(call, d + 3, 8);
    const int flipped = repairCallsign(call, callsignBits);
    if (flipped < 0) return false;
    errs += flipped;
    return true;
}

int mobitexCount(uint8_t control0, int variant) { return variant == MobitexBeesat9 ? kMobitexBlocks : (control0 & 0x1F) + 1; }

} // namespace

size_t mobitexMaxBytes(int variant) { return mobitexHeader(variant) + (size_t)kMobitexBlocks * kMobitexWire; }

std::vector<uint8_t> mobitexEncode(const MobitexFrame& f, bool nx, int variant) {
    const int count = variant == MobitexBeesat9 ? kMobitexBlocks : std::max(1, std::min((int)f.blocks.size(), kMobitexBlocks));
    const uint8_t control[2] = {(uint8_t)((f.control[0] & 0xE0) | (count - 1)), f.control[1]};
    std::vector<uint8_t> v;
    putWord(v, nx ? kSyncMobitexNx : kSyncMobitex, 2);
    v.push_back(control[0]);
    v.push_back(control[1]);
    v.push_back((uint8_t)(((mobitex::encode12(control[0]) & 0x0F) << 4) | (mobitex::encode12(control[1]) & 0x0F)));
    if (variant != MobitexBeesat1) {
        std::string call = f.callsign.substr(0, 6);
        call.resize(6, ' ');
        v.insert(v.end(), call.begin(), call.end());
        putWord(v, crc16Xmodem((const uint8_t*)call.data(), 6), 2);
    }
    Whitener w;
    for (int b = 0; b < count; b++) {
        std::vector<uint8_t> d = (size_t)b < f.blocks.size() ? f.blocks[(size_t)b] : std::vector<uint8_t>();
        d.resize(kMobitexData, 0);
        putWord(d, crc16X25(d.data(), d.size()), 2);
        uint8_t air[kMobitexWire * 8] = {};
        for (int i = 0; i < kMobitexWire * 8; i++)
            air[mobitex::interleaveIndex(i)] = (uint8_t)((mobitex::encode12(d[(size_t)(i / 12)]) >> (11 - i % 12)) & 1);
        for (uint8_t byte : packBits(air, kMobitexWire * 8)) v.push_back((uint8_t)(byte ^ w.byte()));
    }
    return v;
}

bool mobitexDecode(const uint8_t* afterSync, size_t n, int variant, MobitexFrame& f, int callsignBits) {
    const size_t head = mobitexHeader(variant);
    f = MobitexFrame();
    uint8_t call[8] = {};
    if (n < head || !mobitexHead(afterSync, variant, callsignBits, f.control, call, f.bitErrors)) return false;
    const int count = mobitexCount(f.control[0], variant);
    if (n < head + (size_t)count * kMobitexWire) return false;
    Whitener w;
    uint32_t bad = 0;
    int good = 0;
    for (int b = 0; b < count; b++) {
        uint8_t wire[kMobitexWire];
        for (int i = 0; i < kMobitexWire; i++) wire[i] = (uint8_t)(afterSync[head + (size_t)(b * kMobitexWire + i)] ^ w.byte());
        uint8_t d[kMobitexData + 2];
        for (int j = 0; j < kMobitexData + 2; j++) {
            int cw = 0;
            for (int k = 0; k < 12; k++) {
                const int pos = mobitex::interleaveIndex(j * 12 + k);
                cw = (cw << 1) | ((wire[pos / 8] >> (7 - pos % 8)) & 1);
            }
            if (mobitex::decode12(cw, d[j]) == 1) f.bitErrors++;
        }
        const bool ok = crc16X25(d, kMobitexData) == (uint16_t)((d[kMobitexData] << 8) | d[kMobitexData + 1]);
        if (ok) good++;
        else bad |= 1u << b;
        f.blocks.emplace_back(d, d + kMobitexData);
        f.blockOk.push_back(ok);
    }
    if (!good) return false;
    f.reframed.assign(f.control, f.control + 2);
    if (variant != MobitexBeesat1) {
        f.callsign.assign((const char*)call, 6);
        f.callsign.erase(f.callsign.find_last_not_of(' ') + 1);
        f.reframed.insert(f.reframed.end(), call, call + 8);
    }
    for (const auto& b : f.blocks) f.reframed.insert(f.reframed.end(), b.begin(), b.end());
    f.reframed.push_back(0xAA);
    for (int k = 0; k < 4; k++) f.reframed.push_back((uint8_t)(bad >> (8 * k)));
    f.reframed.push_back(0xBB);
    return true;
}

// ---------------------------------------------------------------- the hunter

namespace {

enum class Kind { U482c, Ngham, Usp, Mobitex };
constexpr size_t kRing = 8192;                      // longer than the longest frame (Mobitex, 7768 bits)
constexpr size_t kMaxCandidates = 64;
constexpr size_t kMaxBlocks = 8;                    // concatenated blocks open at once on one path

} // namespace

struct MoreHunter::Impl {
    struct Candidate {
        Kind kind;
        bool inverted, nx;
        int syncErrors;
        uint64_t start;                             // index of the first bit after the sync word
        size_t head;                                // bits needed to know the length
        size_t need = 0;                            // bits of the whole frame, 0 while unknown
    };
    // a block of the concatenated code being collected behind an attached sync marker
    struct Block {
        uint64_t syncBit;
        bool inverted;
        std::vector<uint8_t> bits;
    };
    // the concatenated code, once for each way of pairing the channel symbols
    struct Path {
        ConvStream conv;
        uint64_t decoded = 0;                       // bits taken out of conv so far
        uint32_t reg = 0;
        uint8_t last = 0;
        std::vector<Block> blocks;                  // oldest first
        float held = 0.f;
        bool haveHeld = false;
    };

    MoreHunter& self;
    MoreConfig cfg;
    std::array<float, kRing> ring{};
    uint64_t pos = 0, reg = 0;
    std::vector<Candidate> cand;
    Path path[2];

    explicit Impl(MoreHunter& h) : self(h) {}

    void reset() {
        pos = 0;
        reg = 0;
        cand.clear();
        for (Path& p : path) {
            p.conv.setKind(cfg.concatParams.conv);
            p.decoded = 0;
            p.reg = 0;
            p.last = 0;
            p.blocks.clear();
            p.haveHeld = false;
        }
    }

    void deliver(MoreFrame& m) {
        self.frames++;
        if (self.onFrame) self.onFrame(m);
    }

    // ---- sync words in the channel bits

    void add(Kind kind, uint64_t word, int bits, int maxErrors, size_t head, bool nx) {
        const uint64_t mask = bits == 64 ? ~0ull : (1ull << bits) - 1;
        if (pos + 1 < (uint64_t)bits) return;
        int errs = ones((reg ^ word) & mask);
        const bool inverted = errs > bits / 2;
        if (inverted) errs = bits - errs;
        if (errs > maxErrors) return;
        self.syncs++;
        if (cand.size() >= kMaxCandidates) cand.erase(cand.begin());
        cand.push_back({kind, inverted, nx, errs, pos + 1, head});
    }

    void hunt() {
        if (cfg.u482c) add(Kind::U482c, kSyncU482c, 32, cfg.syncErrU482c, 24, false);
        if (cfg.ngham) add(Kind::Ngham, kSyncNgham, 32, cfg.syncErrNgham, 24, false);
        if (cfg.usp) {
            uint64_t w = 0;
            for (uint8_t b : kUspSync) w = (w << 8) | b;
            add(Kind::Usp, w, 64, cfg.syncErrUsp, kUspPlsBits, false);
        }
        if (cfg.mobitex) {
            const size_t head = mobitexHeader(cfg.mobitexVariant) * 8;
            add(Kind::Mobitex, kSyncMobitex, 16, cfg.syncErrMobitex, head, false);
            add(Kind::Mobitex, kSyncMobitexNx, 16, cfg.syncErrMobitex, head, true);
        }
    }

    std::vector<float> softOf(const Candidate& c, size_t n) const {
        std::vector<float> v(n);
        for (size_t i = 0; i < n; i++) {
            const float s = ring[(c.start + i) % kRing];
            v[i] = c.inverted ? -s : s;
        }
        return v;
    }
    static std::vector<uint8_t> bytesOf(const std::vector<float>& soft) {
        std::vector<uint8_t> bits(soft.size());
        for (size_t i = 0; i < soft.size(); i++) bits[i] = soft[i] > 0.f;
        return packBits(bits.data(), bits.size());
    }

    // the length from the header; false drops the candidate
    bool measure(Candidate& c) {
        const std::vector<float> soft = softOf(c, c.head);
        const std::vector<uint8_t> h = bytesOf(soft);
        switch (c.kind) {
        case Kind::U482c: {
            size_t len = 0;
            int flags = 0, errs = 0;
            if (!u482cField(h.data(), len, flags, &errs)) return false;
            // without Reed-Solomon nothing checks the packet, so ask for an almost clean sync word and length field
            if (!(flags & kU482cRs) && (c.syncErrors > 1 || errs > 1)) return false;
            c.need = 24 + u482cAirBytes(len, flags) * 8;
            return true;
        }
        case Kind::Ngham: {
            const int size = nghamSize(h.data());
            if (size < 0) return false;
            c.need = 24 + (size_t)kNghamWord[size] * 8;
            return true;
        }
        case Kind::Usp:
            c.need = kUspPlsBits + (size_t)(uspDataBytes(soft.data()) + kRsParity) * 16;
            return true;
        case Kind::Mobitex: {
            uint8_t control[2], call[8];
            int errs = 0;
            if (!mobitexHead(h.data(), cfg.mobitexVariant, 2, control, call, errs)) return false;
            c.need = c.head + (size_t)mobitexCount(control[0], cfg.mobitexVariant) * kMobitexWire * 8;
            return true;
        }
        }
        return false;
    }

    bool finish(const Candidate& c, MoreFrame& m) {
        const std::vector<float> soft = softOf(c, c.need);
        m.inverted = c.inverted;
        m.bitPos = c.start - 1;
        switch (c.kind) {
        case Kind::U482c: {
            const std::vector<uint8_t> h = bytesOf(std::vector<float>(soft.begin(), soft.begin() + 24));
            size_t len = 0;
            int flags = 0;
            if (!u482cField(h.data(), len, flags, nullptr) || !u482cSoft(soft.data() + 24, len, flags, m.data, m.rsErrors)) return false;
            m.framing = U482c;
            m.name = "U482C";
            m.how = "Golay";
            if (flags & kU482cConv) m.how += " + Viterbi";
            if (flags & kU482cRs) m.how += " + Reed-Solomon";
            return true;
        }
        case Kind::Ngham: {
            const std::vector<uint8_t> b = bytesOf(soft);
            if (!nghamDecode(b.data(), b.size(), m.data, m.rsErrors)) return false;
            m.framing = Ngham;
            m.name = "NGHam";
            m.how = m.rsErrors >= 0 ? "Reed-Solomon + CRC-16" : "CRC-16";
            return true;
        }
        case Kind::Usp: {
            int len = 0;
            if (!uspDecode(soft.data(), soft.size(), m.data, m.rsErrors, &len)) return false;
            m.framing = Usp;
            m.name = "USP";
            m.how = "Viterbi + Reed-Solomon (" + std::to_string(len) + " byte block)";
            return true;
        }
        case Kind::Mobitex: {
            const std::vector<uint8_t> b = bytesOf(soft);
            MobitexFrame f;
            if (!mobitexDecode(b.data(), b.size(), cfg.mobitexVariant, f)) return false;
            m.framing = Mobitex;
            m.name = cfg.mobitexVariant == MobitexBeesat1 ? "BEESAT-1" : cfg.mobitexVariant == MobitexBeesat9 ? "BEESAT-9" : c.nx ? "Mobitex-NX" : "Mobitex";
            m.data = f.reframed;
            m.callsign = f.callsign;
            m.blocksAll = (int)f.blockOk.size();
            m.blocksOk = (int)std::count(f.blockOk.begin(), f.blockOk.end(), true);
            m.how = "FEC + CRC-16 (" + std::to_string(m.blocksOk) + " of " + std::to_string(m.blocksAll) + " blocks)";
            return true;
        }
        }
        return false;
    }

    void advance() {
        for (size_t i = 0; i < cand.size();) {
            Candidate& c = cand[i];
            const uint64_t have = pos + 1 - c.start;
            if (!c.need && have >= c.head && !measure(c)) { cand.erase(cand.begin() + (ptrdiff_t)i); continue; }
            if (!c.need || have < c.need) { i++; continue; }
            const Candidate done = c;
            cand.erase(cand.begin() + (ptrdiff_t)i);
            MoreFrame m;
            if (!finish(done, m)) { self.failed++; continue; }
            // sync words found inside this frame mean nothing
            const uint64_t end = done.start + done.need;
            cand.erase(std::remove_if(cand.begin(), cand.end(), [&](const Candidate& o) { return o.start > done.start && o.start <= end; }), cand.end());
            deliver(m);
            i = 0;
        }
    }

    // ---- the concatenated code

    // The marker is searched for all the time, also behind an earlier one: a chance match in noise or idle must not hide the
    // marker of a frame that follows within one block. Reed-Solomon tells which start was real.
    void finishConcat(int offset, const Block& b) {
        MoreFrame m;
        const std::vector<uint8_t> block = packBits(b.bits.data(), b.bits.size());
        const bool ok = ccsdsConcatDecode(block.data(), cfg.concatParams, m.data, m.rsErrors);
        std::fprintf(stderr, "concat: path %d sync at %llu inverted %d: %s\n", offset, (unsigned long long)b.syncBit, (int)b.inverted, ok ? "ok" : "failed");
        if (!ok) { self.failed++; return; }
        m.framing = CcsdsConcat;
        m.name = "CCSDS concatenated";
        m.how = "Viterbi + Reed-Solomon";
        m.inverted = b.inverted;
        m.bitPos = b.syncBit * 2 + 1 + (uint64_t)offset;
        path[offset].blocks.clear();                // whatever else started was inside this frame
        deliver(m);
    }

    // finishes the oldest block (its own copy: finishConcat changes the list)
    void finishOldest(int offset) {
        Path& p = path[offset];
        const Block b = std::move(p.blocks.front());
        p.blocks.erase(p.blocks.begin());
        finishConcat(offset, b);
    }

    void decodedBit(int offset, uint8_t raw) {
        Path& p = path[offset];
        const uint8_t bit = cfg.concatParams.differential ? (uint8_t)(raw ^ p.last) : raw;
        p.last = raw;
        const uint64_t index = p.decoded++;
        const size_t size = (size_t)cfg.concatParams.blockBytes() * 8;
        for (Block& b : p.blocks) b.bits.push_back((uint8_t)(bit ^ (b.inverted ? 1 : 0)));
        if (!p.blocks.empty() && p.blocks.front().bits.size() == size) finishOldest(offset);
        p.reg = (p.reg << 1) | bit;
        if (index < 31) return;
        int errs = ones(p.reg ^ kAsmCcsds);
        const bool inverted = errs > 16;
        if (inverted) errs = 32 - errs;
        if (errs > cfg.syncErrConcat) return;
        self.syncs++;
        std::fprintf(stderr, "concat: path %d marker at %llu, %d errors, %zu open\n", offset, (unsigned long long)index, errs, p.blocks.size());
        if (p.blocks.size() >= kMaxBlocks) p.blocks.erase(p.blocks.begin());
        p.blocks.push_back({index, inverted, {}});
    }

    void concat(float soft) {
        for (int offset = 0; offset < 2; offset++) {
            Path& p = path[offset];
            if (pos < (uint64_t)offset) continue;
            if (!p.haveHeld) { p.held = soft; p.haveHeld = true; continue; }
            p.haveHeld = false;
            p.conv.push(p.held, soft);
            std::vector<uint8_t>& out = p.conv.out();
            for (uint8_t b : out) decodedBit(offset, b);
            out.clear();
            // do not wait for the whole traceback once a block has 32 bits behind it: the stream may stop there
            while (!p.blocks.empty()) {
                const size_t left = (size_t)cfg.concatParams.blockBytes() * 8 - p.blocks.front().bits.size();
                if (p.conv.pending() < left + 32) break;
                std::vector<uint8_t> tail;
                p.conv.peek(tail);
                uint8_t last = p.last;
                Block& f = p.blocks.front();
                for (size_t i = 0; i < left; i++) {
                    const uint8_t bit = cfg.concatParams.differential ? (uint8_t)(tail[i] ^ last) : tail[i];
                    last = tail[i];
                    f.bits.push_back((uint8_t)(bit ^ (f.inverted ? 1 : 0)));
                }
                finishOldest(offset);
            }
        }
    }

    void push(float soft) {
        ring[pos % kRing] = soft;
        reg = (reg << 1) | (soft > 0.f ? 1u : 0u);
        advance();
        hunt();
        if (cfg.concat && concatValid(cfg.concatParams)) concat(soft);
        pos++;
    }
};

MoreHunter::MoreHunter() : p_(new Impl(*this)) { p_->reset(); }
MoreHunter::~MoreHunter() = default;
void MoreHunter::configure(const MoreConfig& c) { p_->cfg = c; p_->reset(); }
const MoreConfig& MoreHunter::config() const { return p_->cfg; }
void MoreHunter::reset() { p_->reset(); }
void MoreHunter::push(float soft) { p_->push(soft); }
bool MoreHunter::busy() const {
    for (const auto& c : p_->cand)
        if (c.need) return true;
    return !p_->path[0].blocks.empty() || !p_->path[1].blocks.empty();
}

} // namespace cubesat
} // namespace dect2
