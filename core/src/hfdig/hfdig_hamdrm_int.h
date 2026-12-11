// HamDRM internals shared by the decoder (hfdig_hamdrm.cpp) and the test transmitter (hfdig_hamdrm_gen.cpp): the on-air format of QSSTV /
// EasyPal digital SSTV (carriers, pilots, FAC, multilevel code, packets, MOT objects, Reed-Solomon files) and the 8 <-> 12 kHz resampler.
// The format follows QSSTV 9.5.8 (Johan Maes ON4QZ), whose DRM code comes from Dream (TU Darmstadt, Volker Fischer et al.) and RXAMADRM
// (Ties Bos PA0MBO); the Reed-Solomon file wrapper is QSSTV's use of the code by Phil Karn KA9Q. GPL; see THIRD_PARTY.md.
#pragma once
#include "dect2/drm/drm_defs.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/common/ring.h"
#include "hfdig_hamdrm_tables.h"
#include "hfdig_usb.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>
#include "dect2/common/mathconst.h"

namespace dect2 { namespace hamdrm {

constexpr double kRate = 12000.0;        // the OFDM runs at 12 kHz, where the symbol timing is in whole samples
constexpr double kCarrier0Hz = 350.0;    // audio frequency of carrier 0; carrier k is k spacings above it
constexpr double kMixHz = 1600.0;        // the receiver's first down-conversion (middle of the band)
constexpr int kModes = 3;
constexpr int kLongDepth = 5;            // cell interleaver depth in frames, long (short: 1)
constexpr int kFacCells = tab::kFacCells, kFacBits = 48;

struct Geometry {
    int mode = 1, occ = 1;
    int tu = 0, tg = 0, ns = 0;
    int kmin = 0, kmax = 0;
    int ti = 0;                          // the scattered pilots repeat every ti symbols
    double spacing = 0;
    int len() const { return tu + tg; }
};

inline Geometry geometry(int mode, int occ) {
    Geometry g;
    g.mode = mode; g.occ = occ;
    g.tu = mode == 0 ? 288 : mode == 1 ? 256 : 160;
    g.tg = mode == 0 ? 32 : mode == 1 ? 64 : 80;
    g.ns = mode == 2 ? 20 : 15;
    g.ti = mode == 0 ? 5 : mode == 1 ? 3 : 4;
    g.kmin = tab::kKmin[mode];
    g.kmax = tab::kKmax[occ][mode];
    g.spacing = kRate / g.tu;
    return g;
}

// the cells of one transmission frame (the three frames of a superframe are laid out the same way)
struct Layout {
    Geometry g;
    std::vector<cf32> pilot;                              // [symbol][carrier - kmin], zero where there is none
    std::vector<std::pair<int, int>> fac, msc, timeRef;   // (symbol, carrier) in transmission order
    std::vector<int> freqRef;                             // carriers that have a pilot in every symbol
    bool isPilot(int s, int k) const { return pilot[(size_t)(s * (g.kmax - g.kmin + 1) + k - g.kmin)] != cf32(0, 0); }
    cf32 pilotAt(int s, int k) const { return pilot[(size_t)(s * (g.kmax - g.kmin + 1) + k - g.kmin)]; }
};

inline cf32 polar1024(float amp, int phase) {
    const double a = 2 * hfdig::kPi * phase / 1024.0;
    return cf32((float)(amp * std::cos(a)), (float)(amp * std::sin(a)));
}

inline Layout makeLayout(int mode, int occ) {
    Layout L;
    L.g = geometry(mode, occ);
    const Geometry& g = L.g;
    const int W = g.kmax - g.kmin + 1;
    const int* fac = mode == 0 ? tab::kFacA : mode == 1 ? tab::kFacB : tab::kFacE;
    const int* tp = mode == 0 ? tab::kTimeA : mode == 1 ? tab::kTimeB : tab::kTimeE;
    const int ntp = mode == 0 ? 16 : mode == 1 ? 15 : 8;
    const int* fp = mode == 0 ? tab::kFreqA : mode == 1 ? tab::kFreqB : tab::kFreqE;
    const int* sc = mode == 0 ? tab::kScatConstA : mode == 1 ? tab::kScatConstB : tab::kScatConstE;
    const int* Wt = mode == 0 ? tab::kWA : mode == 1 ? tab::kWB : tab::kWE;
    const int* Zt = mode == 0 ? tab::kZA : mode == 1 ? tab::kZB : tab::kZE;
    const int* boost = (mode == 0 ? tab::kBoostA : mode == 1 ? tab::kBoostB : tab::kBoostE) + occ * tab::kBoosted;
    const int Q = mode == 0 ? tab::kQA : mode == 1 ? tab::kQB : tab::kQE;
    const int cols = mode == 0 ? 3 : 5;
    const int fi = mode == 0 ? 4 : mode == 1 ? 2 : 1;
    const int x = sc[0], y = sc[1], k0 = sc[2];
    L.pilot.assign((size_t)(g.ns * W), cf32(0, 0));
    for (int i = 0; i < tab::kFreqPilots; i++) L.freqRef.push_back(fp[2 * i]);
    for (int s = 0; s < g.ns; s++)
        for (int k = g.kmin; k <= g.kmax; k++) {
            cf32 v(0, 0);
            // scattered pilots; the time and frequency references below take precedence
            const int first = (fi + 1) / 2 + fi * (s % g.ti);
            if (k >= first && (k - first) % (fi * g.ti) == 0) {
                const int n = s % y, m = s / y, p = (k - k0 - n * x) / (x * y);
                const int phase = (4 * Zt[n * cols + m] + p * Wt[n * cols + m] + p * p * (1 + s) * Q) % 1024;
                bool b = false;
                for (int i = 0; i < tab::kBoosted; i++) b |= boost[i] == k;
                v = polar1024(b ? 2.f : 1.41421356f, (phase + 1024) % 1024);
            }
            if (s == 0)
                for (int i = 0; i < ntp; i++)
                    if (tp[2 * i] == k) { v = polar1024(1.41421356f, tp[2 * i + 1]); L.timeRef.push_back({s, k}); }
            for (int i = 0; i < tab::kFreqPilots; i++)
                if (fp[2 * i] == k) {
                    const bool flip = mode == 2 && i != tab::kFreqPilots - 1 && (s & 1);
                    v = polar1024(1.41421356f, (fp[2 * i + 1] + (flip ? 512 : 0)) % 1024);
                }
            L.pilot[(size_t)(s * W + k - g.kmin)] = v;
            bool isFac = false;
            for (int i = 0; i < kFacCells; i++) isFac |= fac[2 * i] == s && fac[2 * i + 1] == k;
            if (isFac) L.fac.push_back({s, k});
            else if (v == cf32(0, 0)) L.msc.push_back({s, k});
        }
    return L;
}

inline const Layout& layoutOf(int mode, int occ) {
    static const Layout all[kModes][2] = {{makeLayout(0, 0), makeLayout(0, 1)}, {makeLayout(1, 0), makeLayout(1, 1)}, {makeLayout(2, 0), makeLayout(2, 1)}};
    return all[mode][occ];
}

// multilevel code of the data cells: qam 0 4-QAM, 1 16-QAM, 2 64-QAM; prot 0 high, 1 normal (4-QAM has the one rate)
inline drm::MlcParams mscParams(int qam, int prot, int cells) {
    static const int r16[2][2][2] = {{{1, 3}, {2, 3}}, {{1, 2}, {3, 4}}};
    static const int r64[2][3][2] = {{{1, 4}, {1, 2}, {3, 4}}, {{1, 3}, {2, 3}, {4, 5}}};
    drm::MlcParams p;
    p.levels = qam + 1;
    for (int l = 0; l < p.levels; l++) {
        p.rxB[l] = qam == 0 ? 3 : qam == 1 ? r16[prot][l][0] : r64[prot][l][0];
        p.ryB[l] = qam == 0 ? 5 : qam == 1 ? r16[prot][l][1] : r64[prot][l][1];
    }
    p.n1 = 0; p.n2 = cells;
    return p;
}

inline const drm::MlcCode& facCode() {
    static const drm::MlcCode c = [] { drm::MlcParams p; p.levels = 1; p.rxB[0] = 3; p.ryB[0] = 5; p.n2 = kFacCells; p.fac = true; return drm::MlcCode(p); }();
    return c;
}

// energy dispersal (FAC and data)
inline void scramble(uint8_t* bits, size_t n) {
    std::vector<uint8_t> p(n);
    drm::prbs(p.data(), n);
    for (size_t i = 0; i < n; i++) bits[i] ^= p[i];
}

// fast access channel: the parameters of the transmission and three characters of the callsign per frame
struct Fac { int frame = 0, occ = 0, shortIl = 0, qam = 0, prot = 0; char call[3] = {0, 0, 0}; };
constexpr int kFrameIdBits[3] = {3, 1, 2};
inline void facBits(const Fac& f, uint8_t* b /* kFacBits */) {
    std::memset(b, 0, kFacBits);
    int n = 0;
    auto put = [&](uint32_t v, int bits) { for (int i = bits - 1; i >= 0; i--) b[n++] = (uint8_t)((v >> i) & 1); };
    put((uint32_t)kFrameIdBits[f.frame], 2);
    put((uint32_t)f.occ, 1);
    put((uint32_t)f.shortIl, 1);
    put(f.qam == 2 ? 0u : 1u, 1);
    put((uint32_t)f.prot, 1);
    put(1, 1);                            // a data service
    put(0, 2);                            // packet id
    put(f.qam == 0 ? 1u : 0u, 1);
    for (char c : f.call) put((uint32_t)(c & 127), 7);
    n = 40;
    put(drm::crc8(b, 40), 8);
}
inline bool facParse(const uint8_t* b, Fac& f) {
    auto get = [&](int at, int bits) { uint32_t v = 0; for (int i = 0; i < bits; i++) v = (v << 1) | b[at + i]; return v; };
    if (drm::crc8(b, 40) != get(40, 8)) return false;
    const int id = (int)get(0, 2);
    if (id == 0) return false;
    f.frame = id == 3 ? 0 : id == 1 ? 1 : 2;
    f.occ = (int)get(2, 1);
    f.shortIl = (int)get(3, 1);
    f.qam = get(4, 1) == 0 ? 2 : get(9, 1) ? 0 : 1;
    f.prot = (int)get(5, 1);
    for (int i = 0; i < 3; i++) f.call[i] = (char)get(10 + 7 * i, 7);
    return get(6, 1) == 1;                // data services only (HamDRM digital voice is not a file)
}

// one packet per frame: [first, last, packet id, padded, continuity] data CRC-16
inline std::vector<uint8_t> makePacket(const uint8_t* d, size_t n, bool first, bool last, int continuity, int packetBytes) {
    std::vector<uint8_t> p((size_t)packetBytes, 0);
    const size_t room = (size_t)packetBytes - 3;
    const bool padded = n < room;
    p[0] = (uint8_t)((first ? 0x80 : 0) | (last ? 0x40 : 0) | (padded ? 0x08 : 0) | (continuity & 7));
    if (padded) p[1] = (uint8_t)n;
    std::copy(d, d + n, p.begin() + (padded ? 2 : 1));
    const uint32_t c = drm::crc16Bytes(p.data(), (size_t)packetBytes - 2);
    p[(size_t)packetBytes - 2] = (uint8_t)(c >> 8); p[(size_t)packetBytes - 1] = (uint8_t)c;
    return p;
}

// MOT data group: type 3 the header, 4 the body
struct Group { int type = 0; uint16_t tid = 0; int seg = 0; bool last = false; std::vector<uint8_t> data; };
constexpr int kGroupHeader = 3, kGroupBody = 4;

inline std::vector<uint8_t> packGroup(const Group& g, int continuity) {
    const size_t n = g.data.size();
    std::vector<uint8_t> b = {(uint8_t)(0x70 | g.type), (uint8_t)((continuity & 15) << 4),
                              (uint8_t)((g.last ? 0x80 : 0) | (g.seg >> 8)), (uint8_t)g.seg, 0x12, (uint8_t)(g.tid >> 8), (uint8_t)g.tid,
                              (uint8_t)(n >> 8), (uint8_t)n};
    b.insert(b.end(), g.data.begin(), g.data.end());
    const uint32_t c = drm::crc16Bytes(b.data(), b.size());
    b.push_back((uint8_t)(c >> 8)); b.push_back((uint8_t)c);
    return b;
}
inline bool parseGroup(const std::vector<uint8_t>& b, Group& g) {
    const size_t P = b.size();
    if (P < 4 || !(b[0] & 0x40)) return false;
    if (drm::crc16Bytes(b.data(), P - 2) != (uint32_t)((uint32_t)b[P - 2] << 8 | b[P - 1])) return false;
    g.type = b[0] & 15;
    size_t at = 2 + ((b[0] & 0x80) ? 2 : 0);
    const size_t end = P - 2;
    if (!(b[0] & 0x20) || !(b[0] & 0x10) || at + 3 > end) return false;
    g.last = (b[at] & 0x80) != 0;
    g.seg = (b[at] & 0x7F) << 8 | b[at + 1];
    at += 2;
    const int ua = b[at++];
    const size_t ulen = (size_t)(ua & 15);
    if (!(ua & 0x10) || ulen < 2 || at + ulen + 2 > end) return false;
    g.tid = (uint16_t)(b[at] << 8 | b[at + 1]);
    at += ulen;
    const size_t n = (size_t)((b[at] & 0x1F) << 8 | b[at + 1]);
    at += 2;
    if (at + n > end) return false;
    g.data.assign(b.begin() + (long)at, b.begin() + (long)(at + n));
    return true;
}

// MOT header: body size (28 bits), header size (13), content type (6), subtype (9), then parameters; 12 = the content name
inline std::vector<uint8_t> headerData(size_t bodySize, const std::string& name) {
    const std::string nm = name.substr(0, 80);
    const size_t hsize = 7 + 5 + 2 + 3 + nm.size();
    const uint64_t core = (uint64_t)bodySize << 28 | (uint64_t)hsize << 15 | (uint64_t)2 << 9 | 1;
    std::vector<uint8_t> h;
    for (int i = 6; i >= 0; i--) h.push_back((uint8_t)(core >> (8 * i)));
    h.insert(h.end(), {0x85, 0, 0, 0, 0, 0x46, 0, 0xCC, (uint8_t)(nm.size() + 1), 0});
    h.insert(h.end(), nm.begin(), nm.end());
    return h;
}
struct Header { size_t bodySize = 0; std::string name; };
inline bool parseHeader(const std::vector<uint8_t>& h, Header& o) {
    if (h.size() < 7) return false;
    uint64_t core = 0;
    for (int i = 0; i < 7; i++) core = core << 8 | h[(size_t)i];
    o.bodySize = (size_t)(core >> 28);
    for (size_t i = 7; i < h.size();) {
        const int pli = h[i] >> 6, id = h[i] & 63;
        i++;
        size_t n = pli == 1 ? 1 : pli == 2 ? 4 : 0;
        if (pli == 3) {
            if (i >= h.size()) break;
            n = h[i] & 127;
            if (h[i] & 128) { if (i + 1 >= h.size()) break; n = n << 8 | h[i + 1]; i++; }
            i++;
        }
        if (i + n > h.size()) break;
        if (id == 12 && n >= 1) {
            o.name.assign(h.begin() + (long)i + 1, h.begin() + (long)(i + n));
            for (char& c : o.name) if ((unsigned char)c < 32 || (unsigned char)c > 126 || c == '/' || c == '\\') c = '_';
        }
        i += n;
    }
    return true;
}

// ---- Reed-Solomon files (name.rs1 .. name.rs4): RS(255,k), the code words byte interleaved over the whole file
inline int rsDataBytes(const std::string& name) {
    if (name.size() < 4 || name.compare(name.size() - 4, 3, ".rs") != 0) return 0;
    const char c = name.back();
    return c == '1' ? 224 : c == '2' ? 192 : c == '3' ? 160 : c == '4' ? 128 : 0;
}

// GF(256) with x^8 + x^4 + x^3 + x^2 + 1, roots alpha^1 .. alpha^(255 - k); m[j] is the coefficient of x^j. eras: positions j.
inline bool rsDecodeBlock(uint8_t* m, int k, const std::vector<int>& eras) {
    struct Gf {
        uint8_t exp[512], log[256];
        Gf() {
            int x = 1;
            for (int i = 0; i < 255; i++) { exp[i] = (uint8_t)x; log[x] = (uint8_t)i; x <<= 1; if (x & 0x100) x ^= 0x11D; }
            for (int i = 255; i < 512; i++) exp[i] = exp[i - 255];
            log[0] = 0;
        }
        uint8_t mul(uint8_t a, uint8_t b) const { return a && b ? exp[log[a] + log[b]] : 0; }
        uint8_t div(uint8_t a, uint8_t b) const { return a ? exp[(log[a] + 255 - log[b]) % 255] : 0; }
    };
    static const Gf G;
    const int R = 255 - k, ne = (int)eras.size();
    if (ne > R) return false;
    std::vector<uint8_t> S((size_t)R), lam((size_t)R + 1, 0), b, t((size_t)R + 1), om((size_t)R, 0);
    bool zero = true;
    for (int i = 0; i < R; i++) {
        uint8_t s = 0;
        for (int j = 254; j >= 0; j--) s = (uint8_t)(G.mul(s, G.exp[i + 1]) ^ m[j]);
        S[(size_t)i] = s; zero &= s == 0;
    }
    if (zero) return true;
    lam[0] = 1;
    for (int e = 0; e < ne; e++) for (int i = e + 1; i > 0; i--) lam[(size_t)i] ^= G.mul(lam[(size_t)i - 1], G.exp[eras[(size_t)e]]);
    b = lam;
    auto shift = [&] { for (int i = R; i > 0; i--) b[(size_t)i] = b[(size_t)i - 1]; b[0] = 0; };
    int L = ne;
    for (int r = ne + 1; r <= R; r++) {
        uint8_t d = 0;
        for (int i = 0; i < r; i++) d ^= G.mul(lam[(size_t)i], S[(size_t)(r - i - 1)]);
        if (d == 0) { shift(); continue; }
        t[0] = lam[0];
        for (int i = 1; i <= R; i++) t[(size_t)i] = (uint8_t)(lam[(size_t)i] ^ G.mul(d, b[(size_t)i - 1]));
        if (2 * L <= r + ne - 1) {
            L = r + ne - L;
            for (int i = 0; i <= R; i++) b[(size_t)i] = G.div(lam[(size_t)i], d);
        } else shift();
        lam = t;
    }
    int deg = 0;
    for (int i = 0; i <= R; i++) if (lam[(size_t)i]) deg = i;
    for (int i = 0; i < R; i++) for (int j = 0; j <= i; j++) om[(size_t)i] ^= G.mul(S[(size_t)j], lam[(size_t)(i - j)]);
    int found = 0;
    for (int pos = 0; pos < 255; pos++) {
        const int inv = (255 - pos) % 255;
        auto at = [&](int i) { return G.exp[(inv * i) % 255]; };   // (1 / X)^i
        uint8_t v = 0;
        for (int i = 0; i <= deg; i++) v ^= G.mul(lam[(size_t)i], at(i));
        if (v) continue;
        found++;
        uint8_t num = 0, den = 0;
        for (int i = 0; i < R; i++) num ^= G.mul(om[(size_t)i], at(i));
        for (int i = 1; i <= deg; i += 2) den ^= G.mul(lam[(size_t)i], at(i - 1));
        if (!den) return false;
        m[pos] ^= G.div(num, den);
    }
    return found == deg;
}

// the received RS file (missing[i] != 0: byte i was never received) back to the original file and its extension
inline bool rsFileDecode(const std::vector<uint8_t>& in, const std::vector<uint8_t>& missing, int k, std::vector<uint8_t>& out, std::string& ext) {
    const size_t blocks = in.size() / 255;
    if (blocks == 0 || in.size() % 255 != 0) return false;
    std::vector<uint8_t> data;
    data.reserve(blocks * (size_t)k);
    uint8_t m[255];
    std::vector<int> eras;
    for (size_t b = 0; b < blocks; b++) {
        eras.clear();
        for (int j = 0; j < 255; j++) {
            m[j] = in[(size_t)j * blocks + b];
            if (missing[(size_t)j * blocks + b]) eras.push_back(j);
        }
        if (!rsDecodeBlock(m, k, eras)) return false;
        data.insert(data.end(), m, m + k);
    }
    if (data.size() < 7 || (size_t)(data[1] | data[2] << 8) != blocks) return false;
    const size_t total = blocks * (size_t)k;
    if (data[0] > total) return false;
    const size_t n = std::min(total - data[0], data.size() - 7);
    ext.clear();
    for (int i = 3; i < 6; i++) if (data[(size_t)i] > 32 && data[(size_t)i] < 127 && data[(size_t)i] != '/' && data[(size_t)i] != '\\') ext += (char)data[(size_t)i];
    out.assign(data.begin() + 7, data.begin() + 7 + (long)n);
    return true;
}

// a rational resampler of real audio (up by L, a Kaiser low-pass at `cutHz`, down by M)
class Resampler {
public:
    Resampler(int up, int down, double inRate, double cutHz) : L_(up), M_(down) {
        const int n = 48 * up;
        const auto lp = hfdig::lowpass(n, cutHz / (inRate * up), 7.0);
        taps_.resize((size_t)n);
        for (int i = 0; i < n; i++) taps_[(size_t)i] = (float)(lp[(size_t)i] * up);
        perPhase_ = n / up;
    }
    void reset() { hist_.assign((size_t)perPhase_, 0.f); pos_ = 0; cnt_ = 0; }
    void process(const float* x, size_t n, std::vector<float>& out) {
        if (hist_.empty()) reset();
        for (size_t i = 0; i < n; i++) {
            hist_.push_back(x[i]);
            // input i sits at i * L of the upsampled stream; the outputs are at multiples of M
            const int64_t inIdx = cnt_++, newest = inIdx * L_;
            while (pos_ <= newest) {
                const int64_t i0 = pos_ / L_;
                float s = 0;
                int64_t idx = (int64_t)hist_.size() - 1 - (inIdx - i0);
                for (int64_t j = pos_ - i0 * L_; j < (int64_t)taps_.size() && idx >= 0; j += L_, idx--) s += taps_[(size_t)j] * hist_[(size_t)idx];
                out.push_back(s);
                pos_ += M_;
            }
            if (hist_.size() > (size_t)(4 * perPhase_ + 64)) hist_.erase(hist_.begin(), hist_.end() - perPhase_ - 2);
        }
    }
private:
    int L_, M_, perPhase_ = 0;
    std::vector<float> taps_, hist_;
    int64_t cnt_ = 0, pos_ = 0;
};

}} // namespace dect2::hamdrm
