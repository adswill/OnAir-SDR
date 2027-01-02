// DVB-S2 receiver: hard decisions, code word and BCH check on packed bits, see dvbs_s2hard.h.
#include "dvbs_s2hard.h"
#include "dvbs_s2refine.h"
#include "dect2/dvbs/dvbs_s2.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>

namespace dect2 {
namespace dvbs {

namespace {
// 64 bytes of 0 and 1 -> 64 bits, byte i to bit i
inline uint64_t bits64(const uint8_t* p) {
    uint64_t w = 0;
    for (int i = 0; i < 8; i++) {
        uint64_t b = 0;
        for (int k = 0; k < 8; k++) b |= (uint64_t)p[8 * i + k] << (8 * k);
        w |= ((b * 0x0102040810204080ull) >> 56) << (8 * i);
    }
    return w;
}
// the 64 bits from bit `at` on (the word after the last one is read)
inline uint64_t bitsAt(const uint64_t* w, size_t at) {
    const unsigned s = at & 63;
    return w[at >> 6] >> s | (w[(at >> 6) + 1] << 1) << (63 - s);
}
// bit c of word r <-> bit r of word c
inline void transpose64(uint64_t a[64]) {
    uint64_t m = 0x00000000FFFFFFFFull;
    for (int j = 32; j; j >>= 1, m ^= m << j)
        for (int k = 0; k < 64; k = ((k | j) + 1) & ~j) {
            const uint64_t t = ((a[k] >> j) ^ a[k | j]) & m;
            a[k | j] ^= t;
            a[k] ^= t << j;
        }
}

// The 8PSK mapping (figure 10) on two axes at 292.5 and 202.5 degrees: last bit = positive on the first, middle bit = positive on the second, first bit =
// further out on the first than on the second
constexpr float kPc = 0.38268343f, kPs = -0.92387953f, kQc = -0.92387953f, kQs = -0.38268343f;

struct SliceInfo {
    bool psk = false;                 // 8PSK as above; the others go through the grid of the nearest points (QPSK: the signs)
    float half = 0;                   // from a point to the border of its decision area
    const NearestPoint* np = nullptr;
};
const SliceInfo& sliceInfo(int mod, int rate) {
    static std::mutex mu;
    static std::map<int, SliceInfo> cache;
    std::lock_guard<std::mutex> lk(mu);
    const int key = mod * 1000 + rate;
    auto it = cache.find(key);
    if (it != cache.end()) return it->second;
    SliceInfo s;
    const cf32* c = s2Constellation(mod, rate);
    const int P = s2ConstellationSize(mod);
    float d = 1e9f;
    for (int i = 0; i < P; i++) for (int j = i + 1; j < P; j++) d = std::min(d, math::mag(c[i] - c[j]));
    s.half = 0.5f * d;
    if (mod == k8psk) {
        s.psk = true;                 // (8APSK of S2X has two rings)
        for (int i = 0; i < 8; i++) {
            const float p = c[i].real() * kPc + c[i].imag() * kPs, q = c[i].real() * kQc + c[i].imag() * kQs;
            const int l = (std::fabs(p) > std::fabs(q)) << 2 | (q > 0) << 1 | (p > 0);
            if (l != i || std::fabs(math::mag(c[i]) - 1.f) > 0.01f) s.psk = false;
        }
    }
    if (mod != kQpsk && !s.psk) {
        s.np = &nearestPoint(mod, rate);
        s.half = std::max(0.f, s.half - s.np->slack());
    }
    return cache[key] = s;
}

// Remainder of a division by the generator polynomial of the BCH code, 32 bits a step. The register is held like the bits: bit i is the coefficient of
// x^(degree - 1 - i).
struct BchTable {
    uint64_t t[4][256][3];            // the register after a byte and 0..3 zero bytes
    explicit BchTable(const BchCode& code) {
        std::vector<uint8_t> one(1, 1);
        code.encode(one, 1);          // the parity bits of a single one: the generator without its highest term
        uint64_t g[3] = {};
        for (int i = 0; i < code.parityBits(); i++) g[i >> 6] |= (uint64_t)(one[(size_t)i + 1] & 1) << (i & 63);
        for (int j = 0; j < 4; j++)
            for (int b = 0; b < 256; b++) {
                uint64_t s[3] = {(uint64_t)b, 0, 0};
                if (j) std::memcpy(s, t[j - 1][b], sizeof s);
                for (int i = 0; i < 8; i++) {
                    const uint64_t f = 0 - (s[0] & 1);
                    s[0] = (s[0] >> 1 | s[1] << 63) ^ (g[0] & f);
                    s[1] = (s[1] >> 1 | s[2] << 63) ^ (g[1] & f);
                    s[2] = s[2] >> 1 ^ (g[2] & f);
                }
                std::memcpy(t[j][b], s, sizeof s);
            }
    }
};
const BchTable& bchTable(int rate, bool shortFrame) {
    static std::mutex mu;
    static std::map<const BchCode*, std::unique_ptr<BchTable>> cache;
    const BchCode& code = s2Bch(rate, shortFrame);
    std::lock_guard<std::mutex> lk(mu);
    auto& p = cache[&code];
    if (!p) p = std::make_unique<BchTable>(code);
    return *p;
}
int kbch(int rate, bool shortFrame) { return s2Ldpc(rate, shortFrame).k() - s2Bch(rate, shortFrame).parityBits(); }
} // namespace

std::atomic<uint64_t> s2StrongTries{0}, s2StrongPasses{0};

double s2RawSymbolErrors(int mod, int rate, int n, float sigma2) {
    // two neighbours at the smallest distance: about right for PSK and the outer rings, too many for the rest
    const double x = sliceInfo(mod, rate).half / std::sqrt(2.0 * std::max(sigma2, 1e-9f));
    return (double)n * std::erfc(x);
}

void S2HardFrame::slice(const cf32* x, int mod, int rate, bool shortFrame, float gain) {
    const int n = shortFrame ? 16200 : 64800, m = mod + 2;
    const SliceInfo& si = sliceInfo(mod, rate);
    cw_.assign((size_t)n / 64 + 4, 0);
    const float* f = reinterpret_cast<const float*>(x);
    if (mod == kQpsk) {                                   // the signs, in the order of transmission
        for (int i = 0; i < n; i += 64) {
            uint8_t b[64] = {};
            const int e = std::min(64, n - i);
            for (int k = 0; k < e; k++) b[k] = f[i + k] < 0;
            cw_[(size_t)i >> 6] = bits64(b);
        }
        return;
    }
    // bit j of every symbol is one column of the bit interleaver, a stretch of the code word (128APSK: 6 zeros behind the word, then filling symbols)
    const int R = (mod == k128apsk ? n + 6 : n) / m;
    const size_t W = ((size_t)R + 63) / 64;
    plane_.resize(W * (size_t)m);
    if (si.psk) {
        for (size_t w = 0; w < W; w++) {
            uint8_t b[3][64] = {};
            const int e = std::min(64, R - (int)w * 64);
            const float* p = f + w * 128;
            for (int k = 0; k < e; k++) {
                const float re = p[2 * k], im = p[2 * k + 1], u = re * kPc + im * kPs, v = re * kQc + im * kQs;
                b[0][k] = std::fabs(u) > std::fabs(v);
                b[1][k] = v > 0;
                b[2][k] = u > 0;
            }
            for (size_t j = 0; j < 3; j++) plane_[j * W + w] = bits64(b[j]);
        }
    } else {
        label_.assign(W * 64, 0);
        si.np->indexN(x, R, gain, label_.data());
        for (size_t w = 0; w < W; w++)
            for (int j = 0; j < m; j++) {
                uint8_t b[64];
                const int sh = m - 1 - j;
                for (int k = 0; k < 64; k++) b[k] = (uint8_t)(label_[w * 64 + (size_t)k] >> sh & 1);
                plane_[(size_t)j * W + w] = bits64(b);
            }
    }
    int cols[8];
    s2InterleavePattern(mod, rate, cols);
    for (int j = 0; j < m; j++) {
        const size_t at = (size_t)cols[j] * (size_t)R;
        const unsigned s = at & 63;
        uint64_t* o = cw_.data() + (at >> 6);
        const uint64_t* p = plane_.data() + (size_t)j * W;
        for (size_t w = 0; w < W; w++) { o[w] |= p[w] << s; o[w + 1] |= (p[w] >> 1) >> (63 - s); }
    }
}

void S2HardFrame::pack(const uint8_t* bits, int n) {
    cw_.assign((size_t)n / 64 + 4, 0);
    int i = 0;
    for (; i + 64 <= n; i += 64) cw_[(size_t)i >> 6] = bits64(bits + i);
    for (; i < n; i++) cw_[(size_t)i >> 6] |= (uint64_t)(bits[i] & 1) << (i & 63);
}

bool S2HardFrame::isCodeWord(const LdpcCode& code) {
    constexpr int Z = 360;
    const int G = code.groups(), q = code.q(), k = code.k();
    inf_.resize((size_t)G * 13);
    par_.assign((size_t)q * 6, 0);
    const uint64_t* w = cw_.data();
    for (int g = 0; g < G; g++) {
        uint64_t b[6];
        for (int i = 0; i < 6; i++) b[i] = bitsAt(w, (size_t)g * Z + (size_t)i * 64);
        b[5] &= (1ull << 40) - 1;
        ldpcDouble360(b, inf_.data() + (size_t)g * 13);
    }
    // parity bit r + q m: 360 rows of q bits, wanted as q rows of 360
    for (int m = 0; m < Z; m += 64)
        for (int c = 0; c < q; c += 64) {
            uint64_t a[64] = {};
            for (int i = 0; i < std::min(64, Z - m); i++) a[i] = bitsAt(w, (size_t)k + (size_t)(m + i) * (size_t)q + (size_t)c);
            transpose64(a);
            for (int r = c; r < std::min(q, c + 64); r++) par_[(size_t)r * 6 + (size_t)(m >> 6)] = a[r - c];
        }
    return code.failedLayerPacked(inf_.data(), par_.data()) < 0;
}

bool S2HardFrame::bchClean(int rate, bool shortFrame) const {
    const BchTable& T = bchTable(rate, shortFrame);
    const int n = s2Ldpc(rate, shortFrame).k();           // a multiple of 360, so of 8
    uint64_t a = 0, b = 0, c = 0;
    int i = 0;
    for (; i + 32 <= n; i += 32) {
        const uint32_t x = (uint32_t)a ^ (uint32_t)(cw_[(size_t)i >> 6] >> (i & 32));
        const uint64_t *t3 = T.t[3][x & 255], *t2 = T.t[2][x >> 8 & 255], *t1 = T.t[1][x >> 16 & 255], *t0 = T.t[0][x >> 24];
        a = (a >> 32 | b << 32) ^ t3[0] ^ t2[0] ^ t1[0] ^ t0[0];
        b = (b >> 32 | c << 32) ^ t3[1] ^ t2[1] ^ t1[1] ^ t0[1];
        c = c >> 32 ^ t3[2] ^ t2[2] ^ t1[2] ^ t0[2];
    }
    for (; i < n; i += 8) {
        const uint64_t* t = T.t[0][(a ^ cw_[(size_t)i >> 6] >> (i & 63)) & 255];
        a = (a >> 8 | b << 56) ^ t[0];
        b = (b >> 8 | c << 56) ^ t[1];
        c = c >> 8 ^ t[2];
    }
    return (a | b | c) == 0;
}

bool S2HardFrame::decode(int rate, bool shortFrame, std::vector<uint8_t>& bb) {
    if (!isCodeWord(s2Ldpc(rate, shortFrame)) || !bchClean(rate, shortFrame)) return false;
    descramble(kbch(rate, shortFrame), bb);
    return true;
}

int S2HardFrame::finish(const uint8_t* hard, int rate, bool shortFrame, std::vector<uint8_t>& bb) {
    pack(hard, s2Ldpc(rate, shortFrame).k());
    if (bchClean(rate, shortFrame)) { descramble(kbch(rate, shortFrame), bb); return 0; }
    const int fixed = s2BchDecode(hard, rate, shortFrame, bb);      // the full decoder only when there is something to correct
    if (fixed >= 0) s2BbScramble(bb.data(), (int)bb.size());
    return fixed;
}

void S2HardFrame::descramble(int n, std::vector<uint8_t>& bb) const {
    static const std::vector<uint64_t> prbs = [] {
        std::vector<uint8_t> z(64800, 0);
        s2BbScramble(z.data(), (int)z.size());
        S2HardFrame p;
        p.pack(z.data(), (int)z.size());
        return p.cw_;
    }();
    bb.resize((size_t)n);
    for (int i = 0; i < n; i += 64) {
        uint64_t w = cw_[(size_t)i >> 6] ^ prbs[(size_t)i >> 6];
        uint8_t o[64];
        for (int k = 0; k < 8; k++, w >>= 8) {            // eight bits -> eight bytes of 0 and 1
            const uint64_t v = (((w & 255) * 0x0101010101010101ull & 0x8040201008040201ull) + 0x7F7F7F7F7F7F7F7Full) >> 7 & 0x0101010101010101ull;
            for (int j = 0; j < 8; j++) o[8 * k + j] = (uint8_t)(v >> (8 * j));
        }
        std::memcpy(bb.data() + i, o, (size_t)std::min(64, n - i));
    }
}

} // namespace dvbs
} // namespace dect2
