// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GMR-1 bursts, modulation and burst demodulation. See gmr1_phy.h for the sources.
#include "dect2/thuraya/gmr1_phy.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>

namespace dect2::gmr1 {

cf symbolPoint(int k, int b1, int b2, bool bpsk);

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Field { int start, len; char kind; const char* uw; };   // kind D data, U unique word (uw: its bits, '-' ignored)

std::vector<uint8_t> uwBits(const char* s) {
    std::vector<uint8_t> b;
    for (; *s; s++) if (*s == '0' || *s == '1') b.push_back((uint8_t)(*s - '0'));
    return b;
}

BurstFormat build(BurstType t, const char* name, int N, bool bpsk, std::initializer_list<Field> fields) {
    BurstFormat f;
    f.type = t; f.name = name; f.slots = N; f.bpsk = bpsk;
    const int len = bpsk ? 39 * N : 78 * N;
    f.map.assign((size_t)len, -1);
    int e = 0;
    for (const Field& fd : fields) {
        if (fd.kind == 'D') {
            for (int i = 0; i < fd.len; i++) f.map[(size_t)(fd.start + i)] = e++;
        } else {
            const auto b = uwBits(fd.uw);
            for (int i = 0; i < fd.len; i++) { f.map[(size_t)(fd.start + i)] = -2; f.uw.push_back(b[(size_t)i]); }
        }
    }
    f.ebits = e;
    // symbols carrying only unique word bits
    const int nsym = 39 * N + 1;
    for (int k = 0; k < nsym; k++) {
        if (bpsk) { if (k < len && f.map[(size_t)k] == -2) f.uwSyms.push_back(k); continue; }
        const int h1 = 2 * k - 1, h2 = 2 * k;
        if (h1 >= 0 && h2 < len && f.map[(size_t)h1] == -2 && f.map[(size_t)h2] == -2) f.uwSyms.push_back(k);
    }
    std::vector<int> uwAt((size_t)len, -1);
    { int u = 0; for (int i = 0; i < len; i++) if (f.map[(size_t)i] == -2) uwAt[(size_t)i] = u++; }
    for (int k : f.uwSyms) {
        int b1, b2 = 0;
        if (bpsk) b1 = f.uw[(size_t)uwAt[(size_t)k]];
        else { b1 = f.uw[(size_t)uwAt[(size_t)(2 * k - 1)]]; b2 = f.uw[(size_t)uwAt[(size_t)(2 * k)]]; }
        f.uwRef.push_back(symbolPoint(k, b1, b2, bpsk));
        f.uwRef0.push_back(symbolPoint(0, b1, b2, bpsk));
    }
    return f;
}

std::array<BurstFormat, (size_t)BurstType::Count> makeFormats() {
    std::array<BurstFormat, (size_t)BurstType::Count> a;
    // 05.002 tables 7.2 - 7.19 (half-symbol numbers; BPSK bursts in bit numbers = (HSN + 1) / 2)
    a[(size_t)BurstType::Bcch] = build(BurstType::Bcch, "BCCH", 6, false,
        {{5, 52, 'D', ""}, {57, 22, 'U', "00-11-11-00-00-00-11-00-11-11-11"}, {79, 160, 'D', ""}, {239, 6, 'U', "11-11-00"},
         {245, 150, 'D', ""}, {395, 6, 'U', "11-11-00"}, {401, 62, 'D', ""}});
    a[(size_t)BurstType::Dc6] = build(BurstType::Dc6, "DC6", 6, false,
        {{5, 52, 'D', ""}, {57, 14, 'U', "00-00-00-11-11-00-11"}, {71, 168, 'D', ""}, {239, 6, 'U', "00-10-00"},
         {245, 150, 'D', ""}, {395, 6, 'U', "10-01-01"}, {401, 62, 'D', ""}});
    a[(size_t)BurstType::Dc2] = build(BurstType::Dc2, "DC2", 2, false,
        {{5, 52, 'D', ""}, {57, 14, 'U', "00-01-11-10-00-10-00"}, {71, 80, 'D', ""}});
    a[(size_t)BurstType::Nt3Speech] = build(BurstType::Nt3Speech, "NT3 speech", 3, false,
        {{5, 52, 'D', ""}, {57, 12, 'U', "00-10-10-01-11-10"}, {69, 160, 'D', ""}});
    a[(size_t)BurstType::Nt3Facch0] = build(BurstType::Nt3Facch0, "NT3 FACCH", 3, true,
        {{3, 26, 'D', ""}, {29, 8, 'U', "10101010"}, {37, 78, 'D', ""}});
    a[(size_t)BurstType::Nt3Facch1] = build(BurstType::Nt3Facch1, "NT3 FACCH", 3, true,
        {{3, 26, 'D', ""}, {29, 8, 'U', "11001001"}, {37, 78, 'D', ""}});
    a[(size_t)BurstType::Nt6Facch] = build(BurstType::Nt6Facch, "NT6 FACCH", 6, false,
        {{5, 52, 'D', ""}, {57, 12, 'U', "00-11-11-10-11-10"}, {69, 170, 'D', ""}, {239, 6, 'U', "00-01-00"},
         {245, 150, 'D', ""}, {395, 6, 'U', "11-10-00"}, {401, 62, 'D', ""}});
    a[(size_t)BurstType::Nt6Data] = build(BurstType::Nt6Data, "NT6 data", 6, false,
        {{5, 52, 'D', ""}, {57, 12, 'U', "00-00-00-11-11-00"}, {69, 170, 'D', ""}, {239, 6, 'U', "01-10-00"},
         {245, 150, 'D', ""}, {395, 6, 'U', "11-01-10"}, {401, 62, 'D', ""}});
    a[(size_t)BurstType::Nt9Facch] = build(BurstType::Nt9Facch, "NT9 FACCH", 9, false,
        {{5, 52, 'D', ""}, {57, 12, 'U', "00-11-11-10-11-10"}, {69, 170, 'D', ""}, {239, 6, 'U', "01-11-11"},
         {245, 150, 'D', ""}, {395, 6, 'U', "00-01-00"}, {401, 150, 'D', ""}, {551, 6, 'U', "11-10-00"}, {557, 140, 'D', ""}});
    a[(size_t)BurstType::Nt9Data] = build(BurstType::Nt9Data, "NT9 data", 9, false,
        {{5, 52, 'D', ""}, {57, 12, 'U', "00-00-00-11-11-00"}, {69, 170, 'D', ""}, {239, 6, 'U', "00-11-00"},
         {245, 150, 'D', ""}, {395, 6, 'U', "01-10-00"}, {401, 150, 'D', ""}, {551, 6, 'U', "11-01-10"}, {557, 140, 'D', ""}});
    const char* sd[4][3] = {{"0101010", "1010101", "0101011"}, {"0011001", "1001100", "1100111"},
                            {"0000111", "1000011", "1100001"}, {"0110100", "1011010", "0101101"}};
    for (int s = 0; s < 4; s++)
        a[(size_t)BurstType::Sdcch0 + (size_t)s] = build((BurstType)((int)BurstType::Sdcch0 + s), "SDCCH", 6, true,
            {{3, 26, 'D', ""}, {29, 7, 'U', sd[s][0]}, {36, 80, 'D', ""}, {116, 7, 'U', sd[s][1]}, {123, 75, 'D', ""},
             {198, 7, 'U', sd[s][2]}, {205, 27, 'D', ""}});
    return a;
}

std::vector<float> makeRrc() {
    const double a = 0.35;
    const int span = 8, n = 2 * span * kSps + 1;
    std::vector<float> h((size_t)n);
    double e = 0;
    for (int i = 0; i < n; i++) {
        const double t = (double)(i - span * kSps) / kSps;
        double v;
        if (std::fabs(t) < 1e-9) v = 1 - a + 4 * a / kPi;
        else if (std::fabs(std::fabs(t) - 1 / (4 * a)) < 1e-9)
            v = a / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * a)) + (1 - 2 / kPi) * std::cos(kPi / (4 * a)));
        else v = (std::sin(kPi * t * (1 - a)) + 4 * a * t * std::cos(kPi * t * (1 + a))) / (kPi * t * (1 - 16 * a * a * t * t));
        h[(size_t)i] = (float)v; e += v * v;
    }
    const float g = (float)(1.0 / std::sqrt(e));
    for (auto& v : h) v *= g;
    return h;
}

// phase of the FCCH chirp at time t (symbols from the burst start): 2 pi 0.32 (t - 58.5)^2 / 117, sweeping -7.488 .. +7.488 kHz
inline double chirpPhase(double t) { const double u = t - 58.5; return 2 * kPi * 0.32 * u * u / 117.0; }
constexpr double kChirpRateHzPerSec = 0.64 / 117.0 * kSymRate * kSymRate;   // 2.9952 MHz/s
constexpr double kChirpOn0 = 2.5, kChirpOn1 = 114.5;                       // active part (half-symbol numbers 5 .. 228)

// ---- the unique word search: eight neighbouring sample offsets at a time ----
constexpr int kLanes = 8;

// x at pos, pos + 1, ... (linear interpolation, the same fraction everywhere), split into real and imaginary parts
DECT2_SIMD_BODY void lerpRunBody(const float* x, float f, int n, float* __restrict re, float* __restrict im) {
    const float g = 1 - f;
    for (int i = 0; i < n; i++) { re[i] = x[2 * i] * g + x[2 * i + 2] * f; im[i] = x[2 * i + 1] * g + x[2 * i + 3] * f; }
}
DECT2_AVX2_DISPATCH(void, lerpRun, (const float* x, float f, int n, float* re, float* im), (x, f, n, re, im))

void samplesAt(const std::vector<cf>& x, double pos, int n, float* re, float* im);

// One burst type's unique word: runs of neighbouring symbols, correlated one by one (robust to a residual frequency error)
struct UwPlan {
    int runs = 0, syms = 0;
    int first[4] = {}, len[4] = {};
    float refRe[32] = {}, refIm[32] = {};
};

// Scores at eight offsets. re, im: the samples from symbol 0 at the first offset (only those under the unique word need to be there)
DECT2_SIMD_BODY void uwLanesBody(const float* re, const float* im, const UwPlan& u, float* out) {
    Vec8f den = {};
    float mag[4][kLanes], d[kLanes];
    int q = 0;
    for (int r = 0; r < u.runs; r++) {
        Vec8f ar = {}, ai = {}, a, b;
        for (int i = 0; i < u.len[r]; i++, q++) {
            const int at = (u.first[r] + i) * kSps;
            DECT2_VEC_LOAD(a, re + at); DECT2_VEC_LOAD(b, im + at);
            ar += a * u.refRe[q] + b * u.refIm[q];
            ai += b * u.refRe[q] - a * u.refIm[q];
            den += a * a + b * b;
        }
        ar = ar * ar + ai * ai;
        DECT2_VEC_STORE(mag[r], ar);
    }
    DECT2_VEC_STORE(d, den);
    for (int l = 0; l < kLanes; l++) {
        float num = 0;
        for (int r = 0; r < u.runs; r++) num += std::sqrt(mag[r][l]);
        out[l] = d[l] > 0 ? num / std::sqrt(d[l] * (float)u.syms) : 0;
    }
}
DECT2_AVX2_DISPATCH(void, uwLanes, (const float* re, const float* im, const UwPlan& u, float* out), (re, im, u, out))

// The 18 four-symbol sums of a BACH burst against the 16 sequences, at eight offsets: out[16][8]
DECT2_SIMD_BODY void bachLanesBody(const float* re, const float* im, const float* pr, const float* pi, const float* refRe, const float* refIm, float* out) {
    Vec8f cr[18], ci[18], e = {}, a, b;
    for (int i = 0; i < 18; i++) {
        Vec8f sr = {}, si = {};
        for (int k = 4 * i; k < 4 * i + 4; k++) {
            DECT2_VEC_LOAD(a, re + k * kSps); DECT2_VEC_LOAD(b, im + k * kSps);
            sr += a * pr[k] - b * pi[k];
            si += a * pi[k] + b * pr[k];
        }
        cr[i] = sr; ci[i] = si;
        e += sr * sr + si * si;
    }
    float en[kLanes], m[kLanes];
    DECT2_VEC_STORE(en, e);
    for (int j = 0; j < 16; j++) {
        const float *rr = refRe + 18 * j, *ri = refIm + 18 * j;
        Vec8f sr = {}, si = {};
        for (int i = 0; i < 18; i++) { sr += cr[i] * rr[i] + ci[i] * ri[i]; si += ci[i] * rr[i] - cr[i] * ri[i]; }
        sr = sr * sr + si * si;
        DECT2_VEC_STORE(m, sr);
        for (int l = 0; l < kLanes; l++) out[kLanes * j + l] = en[l] > 0 ? std::sqrt(m[l] / (18.f * en[l])) : 0;
    }
}
DECT2_AVX2_DISPATCH(void, bachLanes, (const float* re, const float* im, const float* pr, const float* pi, const float* refRe, const float* refIm, float* out),
                    (re, im, pr, pi, refRe, refIm, out))

// z[k] turned by p0 + dp k: eight symbols at a time from one small table, the oscillator stepped between them in double precision
void turn(std::vector<cf>& z, double p0, double dp) {
    float tr[8], ti[8];
    for (int l = 0; l < 8; l++) { tr[l] = (float)std::cos(dp * l); ti[l] = (float)std::sin(dp * l); }
    const double dr = std::cos(8 * dp), di = std::sin(8 * dp);
    double pr = std::cos(p0), pi = std::sin(p0);
    float* v = reinterpret_cast<float*>(z.data());
    for (size_t k = 0; k < z.size(); k += 8, v += 16) {
        const float br = (float)pr, bi = (float)pi;
        const int n = (int)std::min<size_t>(8, z.size() - k);
        for (int l = 0; l < n; l++) {
            const float c = br * tr[l] - bi * ti[l], s = br * ti[l] + bi * tr[l], a = v[2 * l], b = v[2 * l + 1];
            v[2 * l] = a * c - b * s; v[2 * l + 1] = a * s + b * c;
        }
        const double q = pr * dr - pi * di;
        pi = pr * di + pi * dr; pr = q;
    }
}

// the angle of a point in the right half plane, to 2e-4 rad (the phase loop takes a fiftieth of it)
inline float angleRight(float x, float y) {
    const float ay = std::fabs(y), hi = std::max(x, ay), lo = std::min(x, ay);
    if (!(hi > 0)) return 0;
    const float r = lo / hi, s = r * r;
    float a = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * r + r;
    if (ay > x) a = 1.57079633f - a;
    return y < 0 ? -a : a;
}

inline cf at(const std::vector<cf>& x, double pos) {
    if (pos < 0 || pos >= (double)x.size() - 1) return cf();
    const size_t i = (size_t)pos;
    const float f = (float)(pos - (double)i);
    return x[i] * (1 - f) + x[i + 1] * f;
}

void samplesAt(const std::vector<cf>& x, double pos, int n, float* re, float* im) {
    if (pos >= 0 && pos + n + 1 < (double)x.size()) {
        const size_t i = (size_t)pos;
        lerpRun(reinterpret_cast<const float*>(x.data() + i), (float)(pos - (double)i), n, re, im);
        return;
    }
    for (int i = 0; i < n; i++) { const cf v = at(x, pos + i); re[i] = v.real(); im[i] = v.imag(); }
}

} // namespace

namespace {
// 05.004 tables 7.1 and 7.2
constexpr uint8_t kBachSeq[16][18] = {
    {0,3,0,3,0,3,0,3,0,3,0,3,0,3,0,3,0,3}, {0,0,1,1,2,2,0,0,1,1,2,2,0,0,1,1,2,2}, {0,3,1,5,2,4,0,3,1,5,2,4,0,3,1,5,2,4},
    {0,0,2,2,1,1,0,0,2,2,1,1,0,0,2,2,1,1}, {0,3,2,4,1,5,0,3,2,4,1,5,0,3,2,4,1,5}, {0,0,0,0,0,0,1,1,1,1,1,1,2,2,2,2,2,2},
    {0,3,0,3,0,3,1,5,1,5,1,5,2,4,2,4,2,4}, {0,0,1,1,2,2,1,1,2,2,0,0,2,2,0,0,1,1}, {0,3,1,5,2,4,1,5,2,4,0,3,2,4,0,3,1,5},
    {0,0,2,2,1,1,1,1,0,0,2,2,2,2,1,1,0,0}, {0,3,2,4,1,5,1,5,0,3,2,4,2,4,1,5,0,3}, {0,0,0,0,0,0,2,2,2,2,2,2,1,1,1,1,1,1},
    {0,3,0,3,0,3,2,4,2,4,2,4,1,5,1,5,1,5}, {0,0,1,1,2,2,2,2,0,0,1,1,1,1,2,2,0,0}, {0,3,1,5,2,4,2,4,0,3,1,5,1,5,2,4,0,3},
    {0,0,2,2,1,1,2,2,1,1,0,0,1,1,0,0,2,2}};
cf hpsk(int v) {
    static const double ph[6] = {0, 2 * kPi / 3, -2 * kPi / 3, kPi, kPi / 3, -kPi / 3};
    return cf((float)std::cos(ph[v]), (float)std::sin(ph[v]));
}
} // namespace

std::vector<cf> bachBurst(int seq) {
    const int nsym = 79, nOut = 78 * kSps;
    const auto& h = rrcTaps();
    const int half = (int)h.size() / 2;
    std::vector<cf> out((size_t)nOut);
    for (int k = 0; k < nsym; k++) {
        const cf a = (k >= 3 && k <= 74) ? hpsk(kBachSeq[seq & 15][(k - 3) / 4]) : hpsk(0);
        for (int j = 0; j < (int)h.size(); j++) {
            const int n = k * kSps + j - half;
            if (n >= 0 && n < nOut) out[(size_t)n] += a * (h[(size_t)j] * (float)std::sqrt((double)kSps));
        }
    }
    return out;
}

float bachScore(const std::vector<cf>& x, double start, double cfoHintHz, int search, int* seq) {
    constexpr int kSyms = 72;   // symbols 3 .. 74
    struct Refs { float re[16][18], im[16][18]; };
    static const Refs refs = [] {
        Refs t;
        for (int j = 0; j < 16; j++)
            for (int i = 0; i < 18; i++) { const cf p = hpsk(kBachSeq[j][i]); t.re[j][i] = p.real(); t.im[j][i] = p.imag(); }
        return t;
    }();
    const double w = 2 * kPi * cfoHintHz / kSymRate;
    float pr[kSyms], pi[kSyms];
    for (int k = 0; k < kSyms; k++) { pr[k] = (float)std::cos(-w * (k + 3)); pi[k] = (float)std::sin(-w * (k + 3)); }
    float best = 0;
    int bs = 0;
    float re[4 * kSyms + kLanes], im[4 * kSyms + kLanes], sc[16][kLanes];
    for (int off = -search; off <= search; off += kLanes) {
        samplesAt(x, start + off + 3.0 * kSps, 4 * kSyms + kLanes, re, im);
        bachLanes(re, im, pr, pi, &refs.re[0][0], &refs.im[0][0], &sc[0][0]);
        const int lanes = std::min(kLanes, search - off + 1);
        for (int l = 0; l < lanes; l++)
            for (int j = 0; j < 16; j++) if (sc[j][l] > best) { best = sc[j][l]; bs = j; }
    }
    if (seq) *seq = bs;
    return best;
}

const BurstFormat& burstFormat(BurstType t) {
    static const auto f = makeFormats();
    return f[(size_t)t];
}

const std::vector<float>& rrcTaps() {
    static const auto h = makeRrc();
    return h;
}

cf symbolPoint(int k, int b1, int b2, bool bpsk) {
    // 05.004 tables 5.1, 5.2 and 9.1: 00 -> 1, 01 -> j, 11 -> -1, 10 -> -j; BPSK 0 -> 1, 1 -> -1; times e^(j pi k / 4)
    cf s;
    if (bpsk) s = b1 ? cf(-1, 0) : cf(1, 0);
    else {
        static const cf q[4] = {cf(1, 0), cf(0, 1), cf(0, -1), cf(-1, 0)};   // index b1 * 2 + b2: 00, 01, 10, 11
        s = q[b1 * 2 + b2];
    }
    const double ph = kPi / 4 * (k & 7);
    return s * cf((float)std::cos(ph), (float)std::sin(ph));
}

std::vector<cf> modulateBurst(BurstType t, const std::vector<uint8_t>& ebits) {
    const BurstFormat& f = burstFormat(t);
    const int nsym = 39 * f.slots + 1;
    const int len = (int)f.map.size();
    // bit values per position
    std::vector<int> bit((size_t)len, -1);
    size_t u = 0;
    for (int i = 0; i < len; i++) {
        const int m = f.map[(size_t)i];
        if (m >= 0) bit[(size_t)i] = m < (int)ebits.size() ? (ebits[(size_t)m] & 1) : 0;
        else if (m == -2) bit[(size_t)i] = f.uw[u++];
    }
    std::vector<cf> sym((size_t)nsym);
    for (int k = 0; k < nsym; k++) {
        int b1, b2 = 0;
        if (f.bpsk) { b1 = k < len ? bit[(size_t)k] : -1; if (b1 < 0) continue; }
        else {
            const int h1 = 2 * k - 1, h2 = 2 * k;
            b1 = (h1 >= 0 && h1 < len) ? bit[(size_t)h1] : -1;
            b2 = (h2 < len) ? bit[(size_t)h2] : -1;
            if (b1 < 0 && b2 < 0) continue;   // guard symbol: zero (05.004 clause 5.1.2, second approach)
            b1 = std::max(b1, 0); b2 = std::max(b2, 0);
        }
        sym[(size_t)k] = symbolPoint(k, b1, b2, f.bpsk);
    }
    const auto& h = rrcTaps();
    const int half = (int)h.size() / 2;
    const int nOut = 39 * f.slots * kSps;
    std::vector<cf> out((size_t)nOut);
    for (int k = 0; k < nsym; k++) {
        if (sym[(size_t)k] == cf()) continue;
        const int c = k * kSps;
        for (int j = 0; j < (int)h.size(); j++) {
            const int n = c + j - half;
            if (n >= 0 && n < nOut) out[(size_t)n] += sym[(size_t)k] * (h[(size_t)j] * (float)std::sqrt((double)kSps));
        }
    }
    return out;
}

std::vector<cf> fcchBurst() {
    const int n = 3 * 39 * kSps;
    std::vector<cf> out((size_t)n);
    for (int i = 0; i < n; i++) {
        const double t = (double)i / kSps;
        if (t < kChirpOn0 || t > kChirpOn1) continue;
        // short raised-cosine ramps (one symbol) at both ends
        double g = 1;
        if (t < kChirpOn0 + 1) g = 0.5 - 0.5 * std::cos(kPi * (t - kChirpOn0));
        if (t > kChirpOn1 - 1) g = 0.5 - 0.5 * std::cos(kPi * (kChirpOn1 - t));
        out[(size_t)i] = cf((float)(std::sqrt(2.0) * g * std::cos(chirpPhase(t))), 0.f);
    }
    return out;
}

namespace {

const std::array<UwPlan, (size_t)BurstType::Count>& uwPlans() {
    static const auto plans = [] {
        std::array<UwPlan, (size_t)BurstType::Count> a;
        for (size_t t = 0; t < a.size(); t++) {
            const BurstFormat& f = burstFormat((BurstType)t);
            UwPlan& u = a[t];
            for (size_t q = 0; q < f.uwSyms.size(); q++) {
                if (q == 0 || f.uwSyms[q] != f.uwSyms[q - 1] + 1) u.first[u.runs++] = f.uwSyms[q];
                u.len[u.runs - 1]++;
                u.refRe[q] = f.uwRef[q].real(); u.refIm[q] = f.uwRef[q].imag();
            }
            u.syms = (int)f.uwSyms.size();
        }
        return a;
    }();
    return plans;
}

constexpr int kMaxUwSym = 9 * kSlotSyms + 1;   // the longest burst
struct UwSamples { float re[kMaxUwSym * kSps + kLanes], im[kMaxUwSym * kSps + kLanes]; };   // from symbol 0 at the first offset

void loadRun(const std::vector<cf>& x, double pos, int first, int len, UwSamples& s) {
    const int i = first * kSps;
    samplesAt(x, pos + i, (len - 1) * kSps + kLanes, s.re + i, s.im + i);
}

// the best of the scores at offsets from .. from + n - 1; ties (a periodic unique word shifted by whole symbols) go to the expected time
void takeBest(const float* s, int from, int n, float& best, int& bo) {
    for (int l = 0; l < n; l++) {
        const int off = from + l;
        if (s[l] - 0.004f * (float)std::abs(off) > best - 0.004f * (float)std::abs(bo)) { best = s[l]; bo = off; }
    }
}

} // namespace

float uwScore(const std::vector<cf>& x, double start, BurstType t, int search, int* bestOff) {
    const UwPlan& u = uwPlans()[(size_t)t];
    UwSamples y;
    float best = 0, s[kLanes]; int bo = 0;
    for (int off = -search; off <= search; off += kLanes) {
        for (int r = 0; r < u.runs; r++) loadRun(x, start + off, u.first[r], u.len[r], y);
        uwLanes(y.re, y.im, u, s);
        takeBest(s, off, std::min(kLanes, search - off + 1), best, bo);
    }
    if (bestOff) *bestOff = bo;
    return best;
}

void uwScores(const std::vector<cf>& x, double start, float scores[(size_t)BurstType::Count]) {
    constexpr int kSearch = 3;
    const auto& plans = uwPlans();
    // the runs of all types, those that overlap or touch joined
    static const std::vector<std::pair<int, int>> runs = [&plans] {
        std::vector<std::pair<int, int>> v, m;   // first symbol, one past the last
        for (const UwPlan& u : plans) for (int r = 0; r < u.runs; r++) v.push_back({u.first[r], u.first[r] + u.len[r]});
        std::sort(v.begin(), v.end());
        for (const auto& e : v) { if (!m.empty() && e.first <= m.back().second) m.back().second = std::max(m.back().second, e.second); else m.push_back(e); }
        return m;
    }();
    UwSamples y;
    for (const auto& [a, b] : runs) loadRun(x, start - kSearch, a, b - a, y);
    for (size_t t = 0; t < plans.size(); t++) {
        float s[kLanes]; int bo = 0;
        uwLanes(y.re, y.im, plans[t], s);
        scores[t] = 0;
        takeBest(s, -kSearch, 2 * kSearch + 1, scores[t], bo);
    }
}

BurstResult demodBurst(const std::vector<cf>& x, double start, BurstType t, int search, float minCorr, double cfoHintHz, bool atStart) {
    BurstResult r;
    const BurstFormat& f = burstFormat(t);
    int off = 0;
    const float sc = uwScore(x, start, t, search, &off);   // (segments correlated separately: a hint error of 100 Hz costs little here)
    r.uwCorr = sc;
    if (sc < minCorr) return r;
    // fractional timing: parabola through the neighbours
    const float sm = uwScore(x, start + off - 1, t, 0), sp = uwScore(x, start + off + 1, t, 0);
    double frac = 0;
    const float den = sm - 2 * sc + sp;
    if (den < 0) frac = std::clamp(0.5 * (sm - sp) / den, -0.5, 0.5);
    const double s0 = atStart ? start : start + off + frac;
    r.timingSyms = (float)((off + frac) / kSps);
    const int nsym = 39 * f.slots + 1;
    const int len = (int)f.map.size();
    // symbols, pi/4 rotation removed
    std::vector<cf> z((size_t)nsym);
    std::vector<char> active((size_t)nsym, 0);
    static const std::array<cf, 8> unturn = [] {
        std::array<cf, 8> a;
        for (int k = 0; k < 8; k++) a[(size_t)k] = cf((float)std::cos(-kPi / 4 * k), (float)std::sin(-kPi / 4 * k));
        return a;
    }();
    for (int k = 0; k < nsym; k++) {
        z[(size_t)k] = at(x, s0 + (double)k * kSps) * unturn[(size_t)(k & 7)];
        if (f.bpsk) active[(size_t)k] = k < len && f.map[(size_t)k] != -1;
        else {
            const int h1 = 2 * k - 1, h2 = 2 * k;
            active[(size_t)k] = (h1 >= 0 && h1 < len && f.map[(size_t)h1] != -1) || (h2 < len && f.map[(size_t)h2] != -1);
        }
    }
    // frequency error: the hint (the carrier's tracked offset), then the phase slope between the unique word segments
    double w = 2 * kPi * cfoHintHz / kSymRate;   // rad per symbol
    if (w != 0) turn(z, 0, -w);
    {
        std::vector<double> kc, phs, wt;
        cf acc; double ks = 0; int cnt = 0, prev = -10;
        auto flush = [&]() { if (cnt) { kc.push_back(ks / cnt); phs.push_back(std::arg(acc)); wt.push_back(math::mag(acc)); } acc = cf(); ks = 0; cnt = 0; };
        for (size_t q = 0; q < f.uwSyms.size(); q++) {
            const int k = f.uwSyms[q];
            if (k != prev + 1) flush();
            prev = k;
            acc += z[(size_t)k] * std::conj(f.uwRef0[q]); ks += k; cnt++;
        }
        flush();
        if (kc.size() >= 2) {
            // unwrap along the burst, weighted least squares slope
            for (size_t i = 1; i < phs.size(); i++) {
                double d = phs[i] - phs[i - 1];
                while (d > kPi) d -= 2 * kPi;
                while (d < -kPi) d += 2 * kPi;
                phs[i] = phs[i - 1] + d;
            }
            double sw = 0, sk = 0, sp = 0;
            for (size_t i = 0; i < kc.size(); i++) { sw += wt[i]; sk += wt[i] * kc[i]; sp += wt[i] * phs[i]; }
            const double km = sk / sw, pm = sp / sw;
            double num = 0, den2 = 0;
            for (size_t i = 0; i < kc.size(); i++) { num += wt[i] * (kc[i] - km) * (phs[i] - pm); den2 += wt[i] * (kc[i] - km) * (kc[i] - km); }
            const double dw = den2 > 0 ? num / den2 : 0;
            turn(z, 0, -dw);
            w += dw;
        }
    }
    r.cfoHz = (float)(w * kSymRate / (2 * kPi));
    // phase from the unique word
    cf acc;
    for (size_t q = 0; q < f.uwSyms.size(); q++) acc += z[(size_t)f.uwSyms[q]] * std::conj(f.uwRef0[q]);
    const float A = math::mag(acc) / (float)std::max<size_t>(1, f.uwSyms.size());
    if (A <= 0) return r;
    const cf rot = std::conj(acc) / math::mag(acc);
    {
        // decision-directed refinement over the whole burst: the unique word segments are short (3 symbols at the ends of a 6-slot burst), so
        // their phase slope is noisy at low SNR. Every symbol against its decision (the unique word against its reference), in windows of
        // 24 symbols: a phase per window, a weighted straight line through them, twice.
        for (int k = 0; k < nsym; k++) z[(size_t)k] *= rot / A;
        std::vector<int> uwAtSym((size_t)nsym, -1);
        for (size_t q = 0; q < f.uwSyms.size(); q++) uwAtSym[(size_t)f.uwSyms[q]] = (int)q;
        for (int it = 0; it < 2; it++) {
            std::vector<double> kc, phs, wt;
            const int W = 24;
            for (int k0 = 0; k0 < nsym; k0 += W) {
                cf a2; double ks = 0, n2 = 0;
                for (int k = k0; k < std::min(nsym, k0 + W); k++) {
                    if (!active[(size_t)k] && uwAtSym[(size_t)k] < 0) continue;
                    const cf v = z[(size_t)k];
                    cf d;
                    if (uwAtSym[(size_t)k] >= 0) d = f.uwRef0[(size_t)uwAtSym[(size_t)k]] * 2.f;   // known: counts double
                    else if (f.bpsk) d = cf(v.real() >= 0 ? 1.f : -1.f, 0);
                    else d = std::fabs(v.real()) >= std::fabs(v.imag()) ? cf(v.real() >= 0 ? 1.f : -1.f, 0) : cf(0, v.imag() >= 0 ? 1.f : -1.f);
                    a2 += v * std::conj(d); ks += k * math::mag(d); n2 += math::mag(d);
                }
                if (n2 > 0) { kc.push_back(ks / n2); phs.push_back(std::arg(a2)); wt.push_back(math::mag(a2)); }
            }
            if (kc.size() < 2) break;
            for (size_t i = 1; i < phs.size(); i++) {
                double d = phs[i] - phs[i - 1];
                while (d > kPi) d -= 2 * kPi;
                while (d < -kPi) d += 2 * kPi;
                phs[i] = phs[i - 1] + d;
            }
            double sw = 0, sk = 0, sp = 0;
            for (size_t i = 0; i < kc.size(); i++) { sw += wt[i]; sk += wt[i] * kc[i]; sp += wt[i] * phs[i]; }
            const double km = sk / sw, pm = sp / sw;
            double num = 0, den2 = 0;
            for (size_t i = 0; i < kc.size(); i++) { num += wt[i] * (kc[i] - km) * (phs[i] - pm); den2 += wt[i] * (kc[i] - km) * (kc[i] - km); }
            const double dw = den2 > 0 ? num / den2 : 0;
            turn(z, -(pm - dw * km), -dw);
            w += dw;
        }
    }
    // decision-directed phase tracking (first order), and the error vector. A light touch: the fit above has the phase already, and at low SNR
    // a faster loop follows wrong decisions (0.02 against 0.05: about 2% more blocks at Es/N0 0 - 2 dB over a range of frequency errors, with
    // and without oscillator phase noise)
    double err2 = 0; int nerr = 0;
    double pr = 1, pi = 0;   // the correction so far, as a phasor
    const double g = 0.02;
    for (int k = 0; k < nsym; k++) {
        cf v = z[(size_t)k] * cf((float)pr, (float)pi);
        z[(size_t)k] = v;
        if (!active[(size_t)k]) continue;
        cf dec;
        if (f.bpsk) dec = cf(v.real() >= 0 ? 1.f : -1.f, 0);
        else dec = std::fabs(v.real()) >= std::fabs(v.imag()) ? cf(v.real() >= 0 ? 1.f : -1.f, 0) : cf(0, v.imag() >= 0 ? 1.f : -1.f);
        const cf toward = v * std::conj(dec);   // (its nearest point: always in the right half plane)
        const double e = angleRight(toward.real(), toward.imag());
        const double dp = -g * e, c = 1 - 0.5 * dp * dp, s = dp - dp * dp * dp / 6;   // |dp| < 0.032: exact to 1e-7
        const double q = pr * c - pi * s;
        pi = pr * s + pi * c; pr = q;
        err2 += std::norm(v - dec); nerr++;
    }
    const double evm2 = nerr ? err2 / nerr : 1;
    r.snrDb = (float)(10 * std::log10(1.0 / std::max(evm2, 1e-4)));
    const float sigma2 = (float)std::max(evm2 / 2, 1e-3);
    const float scale = 1.0f / sigma2;
    r.soft.assign((size_t)f.ebits, 0.f);
    const cf rot45((float)std::cos(-kPi / 4), (float)std::sin(-kPi / 4));
    for (int k = 0; k < nsym; k++) {
        if (!active[(size_t)k]) continue;
        const cf v = z[(size_t)k];
        if (f.bpsk) {
            const int m = f.map[(size_t)k];
            if (m >= 0) r.soft[(size_t)m] = v.real() * 2 * scale;
        } else {
            const cf wv = v * rot45;
            const int h1 = 2 * k - 1, h2 = 2 * k;
            if (h1 >= 0 && h1 < len && f.map[(size_t)h1] >= 0) r.soft[(size_t)f.map[(size_t)h1]] = wv.real() * 1.41421356f * scale;
            if (h2 < len && f.map[(size_t)h2] >= 0) r.soft[(size_t)f.map[(size_t)h2]] = -wv.imag() * 1.41421356f * scale;
        }
        r.syms.push_back(v);
    }
    r.found = true;
    return r;
}

FcchHit findFcch(const std::vector<cf>& x, size_t from, size_t to, float minPeak) {
    static std::vector<cf> up, dn;
    static std::once_flag once;
    static double refE = 0;
    std::call_once(once, [] {
        const int n0 = (int)std::ceil(kChirpOn0 * kSps), n1 = (int)std::floor(kChirpOn1 * kSps);
        for (int i = n0; i <= n1; i++) {
            const double p = chirpPhase((double)i / kSps);
            up.push_back(cf((float)std::cos(p), (float)std::sin(p)));
            dn.push_back(cf((float)std::cos(p), (float)-std::sin(p)));
        }
        refE = (double)up.size();
    });
    const size_t L = up.size();
    const int n0 = (int)std::ceil(kChirpOn0 * kSps);
    FcchHit h;
    if (x.size() < L + 2) return h;
    to = std::min(to, x.size() - L);
    if (from >= to) return h;
    const size_t n = to - from;
    std::vector<float> cu(n), cd(n), en(n);
    // running energy of the window
    double e = 0;
    for (size_t i = 0; i < L; i++) e += std::norm(x[from + i]);
    for (size_t s = 0; s < n; s++) {
        if (s) e += std::norm(x[from + s + L - 1]) - std::norm(x[from + s - 1]);
        cf a, b;
        const cf* p = x.data() + from + s;
        for (size_t i = 0; i < L; i++) { a += p[i] * std::conj(up[i]); b += p[i] * std::conj(dn[i]); }
        const float nrm = (float)std::sqrt(std::max(e, 1e-20) * refE);
        cu[s] = math::mag(a) / nrm * 1.41421356f; cd[s] = math::mag(b) / nrm * 1.41421356f;
        en[s] = (float)e;
    }
    // the burst: the best sum of an up peak and a down peak no more than +-120 samples apart (about +-3.8 kHz)
    const int maxSep = 120;
    size_t bu = 0; float best = 0; size_t bd = 0;
    for (size_t s = 0; s < n; s++) {
        if (cu[s] < minPeak * 0.6f) continue;
        for (int dlt = -maxSep; dlt <= maxSep; dlt++) {
            const long j = (long)s + dlt;
            if (j < 0 || j >= (long)n) continue;
            const float v = cu[s] + cd[(size_t)j];
            if (v > best) { best = v; bu = s; bd = (size_t)j; }
        }
    }
    auto refine = [&](const std::vector<float>& c, size_t i) {
        if (i == 0 || i + 1 >= c.size()) return (double)i;
        const double a = c[i - 1], b = c[i], d = c[i + 1], den = a - 2 * b + d;
        return den < 0 ? (double)i + std::clamp(0.5 * (a - d) / den, -0.5, 0.5) : (double)i;
    };
    h.peak = best / 2;
    if (h.peak < minPeak) return h;
    const double su = refine(cu, bu), sd = refine(cd, bd);
    // up peak at tau - df / r, down peak at tau + df / r (in seconds)
    const double tau = 0.5 * (su + sd);
    h.cfoHz = 0.5 * (sd - su) / kChanRate * kChirpRateHzPerSec;
    h.start = (double)from + tau - n0;
    h.found = true;
    return h;
}

} // namespace dect2::gmr1
