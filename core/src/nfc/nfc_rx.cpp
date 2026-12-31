// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NFC / RFID physical-layer demodulation (see nfc_rx.h). Clean-room; receive only.
//
// Reader (PCD) frames: the field envelope |x| is tracked; a "pause" is a sharp dip. Once a start pause is seen the etu grid is
// locked (samples per etu come from fs) and each etu is classified by where its pause sits (none / 2nd half / 1st half), giving the
// modified-Miller symbols that millerSeqToBytes turns into bytes. ISO/IEC 15693 reader frames are told apart by their pulse-position
// pattern (a single narrow pause per symbol at one of four slots, 75.5 us apart) and decoded with the 1-of-4 rule.
// Tag (PICC) frames: the signal is mixed down by the subcarrier (847.5 kHz for 14443, 423.75 kHz for 15693) and low-pass filtered;
// the subcarrier envelope is Manchester-decoded (first half vs second half energy) into bits.
#include "dect2/nfc/nfc_rx.h"
#include "dect2/nfc/nfc_proto.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace dect2::nfc {

// ---------------------------------------------------------------- bit / byte framing (LSB first, odd parity)
std::vector<uint8_t> bytesToBits(const std::vector<uint8_t>& bytes, int bits) {
    std::vector<uint8_t> out;
    if (bits == 7 && bytes.size() == 1) {   // short frame, no parity
        for (int i = 0; i < 7; i++) out.push_back((bytes[0] >> i) & 1);
        return out;
    }
    for (uint8_t by : bytes) {
        int ones = 0;
        for (int i = 0; i < 8; i++) { const uint8_t b = (by >> i) & 1; out.push_back(b); ones += b; }
        out.push_back((ones & 1) ? 0 : 1);   // odd parity: total number of 1s (data + parity) is odd
    }
    return out;
}

std::vector<uint8_t> bitsToBytes(const std::vector<uint8_t>& bits, int& outBits, bool& parityOk) {
    std::vector<uint8_t> bytes;
    parityOk = true;
    if (bits.size() == 7) { uint8_t b = 0; for (int i = 0; i < 7; i++) b |= (uint8_t)(bits[i] << i); bytes.push_back(b); outBits = 7; return bytes; }
    const size_t groups = bits.size() / 9;
    for (size_t g = 0; g < groups; g++) {
        uint8_t b = 0; int ones = 0;
        for (int i = 0; i < 8; i++) { const uint8_t bit = bits[g * 9 + i]; b |= (uint8_t)(bit << i); ones += bit; }
        const uint8_t par = bits[g * 9 + 8];
        if (((ones + par) & 1) == 0) parityOk = false;   // odd parity expected
        bytes.push_back(b);
    }
    outBits = (int)groups * 8;
    return bytes;
}

// ---------------------------------------------------------------- modified-Miller symbol codec (0 = Y, 1 = X, 2 = Z)
std::vector<uint8_t> bytesToMillerSeq(const std::vector<uint8_t>& bytes, int bits) {
    const std::vector<uint8_t> b = bytesToBits(bytes, bits);
    std::vector<uint8_t> seq;
    seq.push_back(2);   // SOF = Z
    int prev = 0;       // SOF behaves as a preceding logic 0, so a leading 0 is coded Z
    for (uint8_t bit : b) {
        if (bit) { seq.push_back(1); prev = 1; }           // X
        else { seq.push_back(prev == 1 ? 0 : 2); prev = 0; } // Y after a 1, else Z
    }
    // end of communication: a logic 0 (a Z after a 0, a Y after a 1) followed by a Y
    seq.push_back(prev == 1 ? 0 : 2);
    seq.push_back(0);
    return seq;
}

std::vector<uint8_t> millerSeqToBytes(const std::vector<uint8_t>& seq, int& bits, bool& parityOk) {
    bits = 0; parityOk = true;
    if (seq.size() < 3) return {};
    std::vector<uint8_t> all;   // bits after the SOF, one per symbol (X->1, Y/Z->0)
    for (size_t i = 1; i < seq.size(); i++) all.push_back(seq[i] == 1 ? 1 : 0);
    if (all.empty()) return {};
    all.pop_back();   // drop the Y of the end of communication
    all.pop_back();   // and its logic 0
    if (all.empty()) return {};
    if (all.size() == 7) return bitsToBytes(all, bits, parityOk);
    // trim to a whole number of (8 + parity) groups
    const size_t groups = all.size() / 9;
    all.resize(groups * 9);
    return bitsToBytes(all, bits, parityOk);
}

// ---------------------------------------------------------------- the demodulator
namespace {
constexpr double kIdleEtu = 6.0;        // a gap of this many etu ends a burst (must exceed an ISO 15693 Manchester gap: a bit is
                                        // 4 etu, so a "1" then "0" leaves up to 4 etu of no subcarrier within one frame)
constexpr float kMinField = 0.003f;     // below this the carrier is not there (0.4 LSB of an 8-bit capture)
constexpr float kPauseFrac = 0.4f;      // envelope below this fraction of the field = a pause (a 100% ASK reader pause goes to ~0;
                                        // a tag's weaker load modulation never dips this far, so the two are told apart)
}

// ---------------------------------------------------------------- the per-sample kernels
// Four floats at a time in both copies: a sample's two complex filter values fill one vector, and GCC keeps four floats in a register
// everywhere. Memory is read and written through FourU, at any address.
namespace {
typedef float Four __attribute__((vector_size(16)));
typedef float FourU __attribute__((vector_size(16), aligned(4), may_alias));
#define NFC_LOAD(p) (*(const FourU*)(p))
#define NFC_STORE(p, v) (*(FourU*)(p) = (v))
#if defined(__clang__) || __GNUC__ >= 12
#define NFC_SHUFFLE(a, b, i, j, k, l) __builtin_shufflevector(a, b, i, j, k, l)
#else
typedef int FourI __attribute__((vector_size(16)));
#define NFC_SHUFFLE(a, b, i, j, k, l) __builtin_shuffle(a, b, FourI{i, j, k, l})
#endif

DECT2_SIMD_BODY Four sqrt4(Four v) {
#if defined(__SSE2__)
    return (Four)_mm_sqrt_ps((__m128)v);
#elif defined(__aarch64__)
    return (Four)vsqrtq_f32((float32x4_t)v);
#else
    for (int k = 0; k < 4; k++) v[k] = std::sqrt(v[k]);
    return v;
#endif
}

// mag[i] = |x[i]|, x as re, im pairs
DECT2_SIMD_BODY void magnitudesBody(const float* x, float* mag, size_t n) {
    size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        const Four a = NFC_LOAD(x + 2 * i), b = NFC_LOAD(x + 2 * i + 4);
        const Four re = NFC_SHUFFLE(a, b, 0, 2, 4, 6), im = NFC_SHUFFLE(a, b, 1, 3, 5, 7);
        NFC_STORE(mag + i, sqrt4(re * re + im * im));
    }
    for (; i < n; i++) mag[i] = std::sqrt(x[2 * i] * x[2 * i] + x[2 * i + 1] * x[2 * i + 1]);
}
DECT2_AVX2_DISPATCH(void, magnitudes, (const float* x, float* mag, size_t n), (x, mag, n))

// Both subcarrier detectors at once: x times the table (rot = cos, sin of A, cos, sin of V; rotJ = the same times j), then three one-pole
// low-passes held in lp (12 floats: re, im of A and of V for each pole). y gets the last pole, four floats per sample.
DECT2_SIMD_BODY void subcarriersBody(const float* x, const float* rot, const float* rotJ, const float* alpha, float* lp, float* y, size_t n) {
    const Four a = NFC_LOAD(alpha), b = 1.f - a;
    Four l0 = NFC_LOAD(lp), l1 = NFC_LOAD(lp + 4), l2 = NFC_LOAD(lp + 8);
    for (size_t i = 0; i < n; i++) {
        l0 = l0 * b + (NFC_LOAD(rot + 4 * i) * x[2 * i] + NFC_LOAD(rotJ + 4 * i) * x[2 * i + 1]) * a;
        l1 = l1 * b + l0 * a;
        l2 = l2 * b + l1 * a;
        NFC_STORE(y + 4 * i, l2);
    }
    NFC_STORE(lp, l0); NFC_STORE(lp + 4, l1); NFC_STORE(lp + 8, l2);
}
DECT2_AVX2_DISPATCH(void, subcarriers, (const float* x, const float* rot, const float* rotJ, const float* alpha, float* lp, float* y, size_t n), (x, rot, rotJ, alpha, lp, y, n))

// the two magnitudes of each y of subcarriers()
DECT2_SIMD_BODY void subMagnitudesBody(const float* y, float* sa, float* sv, size_t n) {
    size_t i = 0;
    for (; i + 4 <= n; i += 4) {
        const Four p = NFC_LOAD(y + 4 * i), q = NFC_LOAD(y + 4 * i + 4), r = NFC_LOAD(y + 4 * i + 8), s = NFC_LOAD(y + 4 * i + 12);
        const Four p2 = p * p, q2 = q * q, r2 = r * r, s2 = s * s;
        const Four u = NFC_SHUFFLE(p2, q2, 0, 2, 4, 6) + NFC_SHUFFLE(p2, q2, 1, 3, 5, 7);   // A, V, A, V of two samples
        const Four w = NFC_SHUFFLE(r2, s2, 0, 2, 4, 6) + NFC_SHUFFLE(r2, s2, 1, 3, 5, 7);
        NFC_STORE(sa + i, sqrt4(NFC_SHUFFLE(u, w, 0, 2, 4, 6)));
        NFC_STORE(sv + i, sqrt4(NFC_SHUFFLE(u, w, 1, 3, 5, 7)));
    }
    for (; i < n; i++) {
        const float* v = y + 4 * i;
        sa[i] = std::sqrt(v[0] * v[0] + v[1] * v[1]); sv[i] = std::sqrt(v[2] * v[2] + v[3] * v[3]);
    }
}
DECT2_AVX2_DISPATCH(void, subMagnitudes, (const float* y, float* sa, float* sv, size_t n), (y, sa, sv, n))

typedef double Two __attribute__((vector_size(16)));

// The three running levels. Each is a one-pole follower with one speed up and another down: the step is the smaller (the field: the larger)
// of the two candidate steps, which is the right one by the sign of the difference. No branch, as noise would make it a coin toss. The
// field is held negated so that the three share the operation.
DECT2_SIMD_BODY void followLevelsBody(const float* mag, const float* sa, const float* sv, double* st, float* level, float* na, float* nv, size_t n) {
    const Two fUp = {0.05, 0.05}, fDown = {0.0005, 0.0005};       // field level: attack fast on high, decay slow
    const Two nDown = {0.01, 0.01}, nUp = {0.0002, 0.0002};       // the detectors' own noise: follows a fall at once and a rise slowly, so an answer (a few ms at most) does not lift it
    Two f = {-st[0], 0}, q = {st[1], st[2]};
    for (size_t i = 0; i < n; i++) {
        const Two df = Two{-(double)mag[i], 0} - f, dq = Two{(double)sa[i], (double)sv[i]} - q;
        const Two f1 = df * fUp, f2 = df * fDown, q1 = dq * nDown, q2 = dq * nUp;
        f += f1 < f2 ? f1 : f2;
        q += q1 < q2 ? q1 : q2;
        level[i] = (float)-f[0]; na[i] = (float)q[0]; nv[i] = (float)q[1];
    }
    st[0] = -f[0]; st[1] = q[0]; st[2] = q[1];
}
DECT2_AVX2_DISPATCH(void, followLevels, (const float* mag, const float* sa, const float* sv, double* st, float* level, float* na, float* nv, size_t n), (mag, sa, sv, st, level, na, nv, n))

// active[i] = 1 where the field pauses (reader) or a subcarrier stands clear of the field and of the detector's noise (tag); returns their number
DECT2_SIMD_BODY size_t findActivityBody(const float* mag, const float* sa, const float* sv, const float* level, const float* na, const float* nv, int* active, size_t n) {
    size_t i = 0;
    int count = 0;
    typedef int Int4 __attribute__((vector_size(16)));
    typedef int Int4U __attribute__((vector_size(16), aligned(4), may_alias));
    Int4 sum = {};
    for (; i + 4 <= n; i += 4) {
        const Four l = NFC_LOAD(level + i), gate = l * 0.05f, a = NFC_LOAD(sa + i), v = NFC_LOAD(sv + i);
        const Int4 pause = (Int4)(l > 1e-6f) & (Int4)(NFC_LOAD(mag + i) < l * kPauseFrac);
        const Int4 subA = (Int4)(a > gate) & (Int4)(a > NFC_LOAD(na + i) * 4.f), subV = (Int4)(v > gate) & (Int4)(v > NFC_LOAD(nv + i) * 4.f);
        const Int4 on = (pause | subA | subV) & 1;
        *(Int4U*)(active + i) = on;
        sum += on;
    }
    for (int k = 0; k < 4; k++) count += sum[k];
    for (; i < n; i++) {
        const float gate = level[i] * 0.05f;
        active[i] = (level[i] > 1e-6f && mag[i] < level[i] * kPauseFrac) || (sa[i] > gate && sa[i] > na[i] * 4.f) || (sv[i] > gate && sv[i] > nv[i] * 4.f);
        count += active[i];
    }
    return (size_t)count;
}
DECT2_AVX2_DISPATCH(size_t, findActivity, (const float* mag, const float* sa, const float* sv, const float* level, const float* na, const float* nv, int* active, size_t n), (mag, sa, sv, level, na, nv, active, n))

// the largest of the n values at p and `from`; with sign = -1 the largest of -v
float largest(const float* p, size_t n, float from, float sign = 1.f) {
    Four m = {from, from, from, from};
    size_t i = 0;
    for (; i + 4 <= n; i += 4) { const Four x = NFC_LOAD(p + i) * sign; m = x > m ? x : m; }
    float out = from;
    for (int k = 0; k < 4; k++) out = std::max(out, (float)m[k]);
    for (; i < n; i++) out = std::max(out, p[i] * sign);
    return out;
}
float largest(const std::vector<float>& v, float from, float sign = 1.f) { return largest(v.data(), v.size(), from, sign); }
}  // namespace

struct Demod::State {
    static constexpr size_t kTab = 256;   // samples of the mixer table, and the longest stretch worked on at a time
    double fs = 0, offset = 0;
    // Running levels: [0] the field, a slow maximum of |x| (the un-paused field); [1], [2] the A and V subcarrier detectors while nothing
    // is happening, which is the quantisation / thermal noise they show.
    double levels[3] = {};
    // subcarrier mixers (Type A/B at 847.5 kHz, 15693 at 423.75 kHz), each with a 3-pole low-pass after the down-mix so the carrier
    // leakage at the (negative) subcarrier image is well below the detection threshold while the data band passes.
    // The table always starts at phase 0: when it wraps, the poles are turned back by the phase it covered instead, as only their
    // magnitude is used.
    float rot[4 * kTab], rotJ[4 * kTab];
    double stepA = 0, stepV = 0;        // radians per sample
    size_t pos = 0;                     // place in the table
    float lp[12] = {};
    float alpha[4] = {0.2f, 0.2f, 0.1f, 0.1f};
    float peakSub = 0, peakField = 0;   // the largest since the last reset, linear
    // burst capture
    std::vector<float> env;             // field envelope, |x|
    std::vector<float> subA;            // 847.5 kHz subcarrier magnitude
    std::vector<float> subV;            // 423.75 kHz subcarrier magnitude
    bool inBurst = false;
    size_t idleRun = 0;
    double sampleTime = 0;              // absolute time of env[0..]
    uint64_t sampleIdx = 0;

    void restartTable() {               // table place back to 0, the poles turned so that their phase against the table is unchanged
        const std::complex<float> back[2] = {std::complex<float>(std::polar(1.0, -stepA * (double)pos)), std::complex<float>(std::polar(1.0, -stepV * (double)pos))};
        for (int k = 0; k < 6; k++) {
            const std::complex<float> v = std::complex<float>(lp[2 * k], lp[2 * k + 1]) * back[k & 1];
            lp[2 * k] = v.real(); lp[2 * k + 1] = v.imag();
        }
        pos = 0;
    }
    void makeTable() {
        restartTable();
        const double w = fs > 0 ? -2.0 * 3.14159265358979 / fs : 0;
        stepA = w * (kSubA + offset); stepV = w * (kSubV + offset);
        for (size_t i = 0; i < kTab; i++) {
            const double a = stepA * (double)i, v = stepV * (double)i;
            float* r = rot + 4 * i; float* j = rotJ + 4 * i;
            r[0] = (float)std::cos(a); r[1] = (float)std::sin(a); r[2] = (float)std::cos(v); r[3] = (float)std::sin(v);
            j[0] = -r[1]; j[1] = r[0]; j[2] = -r[3]; j[3] = r[2];
        }
    }
};

Demod::Demod(double fs) : st_(std::make_shared<State>()) { setFs(fs); }

void Demod::setFs(double fs) {
    State& s = *st_;
    s.fs = fs;
    // Type A/B path passes the ~106 kbit/s data (cutoff ~160 kHz); ISO 15693 path passes the ~26 kbit/s data (cutoff ~55 kHz). Both
    // reject their subcarrier-frequency carrier leakage by about -45 dB across three poles.
    s.alpha[0] = s.alpha[1] = fs > 0 ? (float)(1.0 - std::exp(-2.0 * 3.14159265358979 * 160e3 / fs)) : 0.2f;
    s.alpha[2] = s.alpha[3] = fs > 0 ? (float)(1.0 - std::exp(-2.0 * 3.14159265358979 * 55e3 / fs)) : 0.1f;
    s.makeTable();
    reset();
}

void Demod::setCarrierOffset(double hz) {
    State& s = *st_;
    if (hz == s.offset) return;
    s.offset = hz;
    s.makeTable();
}

void Demod::reset() {
    State& s = *st_;
    std::fill(std::begin(s.levels), std::end(s.levels), 0.0);
    s.peakSub = s.peakField = 0;
    std::fill(std::begin(s.lp), std::end(s.lp), 0.f);
    s.env.clear(); s.subA.clear(); s.subV.clear();
    s.inBurst = false; s.idleRun = 0; s.sampleTime = 0; s.sampleIdx = 0;
    peakSubDb_ = -200; carrierDb_ = -200;
}

// Convert a subcarrier-magnitude envelope burst into bits via Manchester (first vs second half of each etu). The tag SOF is one
// full-on etu (both halves high), which aligns the bit grid and is skipped.
// Does a decoded Type A tag answer have the shape of one? In a weak capture the leakage of a reader's pauses and the quantisation noise
// reach the subcarrier detector and decode to a byte or two that pass parity half the time, so short answers must be an ATQA (2 bytes,
// reserved bits clear, UID size not 3), a SAK / CRC_A-carrying frame, or the 5 bytes of a UID with its BCC; a longer one must pass its
// parity or its CRC_A.
static bool tagFramePlausible(const std::vector<uint8_t>& b, bool parityOk, size_t parityErrors) {
    if (b.empty()) return false;
    if (b.size() >= 3 && crcAOk(b)) return true;
    if (b.size() == 5) { return !(b[0] ^ b[1] ^ b[2] ^ b[3] ^ b[4]); }   // UID and BCC: the XOR check is strong enough on its own
    if (b.size() == 2) return parityOk && (b[0] >> 6) != 3 && !(b[0] & 0x20) && !(b[1] & 0xF0);   // ATQA
    if (b.size() <= 4) return false;
    return parityOk || (b.size() >= 8 && parityErrors <= std::max<size_t>(1, b.size() / 16));   // a long run with a stray bit error is a real answer (shown with its parity flagged); noise fails half its bytes
}

static std::vector<uint8_t> manchesterBits(const std::vector<float>& e, double spEtu, float* contrast = nullptr) {
    double cSum = 0; int cN = 0;
    if (contrast) *contrast = 0;
    const float peak = largest(e, 0.f);
    if (peak <= 0 || spEtu < 2) return {};
    const float th = peak * 0.3f;
    size_t start = 0; while (start < e.size() && e[start] < th) start++;
    // skip a full-on SOF etu if present (both halves high)
    {
        double first = 0, second = 0; const size_t h = (size_t)(start + spEtu / 2);
        for (size_t i = start; i < h && i < e.size(); i++) first += e[i];
        for (size_t i = h; i < (size_t)(start + spEtu) && i < e.size(); i++) second += e[i];
        const double on = th * (spEtu / 2) * 0.5;
        if (first > on && second > on) start += (size_t)spEtu;   // SOF marker
    }
    std::vector<uint8_t> bits;
    for (double c = start; c + spEtu <= e.size(); c += spEtu) {
        double first = 0, second = 0;
        const size_t h = (size_t)(c + spEtu / 2);
        for (size_t i = (size_t)c; i < h && i < e.size(); i++) first += e[i];
        for (size_t i = h; i < (size_t)(c + spEtu) && i < e.size(); i++) second += e[i];
        if (first < th * spEtu * 0.25 && second < th * spEtu * 0.25) break;   // EOF: no subcarrier in either half
        bits.push_back(first > second ? 1 : 0);   // subcarrier in the first half = logic 1
        cSum += std::fabs(first - second) / (first + second + 1e-12); cN++;   // a real Manchester bit has the subcarrier in one half only
    }
    if (contrast) *contrast = cN ? (float)(cSum / cN) : 0.f;
    return bits;
}

// decode one captured burst (field envelope + the two subcarrier envelopes), emit any frames found
static void decodeBurst(const std::function<void(const RawFrame&)>& onFrame, double fs,
                        const std::vector<float>& env, const std::vector<float>& subA, const std::vector<float>& subV,
                        double t0, float fieldLevel, float noiseA, float noiseV) {
    const double spEtu = fs * kEtu;   // samples per etu
    if (spEtu < 4) return;
    if (fieldLevel < kMinField) return;   // no carrier: the 'pauses' and 'subcarriers' of a bare noise floor are not frames

    const float subAPk = largest(subA, 0.f), subVPk = largest(subV, 0.f), envMin = -largest(env, -fieldLevel, -1.f);
    // A reader (PCD) frame drives the field to ~0 during its pauses; a tag (PICC) answer keeps the field on and adds a subcarrier.
    const bool hasPause = fieldLevel > 0 && envMin < fieldLevel * kPauseFrac;

    auto db = [](float lin) { return lin > 0 ? 20.0f * std::log10(lin) : -200.0f; };

    if (!hasPause) {   // tag answer
        // an answer must stand clear of the detectors' own noise (a weak 8-bit capture: the quantisation noise of the carrier alone
        // reaches 5 % of it) and, when its parity fails, by a wide margin: a noise burst is not shown as a frame (#271)
        const float gateA = std::max(fieldLevel * 0.05f, noiseA * 10.f), gateV = std::max(fieldLevel * 0.05f, noiseV * 10.f);
        if (subAPk > gateA && subAPk >= subVPk) {   // Type A/B on 847.5 kHz
            float contrast = 0;
            const std::vector<uint8_t> bits = manchesterBits(subA, spEtu, &contrast);
            int b = 0; bool par = true;
            std::vector<uint8_t> bytes = bitsToBytes(bits, b, par);
            if (contrast < 0.2f) bytes.clear();                                    // the halves do not differ like Manchester: noise
            size_t perr = 0;
            for (size_t g = 0; g + 9 <= bits.size(); g += 9) { int ones = 0; for (int k = 0; k < 9; k++) ones += bits[g + (size_t)k]; if (!(ones & 1)) perr++; }
            if (!tagFramePlausible(bytes, par, perr)) bytes.clear();                     // a noise burst has the shape of no tag answer
            if (!bytes.empty()) {
                RawFrame f; f.proto = Proto::TypeA; f.fromReader = false; f.bits = b; f.parityOk = par;
                f.bytes = bytes; f.timeSec = t0; f.levelDb = db(subAPk);
                onFrame(f);
            }
        } else if (subVPk > gateV) {   // ISO 15693 on 423.75 kHz (high data rate fc/512 = 4 etu/bit, no per-byte parity)
            float contrast = 0;
            const std::vector<uint8_t> bits = manchesterBits(subV, spEtu * 4.0, &contrast);
            std::vector<uint8_t> bytes;
            for (size_t i = 0; i + 8 <= bits.size(); i += 8) { uint8_t by = 0; for (int k = 0; k < 8; k++) by |= (uint8_t)(bits[i+k] << k); bytes.push_back(by); }
            if (contrast < 0.2f || bytes.size() < 3) bytes.clear();                 // an ISO 15693 answer is a flag, data and a CRC_16 at least
            if (!bytes.empty()) {
                RawFrame f; f.proto = Proto::V15693; f.fromReader = false; f.bits = (int)bytes.size()*8; f.parityOk = true;
                f.bytes = bytes; f.timeSec = t0; f.levelDb = db(subVPk);
                onFrame(f);
            }
        }
        return;
    }

    // --- reader burst: find the pauses ---
    const float th = fieldLevel * kPauseFrac;
    std::vector<size_t> pauseCentre;
    std::vector<size_t> edge(env.size() + 1);   // where the envelope crosses th, down and up in turn; written without a branch, as noise crosses it at random
    size_t edges = 0;
    bool below = false;
    for (size_t i = 0; i < env.size(); i++) {
        const bool now = env[i] < th;
        edge[edges] = i;
        edges += (size_t)(now != below);
        below = now;
    }
    for (size_t k = 0; k + 1 < edges; k += 2) pauseCentre.push_back((edge[k] + edge[k + 1]) / 2);
    if (pauseCentre.empty()) return;

    // ISO 15693 1-of-4: pauses are ~spEtu wide spaced ~8*spEtu (75.5 us). Heuristic: the gap between the first two pauses.
    bool looksVicinity = false;
    if (pauseCentre.size() >= 2) {
        double meanGap = 0; int ng = 0;
        for (size_t i = 1; i < pauseCentre.size(); i++) { meanGap += pauseCentre[i] - pauseCentre[i-1]; ng++; }
        meanGap /= std::max(1, ng);
        if (meanGap > spEtu * 4.0) looksVicinity = true;   // sparse pauses = vicinity PPM
    }

    if (looksVicinity) {
        // 1-of-4: a symbol is 8 etu long (256/fc = 2 etu pause slot grid of 4). The pause position in the symbol encodes 2 bits.
        const double sym = spEtu * 8.0;
        const size_t sof = pauseCentre.front();
        std::vector<uint8_t> bitsV;
        for (double c = sof; c + sym <= env.size(); c += sym) {
            // find the pause nearest this symbol window
            double best = -1; for (size_t p : pauseCentre) if (p >= c - spEtu && p < c + sym) { best = p - c; }
            if (best < 0) break;
            const int slot = std::min(3, std::max(0, (int)std::round((best - spEtu) / (spEtu * 2.0))));
            bitsV.push_back(slot & 1); bitsV.push_back((slot >> 1) & 1);
        }
        std::vector<uint8_t> bytes;
        for (size_t i = 0; i + 8 <= bitsV.size(); i += 8) { uint8_t by = 0; for (int k = 0; k < 8; k++) by |= (uint8_t)(bitsV[i+k] << k); bytes.push_back(by); }
        if (!bytes.empty()) {
            RawFrame f; f.proto = Proto::V15693; f.fromReader = true; f.bits = (int)bytes.size()*8; f.parityOk = true;
            f.bytes = bytes; f.timeSec = t0; f.levelDb = db(fieldLevel);
            onFrame(f);
        }
        return;
    }

    // ISO 14443 Type A reader: the first pause is the start of communication (Z). Every other pause sits on the half-etu grid from it:
    // on a whole etu it is a Z (first half), on a half it is an X (second half). The last pause ends the frame: a Z there is the
    // logic 0 of the end of communication (the data ends one etu before it); an X there is the last data bit (a 1), and the end of
    // communication after a 1 is a Y without any pause. So the bit count follows exactly, and a 7-bit short frame (REQA, WUPA) is
    // told from a 9-bits-per-byte one.
    const double c0 = (double)pauseCentre.front();
    std::vector<int> half;   // pause position in half etus from the first pause
    bool onGrid = true;
    for (size_t pi = 1; pi < pauseCentre.size(); pi++) {
        const double h = 2.0 * ((double)pauseCentre[pi] - c0) / spEtu;
        const int hi = (int)std::lround(h);
        if (std::fabs(h - hi) > 0.45) onGrid = false;
        if (hi > 0 && (half.empty() || hi != half.back())) half.push_back(hi);
    }
    if (half.empty() || half.back() > 2 * 4096) return;
    const int lastH = half.back();
    const int dataEtus = (lastH % 2 == 0) ? lastH / 2 - 1 : (lastH - 1) / 2;
    if (dataEtus < 7) return;                                   // shorter than a REQA: not a frame
    std::vector<uint8_t> bits((size_t)dataEtus, 0);
    bool legal = onGrid;
    for (int h : half) {
        const int etu = h / 2;
        if (h % 2) { if (etu >= 1 && etu <= dataEtus) bits[(size_t)etu - 1] = 1; }
        else if (etu >= 1 && etu <= dataEtus && etu >= 2 && bits[(size_t)etu - 2] == 1) legal = false;   // a Z straight after an X cannot happen
    }
    RawFrame best; best.proto = Proto::TypeA; best.fromReader = true; best.timeSec = t0; best.levelDb = db(fieldLevel);
    int b = 0; bool par = false;
    std::vector<uint8_t> use = bits;
    if (use.size() != 7 && use.size() % 9 != 0) use.resize(use.size() / 9 * 9);   // a timing slip: keep whole bytes only
    std::vector<uint8_t> bytes = bitsToBytes(use, b, par);
    if (bytes.empty()) return;
    if (!par && bytes.size() <= 2) return;   // a short fragment that fails its parity is a glitch, not a frame
    best.bits = b; best.parityOk = par && legal && use.size() == bits.size(); best.bytes = bytes;
    onFrame(best);
}

void Demod::feed(const std::complex<float>* x, size_t n) {
    State& s = *st_;
    if (s.fs <= 0 || !onFrame_) { return; }
    DenormalsOff flush;
    const size_t idleMax = (size_t)(kIdleEtu * s.fs * kEtu), burstMax = (size_t)(s.fs * 0.02);   // safety cap ~20 ms
    float mag[State::kTab], sa[State::kTab], sv[State::kTab], y[4 * State::kTab], level[State::kTab], na[State::kTab], nv[State::kTab];
    int active[State::kTab];
    auto publishPeaks = [&] {
        if (s.peakSub > 0) peakSubDb_ = std::max(peakSubDb_, 20.f * std::log10(s.peakSub));
        if (s.peakField > 0) carrierDb_ = std::max(carrierDb_, 20.f * std::log10(s.peakField));
    };
    while (n > 0) {
        const size_t m = std::min(n, State::kTab - s.pos);
        const float* xf = reinterpret_cast<const float*>(x);
        magnitudes(xf, mag, m);
        subcarriers(xf, s.rot + 4 * s.pos, s.rotJ + 4 * s.pos, s.alpha, s.lp, y, m);
        subMagnitudes(y, sa, sv, m);
        s.pos += m;
        if (s.pos == State::kTab) s.restartTable();

        // The noise levels start, from the first values they see, once there is a field. In a stretch it falls by an eighth at most, so
        // well above that limit the whole stretch can be followed in one go.
        double* lv = s.levels;
        if (lv[0] > 2e-6 && lv[1] > 1e-30) {
            followLevels(mag, sa, sv, lv, level, na, nv, m);
        } else {
            for (size_t i = 0; i < m; i++) {
                const double noise[2] = {lv[1], lv[2]};
                followLevels(mag + i, sa + i, sv + i, lv, level + i, na + i, nv + i, 1);
                if (lv[0] <= 1e-6) { lv[1] = noise[0]; lv[2] = noise[1]; }
                else if (noise[0] == 0) { lv[1] = sa[i]; lv[2] = sv[i]; }
                na[i] = (float)lv[1]; nv[i] = (float)lv[2];
            }
        }
        s.peakSub = largest(sa, m, s.peakSub); s.peakField = largest(level, m, s.peakField);
        const size_t activity = findActivity(mag, sa, sv, level, na, nv, active, m);

        if (s.inBurst || activity) {
            size_t from = 0;   // first sample of this stretch that the burst does not hold yet
            auto keep = [&](size_t to) {
                s.env.insert(s.env.end(), mag + from, mag + to);
                s.subA.insert(s.subA.end(), sa + from, sa + to);
                s.subV.insert(s.subV.end(), sv + from, sv + to);
            };
            size_t idle = s.idleRun, room = s.inBurst ? burstMax - s.env.size() : 0;   // room: samples the burst may still take before the cap
            bool inBurst = s.inBurst;
            for (size_t i = 0; i < m; i++) {
                if (!inBurst) {
                    if (!active[i]) continue;
                    inBurst = true; idle = 0; from = i; room = burstMax;
                    s.env.clear(); s.subA.clear(); s.subV.clear();
                    s.sampleTime = (double)(s.sampleIdx + i) / s.fs;
                }
                idle = active[i] ? 0 : idle + 1;
                if (idle > idleMax || room == 0) {
                    keep(i + 1);
                    publishPeaks();
                    decodeBurst(onFrame_, s.fs, s.env, s.subA, s.subV, s.sampleTime, level[i], na[i], nv[i]);
                    inBurst = false; idle = 0;
                } else room--;
            }
            if (inBurst) keep(m);
            s.idleRun = idle; s.inBurst = inBurst;
        }
        s.sampleIdx += m;
        x += m; n -= m;
    }
    publishPeaks();
}

}  // namespace dect2::nfc
