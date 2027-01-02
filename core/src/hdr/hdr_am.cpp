// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HD Radio AM physical layer (NRSC-5 layer 1, AM: sections 11 to 14). The standard's up-converter keeps the spectrum the right way
// round, so subcarrier k is k spacings above the carrier. The analog carrier is on the real axis.
#include "dect2/hdr/hdr_phy.h"
#include "dect2/common/mathconst.h"
#include "dect2/hdr/hdr_fec.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cmath>
#include <deque>

namespace dect2 { namespace hdr {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kUp = 16;                     // kRateFm / kRateAm
constexpr int kReach = 174;                 // a pulse covers +-kReach samples of kRateAm around its centre
constexpr int kSpill = kReach - kSymAm / 2; // how far it reaches past its symbol period

// constellation levels of one axis, indexed by that axis's bits (tables 12-1, 12-4, 12-5)
const float kAxis64[8] = {-3.5f, 3.5f, -0.5f, 0.5f, -2.5f, 2.5f, -1.5f, 1.5f};
const float kAxis16[4] = {-1.5f, 1.5f, -0.5f, 0.5f};
const float kAxis4[2] = {-0.5f, 0.5f};

// pulse shape (13.2) at `over` points per sample of kRateAm, centre at index kReach * over
std::vector<float> amPulse(int over) {
    const double alpha = (double)kCpAm / kFftAm, flat = (1 - alpha) / 2 * kFftAm, foot = (1 + alpha) / 2 * kFftAm;
    const double sigma = kSymAm / 90.0, du = 1.0 / 16;
    std::vector<double> g;
    for (double u = -5 * sigma; u <= 5 * sigma; u += du) g.push_back(std::exp(-0.5 * u * u / (sigma * sigma)));
    double norm = 0;
    for (double v : g) norm += v;
    std::vector<float> w((size_t)(2 * kReach * over + 1));
    for (size_t i = 0; i < w.size(); i++) {
        const double x = (double)i / over - kReach;
        double sum = 0;
        for (size_t j = 0; j < g.size(); j++) {
            const double a = std::fabs(x - (-5 * sigma + (double)j * du));
            if (a <= flat) sum += g[j];
            else if (a < foot) sum += g[j] * 0.5 * (1 + std::cos(kPi * (a - flat) / (foot - flat)));
        }
        w[i] = (float)std::sqrt(sum / norm);
    }
    return w;
}

uint32_t parityOf(uint32_t v) {
    uint32_t p = 0;
    for (; v; v >>= 1) p ^= v & 1u;
    return p;
}

// the 32-bit system control word (11.2); bit 31 goes out in row 0. Power level and PIDS power flags are 0.
uint32_t amControlWord(int bc, int smi, bool reduced = false) {
    uint32_t w = (0x32u << 25) | (1u << 22) | (3u << 9);       // the sync bits
    const uint32_t count = (uint32_t)bc & 7u;
    w |= count << 12;
    w |= (reduced ? 1u : 0u) << 16;                          // reduced digital bandwidth indicator
    w |= (parityOf(count) ^ (reduced ? 1u : 0u)) << 11;
    w |= ((uint32_t)smi & 31u) << 1;
    w |= parityOf((uint32_t)smi & 31u);
    return w;
}

cf32 mirrored(cf32 v) { return -std::conj(v); }   // what the lower sideband carries

}

cf32 amQam64(int w) { return cf32(kAxis64[w & 7], kAxis64[(w >> 3) & 7]); }
cf32 amQam16(int w) { return cf32(kAxis16[w & 3], kAxis16[(w >> 2) & 3]); }
cf32 amQpsk(int w) { return cf32(kAxis4[w & 1], kAxis4[(w >> 1) & 1]); }

// ---- transmitter

// The pulses are built directly at kRateFm (an inverse transform kUp times as long), so there is no interpolation filter.
// The output runs kSpill samples of kRateAm behind the symbol grid.
// The pulse covers centre-reach .. centre+reach inclusive, so the tail carried into the next block is one sample longer than 2*kSpill.
AmTx::AmTx() : X_((size_t)kFftAm * kUp), shape_(amPulse(kUp)), over_((size_t)(2 * kSpill) * kUp + 1) {}

void AmTx::block(const uint8_t* pl, const uint8_t* pu, const uint8_t* s, const uint8_t* t, const uint8_t* pids, int bc, const AmLevels& lv,
                 std::vector<cf32>& out, bool ma3, bool reduced) {
    const int n = kFftAm * kUp, period = kSymAm * kUp, reach = kReach * kUp;
    std::vector<cf32> y((size_t)(kBlk * period + 2 * kSpill * kUp) + 1, cf32(0, 0));   // + 1: the last pulse ends at centre + reach, inclusive
    std::copy(over_.begin(), over_.end(), y.begin());
    const uint32_t word = amControlWord(bc, ma3 ? 2 : 1, reduced);
    Fft fft(n);
    auto at = [&](int k) -> cf32& { return X_[(size_t)(k < 0 ? k + n : k)]; };
    for (int row = 0; row < kBlk; row++) {
        std::fill(X_.begin(), X_.end(), cf32(0, 0));
        const cf32 ref = cf32(0, (word >> (31 - row)) & 1u ? 0.5f : -0.5f) * lv.ref;
        at(1) = ref;
        at(-1) = mirrored(ref);
        const int e = row * kAmCols;
        const cf32 p0 = amQam16(pids[2 * row]) * lv.pids, p1 = amQam16(pids[2 * row + 1]) * lv.pids;
        for (int c = 0; c < kAmCols; c++) {
            const cf32 low = amQam64(pl[e + c]) * lv.pri, high = amQam64(pu[e + c]) * lv.pri;
            if (!ma3) {
                at(57 + c) = high;
                at(-(57 + c)) = mirrored(low);
                const cf32 sec = amQam16(s[e + c]) * lv.sec, ter = amQpsk(t[e + c]) * lv.ter;
                at(2 + c) = ter;
                at(-(2 + c)) = mirrored(ter);
                at(28 + c) = sec;
                at(-(28 + c)) = mirrored(sec);
            } else {
                at(2 + c) = high;
                at(-(2 + c)) = mirrored(low);
                at(28 + c) = amQam64(s[e + c]) * lv.sec;
                at(-(28 + c)) = mirrored(amQam64(t[e + c]) * lv.ter);
            }
        }
        if (!ma3) {
            at(27) = p0;
            at(-27) = mirrored(p0);
            at(53) = p1;
            at(-53) = mirrored(p1);
        } else {
            at(-27) = mirrored(p0);
            at(27) = p1;
        }
        if (reduced) {
            // no secondary and tertiary sidebands, and in MA1 no PIDS1 (6.3.2)
            if (!ma3) {
                for (int k = 2; k < 53; k++) at(k) = at(-k) = cf32(0, 0);
            } else {
                for (int k = 28; k < 28 + kAmCols; k++) at(k) = at(-k) = cf32(0, 0);
            }
        }
        fft.inverse(X_.data());
        const int centre = (kSpill + kSymAm / 2 + row * kSymAm) * kUp;
        for (int m = -reach; m <= reach; m++) y[(size_t)(centre + m)] += X_[(size_t)((m + n) % n)] * shape_[(size_t)(m + reach)];
    }
    out.insert(out.end(), y.begin(), y.begin() + (std::ptrdiff_t)kBlk * period);
    std::copy(y.begin() + (std::ptrdiff_t)kBlk * period, y.end(), over_.begin());
}

// ---- receiver

namespace {

constexpr int kTaps = 257;                       // low pass in front of the rate change
constexpr int kAcqFft = 16384;                   // carrier search
constexpr int kAcqSyms = 64;                     // symbols averaged to find the symbol timing
constexpr int kSyncSyms = 3 * kBlk;              // symbols searched for the block sync: two whole blocks
constexpr int kCarMax = 81;
constexpr int kPre = 2 * kSymAm;                 // history kept behind the next symbol
constexpr uint32_t kSyncMask = (0x7Fu << 25) | (1u << 22) | (1u << 17) | (3u << 9);
enum Mat { PL, PU, S, T, PIDS, kMats };

std::vector<float> decimationFilter() {
    std::vector<float> t((size_t)kTaps);
    const double fc = 22000.0 / kRateFm;
    double sum = 0;
    for (int i = 0; i < kTaps; i++) {
        const double n = i - kTaps / 2;
        const double lp = n == 0 ? 2 * fc : std::sin(2 * kPi * fc * n) / (kPi * n);
        const double win = 0.42 - 0.5 * std::cos(2 * kPi * i / (kTaps - 1)) + 0.08 * std::cos(4 * kPi * i / (kTaps - 1));
        t[(size_t)i] = (float)(lp * win);
        sum += lp * win;
    }
    for (float& v : t) v = (float)(v / sum);
    return t;
}

// soft values of the bits of one axis (positive = 1), max-log
void axisSoft(float v, const float* levels, int bits, float gain, float* out) {
    for (int b = 0; b < bits; b++) {
        float d[2] = {1e30f, 1e30f};
        for (int i = 0; i < (1 << bits); i++) {
            const float e = (v - levels[i]) * (v - levels[i]);
            float& best = d[(i >> b) & 1];
            best = std::min(best, e);
        }
        out[b] = (d[0] - d[1]) * gain;
    }
}

float nearest(float v, const float* levels, int n) {
    float best = levels[0];
    for (int i = 1; i < n; i++)
        if (std::fabs(v - levels[i]) < std::fabs(v - best)) best = levels[i];
    return best;
}

// bits per axis of a matrix in each service mode, and its training word (table 10-5)
int axisBits(int m, bool ma3) {
    if (m == PIDS) return 2;
    if (m == PL || m == PU || ma3) return 3;
    return m == S ? 2 : 1;
}
const float* axisLevels(int bits) { return bits == 3 ? kAxis64 : bits == 2 ? kAxis16 : kAxis4; }
cf32 trainingPoint(int m, bool ma3) {
    const int bits = axisBits(m, ma3);
    return bits == 3 ? amQam64(0x25) : bits == 2 ? amQam16(0x9) : amQpsk(0x2);
}

// from punctured to mother code positions
std::vector<float> depuncture(const float* kept, int len, const uint8_t* pattern, int period) {
    std::vector<float> full((size_t)len * 3, 0.f);
    size_t k = 0;
    for (size_t i = 0; i < full.size(); i++)
        if (pattern[i % (size_t)period]) full[i] = kept[k++];
    return full;
}

}

struct AmRx::Impl {
    bool reduced = false, reducedSeen = false;   // the reduced digital bandwidth indicator
    L1Sink* sink;
    L1Stats st;
    std::vector<float> shape = amPulse(1), taps = decimationFilter();
    Fft fft{kFftAm};

    std::vector<cf32> in;                        // input at kRateFm not yet used by the decimator
    std::vector<cf32> raw;                       // at kRateAm, waiting for the carrier search
    std::vector<cf32> buf;                       // at kRateAm, turned so that the carrier is real
    double pos = 0;                              // centre of the next symbol, as an index into buf
    bool locked = false;                         // the carrier loop is running
    double ph = 0, w = 0;                        // carrier loop: phase, radians per sample
    cf32 carrier = cf32(0, 0);                   // its filtered error signal

    bool fresh = true;
    int badBlocks = 0, bc = -1, mode = 1;
    cf32 gain[kMats][kAmCols];
    bool haveGain = false;
    // soft values of the frame being filled, per matrix element and bit
    std::vector<float> frame[4];
    int blocksHave = 0;
    std::deque<std::vector<float>> mainP1, mainP3;   // main halves waiting for their backup (diversity delay)
    double drift = 0;                            // timing corrections added up for the clock estimate
    int driftBlocks = 0;
    bool ppmReady = false;
    double ppm = 0;
    Viterbi vit;

    explicit Impl(L1Sink* s) : sink(s) {}

    void reset() {
        st = L1Stats();
        in.clear();
        restart();
    }

    void restart() {
        st.state = 0;
        st.bc = -1;
        st.mode = -1;
        reduced = reducedSeen = false;
        st.merLower = st.merUpper = 0;
        st.constel.clear();
        raw.clear();
        buf.clear();
        locked = false;
        fresh = true;
        haveGain = false;
        badBlocks = 0;
        bc = -1;
        mode = 1;
        blocksHave = 0;
        mainP1.clear();
        mainP3.clear();
        drift = 0;
        driftBlocks = 0;
        ppmReady = false;
    }

    // the carrier is the strongest line near zero
    void acquireCarrier() {
        Fft big(kAcqFft);
        std::vector<cf32> x((size_t)kAcqFft);
        for (int i = 0; i < kAcqFft; i++) x[(size_t)i] = raw[(size_t)i] * (float)(0.5 - 0.5 * std::cos(2 * kPi * i / kAcqFft));
        big.forward(x.data());
        auto mag = [&](int k) { return math::mag(x[(size_t)((k + kAcqFft) % kAcqFft)]); };
        const int range = (int)(1000.0 / kRateAm * kAcqFft);
        int best = 0;
        for (int k = -range; k <= range; k++)
            if (mag(k) > mag(best)) best = k;
        const double a = mag(best - 1), b = mag(best), c = mag(best + 1);
        const double den = a - 2 * b + c;
        w = 2 * kPi * (best + (den < 0 ? 0.5 * (a - c) / den : 0.0)) / kAcqFft;
        cf32 sum(0, 0);
        for (int i = 0; i < 2048; i++) sum += raw[(size_t)i] * cf32((float)std::cos(w * i), -(float)std::sin(w * i));
        ph = std::arg(sum);
        carrier = cf32(math::mag(sum) / 2048.f, 0);
        locked = true;
        for (cf32 v : raw) track(v);
        raw.clear();
        pos = kReach;
    }

    // second order carrier loop, about 10 Hz wide
    void track(cf32 v) {
        const cf32 y = v * cf32((float)std::cos(ph), -(float)std::sin(ph));
        buf.push_back(y);
        carrier += (y - carrier) * 0.01f;
        const float level = math::mag(carrier);
        const double err = level > 0 ? std::atan2(carrier.imag(), carrier.real()) : 0.0;
        w += 4e-7 * err;
        ph = std::remainder(ph + w + 1.8e-3 * err, 2 * kPi);
        st.cfoHz = w * kRateAm / (2 * kPi);
    }

    // Symbol timing from the quadrature part, which the analog audio does not reach: each pulse repeats kFftAm samples apart
    bool findSymbols() {
        const int need = kPre + (kAcqSyms + 3) * kSymAm;
        if ((int)buf.size() < need) return false;
        const int half = kFftAm / 2;
        std::vector<float> g;
        for (int m = -(kReach - half); m <= kReach - half; m++) g.push_back(shape[(size_t)(kReach + m - half)] * shape[(size_t)(kReach + m + half)]);
        const int gHalf = kReach - half;
        float best = 0;
        int bestT = 0;
        for (int t = 0; t < kSymAm; t++) {
            float c = 0, e = 0;
            for (int s = 0; s < kAcqSyms; s++)
                for (int m = -gHalf; m <= gHalf; m++) {
                    const int i = kPre + s * kSymAm + t + m;
                    const float a = buf[(size_t)(i - half)].imag(), b = buf[(size_t)(i + half)].imag();
                    c += a * b * g[(size_t)(m + gHalf)];
                    e += 0.5f * (a * a + b * b) * g[(size_t)(m + gHalf)];
                }
            const float rho = e > 0 ? c / e : 0.f;
            if (rho > best) { best = rho; bestT = t; }
        }
        if (best < 0.08f) { restart(); return true; }
        pos = kPre + bestT;
        st.state = 1;
        return true;
    }

    // matched filter and transform of the symbol centred at `centre`; Y gets subcarriers -kCarMax .. kCarMax
    void demod(double centre, cf32* Y) {
        const int i0 = (int)std::llround(centre);
        std::vector<cf32> x((size_t)kFftAm, cf32(0, 0));
        for (int m = -kReach; m <= kReach; m++) x[(size_t)((m + kFftAm) % kFftAm)] += buf[(size_t)(i0 + m)] * shape[(size_t)(m + kReach)];
        fft.forward(x.data());
        for (int k = -kCarMax; k <= kCarMax; k++) {
            const double a = 2 * kPi * k * (i0 - centre) / kFftAm;
            Y[k + kCarMax] = x[(size_t)((k + kFftAm) % kFftAm)] * cf32((float)std::cos(a), -(float)std::sin(a));
        }
    }

    // soft value of the reference subcarriers, positive for a 1. A conjugated input gives the opposite sign and does not hold sync.
    static float refSoft(const cf32* Y) { return Y[kCarMax + 1].imag() + Y[kCarMax - 1].imag(); }

    bool findBlocks() {
        if ((double)buf.size() < pos + kSyncSyms * kSymAm + kReach + 1) return false;
        std::vector<float> r((size_t)kSyncSyms);
        cf32 Y[2 * kCarMax + 1];
        for (int n = 0; n < kSyncSyms; n++) { demod(pos + n * kSymAm, Y); r[(size_t)n] = refSoft(Y); }
        const uint32_t known = amControlWord(0, 0);
        float best = 0;
        int bestRow = 0;
        for (int o = 0; o < kBlk; o++) {
            float num = 0, den = 0;
            for (int blk = 0; blk < 2; blk++)
                for (int row = 0; row < kBlk; row++) {
                    if (!((kSyncMask >> (31 - row)) & 1u)) continue;
                    const float v = r[(size_t)(o + blk * kBlk + row)];
                    num += (known >> (31 - row)) & 1u ? v : -v;
                    den += std::fabs(v);
                }
            const float score = den > 0 ? num / den : 0.f;
            if (score > best) { best = score; bestRow = o; }
        }
        if (best < 0.7f) { restart(); return true; }
        pos += bestRow * kSymAm;
        st.state = 2;
        st.syncs++;
        if (sink) sink->blockSync();
        return true;
    }

    // one block while in sync
    bool trackBlock() {
        if ((double)buf.size() < pos + kBlk * kSymAm + kReach + kCpAm + 1) return false;
        std::vector<cf32> Y((size_t)kBlk * (2 * kCarMax + 1));
        for (int pass = 0;; pass++) {
            for (int n = 0; n < kBlk; n++) demod(pos + n * kSymAm, &Y[(size_t)n * (2 * kCarMax + 1)]);
            if (!block(Y, fresh && pass < 3)) break;
        }
        return true;
    }

    // Returns true if the block should be taken again with the corrected timing
    bool block(const std::vector<cf32>& Y, bool mayRepeat) {
        auto y = [&](int n, int k) { return Y[(size_t)n * (2 * kCarMax + 1) + (size_t)(k + kCarMax)]; };
        // the control word
        uint32_t word = 0;
        float num = 0, den = 0;
        const uint32_t known = amControlWord(0, 0);
        for (int n = 0; n < kBlk; n++) {
            const float v = refSoft(&Y[(size_t)n * (2 * kCarMax + 1)]);
            if (v > 0) word |= 1u << (31 - n);
            if ((kSyncMask >> (31 - n)) & 1u) { num += (known >> (31 - n)) & 1u ? v : -v; den += std::fabs(v); }
        }
        const bool good = den > 0 && num / den > 0.4f;
        const bool bcOk = good && !parityOf((word >> 11) & 0x3Fu);
        const int smi = (int)((word >> 1) & 31u);
        const bool modeOk = good && !parityOf(word & 0x1FFu) && (smi == 1 || smi == 2);
        const int nowMode = modeOk ? smi : mode;
        const bool ma3 = nowMode == 2;
        // reduced digital bandwidth (11.2.5): taken when two blocks agree
        if (bcOk) {
            const bool flag = (word >> 16) & 1u;
            if (flag == reducedSeen) reduced = flag;
            reducedSeen = flag;
        }
        if (nowMode != mode) { haveGain = false; blocksHave = 0; mainP1.clear(); mainP3.clear(); }
        mode = nowMode;

        // the received value of every matrix element. In the hybrid secondary and tertiary sidebands both halves carry the same
        // point, and taking their difference removes the analog audio.
        const int cols[kMats] = {kAmCols, kAmCols, kAmCols, kAmCols, 2};
        std::vector<cf32> v[kMats];
        for (int m = 0; m < kMats; m++) v[m].resize((size_t)kBlk * (size_t)cols[m]);
        for (int n = 0; n < kBlk; n++) {
            auto both = [&](int k) { return 0.5f * (y(n, k) - std::conj(y(n, -k))); };
            for (int c = 0; c < kAmCols; c++) {
                const size_t e = (size_t)n * kAmCols + (size_t)c;
                const int pri = ma3 ? 2 + c : 57 + c;
                v[PL][e] = mirrored(y(n, -pri));
                v[PU][e] = y(n, pri);
                v[S][e] = ma3 ? y(n, 28 + c) : both(28 + c);
                v[T][e] = ma3 ? mirrored(y(n, -(28 + c))) : both(2 + c);
            }
            v[PIDS][(size_t)n * 2] = ma3 ? mirrored(y(n, -27)) : both(27);
            v[PIDS][(size_t)n * 2 + 1] = ma3 ? y(n, 27) : both(53);
        }

        // channel from the training symbols
        const AmMaps& M = amMaps();
        cf32 est[kMats][kAmCols] = {};
        for (int m = 0; m < kMats; m++) {
            const cf32 p = trainingPoint(m, ma3);
            for (int c = 0; c < cols[m]; c++) {
                const int r0 = m == PIDS ? 8 : M.trainRow[c][0], r1 = m == PIDS ? 24 : M.trainRow[c][1];
                est[m][c] = (v[m][(size_t)(r0 * cols[m] + c)] + v[m][(size_t)(r1 * cols[m] + c)]) * std::conj(p) * (0.5f / std::norm(p));
            }
        }
        // timing error from the phase slope across the primary subcarriers
        cf32 slope(0, 0);
        for (int m = PL; m <= PU; m++)
            for (int c = 0; c + 1 < kAmCols; c++) slope += est[m][c + 1] * std::conj(est[m][c]);
        const double late = -std::arg(slope) * kFftAm / (2 * kPi);
        if (mayRepeat && good && std::fabs(late) > 1.0 && pos + late >= kReach + 1) {
            pos += late;
            haveGain = false;
            return true;
        }
        fresh = false;
        for (int m = 0; m < kMats; m++)
            for (int c = 0; c < cols[m]; c++) gain[m][c] = haveGain ? gain[m][c] + (est[m][c] - gain[m][c]) * 0.5f : est[m][c];
        haveGain = true;

        // soft bits, weighed by the noise found in each column
        std::vector<float> soft[kMats];
        float sig[2] = {0, 0}, noise[2] = {0, 0};
        st.constel.clear();
        for (int m = 0; m < kMats; m++) {
            const int bits = axisBits(m, ma3);
            const float* levels = axisLevels(bits);
            soft[m].assign((size_t)kBlk * (size_t)cols[m] * 6, 0.f);
            for (int c = 0; c < cols[m]; c++) {
                // smoothed with the neighbouring columns
                cf32 g = gain[m][c];
                if (m != PIDS && c > 0 && c + 1 < kAmCols) g = (gain[m][c - 1] + g * 2.f + gain[m][c + 1]) * 0.25f;
                const float power = std::norm(g);
                if (!(power > 0)) continue;
                float err = 0;
                std::vector<cf32> z((size_t)kBlk);
                for (int n = 0; n < kBlk; n++) {
                    z[(size_t)n] = v[m][(size_t)(n * cols[m] + c)] * std::conj(g) * (1.f / power);
                    const cf32 d(nearest(z[(size_t)n].real(), levels, 1 << bits), nearest(z[(size_t)n].imag(), levels, 1 << bits));
                    err += std::norm(z[(size_t)n] - d);
                }
                const float var = std::max(err / kBlk, 1e-3f);
                if (m == PL || m == PU) {
                    sig[m] += 10.5f * power * kBlk;
                    noise[m] += err * power;
                }
                for (int n = 0; n < kBlk; n++) {
                    float* out = &soft[m][(size_t)(n * cols[m] + c) * 6];
                    axisSoft(z[(size_t)n].real(), levels, bits, 1.f / var, out);
                    axisSoft(z[(size_t)n].imag(), levels, bits, 1.f / var, out + bits);
                    if (m == PU && (n + c) % 3 == 0) st.constel.push_back(z[(size_t)n] * 0.2f);
                }
            }
        }
        st.merLower = noise[PL] > 0 ? 10 * std::log10(sig[PL] / noise[PL] + 1e-9f) : 0.f;
        st.merUpper = noise[PU] > 0 ? 10 * std::log10(sig[PU] / noise[PU] + 1e-9f) : 0.f;
        // MA1 in reduced bandwidth does not send PIDS1 (column 0): what is there is the analog audio, so it counts for nothing
        if (reduced && !ma3)
            for (int n = 0; n < kBlk; n++) std::fill_n(soft[PIDS].begin() + (std::ptrdiff_t)(n * 2) * 6, 6, 0.f);

        // block count runs on through a damaged word
        const int nowBc = bcOk ? (int)((word >> 12) & 7u) : bc < 0 ? -1 : (bc + 1) & 7;
        bc = nowBc;
        st.bc = bc;
        st.mode = mode;
        if (bc >= 0) deliver(soft, ma3);

        // loops
        if (good) {
            pos += 0.4 * late;
            drift += 0.4 * late;
            if (++driftBlocks == 8) {
                // half of what was seen, so that the caller's correction does not overshoot
                ppm = 0.5e6 * drift / (driftBlocks * kBlk * kSymAm);
                ppmReady = true;
                drift = 0;
                driftBlocks = 0;
            }
        }
        pos += kBlk * kSymAm;
        badBlocks = good ? 0 : badBlocks + 1;
        if (badBlocks >= 3) restart();
        return false;
    }

    std::vector<uint8_t> decode(const ConvCode& code, const std::vector<float>& soft, int len) {
        std::vector<uint8_t> bits((size_t)len);
        vit.decode(code, soft.data(), (size_t)len, bits.data());
        return bits;
    }

    void deliver(const std::vector<float>* soft, bool ma3) {
        const AmMaps& M = amMaps();
        // PIDS: one frame in every block, all of the mother code sent
        {
            std::vector<float> s((size_t)kPidsLen * 3, 0.f);
            for (int n = 0; n < 120; n++) {
                const int i = n / 12, j = n % 12;
                s[(size_t)(i * 24 + kPidsIlDelay[j])] = soft[PIDS][(size_t)(M.pidsRowL[(size_t)n] * 2) * 6 + (size_t)M.pidsBitL[(size_t)n]];
                s[(size_t)(i * 24 + kPidsIuDelay[j])] = soft[PIDS][(size_t)(M.pidsRowU[(size_t)n] * 2 + 1) * 6 + (size_t)M.pidsBitU[(size_t)n]];
            }
            std::vector<uint8_t> bits = decode(kCodeE2, s, kPidsLen);
            scramble(bits.data(), bits.size());
            if (sink) sink->pids(bits.data());
        }
        // gather a frame of 8 blocks, from block count 0
        const size_t perBlock = (size_t)kBlk * kAmCols * 6;
        if (bc == 0) blocksHave = 0;
        if (bc != blocksHave) {
            // a gap: the diversity delay line no longer lines up
            blocksHave = 0;
            mainP1.clear();
            mainP3.clear();
            return;
        }
        for (int m = 0; m < 4; m++) {
            frame[m].resize(8 * perBlock);
            std::copy(soft[m].begin(), soft[m].end(), frame[m].begin() + (std::ptrdiff_t)(perBlock * (size_t)bc));
        }
        if (++blocksHave < 8) return;
        blocksHave = 0;
        auto get = [&](int m, const AmBit& b, int shift) { return frame[m][(size_t)b.elem * 6 + (size_t)(b.bit + shift)]; };
        // the main halves of this frame go to the delay line, the backup halves complete what is three frames old
        std::vector<float> g1(72000, 0.f), main1(72000, 0.f), g3(72000, 0.f), main3(72000, 0.f);
        for (int n = 0; n < 18000; n++) {
            const size_t base = (size_t)(n / 3) * 12;
            const AmBit &bl = M.bl[(size_t)n], &ml = M.ml[(size_t)n], &bu = M.bu[(size_t)n], &mu = M.mu[(size_t)n];
            g1[base + (size_t)kBlDelay[n % 3]] = get(PL, bl, 0);
            g1[base + (size_t)kBuDelay[n % 3]] = get(PU, bu, 0);
            main1[base + (size_t)kMlDelay[n % 3]] = get(PL, ml, 0);
            main1[base + (size_t)kMuDelay[n % 3]] = get(PU, mu, 0);
            if (ma3) {
                g3[base + (size_t)kBlDelay[n % 3]] = get(T, ml, -3);
                g3[base + (size_t)kBuDelay[n % 3]] = get(S, mu, -3);
                main3[base + (size_t)kMlDelay[n % 3]] = get(T, ml, 0);
                main3[base + (size_t)kMuDelay[n % 3]] = get(S, mu, 0);
            }
        }
        mainP1.push_back(std::move(main1));
        if (ma3) mainP3.push_back(std::move(main3));
        const bool full = mainP1.size() > 3;
        if (full) {
            const std::vector<float>& old = mainP1.front();
            for (size_t i = 0; i < g1.size(); i++) g1[i] += old[i];       // the two sets of positions do not overlap
            mainP1.pop_front();
            int errors = 0, counted = 0;
            for (int f = 0; f < 8; f++) {
                const std::vector<float> s = depuncture(&g1[(size_t)f * 9000], kP1LenAm, kPunctE1, 15);
                std::vector<uint8_t> bits = decode(kCodeE1, s, kP1LenAm);
                int c = 0;
                errors += reencodeErrors(kCodeE1, s.data(), bits.data(), bits.size(), &c);
                counted += c;
                scramble(bits.data(), bits.size());
                st.p1Frames++;
                if (sink && !sink->transfer(bits.data(), kP1LenAm, 0)) st.p1Bad++;
            }
            st.ber = counted ? (double)errors / counted : 0.0;
        }
        if (ma3) {
            if (mainP3.size() > 3) {
                const std::vector<float>& old = mainP3.front();
                for (size_t i = 0; i < g3.size(); i++) g3[i] += old[i];
                mainP3.pop_front();
                std::vector<uint8_t> bits = decode(kCodeE1, depuncture(g3.data(), kP3LenMa3, kPunctE1, 15), kP3LenMa3);
                scramble(bits.data(), bits.size());
                if (sink && !reduced) sink->transfer(bits.data(), kP3LenMa3, 1);
            }
        } else {
            // MA1 sends P3 without delay
            std::vector<float> kept(36000, 0.f);
            for (int n = 0; n < 12000; n++) kept[(size_t)((n / 2) * 6 + kElDelay[n % 2])] = get(T, M.el[(size_t)n], 0);
            for (int n = 0; n < 24000; n++) kept[(size_t)((n / 4) * 6 + kEuDelay[n % 4])] = get(S, M.eu[(size_t)n], 0);
            std::vector<uint8_t> bits = decode(kCodeE2, depuncture(kept.data(), kP3LenMa1, kPunctE2, 6), kP3LenMa1);
            scramble(bits.data(), bits.size());
            if (sink && !reduced) sink->transfer(bits.data(), kP3LenMa1, 1);
        }
    }

    void feed(const cf32* x, size_t n) {
        // in pieces, so that the buffers stay small whatever the caller hands over
        while (n) {
            const size_t take = std::min(n, (size_t)kBlk * kSymAm * kUp);
            in.insert(in.end(), x, x + take);
            x += take;
            n -= take;
            size_t used = 0;
            for (; used + kTaps <= in.size(); used += kUp) {
                float re = 0, im = 0;
                for (int j = 0; j < kTaps; j++) { re += taps[(size_t)j] * in[used + (size_t)j].real(); im += taps[(size_t)j] * in[used + (size_t)j].imag(); }
                if (locked) track(cf32(re, im));
                else {
                    raw.push_back(cf32(re, im));
                    if ((int)raw.size() == kAcqFft) acquireCarrier();
                }
            }
            in.erase(in.begin(), in.begin() + (std::ptrdiff_t)used);
            for (bool more = locked; more && locked;)
                more = st.state == 0 ? findSymbols() : st.state == 1 ? findBlocks() : trackBlock();
            const int drop = (int)pos - kPre;
            if (locked && drop > kBlk * kSymAm && drop <= (int)buf.size()) {
                buf.erase(buf.begin(), buf.begin() + drop);
                pos -= drop;
            }
        }
    }
};

AmRx::AmRx(L1Sink* sink) : p_(new Impl(sink)) { p_->reset(); }
AmRx::~AmRx() = default;
void AmRx::reset() { p_->reset(); }
void AmRx::feed(const cf32* x, size_t n) { p_->feed(x, n); }
int AmRx::state() const { return p_->st.state; }
L1Stats AmRx::stats() const { return p_->st; }
bool AmRx::clockPpm(double& ppm) {
    if (!p_->ppmReady) return false;
    p_->ppmReady = false;
    ppm = p_->ppm;
    return true;
}

}}
