// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ISDB-S receiver, see isdbs_rx.h.
#include "dect2/isdbs/isdbs_rx.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/simd.h"
#include "isdbs_fec.h"
#include "isdbs_front.h"
#include "dect2/common/stage_prof.h"
#include "dect2/fec/fec_proto.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>

namespace dect2 {

using namespace isdbs;

namespace {
constexpr double kTwoPi = 2.0 * dect2::math::kPi;
constexpr double kMinRate = 39.0e6;
constexpr size_t kCoarseN = 32768;
constexpr size_t kSearchWin = 2 * (size_t)kFrameSyms + 256;
constexpr int kBack = 16;                 // symbols kept before the frame start for the local re-alignment
constexpr int kExtra = 12;                // symbols of the next frame kept with a frame: W1's first 6 bits end the code's path
constexpr double kSyncThr = 0.30;
// Carrier steps of 1 / 414 tried on each side of a sync hit. The 20 symbol correlations pass kSyncThr up to 0.03 cycles per symbol (12.4
// steps) from the carrier, and the bursts add half a step. Every step in reach has to be tried: when the right one is not among them the
// best wrong one is taken (the header fits it to 0.95 of 2, the right one to 1.4 at 3 dB), and the TMCC never decodes.
constexpr int kCarrierSteps = 13;
constexpr int kMargin = 240;              // trellis steps decoded on each side of the wanted slots
// No frame found in a search window: the input is skipped (the front end too) for this many symbols' time before the next window. A
// broadcast does not stop, so this delays the lock by a few milliseconds and costs no sensitivity: every window that is looked at gets
// the whole search. After the slow search over the whole carrier range (every fourth window) the skip is longer, as before.
constexpr double kIdleSkipSyms = 7.0 * (kSearchWin - (size_t)kFrameSyms - kHeaderSyms);
constexpr double kGridSkipSyms = 24.0 * kFrameSyms;

struct SyncHit { int pos = -1; double score = 0; };

// out[i] = in[i] * exp(-j 2 pi f i)
inline void derotate(const cf32* in, size_t n, double f, cf32* out) { rotate(in, n, 0, kTwoPi * f, out); }

// metric of the header's fixed parts for a frame starting at y[0]: the 20 known symbols of W1 (header 12..31) and the 20 of W2 / W3
// (172..191, either sign): |correlation|^2 / (20 * energy), 1 for a clean frame
inline double syncMetric(const cf32* y, cf32* c1 = nullptr, cf32* c2 = nullptr) {
    const auto& a = w1Tail();
    const auto& b = w2Tail();
    float r1 = 0, i1 = 0, r2 = 0, i2 = 0, e = 0;
    for (int i = 0; i < 20; i++) {
        const cf32 u = y[kW1TailPos + i], v = y[kW2TailPos + i];
        r1 += u.real() * a[(size_t)i]; i1 += u.imag() * a[(size_t)i];
        r2 += v.real() * b[(size_t)i]; i2 += v.imag() * b[(size_t)i];
        e += std::norm(u) + std::norm(v);
    }
    if (c1) *c1 = cf32(r1, i1);
    if (c2) *c2 = cf32(r2, i2);
    return e > 1e-9f ? (double)(r1 * r1 + i1 * i1 + r2 * r2 + i2 * i2) / (20.0 * e) : 0.0;
}

// The first metric for many starts at once. The known symbols are +-1: with the sum and the difference of every two neighbours (and their
// negatives) at hand, a correlation over 20 symbols is ten additions. re, im: kSyncBlock + kHeaderSyms symbols; r = |correlation|^2.
constexpr int kSyncBlock = 256;
struct SyncPairs { uint8_t kind[2][10]; };    // of symbols 2 i, 2 i + 1: 0 (+ +), 1 (+ -), 2 (- -), 3 (- +)
const SyncPairs& syncPairs() {
    static const SyncPairs t = [] {
        SyncPairs v{};
        for (int w = 0; w < 2; w++) for (int i = 0; i < 10; i++) {
            const auto& a = w == 0 ? w1Tail() : w2Tail();
            const bool x = a[(size_t)(2 * i)] < 0, y = a[(size_t)(2 * i + 1)] < 0;
            v.kind[w][i] = (uint8_t)(x ? (y ? 2 : 3) : (y ? 1 : 0));
        }
        return v;
    }();
    return t;
}
DECT2_SIMD_BODY void syncBlockBody(const float* re, const float* im, const SyncPairs& sp, float* r) {
    constexpr int M = kSyncBlock + kHeaderSyms;
    float pair[2][4][M];
    for (int c = 0; c < 2; c++) {
        const float* x = c ? im : re;
        for (int i = 0; i + 1 < M; i++) {
            const float s = x[i] + x[i + 1], d = x[i] - x[i + 1];
            pair[c][0][i] = s; pair[c][1][i] = d; pair[c][2][i] = -s; pair[c][3][i] = -d;
        }
    }
    for (int p = 0; p < kSyncBlock; p += 8) {
        Vec8f tot = {};
        for (int w = 0; w < 2; w++) for (int c = 0; c < 2; c++) {
            Vec8f acc = {};
            for (int i = 0; i < 10; i++) {
                Vec8f v;
                DECT2_VEC_LOAD(v, &pair[c][sp.kind[w][i]][p + (w ? kW2TailPos : kW1TailPos) + 2 * i]);
                acc += v;
            }
            tot += acc * acc;
        }
        DECT2_VEC_STORE(r + p, tot);
    }
}
DECT2_AVX2_DISPATCH(void, syncBlock, (const float* re, const float* im, const SyncPairs& sp, float* r), (re, im, sp, r))

// What |correlation|^2 has to reach at each start: a sum over the energies of the 40 symbols, which no carrier offset changes
void syncLimits(const cf32* y, size_t n, std::vector<float>& lim) {
    std::vector<double> sum(n + kHeaderSyms + 1);
    for (size_t i = 0; i < n + kHeaderSyms; i++) sum[i + 1] = sum[i] + (double)std::norm(y[i]);
    lim.resize(n);
    for (size_t p = 0; p < n; p++) {
        const double e = sum[p + kW1TailPos + 20] - sum[p + kW1TailPos] + sum[p + kW2TailPos + 20] - sum[p + kW2TailPos];
        lim[p] = e > 1e-9 ? (float)(0.999 * kSyncThr * 20.0 * e) : 1e30f;   // a little low: syncMetric() decides
    }
}

// First frame start in y (len symbols, at least 2 frames) with the carrier offset f: the fixed header symbols at p and again one frame
// later. Only the first of the two frames is turned by the carrier, the second one just where the first fits.
SyncHit findSync(const cf32* y, size_t len, double f, const std::vector<float>& lim) {
    SyncHit h;
    if (len < (size_t)kFrameSyms + kHeaderSyms + 1) return h;
    const size_t n = len - kFrameSyms - kHeaderSyms;
    const SyncPairs& sp = syncPairs();
    cf32 t[kSyncBlock + kHeaderSyms], u[kHeaderSyms];
    float re[kSyncBlock + kHeaderSyms], im[kSyncBlock + kHeaderSyms], r[kSyncBlock];
    for (size_t p0 = 0; p0 < n; p0 += kSyncBlock) {
        const size_t here = std::min<size_t>(kSyncBlock, n - p0), have = here + kHeaderSyms;
        // (the last kHeaderSyms symbols of the block before are its first ones here: the phase starts anew with every block, no metric minds)
        derotate(y + p0, have, f, t);
        for (size_t i = 0; i < have; i++) { re[i] = t[i].real(); im[i] = t[i].imag(); }
        for (size_t i = have; i < (size_t)(kSyncBlock + kHeaderSyms); i++) re[i] = im[i] = 0;
        syncBlock(re, im, sp, r);
        int any = 0;
        for (size_t k = 0; k < here; k++) any |= r[k] >= lim[p0 + k];
        if (!any) continue;
        for (size_t k = 0; k < here; k++) {
            if (!(r[k] >= lim[p0 + k])) continue;
            const double m1 = syncMetric(t + k);
            if (m1 < kSyncThr) continue;
            derotate(y + p0 + k + kFrameSyms, kHeaderSyms, f, u);
            const double s = std::min(m1, syncMetric(u));
            if (s > h.score && s >= kSyncThr) { h.score = s; h.pos = (int)(p0 + k); }
        }
    }
    return h;
}

// carrier offset (cycles per symbol) from the 8th power of the symbols: BPSK, QPSK and 8PSK points all go to the same point
double coarseCfo(const cf32* z, size_t n, double& ratio) {
    ratio = 0;
    int lg = 0;
    while (((size_t)2 << lg) <= n && lg < 15) lg++;
    const int N = 1 << lg;
    std::vector<float> re((size_t)N), im((size_t)N);
    for (int i = 0; i < N; i++) {
        const float a = math::mag(z[i]);
        cf32 u = a > 1e-9f ? z[i] / a : cf32(1, 0);
        u *= u; u *= u; u *= u;
        re[(size_t)i] = u.real(); im[(size_t)i] = u.imag();
    }
    fftSplit(re.data(), im.data(), lg, false);
    std::vector<float> mag((size_t)N);
    double sum = 0;
    for (int i = 0; i < N; i++) { mag[(size_t)i] = std::sqrt(re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i]); sum += (double)mag[(size_t)i] * mag[(size_t)i]; }
    int kp = 0;
    for (int i = 1; i < N; i++) if (mag[(size_t)i] > mag[(size_t)kp]) kp = i;
    const double mean = (sum - (double)mag[(size_t)kp] * mag[(size_t)kp]) / (N - 1);
    ratio = (double)mag[(size_t)kp] * mag[(size_t)kp] / std::max(1e-30, mean);
    const float a = mag[(size_t)((kp + N - 1) % N)], b = mag[(size_t)kp], c = mag[(size_t)((kp + 1) % N)];
    const double den = (double)a - 2.0 * b + c;
    const double d = den != 0 ? 0.5 * ((double)a - c) / den : 0.0;
    double f8 = ((double)kp + d) / N;
    if (f8 > 0.5) f8 -= 1.0;
    return f8 / 8.0;
}

// the burst of block j, squared and summed: the BPSK data on it (TR-B15 6.5: a receiver must not count on it being fixed) drops out
inline std::complex<double> burstSq(const cf32* F, int j) {
    std::complex<double> a(0, 0);
    for (int i = 0; i < kBurstSyms; i++) { const std::complex<double> y(F[kHeaderSyms + j * kBlockSyms + kBlockData + i]); a += y * y; }
    return a;
}

// The header of a frame (carrier phase removed): W1, the 64 TMCC bits, W2 or W3. Returns the better path metric; `first`: W2 was sent.
float decodeHeader(const cf32* F, uint8_t* tmcc64, bool& first) {
    Branch br[kHeaderBits];
    headerBranches(F, br);
    int8_t forced[kHeaderBits];
    uint8_t bits[kHeaderBits] = {}, best[kHeaderBits] = {};
    float bestM = -1e30f;
    first = false;
    const int n = kHeaderBits - 6;
    for (int w = 0; w < 2; w++) {
        const uint16_t end = w == 0 ? kW2 : kW3;
        for (int i = 0; i < kHeaderBits; i++) forced[i] = -1;
        for (int i = 6; i < 16; i++) forced[i] = (int8_t)((kW1 >> (15 - i)) & 1);
        for (int i = 80; i < 96; i++) forced[i] = (int8_t)((end >> (15 - (i - 80))) & 1);
        unsigned es = 0;
        for (int i = 0; i < 16; i++) es = convNext(es, (end >> (15 - i)) & 1);
        const float m = viterbi(br + 6, n, (int)w1State(), (int)es, forced + 6, bits + 6);
        if (m > bestM) { bestM = m; first = w == 0; memcpy(best, bits, sizeof bits); }
    }
    for (int i = 0; i < 64; i++) tmcc64[i] = best[16 + i];
    return bestM;
}

// how well the header decodes: path metric over the header's energy (about 1 for a clean frame)
double headerQuality(const cf32* F) {
    uint8_t t[64];
    bool first;
    const float m = decodeHeader(F, t, first);
    double e = 0;
    for (int i = 12; i < kHeaderSyms; i++) e += std::abs(F[i].real()) + std::abs(F[i].imag());
    return e > 1e-9 ? m / (2.0 * e) : 0.0;
}
}  // namespace

struct IsdbsReceiver::Impl {
    double rate = 0, offsetHz = 0, centerHz = 0;
    bool configured = false;
    Front front;
    std::vector<cf32> carry;                    // input waiting for a whole block: how it is cut into calls changes nothing
    std::vector<cf32> sy;                       // symbols from the front end
    size_t head = 0;                            // start of the frame being waited for (locked) or of the unsearched symbols
    bool locked = false;
    double cfo = 0;                             // cycles per symbol
    int misses = 0;
    float snrLin = 0;
    // super-frame assembly
    bool collecting = false;
    int nextFrame = 0;
    std::vector<cf32> sfData[kFramesPerSuper];  // each frame (carrier removed) and kExtra symbols of the next
    uint8_t tmccBits[kTmccCoded];
    bool firstOf[kFramesPerSuper] = {};
    Tmcc hist[3];                               // TMCC decoded in the last three super-frames, newest first (valid = false when not)
    Tmcc cfg;                                   // the layout in use
    Layout layout;
    std::vector<IsdbsStreamRow> rows;
    int active = -1;
    int selRequest = -1;
    uint64_t rsClean = 0, rsCorrected = 0, rsFailed = 0, packets = 0;
    std::vector<uint8_t> tsOut;
    std::chrono::steady_clock::time_point lastPacket{};
    double tsRateSecs = 0;
    uint64_t tsRatePackets = 0;
    double tsBitrate = 0;
    std::vector<cf32> consts;
    // telemetry
    std::mutex mu;
    IsdbsTelemetry tel;
    uint64_t seq = 0;
    std::function<void(const std::string&)> log;
    std::function<void(const uint8_t*, size_t, double)> onPackets;

    void say(const std::string& s) { if (log) log(s); }

    void resetAll() {
        front.reset();
        carry.clear();
        sy.clear(); head = 0; idleSkip = 0; failures = 0; sinceTel = 0; locked = false; cfo = 0; misses = 0; snrLin = 0;
        collecting = false; nextFrame = 0;
        for (auto& h : hist) h = Tmcc();
        cfg = Tmcc(); layout = Layout(); rows.clear(); active = -1;
        rsClean = rsCorrected = rsFailed = packets = 0;
        tsOut.clear();
        tsRateSecs = 0; tsRatePackets = 0; tsBitrate = 0; consts.clear();
        std::lock_guard<std::mutex> l(mu);
        const double ir = tel.inputRate, cf = tel.centerHz;
        tel = IsdbsTelemetry();
        tel.inputRate = ir; tel.centerHz = cf;
        tel.state = configured ? 1 : 0;
        tel.seq = ++seq;
    }

    void publish(int state) {
        sinceTel = 0;
        std::lock_guard<std::mutex> l(mu);
        tel.state = state;
        tel.cfoHz = cfo * kSymbolRate + offsetHz;
        tel.snrDb = snrLin > 0 ? (float)(10.0 * std::log10(snrLin)) : 0.f;
        tel.locked = locked;
        tel.tmcc = cfg;
        tel.streams = rows;
        tel.selected = active;
        tel.tsBitrate = tsBitrate;
        tel.constellation = consts;
        tel.packets = packets; tel.rsClean = rsClean; tel.rsCorrected = rsCorrected; tel.rsFailed = rsFailed;
        tel.blocksOk = rsClean + rsCorrected; tel.blocksBad = rsFailed;
        tel.dataValid = std::chrono::steady_clock::now() - lastPacket < std::chrono::seconds(2) && lastPacket.time_since_epoch().count() != 0;
        tel.seq = ++seq;
    }

    // ---- searching: the symbols from `head` on
    // residual carrier offset (cycles per symbol) of the frame in F from the squared bursts: they turn by 2 * 2 pi f 207 from one block
    // to the next, which settles f only up to a multiple of 1 / 414; `coherence` is 1 for a clean signal
    static double refineCfo(const cf32* F, double* coherence = nullptr) {
        std::vector<std::complex<double>> c(kBlocks);
        double total = 0;
        for (int j = 0; j < kBlocks; j++) { c[(size_t)j] = burstSq(F, j); total += std::norm(c[(size_t)j]); }
        double bestV = -1, bestF = 0;
        for (int q = -121; q <= 121; q++) {
            const double fr = q * 1e-5;
            const double w = -kTwoPi * 2.0 * fr * kBlockSyms;
            const std::complex<double> st(std::cos(w), std::sin(w));
            std::complex<double> rot(1, 0), acc(0, 0);
            for (int j = 0; j < kBlocks; j++) { acc += c[(size_t)j] * rot; rot *= st; }
            const double v = std::norm(acc);
            if (v > bestV) { bestV = v; bestF = fr; }
        }
        if (coherence) *coherence = total > 1e-9 ? bestV / ((double)kBlocks * total) : 0.0;
        return bestF;
    }

    // the header of the frame at y[0] after removing frequency f (cycles per symbol) and the phase of W1
    static double headerAt(const cf32* y, double f) {
        cf32 h[kHeaderSyms];
        derotate(y, kHeaderSyms, f, h);
        cf32 c1;
        syncMetric(h, &c1);
        const float m = math::mag(c1);
        if (m < 1e-9f) return 0;
        const cf32 r = std::conj(c1) / m;
        for (auto& v : h) v *= r;
        return headerQuality(h);
    }

    int failures = 0;
    uint64_t idleSkip = 0;                      // input samples to let go by (no front end) before the next search window
    uint64_t sinceTel = 0;                      // input samples since the last report
    uint64_t idleTotal = 0;                     // input samples let go by (tests)
    bool search() {
        if (sy.size() - head < kSearchWin) return false;
        const cf32* w = sy.data() + head;
        double ratio = 0;
        const double c8 = coarseCfo(w, kCoarseN, ratio);
        std::vector<double> cands;
        if (ratio > 10.0) cands.push_back(c8);
        cands.push_back(0.0);
        const bool grid = (failures % 4) == 3;   // the slow search over the whole range, now and then
        if (grid) for (int k = 1; k <= 14; k++) { cands.push_back(k * 0.0048); cands.push_back(-k * 0.0048); }
        SyncHit best; double bestF = 0, bestQ = 0;
        std::vector<cf32> d(kSearchWin), fr(kFrameSyms);
        std::vector<float> lim;
        syncLimits(w, kSearchWin - kFrameSyms - kHeaderSyms, lim);
        for (double f : cands) {
            const SyncHit h = findSync(w, kSearchWin, f, lim);
            if (h.pos < 0) continue;
            derotate(w, kSearchWin, f, d.data());
            for (int i = 0; i < kFrameSyms; i++) fr[(size_t)i] = d[(size_t)(h.pos + i)];
            double coh = 0;
            const double fres = refineCfo(fr.data(), &coh);
            if (coh < 0.2) continue;
            // the squared bursts leave f open by multiples of 1 / 414: the header, which decodes only with the right carrier, decides
            double q = -1e30, fb = 0;
            for (int k = -kCarrierSteps; k <= kCarrierSteps; k++) {
                const double ff = fres + k / (2.0 * kBlockSyms);
                const double v = headerAt(&d[(size_t)h.pos], ff) + headerAt(&d[(size_t)h.pos + kFrameSyms], ff);
                if (v > q) { q = v; fb = ff; }
            }
            if (q > bestQ) { bestQ = q; best = h; bestF = f + fb; }
        }
        if (best.pos < 0 || bestQ < 0.5) {
            // nothing in this window: let the input of the next few go by unprocessed, then look at a fresh window
            failures++;
            idleSkip = (uint64_t)((grid ? kGridSkipSyms : kIdleSkipSyms) * rate / kSymbolRate);
            sy.clear(); head = 0;
            if (sinceTel >= (uint64_t)(0.5 * rate)) publish(1);   // searching: still a report every half second of signal
            return true;
        }
        failures = 0;
        locked = true; cfo = bestF; misses = 0;
        front.setTracking(true);   // the frames carry the timing now: a narrow loop slips less at low Es/N0 (a slip costs a super-frame)
        head += (size_t)best.pos;
        collecting = false; nextFrame = 0;
        say("ISDB-S frame sync found, carrier " + std::to_string((long)(cfo * kSymbolRate + offsetHz)) + " Hz from the centre");
        return true;
    }

    // ---- one frame at sy[head ...], already aligned
    bool frame() {
        const size_t need = (size_t)kFrameSyms + kExtra + 8;
        if (sy.size() - head < need) return false;
        // local alignment: the header may have moved a few symbols (a slip of the symbol clock)
        int shift = 0;
        cf32 hd[kHeaderSyms + 6];
        {
            const int before = (int)std::min<size_t>(3, head);
            derotate(&sy[head - (size_t)before], kHeaderSyms + 6, cfo, hd);
            double m0 = 0, bestM = 0;
            for (int d = -before; d <= 3; d++) {
                const double m = syncMetric(hd + before + d);
                if (d == 0) m0 = m;
                if (m > bestM) { bestM = m; shift = d; }
            }
            if (bestM < m0 + 0.1) { shift = 0; bestM = m0; }
            if (bestM < 0.15) {
                head += (size_t)kFrameSyms;
                collecting = false;
                if (++misses >= 3) {
                    locked = false; cfg.valid = false;
                    front.setTracking(false);
                    { std::lock_guard<std::mutex> l(mu); tel.syncLosses++; }
                    say("ISDB-S frame sync lost");
                    publish(1);
                }
                return true;
            }
            misses = 0;
        }
        head = (size_t)((int64_t)head + shift);
        const cf32* const y = &sy[head];
        const double w0 = kTwoPi * cfo;          // radians per symbol; the phases below are what is left after it
        // ---- carrier phase: W1 (known), then W2 / W3 and the 192 bursts squared (their sign is not known), each one moved by whole half
        // turns next to the phase before it
        const int nP = kBlocks + 2;
        std::vector<double> pos((size_t)nP), ph((size_t)nP);
        std::complex<double> sqTurn[kBurstSyms];
        for (int i = 0; i < kBurstSyms; i++) sqTurn[i] = std::polar(1.0, -2.0 * w0 * i);
        std::vector<std::complex<double>> z((size_t)nP);
        cf32 c1, c2;
        derotate(y, kHeaderSyms, cfo, hd);
        syncMetric(hd, &c1, &c2);
        pos[0] = kW1TailPos + 9.5; ph[0] = std::arg(std::complex<double>(c1));
        pos[1] = kW2TailPos + 9.5; z[1] = std::complex<double>(c2) * std::complex<double>(c2) / 20.0;
        double m2 = 0, m4 = 0;                   // second and fourth moments of the burst symbols
        for (int j = 0; j < kBlocks; j++) {
            const int at = kHeaderSyms + j * kBlockSyms + kBlockData;
            pos[(size_t)j + 2] = at + 1.5;
            std::complex<double> a(0, 0);
            for (int i = 0; i < kBurstSyms; i++) {
                const std::complex<double> v(y[at + i]);
                a += v * v * sqTurn[(size_t)i];
                const double e = std::norm(v);
                m2 += e; m4 += e * e;
            }
            z[(size_t)j + 2] = a * std::polar(1.0, -2.0 * w0 * at);
        }
        for (int k = 1; k < nP; k++) {
            std::complex<double> a(0, 0);
            for (int q = std::max(1, k - 3); q <= std::min(nP - 1, k + 3); q++) a += z[(size_t)q];
            double th = 0.5 * std::arg(a);
            while (th - ph[(size_t)k - 1] > dect2::math::kPi / 2) th -= dect2::math::kPi;
            while (th - ph[(size_t)k - 1] < -dect2::math::kPi / 2) th += dect2::math::kPi;
            ph[(size_t)k] = th;
        }
        // smoothing: a straight line through the neighbours of each point
        std::vector<double> sm((size_t)nP);
        for (int k = 0; k < nP; k++) {
            const int lo = std::max(0, k - 4), hi = std::min(nP - 1, k + 4);
            double sx = 0, sy2 = 0, sxx = 0, sxy = 0; int n = 0;
            for (int q = lo; q <= hi; q++) { const double x = pos[(size_t)q] - pos[(size_t)k]; sx += x; sy2 += ph[(size_t)q]; sxx += x * x; sxy += x * ph[(size_t)q]; n++; }
            const double den = n * sxx - sx * sx;
            sm[(size_t)k] = den > 1e-9 ? (sy2 - sx * (n * sxy - sx * sy2) / den) / n : ph[(size_t)k];
        }
        // the symbols from..to with the carrier removed: its phase is a straight line between the points
        auto turned = [&](int from, int to, cf32* out) {
            int k = 0;
            for (int i = from; i < to;) {
                while (k + 2 < nP && i > pos[(size_t)k + 1]) k++;
                const double slp = (sm[(size_t)k + 1] - sm[(size_t)k]) / (pos[(size_t)k + 1] - pos[(size_t)k]);
                const int e = k + 2 < nP ? std::min(to, (int)pos[(size_t)k + 1] + 1) : to;
                rotate(y + i, (size_t)(e - i), w0 * i + sm[(size_t)k] + slp * (i - pos[(size_t)k]), w0 + slp, out + (i - from));
                i = e;
            }
        };
        const double slope = (sm[(size_t)nP - 1] - sm[0]) / (pos[(size_t)nP - 1] - pos[0]) / kTwoPi;   // cycles per symbol
        cfo += 0.7 * slope;
        // Es/N0 from the burst symbols (constant amplitude, whatever they carry): second and fourth moments
        {
            m2 /= kBlocks * kBurstSyms; m4 /= kBlocks * kBurstSyms;
            const double sq = 2 * m2 * m2 - m4;
            if (sq > 0) {
                const double S = std::sqrt(sq), N = m2 - S;
                const float v = (float)(N > 1e-9 ? S / N : 1e4);
                snrLin = snrLin > 0 ? 0.8f * snrLin + 0.2f * v : v;
            }
        }
        // the header: TMCC bits and whether this is the first frame of a super-frame
        uint8_t t64[64];
        bool first = false;
        turned(0, kHeaderSyms, hd);
        decodeHeader(hd, t64, first);
        { std::lock_guard<std::mutex> l(mu); tel.frames++; }
        if (first) { collecting = true; nextFrame = 0; }
        if (collecting) {
            const int fi = nextFrame;
            sfData[fi].resize((size_t)kFrameSyms + kExtra);
            turned(0, kFrameSyms + kExtra, sfData[fi].data());
            memcpy(tmccBits + fi * 64, t64, 64);
            firstOf[fi] = first;
            nextFrame = fi + 1;
            if (nextFrame == kFramesPerSuper) { finishSuper(); collecting = false; }
        }
        head += (size_t)kFrameSyms;
        if (!collecting && !cfg.valid) publish(2);
        return true;
    }

    void applyConfig(const Tmcc& t) {
        cfg = t;
        layout.build(t);
        rows.clear();
        int bestN = 0, bestRel = -1;
        for (int r = 0; r < kMaxStreams; r++) {
            const int n = t.slotsOf(r);
            if (!n) continue;
            IsdbsStreamRow row;
            row.rel = r; row.tsId = t.tsId[(size_t)r]; row.slots = n; row.mod = t.modOf(r);
            bool mixed = false;
            double br = 0;
            for (int s = 0; s < kSlots; s++) if (t.slotTs[(size_t)s] == r && t.slotMod(s) != kUnused) { if (t.slotMod(s) != row.mod) mixed = true; br += slotTsBitrate(t.slotMod(s)); }
            row.mixed = mixed; row.bitrate = br;
            rows.push_back(row);
            if (t.packetsOf(r) > bestN) { bestN = t.packetsOf(r); bestRel = r; }
        }
        active = selRequest >= 0 && t.packetsOf(selRequest) > 0 ? selRequest : bestRel;
        std::string d;
        for (const auto& r : rows) d += (d.empty() ? "" : "; ") + std::to_string(r.slots) + " slots " + modName(r.mod) + " (TS id " + std::to_string(r.tsId) + ")";
        say("ISDB-S TMCC: " + d);
        tsRateSecs = 0; tsRatePackets = 0;
    }

    bool wanted(int s) const { return cfg.slotTs[(size_t)s] == active && layout.ordinal[(size_t)s] >= 0; }

    std::vector<Cost> costs;                    // scratch of decodeFrame()
    std::vector<uint8_t> signs, dibits;
    std::vector<uint8_t> inter;                 // the slots of the super-frame's frames, still interleaved: kFramesPerSuper * kSlots * kSlotBytes

    // the bytes (interleaved order) of the packet-carrying slots of stream `active` in frame f
    void decodeFrame(int f) {
        const cf32* F = sfData[f].data();
        const Layout& L = layout;
        const int total = L.totalSteps + 6;   // and the next frame's first 6 header bits: the state they end in is known
        auto firstStep = [&](int s) { const auto& G = L.groups[(size_t)L.group[(size_t)s]]; return G.step0 + L.ordinal[(size_t)s] * (G.mod == kTc8psk23 ? kSlotSyms : kSlotBytes * 8); };
        // the stretches to decode: the wanted slots and a margin on each side, joined where they touch (the slots come in the order of their steps)
        int win[kSlots][2], nWin = 0;
        for (int s = 0; s < kSlots; s++) {
            if (!wanted(s)) continue;
            const int st = firstStep(s), len = L.groups[(size_t)L.group[(size_t)s]].mod == kTc8psk23 ? kSlotSyms : kSlotBytes * 8;
            const int a = std::max(kHeaderBits, st - kMargin), e = st + len + kMargin, b = e > L.totalSteps ? total : e;
            if (nWin && a <= win[nWin - 1][1]) win[nWin - 1][1] = std::max(win[nWin - 1][1], b);
            else { win[nWin][0] = a; win[nWin][1] = b; nWin++; }
        }
        if (!nWin) return;
        costs.resize((size_t)total); signs.resize((size_t)total); dibits.resize((size_t)total);
        unsigned hs = 0;   // the state after the header: the last 6 bits of W2 / W3
        { const uint16_t end = firstOf[f] ? kW2 : kW3; for (int i = 0; i < 16; i++) hs = convNext(hs, (end >> (15 - i)) & 1); }
        for (int w = 0; w < nWin; w++) {
            const int a = win[w][0], b = win[w][1];
            DECT2_STAGE_VAR(costsTime, "isdbs.costs");
            for (size_t g = 0; g < L.groups.size(); g++) {
                const auto& G = L.groups[g];
                const int x = std::max(a, G.step0), e = std::min(b, G.step0 + G.steps);
                if (x < e) groupCosts(L, (int)g, F, x - G.step0, e - G.step0, &costs[(size_t)x], &signs[(size_t)x]);
            }
            if (b == total) headerCosts(F + kFrameSyms, 6, &costs[(size_t)L.totalSteps], &signs[(size_t)L.totalSteps]);
            costsTime.stop();
            DECT2_STAGE("isdbs.trellis");
            viterbi16(&costs[(size_t)a], &signs[(size_t)a], b - a, a == kHeaderBits ? (int)hs : -1, b == total ? (int)w1State() : -1, &dibits[(size_t)a]);
        }
        DECT2_STAGE("isdbs.bytes");
        for (int s = 0; s < kSlots; s++) {
            if (!wanted(s)) continue;
            uint8_t* out = &inter[(size_t)((f * kSlots + s) * kSlotBytes)];
            const uint8_t* d = &dibits[(size_t)firstStep(s)];
            if (L.groups[(size_t)L.group[(size_t)s]].mod == kTc8psk23)
                for (int k = 0; k < kSlotBytes; k++, d += 4) out[k] = (uint8_t)(d[0] << 6 | d[1] << 4 | d[2] << 2 | d[3]);
            else
                for (int k = 0; k < kSlotBytes; k++, d += 8) out[k] = (uint8_t)(d[0] << 7 | d[1] << 6 | d[2] << 5 | d[3] << 4 | d[4] << 3 | d[5] << 2 | d[6] << 1 | d[7]);
        }
    }

    void finishSuper() {
        // TMCC of this super-frame
        Tmcc t;
        bool have = false;
        {
            uint8_t c[kTmccCoded], info[kTmccBits];
            const auto& pr = tmccPrbs();
            for (int i = 0; i < kTmccCoded; i++) c[i] = tmccBits[i] ^ pr[(size_t)i];
            have = tmccDecode(c, info) >= 0 && tmccUnpack(info, t);
            std::lock_guard<std::mutex> l(mu);
            if (have) tel.tmccGood++; else tel.tmccBad++;
        }
        // it describes the super-frame after next (TR-B15 6.2.1), so the one for this super-frame came two super-frames ago. Just after
        // the lock that one is not there: the latest known stands in (wrong only while a change is under way)
        hist[2] = hist[1]; hist[1] = hist[0]; hist[0] = have ? t : Tmcc();
        Tmcc use = hist[2].valid ? hist[2] : hist[1].valid ? hist[1] : hist[0];
        if (!use.valid) { publish(2); return; }
        if (!cfg.valid || use != cfg) applyConfig(use);
        if (!layout.ok || active < 0) { publish(3); return; }
        // the selected stream: inner code, de-interleaving, energy dispersal, Reed-Solomon
        inter.assign((size_t)(kFramesPerSuper * kSlots * kSlotBytes), 0);
        for (int f = 0; f < kFramesPerSuper; f++) decodeFrame(f);
        static const std::vector<int> place = [] {   // where byte j of frame f lies in `inter` (slot 0)
            std::vector<int> t((size_t)(kFramesPerSuper * kSlotBytes));
            for (int f = 0; f < kFramesPerSuper; f++) for (int j = 0; j < kSlotBytes; j++) { int F, k; interleavePos(f, j, F, k); t[(size_t)(f * kSlotBytes + j)] = F * kSlots * kSlotBytes + k; }
            return t;
        }();
        tsOut.clear();
        DECT2_STAGE_VAR(packetsTime, "isdbs.packets");
        for (int f = 0; f < kFramesPerSuper; f++)
            for (int s = 0; s < kSlots; s++) {
                if (!wanted(s)) continue;
                uint8_t blk[204];
                blk[0] = 0x47;
                const uint8_t* in = inter.data() + s * kSlotBytes;
                const uint8_t* pr = prbsRow(f, s);
                const int* pl = place.data() + f * kSlotBytes;
                for (int j = 0; j < kSlotBytes; j++) blk[j + 1] = in[pl[j]] ^ pr[j];
                const int r = fecp::rs204Decode(blk);
                packets++;
                if (r < 0) rsFailed++; else if (r == 0) rsClean++; else rsCorrected++;
                blk[0] = 0x47;
                if (r < 0) blk[1] |= 0x80;   // transport_error_indicator
                tsOut.insert(tsOut.end(), blk, blk + 188);
            }
        packetsTime.stop();
        // a few data symbols for the constellation
        consts.clear();
        for (int s = 0; s < kSlots; s++) if (wanted(s)) {
            for (int i = 0; i < kSlotSyms && consts.size() < 400; i += 2) consts.push_back(sfData[7][(size_t)dataPos(s * kSlotSyms + i)]);
            break;
        }
        const double secs = kFramesPerSuper * kFrameSeconds;
        { std::lock_guard<std::mutex> l(mu); tel.superFrames++; }
        const size_t np = tsOut.size() / 188;
        if (np) {
            lastPacket = std::chrono::steady_clock::now();
            if (onPackets) onPackets(tsOut.data(), np, secs);
        }
        tsRateSecs += secs; tsRatePackets += np;
        if (tsRateSecs >= 1.0) { tsBitrate = (double)tsRatePackets * 188 * 8 / tsRateSecs; tsRateSecs = 0; tsRatePackets = 0; }
        publish(np ? 4 : 3);
    }

    void run() {
        for (;;) {
            if (!locked && idleSkip) break;
            bool progressed = locked ? frame() : search();
            if (!progressed) break;
            // free what has been used
            if (head > (size_t)kFrameSyms * 2 + 4096) {
                const size_t cut = head - kBack;
                sy.erase(sy.begin(), sy.begin() + (std::ptrdiff_t)cut);
                head -= cut;
            }
        }
    }
};

IsdbsReceiver::IsdbsReceiver() : p_(new Impl) {}
IsdbsReceiver::~IsdbsReceiver() = default;

void IsdbsReceiver::configure(double inputRateHz) {
    Impl& m = *p_;
    m.rate = inputRateHz;
    m.configured = ready();
    if (m.configured) {
        m.front.configure(inputRateHz, m.offsetHz);
    }
    { std::lock_guard<std::mutex> l(m.mu); m.tel.inputRate = inputRateHz; }
    m.resetAll();
}

bool IsdbsReceiver::ready() const { return p_->rate >= kMinRate; }

void IsdbsReceiver::reset() { if (p_->configured) p_->resetAll(); }

void IsdbsReceiver::setSignalOffset(double hz) {
    p_->offsetHz = hz;
    if (p_->configured) p_->front.setCenter(hz);
}

void IsdbsReceiver::setCenterHz(double hz) { std::lock_guard<std::mutex> l(p_->mu); p_->centerHz = hz; p_->tel.centerHz = hz; }

void IsdbsReceiver::selectStream(int rel) { p_->selRequest = rel; }

void IsdbsReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->log = std::move(cb); }
void IsdbsReceiver::setPacketCallback(std::function<void(const uint8_t*, size_t, double)> cb) { p_->onPackets = std::move(cb); }

void IsdbsReceiver::feed(const std::complex<float>* x, size_t n) {
    Impl& m = *p_;
    if (!m.configured || !n) return;
    m.sinceTel += n;
    while (n) {
        if (!m.locked && m.idleSkip) {
            const size_t k = (size_t)std::min<uint64_t>(m.idleSkip, n);
            x += k; n -= k; m.idleSkip -= k; m.idleTotal += k;
            if (m.idleSkip) break;
            m.front.reset();   // the next window starts on fresh samples
        }
        // always whole blocks of the same size
        if (m.carry.empty() && n >= Front::kIn) {
            { DECT2_STAGE("isdbs.front"); m.front.process(x, m.sy); }
            x += Front::kIn; n -= Front::kIn;
        } else {
            const size_t k = std::min(n, Front::kIn - m.carry.size());
            m.carry.insert(m.carry.end(), x, x + k);
            x += k; n -= k;
            if (m.carry.size() < Front::kIn) break;
            { DECT2_STAGE("isdbs.front"); m.front.process(m.carry.data(), m.sy); }
            m.carry.clear();
        }
        { DECT2_STAGE("isdbs.decode"); m.run(); }
    }
    // a stream change the interface asked for
    if (m.cfg.valid && m.selRequest != m.active && m.selRequest >= 0 && m.cfg.packetsOf(m.selRequest) > 0) { Tmcc t = m.cfg; m.applyConfig(t); }
}

uint64_t IsdbsReceiver::idleInputSamples() const { return p_->idleTotal; }

bool IsdbsReceiver::telemetry(IsdbsTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> l(p_->mu);
    if (p_->tel.seq == lastSeq) return false;
    out = p_->tel;
    return true;
}

ModeTuning isdbsTuning() {
    ModeTuning t;
    t.stdMode = 156;                       // family 154, engine standard 156
    t.id = "isdbs";
    t.name = "ISDB-S (BS)";
    t.minMhz = 950; t.maxMhz = 2150; t.defMhz = 1049.48;   // L-band IF after an LNB; BS-1 at 11727.48 MHz with the usual 10.678 GHz oscillator
    t.sampleRate = 48e6;
    t.bandwidthMhz = 34.5;
    t.minSampleRate = kMinRate;
    t.carrierAtCentre = true;
    return t;
}

std::string isdbsSummary(const IsdbsTelemetry& t) {
    char b[200];
    if (t.state == 0) return "ISDB-S: no input";
    if (t.state == 1) return "ISDB-S: searching for a BS transponder";
    if (t.state == 2) { snprintf(b, sizeof b, "ISDB-S: frame sync, waiting for the TMCC (Es/N0 %.1f dB)", t.snrDb); return b; }
    snprintf(b, sizeof b, "ISDB-S: %zu streams, TS %d, %llu packets, RS fail %llu, Es/N0 %.1f dB", t.streams.size(), t.selected, (unsigned long long)t.packets, (unsigned long long)t.rsFailed, t.snrDb);
    return b;
}

}  // namespace dect2
