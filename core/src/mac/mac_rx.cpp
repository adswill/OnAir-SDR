// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// MAC television receiver (see mac_rx.h).
#include "dect2/mac/mac_rx.h"
#include "dect2/mac/mac_tel.h"
#include "dect2/tv/teletext.h"
#include "dect2/mac/mac_proto.h"
#include "dect2/audio/audioout.h"
#include "../atv/atv_dsp.h"
#include "mac_kernels.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <vector>
#include "dect2/common/mathconst.h"
#include "dect2/dsp/scalar_math.h"

namespace dect2 {

using namespace mac;

namespace {
using dect2::math::kPi;
using macvec::kTaps;
using macvec::kPhases;
constexpr int kAcqLines = 48;
constexpr double kTimingSlope = 1.2;   // midpoint deviation per bit of timing error (duobinary, measured on the test signal)

double kaiserW(double x, double beta) { if (std::fabs(x) >= 1) return 0; return atvdsp::besselI0(beta * std::sqrt(1 - x * x)) / atvdsp::besselI0(beta); }
} // namespace

struct MacReceiver::Impl {
    std::mutex mu;
    double rateSet = 0, offsetSet = 0;
    std::atomic<bool> resetReq{true};
    std::function<void(const std::string&)> log;
    std::function<void(const float*, size_t)> tapSet, tap;
    std::function<void(const float*, size_t)> tap48Set, tap48;
    std::atomic<bool> tapReq{false};
    std::atomic<float> volume{1.f};
    std::atomic<bool> muted{false}, silent{false};
    MacTelemetry pub, tel;
    std::shared_ptr<const AtvFrame> pubFrame;
    uint64_t frameSeq = 0;

    // ------------------------------------------------------------ front end
    double fs = 0, offset = 0;
    float prevRe = 1, prevIm = 0;
    macvec::Deemphasis deem;
    bool invert = false;
    float hzScale = 0, turn = 0;   // volts per radian; the phase step of the carrier offset
    std::vector<float> buf;        // v (volts, clamp level about 0.5) at the input rate
    int64_t base = 0;              // absolute index of buf[0]
    int64_t nIn = 0;
    double power = 0; int64_t nPower = 0;
    double nextReport = 0;
    std::vector<float> ptab;       // polyphase interpolator kPhases x kTaps

    int64_t total() const { return base + (int64_t)buf.size(); }
    float at(double x) const {
        const double fl = std::floor(x);
        int64_t i0 = (int64_t)fl;
        int ph = (int)((x - fl) * kPhases + 0.5);
        if (ph >= kPhases) { ph = 0; i0++; }
        const int64_t s = i0 - kTaps / 2 + 1 - base;
        if (s < 0 || s + kTaps > (int64_t)buf.size()) return 0.5f;
        const float* b = &buf[(size_t)s];
        const float* h = &ptab[(size_t)ph * kTaps];
        float acc = 0;
        for (int t = 0; t < kTaps; t++) acc += h[t] * b[t];
        return acc;
    }

    // o[i] = at(x + i dx) for i < n
    void atRow(double x, double dx, float* o, int n) const {
        const double first = std::floor(x), off = first - (double)base;
        if (off < kTaps || off + 1 + n * dx + kTaps > (double)buf.size()) { for (int i = 0; i < n; i++) o[i] = at(x + i * dx); return; }
        macvec::interpolate(&buf[(size_t)off], ptab.data(), x - first, dx, o, n);
    }

    void initFront() {
        prevRe = 1; prevIm = 0;
        turn = fs > 0 ? (float)(2 * kPi * std::remainder(offset / fs, 1.0)) : 0.f;
        deem.set(deEmphasis(fs > 0 ? fs : 1));
        hzScale = (float)(fs / (2 * kPi) / kDevHzPerV);
        buf.clear(); base = 0;
        ptab.assign((size_t)kPhases * kTaps, 0.f);
        const double fc = std::min(9.5e6, 0.48 * fs) / fs;
        for (int p = 0; p < kPhases; p++) {
            const double fr = (double)p / kPhases;
            double s = 0;
            for (int t = 0; t < kTaps; t++) {
                const double tau = (t - (kTaps / 2 - 1)) - fr;
                const double v = 2 * fc * dsp::sinc(2 * fc * tau) * kaiserW(tau / (kTaps / 2 + 0.5), 5.0);
                ptab[(size_t)p * kTaps + t] = (float)v; s += v;
            }
            for (int t = 0; t < kTaps; t++) ptab[(size_t)p * kTaps + t] = (float)(ptab[(size_t)p * kTaps + t] / s);
        }
    }

    // ------------------------------------------------------------ line tracking
    enum Mode { Search, Track } mode = Search;
    int variant = kD2;
    double o = 0;                  // input position of sample 0 (= sample 1296 of the previous line) of the line being decoded
    double step = 1;               // input samples per 20.25 MHz clock period
    double stepNom = 1;
    int64_t scanFrom = 0;
    std::vector<float> fold;                        // the search: half of its lines added up
    std::array<float, kLineSamples> acc[2][2], score;   // [variant][half]
    int lineNo = -1;               // 1..625, -1 not known
    int fswMismatch = 0, fswMissed = 0;
    float gain = 1;                // data / video gain (1 = 13.5 MHz/V as received)
    float clampOff = 0;
    double cfoAcc = 0; int cfoN = 0;
    double eyeErr = 0; int eyeN = 0;
    float dataAmpAcc = 0; int dataAmpN = 0;
    int lswOkWin = 0, lswWin = 0, lswBadRun = 0, lswDebt = 0;
    uint64_t frameLines = 0;
    int8_t a[1300 + 4] = {};       // the line's bits, from 1: the level (-1, 0, 1), the bit, the voltage as received
    uint8_t bits[1300 + 1] = {};
    float y[1300 + 2] = {}, mid[1300 + 2] = {};
    int64_t lastFswLine = -100000; int64_t lineCounter = 0;
    double fswErrAcc = 0, fswBitsAcc = 0;
    // line 624 calibration
    float black = 0, white = 1; bool calib = false;
    double refVar = 0; int refN = 0;
    // picture store
    std::vector<float> luma, chroma;   // [line][697], [line][349]
    std::vector<uint8_t> haveLine;
    std::vector<int> xj0, xc0; std::vector<float> xjf, xcf;   // the picture's column positions
    // packets
    std::vector<uint8_t> pk[2];
    int pkFill[2] = {0, 0}, pkCount[2] = {0, 0};
    SiAssembler si[2];
    int ecmAddr = -1;
    // sound: every address that carries sound packets (key: the address, + 1024 in D-MAC's second subframe), and the one that is played
    struct Channel {
        uint64_t packets = 0;
        uint64_t since = 0; int inWindow = 0;   // packets counted since this frame, for the rate
        SoundFormat f;
        bool told = false;                      // an interpretation block named the format
        bool scrambled = false;                 // ... and says the blocks are scrambled
        int guess = 0;                          // 1: no block, but the packet rate has settled it
    };
    std::map<int, Channel> channels;
    std::map<int, int> siLang;                  // language of the addresses in the TV service's description
    std::atomic<int> soundWant{-1};             // the user's choice, -1: the TV sound
    int soundKey = -1, siSound = -1;
    bool siTold = false;                        // the TV service description came: it says whether the sound is clear
    int lastSoundCi = -1;
    std::vector<uint8_t> blocks;                // sound bytes not yet a whole block (120-byte blocks run across packets)
    bool aligned = false; int startCi = 0, runBad = 0, runAll = 0;
    Iir1 j17[2];
    std::vector<float> aud, pcmOut;             // the played channel, left and right in turn at the format's rate
    std::vector<float> upHist; int upPhase = 0, upRate = 0;
    std::vector<float> upTab;                   // 3 phases x kUpTaps
    static constexpr int kUpTaps = 32;
    double sndPow = 0; int sndN = 0;
    // teletext in the blanking lines, and the clock of line 625
    std::shared_ptr<TeletextDecoder> ttx = std::make_shared<TeletextDecoder>();
    UdtDecoder udt;
    std::unique_ptr<AudioOut> audioOut;
    // service information
    Sdf sdf; bool sdfSeen = false;
    bool accm = false, vconfWide = false, vconfKnown = false;
    int caByte = -1;

    double sigSec() const { return fs > 0 ? (double)nIn / fs : 0; }
    void say(const std::string& s) { if (log) log(s); }

    void resetState() {
        { std::lock_guard<std::mutex> lk(mu); fs = rateSet; offset = offsetSet; }
        initFront();
        mode = Search; variant = kD2; lineNo = -1; fswMismatch = fswMissed = 0;
        stepNom = step = fs / kClockHz; o = 0; scanFrom = 0;
        gain = 1; clampOff = 0; cfoAcc = 0; cfoN = 0; eyeErr = 0; eyeN = 0; dataAmpAcc = 0; dataAmpN = 0;
        lswOkWin = lswWin = lswBadRun = lswDebt = 0; frameLines = 0; lastFswLine = -100000; lineCounter = 0; fswErrAcc = fswBitsAcc = 0;
        black = 0; white = 1; calib = false; refVar = 0; refN = 0; invert = false;
        luma.assign((size_t)(kLines + 1) * kLumaN, 0.f); chroma.assign((size_t)(kLines + 1) * kChromaN, 0.5f); haveLine.assign(kLines + 1, 0);
        for (int s = 0; s < 2; s++) { pk[s].assign(kPacketBits, 0); pkFill[s] = 0; pkCount[s] = 0; }
        for (auto& a : si) a = SiAssembler();
        ecmAddr = -1; channels.clear(); siLang.clear(); siSound = -1; siTold = false; soundKey = -1; startSound();
        ttx = std::make_shared<TeletextDecoder>(); udt.reset();
        sndPow = 0; sndN = 0;
        sdf = Sdf(); sdfSeen = false; accm = false; vconfWide = false; vconfKnown = false; caByte = -1;
        power = 0; nPower = 0; nIn = 0; nextReport = 0.25 * fs;
        const uint64_t seq = tel.seq;
        tel = MacTelemetry(); tel.seq = seq;
        tel.inputRate = fs;
    }

    // ------------------------------------------------------------ acquisition
    void acquire() {
        const double lineLen = kLineSamples * step;
        const int64_t need = (int64_t)((kAcqLines + 2) * lineLen) + 64;
        if (scanFrom < base + 64) scanFrom = base + 64;
        if (total() - scanFrom < need) return;
        const double a = (double)scanFrom + 16;
        auto raw = [&](double x) { const int64_t i = (int64_t)std::llround(x) - base; return i >= 0 && i < (int64_t)buf.size() ? buf[(size_t)i] : 0.5f; };
        // the line sync word correlation at every position of the line, the two halves of the window apart (they give the clock error). It works on the
        // distance from the clamp level; the mean of that distance drops out, because the word has three ones and three zeros
        constexpr int kPad = 8;
        int offs[2][6]; float tm[6];
        for (int V = 0; V < 2; V++) for (int b = 0; b < 6; b++) offs[V][b] = bitSample(V, b + lswBit1(V)) + kPad;
        for (int b = 0; b < 6; b++) tm[b] = lswBit(true, b) ? 1.f : -1.f;
        for (int h = 0; h < 2; h++) {
            fold.assign((size_t)kLineSamples + 2 * kPad, 0.f);
            for (int l = h * kAcqLines / 2; l < (h + 1) * kAcqLines / 2; l++) {
                const double x0 = a + (double)l * lineLen - kPad * step - (double)base + 0.5;   // + 0.5: the nearest sample
                const float sg = (l & 1) ? -1.f : 1.f;
                if (x0 >= 0 && x0 + (kLineSamples + 2 * kPad) * step < (double)buf.size()) macvec::foldLine(buf.data(), x0, step, sg, fold.data(), (int)fold.size());
                else for (size_t s = 0; s < fold.size(); s++) fold[s] += sg * std::fabs(raw(a + (double)l * lineLen + ((double)s - kPad) * step) - 0.5f);
            }
            for (int V = 0; V < 2; V++) macvec::matchWord(fold.data(), offs[V], tm, acc[V][h].data(), kLineSamples);
        }
        double bestRatio = 0, bestFrac = 0; int bestK = 0, bestV = kD2;
        for (int V = 0; V < 2; V++) {
            // a clock error moves the peak between the halves: the best neighbour of the other half is taken
            const double mean = macvec::joinHalves(acc[V][0].data(), acc[V][1].data(), score.data(), kLineSamples) / kLineSamples;
            const int km = (int)(std::max_element(score.begin(), score.end()) - score.begin());
            const double mx = score[(size_t)km];
            const double ratio = mx / (mean + 1e-9);
            if (ratio > bestRatio) { bestRatio = ratio; bestK = km; bestV = V; }
        }
        if (bestRatio < 5) { scanFrom += (int64_t)(kAcqLines * lineLen); trim(scanFrom - 64); return; }
        {   // the clock error: where the peak is in each half (with a parabola through the top)
            auto peak = [&](const std::array<float, kLineSamples>& v, int around) {
                int km = around; double mx = -1;
                for (int d = -4; d <= 4; d++) { const int k = (around + d + kLineSamples) % kLineSamples; if (std::fabs(v[(size_t)k]) > mx) { mx = std::fabs(v[(size_t)k]); km = k; } }
                const double y0 = std::fabs(v[(size_t)((km + kLineSamples - 1) % kLineSamples)]), y1 = mx, y2 = std::fabs(v[(size_t)((km + 1) % kLineSamples)]);
                const double den = y0 - 2 * y1 + y2;
                double k = km + (den < 0 ? 0.5 * (y0 - y2) / den : 0.0);
                if (k - around > kLineSamples / 2) k -= kLineSamples;
                if (around - k > kLineSamples / 2) k += kLineSamples;
                return k;
            };
            const double kA = peak(acc[bestV][0], bestK), kB = peak(acc[bestV][1], bestK);
            const double drift = (kB - kA) / (kAcqLines / 2);   // clock periods per line
            if (std::fabs(drift) < 0.3) {
                step *= 1 + drift / kLineSamples;
                bestK = (int)std::lround(0.5 * (kA + kB) + 0.5 * drift);
                bestK = (bestK % kLineSamples + kLineSamples) % kLineSamples;
            }
        }
        // fine timing: the fraction of a clock period where the burst decisions sit closest to the three levels
        const int V = bestV, nb = burstBits(V);
        const int lm = kAcqLines / 2;   // decoding starts in the middle of the window
        const double lineLen2 = kLineSamples * step;
        // the extreme level: the mean distance from the clamp level of the outer cluster of the burst samples
        double m1 = 0, amp = 0; int an = 0, n1 = 0;
        for (int pass = 0; pass < 2; pass++, m1 /= std::max(1, n1), n1 = 1)
            for (int l = lm; l < lm + 8; l++)
                for (int i = 1; i <= nb; i++) {
                    const double v = std::fabs(at(a + l * lineLen2 - lm * (lineLen2 - lineLen) + (bestK + bitSample(V, i)) * step) - 0.5f);
                    if (!pass) { m1 += v; n1++; } else if (v > m1) { amp += v; an++; }
                }
        amp = std::max(0.05, amp / std::max(1, an));
        double bestD = 1e30;
        for (int fi = -4; fi <= 4; fi++) {
            const double fr = fi * 0.125;
            double dsum = 0;
            for (int l = lm; l < lm + 8; l++)
                for (int i = 7; i <= nb; i++) {
                    const double y = std::fabs(at(a + l * lineLen2 - lm * (lineLen2 - lineLen) + (bestK + fr + bitSample(V, i)) * step) - 0.5f) / amp;
                    dsum += std::min(y, std::fabs(y - 1));
                }
            if (dsum < bestD) { bestD = dsum; bestFrac = fr; }
        }
        variant = V;
        o = a + lm * lineLen + (bestK + bestFrac) * step;   // line lm of the window (the clock error counted from its middle)
        gain = (float)(amp / kDataAmp);
        mode = Track; lineNo = -1; fswMismatch = fswMissed = 0; lswBadRun = lswDebt = 0;
        for (int s = 0; s < 2; s++) { pkFill[s] = 0; pkCount[s] = 0; }
        char b[160];
        snprintf(b, sizeof b, "MAC: %s line sync found (score %.0f), data level %.2f V", variantName(V), bestRatio, amp);
        say(b);
    }

    void trim(int64_t keepFrom) {
        const int64_t drop = keepFrom - base - 2 * kTaps;
        if (drop > (int64_t)(1 << 17)) { buf.erase(buf.begin(), buf.begin() + drop); base += drop; }
    }

    // ------------------------------------------------------------ one line
    // v[i] = val(s + i ds) for i < n
    void valRow(double s, double ds, float* v, int n) const { atRow(this->o + s * step, ds * step, v, n); macvec::level(v, n, 0.5f + clampOff, gain); }
    float val(double s) const { return (at(o + s * step) - 0.5f - clampOff) / gain + 0.5f; }

    void decodeLine() {
        const int V = variant;
        // clamp (not on line 625)
        // (line 625 has data there: a clamp period that is not flat is not used)
        float cl = 0, cq = 0;
        float cv[11];
        atRow(o + 213 * step, step, cv, 11);
        for (const float v : cv) { cl += v; cq += v * v; }
        cl /= 11; cq = cq / 11 - cl * cl;
        cl -= 0.5f;
        const bool is625 = lineNo == 625;
        // the burst
        const int nbN = burstBits(V);
        int nb = nbN;
        auto decide = [&](int i0, int i1) {
            valRow(bitSample(V, i0), bitSpacing(V), y + i0, i1 - i0 + 1);
            for (int i = i0; i <= i1; i++) {
                const float v = (y[(size_t)i] - 0.5f) / kDataAmp;
                y[(size_t)i] = v;
                a[(size_t)i] = (int8_t)(std::fabs(v) > 0.5f ? (v > 0 ? 1 : -1) : 0);
                bits[(size_t)i] = a[(size_t)i] != 0;
            }
        };
        decide(1, nbN);
        // line sync word
        int e1 = 0, e2 = 0;
        const int d1 = dataBit1(V), s1 = lswBit1(V);
        for (int b = 0; b < 6; b++) { e1 += bits[(size_t)(b + s1)] != lswBit(true, b); e2 += bits[(size_t)(b + s1)] != lswBit(false, b); }
        const bool lswOk = std::min(e1, e2) <= 1;
        lswWin++; lswOkWin += lswOk;
        lswBadRun = lswOk ? 0 : lswBadRun + 1;
        // noise passes this test of six bits in one line of five, so that a long run of bad lines hardly ever comes in it: the balance tells
        lswDebt = std::max(0, lswDebt + (lswOk ? -3 : 1));
        // frame sync sequence (96 bits after the line sync word)
        int fe = 0;
        for (int i = 0; i < 96; i++) fe += bits[(size_t)(i + d1)] != fsdBit(i);
        const bool fswTrue = fe <= 12, fswInv = fe >= 84;
        const bool fsw = fswTrue || fswInv;
        if (fsw) {
            tel.fswFound++;
            fswErrAcc += fswTrue ? fe : 96 - fe; fswBitsAcc += 96;
            if (lineNo != 625) {
                if (lineNo < 0 || ++fswMismatch >= 2) {
                    if (lineNo >= 0) say("MAC: frame sync moved, line count restarted");
                    lineNo = 625; fswMismatch = 0;
                    haveLine.assign(kLines + 1, 0);
                }
            } else fswMismatch = 0;
            lastFswLine = lineCounter;
        }
        // the clamp level of this line (the burst above was sliced with the last one): not on line 625
        if (!is625 && !fsw && cq < 0.004f * gain * gain) { clampOff = cl; cfoAcc += cl; cfoN++; }
        // timing error on the burst transitions (not on line 625, where the special data runs into the line)
        if (lineNo != 625) {
            double e = 0; int ne = 0;
            const float sp = (float)bitSpacing(V);
            valRow(bitSample(V, 1) + 0.5 * sp, sp, mid + 1, nb - 1);
            for (int i = 1; i < nb; i++) {
                if (a[(size_t)i] == a[(size_t)i + 1]) continue;
                const float am = i > 1 ? a[(size_t)i - 1] : 0, ap = i + 2 <= nb ? a[(size_t)i + 2] : 0;
                const float ref = 9.f / 16 * (a[(size_t)i] + a[(size_t)i + 1]) - 1.f / 16 * (am + ap);
                const float m = (mid[i] - 0.5f) / kDataAmp;
                e += (m - ref) * (a[(size_t)i + 1] > a[(size_t)i] ? 1 : -1);
                ne++;
            }
            if (ne > 8 && lswOk) {
                const double tau = e / ne / kTimingSlope * sp;   // clock periods late
                o += -0.25 * tau * step;
                step *= 1 - 0.004 * tau / kLineSamples;
                step = std::max(stepNom * 0.999, std::min(stepNom * 1.001, step));
            }
            // eye and data level
            float ampAcc = 0; int an = 0;
            for (int i = 7; i <= nb; i++) {
                const float v = y[(size_t)i];
                if (a[(size_t)i]) { eyeErr += (std::fabs(v) - 1) * (std::fabs(v) - 1); ampAcc += std::fabs(v); an++; }
                else eyeErr += v * v;
                eyeN++;
            }
            if (an > 10 && lswOk) {
                const float g = ampAcc / an;   // measured extreme level / 0.4 V
                gain *= 1 + 0.02f * (g - 1);
                dataAmpAcc += g * gain * kDataAmp; dataAmpN++;
            }
            if (lineNo == 100 || (lineNo < 0 && lineCounter % 625 == 100)) {
                tel.lineWave.resize(512);
                for (int k = 0; k < 512; k++) tel.lineWave[(size_t)k] = val(1 + k * (kLineSamples - 1) / 511.0);
                tel.eye.assign(y + 1, y + 1 + nb);
            }
        }
        // what the line carries
        if (lineNo >= 1 && lineNo <= kDataLines) {
            const std::vector<uint8_t>& pr = prbsFrame(V);
            const int per = line625Bits(V);
            if (lineNo == 1) for (int s = 0; s < 2; s++) { pkFill[s] = 0; pkCount[s] = 0; }
            for (int s = 0; s < subframes(V); s++)
                for (int i = 0; i < kSubframeBits; i++) {
                    const int bit = d1 + s * kSubframeBits + i;
                    if (pkCount[s] >= kPacketsPerFrame) break;
                    pk[s][(size_t)pkFill[s]++] = bits[(size_t)bit] ^ pr[(size_t)(lineNo - 1) * per + (bit - d1)];
                    if (pkFill[s] == kPacketBits) { packet(pk[s].data(), s); pkFill[s] = 0; pkCount[s]++; }
                }
        }
        if (lineNo >= kField1First && lineNo <= 622) {
            valRow(kLumaFirst, 1, &luma[(size_t)lineNo * kLumaN], kLumaN);
            valRow(kChromaFirst, 1, &chroma[(size_t)lineNo * kChromaN], kChromaN);
            haveLine[(size_t)lineNo] = 1;
        }
        if ((lineNo >= 1 && lineNo <= 22) || (lineNo >= 313 && lineNo <= 334)) teletextLine();
        if (lineNo == 624) line624();
        if (lineNo == 625) {
            decide(nbN + 1, line625Bits(V));
            uint8_t sp[546];
            for (int i = 0; i < 546; i++) sp[i] = bits[(size_t)(d1 + 96 + i * (V == kD ? 2 : 1))];   // D-MAC: every other bit is energy dispersal
            Sdf s; Rdf r[5]; bool ok = false;
            const int good = line625Decode(sp, s, r, ok);
            tel.blocksBad += (uint64_t)(6 - good);
            if (ok) {
                if (!sdfSeen || s.mvscg != sdf.mvscg) {
                    char b[160];
                    snprintf(b, sizeof b, "MAC: line 625: channel id %04X, %s, %s", s.chid, s.wide() ? "16:9" : "4:3", vsamText(s).c_str());
                    say(b);
                }
                sdf = s; sdfSeen = true;
            }
            for (const Rdf& x : r) if (x.tdmcid >= 0) tel.fcnt = x.fcnt;
            int group = 0;
            for (int i = 0; i < 5; i++) group = group << 1 | sp[i];
            if (udt.push((uint8_t)group)) { tel.clockUtc = (double)udt.utc + 1; tel.clockOffsetHours = udt.halfHours * 0.5; }   // the message took the second it names
            endFrame();
        }
        // next line
        lineCounter++;
        tel.lines++;
        if (lineNo > 0) {
            if (lineNo == 625 && !fsw) fswMissed++;
            lineNo = lineNo == 625 ? 1 : lineNo + 1;
        }
        if (lineCounter - lastFswLine > 4 * kLines && lineNo > 0) { lineNo = -1; say("MAC: frame sync lost"); }
        o += kLineSamples * step;
        if (lswBadRun > 60 || lswDebt > 120) {
            say("MAC: line sync lost");
            mode = Search; scanFrom = (int64_t)o; lineNo = -1;
        }
    }

    void line624() {
        auto mean = [&](int s0, int s1, double& var) {
            double s = 0, q = 0; int n = 0;
            for (int x = s0; x <= s1; x += 2) { const double v = val(x); s += v; q += v * v; n++; }
            s /= n; var = q / n - s * s;
            return (float)s;
        };
        double vg, vw, vb;
        mean(kRefGrey0, kRefGrey1, vg);
        const float w = mean(kRefWhite0, kRefWhite1, vw), b = mean(kRefBlack0, kRefBlack1, vb);
        if (w - b < -0.3f && !invert) { invert = true; say("MAC: the picture is negative: spectrum inverted, corrected"); return; }
        if (w - b < 0.3f) return;
        if (!calib) { black = b; white = w; calib = true; }
        else { black += 0.2f * (b - black); white += 0.2f * (w - white); }
        refVar += (vg + vw + vb) / 3; refN++;
    }

    // ------------------------------------------------------------ the picture
    void endFrame() {
        tel.frames++;
        int have = 0;
        for (int L = kField1First; L <= 622; L++) have += haveLine[(size_t)L];
        if (have < 400) return;
        const bool wide = sdfSeen ? sdf.wide() : vconfWide;
        const int W = wide ? 1024 : 768, H = 576;
        auto f = std::make_shared<AtvFrame>();
        f->width = W; f->height = H; f->fieldRate = 50; f->colour = true; f->field = 1;
        f->rgba.assign((size_t)W * H * 4, 255);
        const float bl = calib ? black : 0.f, sc = calib ? 1.f / std::max(0.3f, white - black) : 1.f;
        // where each output column samples the luminance and colour-difference rows (linear interpolation)
        if ((int)xj0.size() != W) {
            xj0.resize((size_t)W); xjf.resize((size_t)W); xc0.resize((size_t)W); xcf.resize((size_t)W);
            for (int x = 0; x < W; x++) {
                const double j = (x + 0.5) * kLumaN / W - 0.5;
                const double jj = std::max(0.0, std::min((double)kLumaN - 1.001, j));
                xj0[(size_t)x] = (int)jj; xjf[(size_t)x] = (float)(jj - (int)jj);
                const double c = std::max(0.0, std::min((double)kChromaN - 1.001, (j + 4) / 2));
                xc0[(size_t)x] = (int)c; xcf[(size_t)x] = (float)(c - (int)c);
            }
        }
        // the colour-difference rows at the picture's width: each serves two or three rows of its field
        std::vector<float> wideRows((size_t)W * 6), neutral((size_t)W, 0.5f), Yr((size_t)W);
        int held[6] = {-1, -1, -1, -1, -1, -1};
        const auto row = [&](int L, int fl) -> const float* {
            const int k = 3 * fl + L % 3;
            float* w = &wideRows[(size_t)k * W];
            if (held[k] != L) { held[k] = L; macvec::stretchRow(&chroma[(size_t)L * kChromaN], xc0.data(), xcf.data(), 0.f, 1.f, w, W); }
            return w;
        };
        for (int R = 0; R < H; R++) {
            const int fl = R & 1, r = R >> 1;
            const int first = fl ? kField2First : kField1First;
            const int L = first + r;
            uint8_t* px = &f->rgba[(size_t)R * W * 4];
            const bool okY = L <= 622 && haveLine[(size_t)L] && r > 0;
            const bool okA = r > 0 && L - 1 >= first && haveLine[(size_t)L - 1];
            const bool okB0 = L - 2 >= first && haveLine[(size_t)L - 2], okB1 = L <= 622 && haveLine[(size_t)L];
            const bool aIsU = chromaIsU(L - 1);
            const float* Ca = okA ? row(L - 1, fl) : neutral.data();
            const float* Cb0 = okB0 ? row(L - 2, fl) : okB1 ? row(L, fl) : neutral.data();
            const float* Cb1 = okB1 ? row(L, fl) : Cb0;
            const float su = sc / kUScale, sv = sc / kVScale;
            if (okY) macvec::stretchRow(&luma[(size_t)L * kLumaN], xj0.data(), xjf.data(), bl, sc, Yr.data(), W);
            else std::fill(Yr.begin(), Yr.end(), 0.f);
            if (aIsU) macvec::colourRow(Yr.data(), Ca, Ca, Cb0, Cb1, su, sv, px, W);
            else macvec::colourRow(Yr.data(), Cb0, Cb1, Ca, Ca, su, sv, px, W);
        }
        f->seq = ++frameSeq;
        std::lock_guard<std::mutex> lk(mu);
        pubFrame = f;
    }

    // ------------------------------------------------------------ teletext: 360 bits in the vision part of the blanking lines, at D2-MAC's bit rate
    void teletextLine() {
        const int V = variant, first = V == kD ? 231 : 117, gap = V == kD ? 2 : 1;   // D-MAC sends energy dispersal bits in between
        float v[360];
        const auto take = [&](int i0, int n) { valRow(bitSample(V, first + i0 * gap), bitSpacing(V) * gap, v + i0, n); };
        const auto bit = [&](int i) { return std::fabs(v[i] - 0.5f) > 0.5f * kDataAmp; };
        take(0, 24);
        static const char* const pat = "101010101010101011100100";
        int bad = 0;
        for (int i = 0; i < 24; i++) bad += bit(i) != (pat[i] == '1');
        if (bad > 2) return;
        take(24, 336);
        uint8_t pes[9 + 1 + 2 + 44] = {0, 0, 1, 0xBD, 0, 0, 0x80, 0, 0};   // as DVB carries it, which is what the teletext decoder takes
        pes[5] = (uint8_t)(sizeof pes - 6);
        pes[9] = 0x10; pes[10] = 0x02; pes[11] = 44; pes[12] = 0x00; pes[13] = 0xE4;
        for (int i = 0; i < 336; i++) if (bit(24 + i)) pes[14 + i / 8] |= (uint8_t)(0x80 >> (i & 7));
        ttx->feedPes(pes, sizeof pes);
        tel.ttxPackets++;
        tel.ttx = ttx;
    }

    // ------------------------------------------------------------ packets
    void packet(const uint8_t* bits, int sub) {
        Packet p;
        const int e = parsePacket(bits, p);
        tel.packets++; tel.blocksOk++;
        if (e) tel.packetsCorrected++;
        if (p.address == 1023) { tel.dummyPackets++; return; }
        if (p.address == 0) {
            int tg; std::vector<SiCommand> cmds;
            if (si[sub].push(p, tg, cmds)) siGroup(tg, cmds);
            tel.siGroupsOk = si[0].groupsOk + si[1].groupsOk; tel.siGroupsBad = si[0].groupsBad + si[1].groupsBad;
            return;
        }
        if (p.address == ecmAddr) { tel.ecmPackets++; return; }
        const uint8_t pt = p.data[0];
        const int key = p.address | sub << 10;
        if (pt == kPtBi1) {
            SoundFormat f; bool scr = false;
            if (!soundInterpret(p.data, f, scr)) return;
            Channel& c = channels[key];
            const bool changed = !c.told || !(c.f == f);
            c.told = true; c.scrambled = scr; c.f = f;
            if (changed && key == soundKey) startSound();
            return;
        }
        if (pt != kPtBc1 && pt != kPtBc2) return;
        if (channels.size() > 64 && !channels.count(key)) return;   // headers of a very noisy signal
        Channel& c = channels[key];
        if (!c.packets++) c.since = tel.frames;
        c.inWindow++;
        if (!c.told && tel.frames >= c.since + 25) {   // a second of it, and no interpretation block: the packet rate against what the address says
            if (!c.guess && c.inWindow > 100) { guessFormat(c, key, c.inWindow * 25.0 / (double)(tel.frames - c.since)); if (key == soundKey) startSound(); }
            c.since = tel.frames; c.inWindow = 0;
        }
        const int want = chooseSound();
        if (want != soundKey) { soundKey = want; startSound(); if (want >= 0) { char b[80]; snprintf(b, sizeof b, "MAC: sound packets on address %d", want & 1023); say(b); } }
        if (key != soundKey) return;
        tel.soundPackets++;
        const bool lost = lastSoundCi >= 0 && p.ci != ((lastSoundCi + 1) & 3);
        if (lost) tel.soundErrors++;
        lastSoundCi = p.ci;
        if (tel.soundScrambled || c.scrambled) return;
        if (!siTold && tel.frames < 50) return;   // play only once the TV service description says the sound is clear (or none came for 2 s)
        if (!c.told && !c.guess) return;
        soundPacket(c, p, lost);
    }

    int chooseSound() const {
        const int want = soundWant.load();
        if (want >= 0 && channels.count(want)) return want;
        if (siSound >= 0) return channels.count(siSound) ? siSound : channels.count(siSound | 1024) ? siSound | 1024 : soundKey;
        if (soundKey >= 0 && channels.count(soundKey)) return soundKey;
        for (const auto& c : channels) if (c.second.packets >= 8) return c.first;
        return -1;
    }

    // Without interpretation blocks: the format the address stands for if the packets come at its rate, else the first that fits (companded, first level first)
    void guessFormat(Channel& c, int key, double perSec) {
        auto fits = [&](const SoundFormat& f) { return perSec > 0.85 * f.packetsPerSec() && perSec < 1.15 * f.packetsPerSec(); };
        SoundFormat f;
        c.guess = 1;
        if (SoundFormat::fromAddress(key & 1023, f) && fits(f)) { c.f = f; return; }
        for (int k = 0; k < 16; k++) {
            f.level2 = k >> 3 & 1; f.linear = k >> 2 & 1; f.stereo = !(k >> 1 & 1); f.high = !(k & 1);
            if (fits(f)) { c.f = f; return; }
        }
        c.f = SoundFormat();
    }

    void startSound() {
        const Channel* c = soundKey >= 0 && channels.count(soundKey) ? &channels[soundKey] : nullptr;
        const int rate = c ? c->f.rateHz() : 32000;
        for (auto& f : j17) f = j17De(rate);
        blocks.clear(); aligned = false; startCi = 0; runBad = runAll = 0; lastSoundCi = -1;
        aud.clear(); upHist.assign((size_t)kUpTaps * 2, 0.f); upPhase = 0;
        if (upRate != rate) {   // up to 48 kHz: three phases, the cut-off at the edge of the sound
            upRate = rate;
            upTab.assign((size_t)3 * kUpTaps, 0.f);
            for (int p = 0; p < 3; p++) {
                double sum = 0;
                for (int t = 0; t < kUpTaps; t++) {
                    const double tau = (kUpTaps / 2 - t) - 1 + p / 3.0, v = dsp::sinc(0.97 * tau) * kaiserW(tau / (kUpTaps / 2 + 0.5), 7.0);
                    upTab[(size_t)p * kUpTaps + t] = (float)v; sum += v;
                }
                for (int t = 0; t < kUpTaps; t++) upTab[(size_t)p * kUpTaps + t] = (float)(upTab[(size_t)p * kUpTaps + t] / sum);
            }
        }
    }

    void soundPacket(const Channel& c, const Packet& p, bool lost) {
        const int size = c.f.blockBytes();
        if (size == 90) { soundBlock(c.f, p.data + 1); return; }
        if (lost) { blocks.clear(); aligned = false; }
        if (p.ci == startCi) { blocks.clear(); aligned = true; }
        if (!aligned) return;
        blocks.insert(blocks.end(), p.data + 1, p.data + kPacketBytes);
        while (blocks.size() >= 120) {
            runBad += soundBlock(c.f, blocks.data()); runAll += c.f.samples();
            blocks.erase(blocks.begin(), blocks.begin() + 120);
            if (runAll >= 12 * 64) {   // samples wrong all the time: the blocks start in another packet
                if (runBad * 4 > runAll) { startCi = (startCi + 1) & 3; aligned = false; blocks.clear(); }
                runBad = runAll = 0;
            }
        }
    }

    int soundBlock(const SoundFormat& f, const uint8_t* block) {
        int16_t x[64];
        int fixed = 0;
        const int errs = soundDecode(block, f, x, nullptr, &fixed), n = f.samples();
        tel.soundErrors += (uint64_t)errs; tel.soundCorrected += (uint64_t)fixed;
        for (int i = 0; i < n; i++) {
            const float v = j17[f.stereo ? i & 1 : 0].run(x[i] / 8192.f);
            aud.push_back(v);
            if (!f.stereo) aud.push_back(v);
            sndPow += (double)v * v; sndN++;
        }
        if (aud.size() >= (size_t)f.rateHz() / 25) flushAudio(f);
        return errs;
    }

    void siGroup(int tg, const std::vector<SiCommand>& cmds) {
        tel.siSeen = true;
        for (const SiCommand& c : cmds) {
            if ((c.ci & 0xFC) == kCiNetwork) {
                for (const SiParam& p : c.params) {
                    if (p.pi == kPiNwo && p.field.size() >= 3) {
                        tel.satChannel = (p.field[0] >> 4) * 10 + (p.field[0] & 15);
                        tel.country = siText(p.field, 3);
                    } else if (p.pi == kPiNwname) tel.networkName = siText(p.field);
                    else if (p.pi == kPiListx && p.field.size() >= 4 && p.field[0] == 0x01 && siSound < 0) {
                        const int acc = si16(p.field, 2);
                        if ((acc & 0x3FF) != 0) siSound = acc & 0x3FF;
                    }
                }
            } else if ((c.ci & 0xFC) == kCiTv) {
                std::function<void(const std::vector<SiParam>&, bool)> walk = [&](const std::vector<SiParam>& ps, bool inCa) {
                    bool caHere = inCa;
                    for (const SiParam& p : ps) if (p.pi == kPiAccm) caHere = true;
                    for (const SiParam& p : ps) {
                        if (p.pi == kPiPg) walk(p.group, inCa);
                        else if (p.pi == kPiSref && p.field.size() >= 1) {
                            const std::string n = siText(p.field, 1);
                            if (!n.empty() && n != tel.channelName) { tel.channelName = n; say("MAC: channel \"" + n + "\""); }
                        } else if (p.pi == kPiVconf && p.field.size() >= 1) {
                            vconfKnown = true; vconfWide = ((p.field[0] >> 3) & 7) == 6;
                        } else if (p.pi == kPiAccm && p.field.size() >= 2) {
                            accm = true;
                            const int v = si16(p.field, 0);
                            if (v >> 15 & 1) ecmAddr = v & 0x3FF;
                            if (p.field.size() >= 3) caByte = p.field[2];
                        } else if ((p.pi & 0xF0) == (kPiTvSound & 0xF0) && p.field.size() >= 3) {   // A4: the original sound; the others: further sounds of the programme
                            const int adr = si16(p.field, 1) & 0x3FF;
                            if (adr == 0) continue;
                            siLang[adr] = p.field[0];
                            if (p.pi == kPiTvSound) { siSound = adr; siTold = true; tel.soundScrambled = caHere; }
                        }
                    }
                };
                walk(c.params, false);
            }
        }
        (void)tg;
        if (tel.channelName.empty() && !tel.networkName.empty()) tel.channelName = tel.networkName;
    }

    void flushAudio(const SoundFormat& f) {
        if (aud.empty()) return;
        if (tap) {   // one channel at the format's rate
            std::vector<float> mono(aud.size() / 2);
            for (size_t i = 0; i < mono.size(); i++) mono[i] = 0.5f * (aud[2 * i] + aud[2 * i + 1]);
            tap(mono.data(), mono.size());
        }
        if (tap48 || !silent.load()) {
            // positions n + phase / 3; a step is 2/3 of an input sample from 32 kHz and 1/3 from 16 kHz
            const int step = f.high ? 2 : 1;
            pcmOut.clear();
            for (size_t i = 0; i + 1 < aud.size(); i += 2) {
                upHist.push_back(aud[i]); upHist.push_back(aud[i + 1]);
                const float* h = upHist.data() + upHist.size() - (size_t)kUpTaps * 2;
                for (; upPhase < 3; upPhase += step) {
                    const float* w = &upTab[(size_t)upPhase * kUpTaps];
                    float l = 0, r = 0;
                    for (int t = 0; t < kUpTaps; t++) { l += w[t] * h[2 * t]; r += w[t] * h[2 * t + 1]; }
                    pcmOut.push_back(l); pcmOut.push_back(r);
                }
                upPhase -= 3;
            }
            upHist.erase(upHist.begin(), upHist.end() - (std::ptrdiff_t)(kUpTaps * 2));
            if (tap48) tap48(pcmOut.data(), pcmOut.size() / 2);
        }
        if (!silent.load()) {
            if (!audioOut) { audioOut = std::make_unique<AudioOut>(); audioOut->start(48000); audioOut->setStartThreshold(48000 / 5); }
            audioOut->setVolume(volume.load()); audioOut->setMuted(muted.load());
            if (audioOut->bufferedFrames() > 48000 * 3 / 2) audioOut->flush();
            audioOut->write(pcmOut.data(), (int)(pcmOut.size() / 2));
        }
        aud.clear();
    }

    // ------------------------------------------------------------ input
    void process() {
        for (int guard = 0; guard < 4000; guard++) {
            if (mode == Search) {
                const int64_t before = scanFrom;
                const Mode m0 = mode;
                acquire();
                if (mode == m0 && scanFrom == before) return;   // waits for more samples
                continue;
            }
            const double end = o + (line625Bits(variant) * 2 + 16) * step + kTaps;   // a whole line and a margin
            if (end >= (double)total()) return;
            decodeLine();
            trim((int64_t)o - 2 * kLineSamples);
        }
    }

    void report() {
        if (tapReq.exchange(false)) { std::lock_guard<std::mutex> lk(mu); tap = tapSet; tap48 = tap48Set; }
        tel.seq++;
        tel.levelDb = nPower ? (float)(10 * std::log10(power / (double)nPower + 1e-20)) : -200.f;
        power = 0; nPower = 0;
        const bool tracking = mode == Track;
        const bool framed = tracking && lineNo > 0 && lineCounter - lastFswLine < 2 * kLines;
        tel.state = framed ? 2 : tracking ? 1 : 0;
        tel.dataValid = framed;
        tel.variant = tracking ? variant : -1;
        tel.variantName = tracking ? std::string(variantName(variant)) + "/packet" : "";
        tel.syncQuality = lswWin ? (float)lswOkWin / lswWin : 0.f;
        lswWin = lswOkWin = 0;
        tel.lineHz = tracking ? fs / (kLineSamples * step) : 0;
        tel.lineErrPpm = tracking ? (tel.lineHz / kLineHz - 1) * 1e6 : 0;
        if (cfoN) { tel.cfoHz = (invert ? -1 : 1) * cfoAcc / cfoN * kDevHzPerV * kPreA; cfoAcc = 0; cfoN = 0; }
        if (eyeN) { const double s = std::sqrt(eyeErr / eyeN); tel.snrDb = (float)(20 * std::log10(1.0 / std::max(1e-4, s))); eyeErr = 0; eyeN = 0; }
        if (dataAmpN) { tel.dataAmp = dataAmpAcc / dataAmpN; tel.deviationMhzPerV = (float)(13.5 * tel.dataAmp / kDataAmp); dataAmpAcc = 0; dataAmpN = 0; }
        if (refN) { tel.videoSnrDb = (float)(20 * std::log10(1.0 / std::sqrt(std::max(1e-8, refVar / refN)))); refVar = 0; refN = 0; }
        tel.blackLevel = black; tel.whiteLevel = white;
        tel.bitErrorRate = fswBitsAcc > 0 ? (float)(fswErrAcc / fswBitsAcc) : 0.f;
        if (fswBitsAcc > 96 * 50) { fswErrAcc *= 0.5; fswBitsAcc *= 0.5; }
        tel.inverted = invert;
        if (sdfSeen) {
            tel.chid = sdf.chid; tel.aspectKnown = true; tel.wide = sdf.wide();
            tel.scrambling = vsamText(sdf);
            tel.controlledAccess = sdf.controlled() && sdf.scrambled();
        } else if (vconfKnown) { tel.aspectKnown = true; tel.wide = vconfWide; }
        tel.scrambled = (sdfSeen && sdf.scrambled()) || accm;
        tel.caSystem = accm ? (caByte >= 0 ? caSystemName(caByte) : "conditional access") : (tel.scrambled && tel.controlledAccess ? "conditional access" : "");
        const Channel* sc = soundKey >= 0 && channels.count(soundKey) ? &channels[soundKey] : nullptr;
        const bool scr = tel.soundScrambled || (sc && sc->scrambled);
        tel.soundAddress = soundKey < 0 ? -1 : soundKey & 1023;
        tel.soundPresent = framed && tel.soundPackets > 0 && !scr;
        tel.soundMode = !sc ? "" : scr ? "scrambled (not played)" : sc->told || sc->guess ? sc->f.text() : "";
        tel.soundStereo = sc && !scr && sc->f.stereo;
        tel.sounds.clear();
        for (const auto& c : channels) {
            if (c.second.packets < 8) continue;
            MacSound m;
            m.id = c.first; m.address = c.first & 1023; m.packets = c.second.packets; m.playing = c.first == soundKey;
            m.format = c.second.scrambled ? "scrambled" : c.second.told || c.second.guess ? c.second.f.text() : "";
            if (const auto l = siLang.find(m.address); l != siLang.end()) m.language = languageName(l->second);
            tel.sounds.push_back(std::move(m));
        }
        if (sndN) { tel.soundLevelDb = (float)(10 * std::log10(sndPow / sndN + 1e-12)); sndPow = 0; sndN = 0; }
        else if (!tel.soundPresent) tel.soundLevelDb = -120;
        std::lock_guard<std::mutex> lk(mu);
        pub = tel;
    }

    void feed(const cf32* x, size_t n) {
        for (size_t i = 0; i < n;) {
            const int64_t due = std::max<int64_t>(1, (int64_t)std::ceil(nextReport) - nIn);   // samples up to the next report
            const size_t m = (size_t)std::min<int64_t>((int64_t)(n - i), due), had = buf.size();
            buf.resize(had + ((m + 7) & ~(size_t)7));   // the discriminator writes whole groups of eight
            macvec::discriminate(x + i, m, prevRe, prevIm, &buf[had], power);
            buf.resize(had + m);
            macvec::phaseToVolts(deem, &buf[had], m, turn, invert ? -hzScale : hzScale);
            nIn += (int64_t)m; i += m;
            if ((double)nIn >= nextReport) {
                nextReport += 0.25 * fs;
                process();
                report();
            }
        }
        nPower += (int64_t)n;
        process();
    }
};

MacReceiver::MacReceiver() : p_(std::make_unique<Impl>()) {}
MacReceiver::~MacReceiver() = default;

void MacReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; p_->resetReq = true; }
void MacReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetSet) { p_->offsetSet = hz; p_->resetReq = true; } }
bool MacReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= macTuning().minSampleRate - 1; }
void MacReceiver::reset() { p_->resetReq = true; }

void MacReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) m.resetState();
    if (m.tapReq.load()) { std::lock_guard<std::mutex> lk(m.mu); m.tap = m.tapSet; m.tap48 = m.tap48Set; m.tapReq = false; }
    if (m.fs <= 0 || n == 0) return;
    m.feed(x, n);
}

bool MacReceiver::telemetry(MacTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}

std::shared_ptr<const AtvFrame> MacReceiver::frame(uint64_t& lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->pubFrame || p_->pubFrame->seq <= lastSeq) return nullptr;
    lastSeq = p_->pubFrame->seq;
    return p_->pubFrame;
}

void MacReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }
void MacReceiver::setVolume(float v) { p_->volume = std::max(0.f, std::min(1.f, v)); }
void MacReceiver::setMuted(bool m) { p_->muted = m; }
void MacReceiver::setSilent(bool s) { p_->silent = s; }
void MacReceiver::setAudioTap(std::function<void(const float*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->tapSet = std::move(cb); p_->tapReq = true; }

void MacReceiver::setStereoTap(std::function<void(const float*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->tap48Set = std::move(cb); p_->tapReq = true; }
void MacReceiver::setSound(int id) { p_->soundWant = id; }

ModeTuning macTuning() {
    ModeTuning t;
    t.stdMode = 49; t.id = "mac"; t.name = "MAC";
    t.minMhz = 50; t.maxMhz = 6000; t.defMhz = 1200.0;   // satellite first IF (950 - 2150 MHz) behind an LNB
    t.sampleRate = 20e6;
    t.basebandHz = 20e6;
    t.bandwidthMhz = 27;
    t.minSampleRate = 16e6;
    return t;
}

} // namespace dect2
