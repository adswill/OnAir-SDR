// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Elektro-L GGAK demodulator and test generator (elektro_ggak.h).
//
// The downlink is phase modulation with part of the carrier left in it, and split-phase bits, which puts the data on a 5 kHz subcarrier
// (SatDump's pm_demod demodulates it this way). So: find the carrier line, hold it with a phase locked loop, take the quadrature part,
// bring the subcarrier down to zero, integrate over a bit, then BPSK and bit timing as usual. There is no error correction; what helps a
// weak signal is that every frame is sent twice, so the soft values of the two copies are added when a copy alone fails its check.
#include "dect2/elektro/elektro_ggak.h"
#include "dect2/common/incognito.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/results/results_io.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include "dect2/common/mathconst.h"

namespace dect2 {

namespace {
using dect2::math::kPi;
constexpr size_t kHist = 120, kLogMax = 80, kFramesMax = 80;
constexpr int kAcqFft = 8192, kAcqBlocks = 8;
constexpr int kLockBlock = 4000;                 // samples a look at the carrier covers

using dect2::dsp::rrc;

struct Fir {
    std::vector<float> h;
    std::vector<cf32> buf;
    size_t pos = 0;
    void set(std::vector<float> taps) { h = std::move(taps); buf.assign(2 * h.size(), cf32(0, 0)); pos = 0; }
    void push(cf32 x) { buf[pos] = x; buf[pos + h.size()] = x; pos = (pos + 1) % h.size(); }
    cf32 out() const {
        const cf32* b = buf.data() + pos;
        float re = 0, im = 0;
        const size_t n = h.size();
        for (size_t i = 0; i < n; i++) { re += h[n - 1 - i] * b[i].real(); im += h[n - 1 - i] * b[i].imag(); }
        return cf32(re, im);
    }
    void clear() { std::fill(buf.begin(), buf.end(), cf32(0, 0)); pos = 0; }
};

inline cf32 cubic(const cf32* y, double t) {
    const int i = (int)std::floor(t);
    const float f = (float)(t - i);
    const cf32 p0 = y[i - 1], p1 = y[i], p2 = y[i + 1], p3 = y[i + 2];
    const cf32 a = -0.5f * p0 + 1.5f * p1 - 1.5f * p2 + 0.5f * p3;
    const cf32 b = p0 - 2.5f * p1 + 2.f * p2 - 0.5f * p3;
    const cf32 c = -0.5f * p0 + 0.5f * p2;
    return ((a * f + b) * f + c) * f + p1;
}

void loopGains(double bnT, double zeta, double& alpha, double& beta) {
    const double th = bnT / (zeta + 1 / (4 * zeta)), d = 1 + 2 * zeta * th + th * th;
    alpha = 4 * zeta * th / d;
    beta = 4 * th * th / d;
}

int16_t be16(const uint8_t* p) { return (int16_t)((uint16_t)p[0] << 8 | p[1]); }
} // namespace

uint16_t ggakCrc16(const uint8_t* d, size_t n) {
    uint16_t c = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        c ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; b++) c = (uint16_t)((c & 0x8000) ? (c << 1) ^ 0x8005 : c << 1);
    }
    return c;
}
void ggakPutCrc(uint8_t frame[kGgakFrameBytes]) {
    const uint16_t c = ggakCrc16(frame + 4, (size_t)(kGgakFrameBytes - 6));
    frame[kGgakFrameBytes - 2] = (uint8_t)(c >> 8);
    frame[kGgakFrameBytes - 1] = (uint8_t)c;
}
bool ggakCrcOk(const uint8_t frame[kGgakFrameBytes]) {
    const uint16_t got = (uint16_t)((uint16_t)frame[kGgakFrameBytes - 2] << 8 | frame[kGgakFrameBytes - 1]);
    return got == ggakCrc16(frame + 4, (size_t)(kGgakFrameBytes - 6));
}

void ggakParse(GgakFrame& f) {
    f.marker = f.raw[4] >> 4;
    f.sub = f.raw[4] & 0x0F;
    f.timestamp = 0;
    for (int i = 0; i < 8; i++) f.timestamp = (f.timestamp << 8) | f.raw[5 + i];
    f.crcOk = ggakCrcOk(f.raw);
    const uint8_t* p = f.raw + 13;
    f.bx = (float)be16(p);
    f.by = (float)be16(p + 2);
    f.bz = (float)be16(p + 4);
    const float m = std::sqrt(f.bx * f.bx + f.by * f.by + f.bz * f.bz);
    f.magOk = m > 10.f && m < 65000.f;
}

void ggakBuildTestFrame(uint8_t out[kGgakFrameBytes], int marker, int sub, uint64_t timestamp, int16_t bx, int16_t by, int16_t bz) {
    std::memset(out, 0xAA, kGgakFrameBytes);
    out[0] = (uint8_t)(kGgakAsm >> 24);
    out[1] = (uint8_t)(kGgakAsm >> 16);
    out[2] = (uint8_t)(kGgakAsm >> 8);
    out[3] = (uint8_t)kGgakAsm;
    out[4] = (uint8_t)(((marker & 15) << 4) | (sub & 15));
    for (int i = 7; i >= 0; i--) out[5 + (7 - i)] = (uint8_t)(timestamp >> (8 * i));
    auto put = [&](int o, int16_t v) { out[o] = (uint8_t)((uint16_t)v >> 8); out[o + 1] = (uint8_t)v; };
    for (int k = 0; k < 13; k++) {
        put(13 + k * 6, bx);
        put(15 + k * 6, by);
        put(17 + k * 6, bz);
    }
    ggakPutCrc(out);
}

struct GgakReceiver::Impl {
    std::mutex mu;
    GgakTelemetry pub;
    std::function<void(const std::string&)> logCb;
    std::atomic<bool> resetReq{false}, clearReq{false};
    std::atomic<double> offset{0};
    double rateSet = 0, symbolRate = kGgakSymbolRate;
    double rate = 0, fs2 = 0, sps = 0;
    int D = 1, decPhase = 0;
    Fir lpf, box;
    double appliedOffset = 0, cfo = 0;
    std::complex<double> nco{1, 0}, rot{1, 0}, sub{1, 0}, subRot{1, 0};
    int ncoCount = 0, subCount = 0;
    // the carrier
    double pPhase = 0, pFreq = 0, pAlpha = 0, pBeta = 0;
    float ampAcq = 0, ampTrk = 0;
    float sumRe = 0, sumIm = 0, sumPow = 0, carrierMetric = 0;
    int blockN = 0, weakBlocks = 0;
    std::vector<double> candidates;              // carrier frequencies still to try, best first
    std::vector<float> candAmp;
    size_t candAt = 0;
    int64_t sinceCand = 0;
    // symbols
    std::vector<cf32> y;
    double pos = 0, spsEst = 0, tAlpha = 0, tBeta = 0;
    cf32 yprev{0, 0};
    float agc = 1;
    double cPhase = 0, cFreq = 0, cAlpha = 0, cBeta = 0;
    float lockM = 0, meanAbs = 0.5f, meanIm2 = 0.1f;
    int64_t nSym = 0;
    bool acq = true, carrierLock = false, frameLock = false;
    std::vector<cf32> acqBuf;
    std::vector<float> acqSpec;
    int acqBlocks = 0;
    int64_t nIn = 0;
    std::unique_ptr<Fft> fft;
    // frames: soft bits, positive for a 1
    std::vector<float> softRing;                 // the last two frames' worth
    int64_t bits = 0, frameAt = 0, lastFrameBit = 0;
    uint32_t bitReg = 0;
    bool synced = false;
    int polarity = 1, misses = 0;
    std::vector<float> cur, prev;
    GgakFrame held;                              // a frame that failed its check, kept until the next sync word confirms there was a frame
    bool holding = false;
    uint8_t last[kGgakFrameBytes]{};
    bool haveLast = false;
    uint64_t ok = 0, bad = 0, dup = 0;
    std::string logPath;
    std::atomic<bool> logReq{false};
    std::string logPathReq;
    double nextReport = 0, levelAcc = 0;
    int64_t levelN = 0;
    std::deque<cf32> constel;
    std::deque<float> snrH, bxH, byH, bzH;
    std::deque<GgakFrame> frames;
    std::deque<std::string> logLines;
    uint64_t seq = 0;
    bool carrierReported = false, frameReported = false;

    double minInputRate() const { return std::max(20000.0, 2.1 * symbolRate); }
    double carrierHz() const { return cfo + pFreq / (2 * kPi) * fs2; }

    void addLog(const std::string& s, bool engine) {
        logLines.push_front(s);
        while (logLines.size() > kLogMax) logLines.pop_back();
        if (engine) {
            std::function<void(const std::string&)> cb;
            { std::lock_guard<std::mutex> lk(mu); cb = logCb; }
            if (cb) cb(s);
        }
    }

    void setup(double r) {
        rate = r;
        // 80 to 160 kHz after the decimation: room to find a carrier 30 kHz off (20 ppm at 1.7 GHz)
        D = std::max(1, (int)std::floor(r / 80000.0));
        fs2 = r / D;
        sps = fs2 / symbolRate;
        if (D > 1) {
            const int n = 8 * D + 1;
            std::vector<float> h((size_t)n);
            const double fc = 0.45 * fs2 / r;
            double sum = 0;
            for (int i = 0; i < n; i++) {
                const double m = i - (n - 1) / 2.0, w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
                h[(size_t)i] = (float)(w * (std::fabs(m) < 1e-9 ? 2 * fc : std::sin(2 * kPi * fc * m) / (kPi * m)));
                sum += h[(size_t)i];
            }
            for (auto& v : h) v = (float)(v / sum);
            lpf.set(h);
        }
        const int n = std::max(2, (int)std::lround(sps));
        box.set(std::vector<float>((size_t)n, 1.f / (float)n));      // a bit's integral; its nulls take out the subcarrier's image
        const double w = -2 * kPi * symbolRate / fs2;
        subRot = std::complex<double>(std::cos(w), std::sin(w));
        fft = std::make_unique<Fft>(kAcqFft);
        loopGains(0.004, 0.707, tAlpha, tBeta);
        loopGains(30.0 / fs2, 0.707, pAlpha, pBeta);
        softRing.assign(2 * (size_t)kGgakFrameBits, 0.f);
        resetState();
    }

    void setRot() {
        const double w = -2 * kPi * (appliedOffset + cfo) / rate;
        rot = std::complex<double>(std::cos(w), std::sin(w));
    }
    void resetSymbols() {
        box.clear(); sub = 1; subCount = 0;
        y.clear(); pos = 2 + sps; spsEst = sps; yprev = 0; agc = 1;
        cPhase = 0; cFreq = 0; lockM = 0; nSym = 0;
        loopGains(0.01, 0.707, cAlpha, cBeta);
        resetBits();
    }
    void resetBits() { bitReg = 0; synced = false; frameLock = false; misses = 0; holding = false; prev.clear(); }
    void resetAcq() {
        acq = true; carrierLock = false;
        acqBuf.clear(); acqSpec.assign(kAcqFft, 0.f); acqBlocks = 0;
        candidates.clear(); candAmp.clear(); candAt = 0;
    }
    void resetState() {
        cfo = 0; appliedOffset = offset.load(); setRot(); nco = 1;
        lpf.clear(); decPhase = 0;
        pPhase = pFreq = 0; carrierMetric = 0;
        meanAbs = 0.5f; meanIm2 = 0.1f;
        resetAcq();
        resetSymbols();
        bits = 0; lastFrameBit = 0;
        haveLast = false;
        carrierReported = frameReported = false;
    }

    // ---- the carrier line
    // The data's two sidebands lie evenly about the carrier. That tells it from a sideband line of repetitive data, which can be the
    // stronger, and from a radio's own spike.
    double symmetry(const std::vector<double>& ex, int at) const {
        const int reach = (int)(12000.0 / (fs2 / kAcqFft)), skip = (int)(300.0 / (fs2 / kAcqFft)) + 1;
        double ab = 0, aa = 0, bb = 0;
        for (int d = skip; d <= reach; d++) {
            const double a = ex[(size_t)((at + d + kAcqFft) % kAcqFft)], b = ex[(size_t)((at - d + kAcqFft) % kAcqFft)];
            ab += a * b; aa += a * a; bb += b * b;
        }
        return aa > 0 && bb > 0 ? ab / std::sqrt(aa * bb) : 0;
    }

    void findCarrier() {
        const double binHz = fs2 / kAcqFft;
        const int reach = std::min(kAcqFft / 2 - 70, (int)(std::min(36000.0, 0.42 * fs2) / binHz));
        std::vector<float> sorted(acqSpec);
        std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 4, sorted.end());
        const double quiet = sorted[sorted.size() / 4];
        std::vector<double> ex((size_t)kAcqFft);
        for (int i = 0; i < kAcqFft; i++) ex[(size_t)i] = std::max(0.0, (double)acqSpec[(size_t)i] - 1.2 * quiet);
        struct Line { double ratio; int at; };
        std::vector<Line> lines;
        auto p = [&](int i) { return (double)acqSpec[(size_t)((i + kAcqFft) % kAcqFft)]; };
        for (int k = -reach; k <= reach; k++) {
            const double v = p(k);
            if (v < p(k - 1) || v < p(k + 1)) continue;
            double around = 0;
            for (int d = 4; d < 68; d++) around += p(k - d) + p(k + d);
            around /= 128;
            if (v > 5 * around) lines.push_back({v / around, k});
        }
        std::sort(lines.begin(), lines.end(), [](const Line& a, const Line& b) { return a.ratio > b.ratio; });
        if (lines.size() > 8) lines.resize(8);
        std::vector<std::pair<double, Line>> ranked;
        for (const Line& l : lines) ranked.push_back({symmetry(ex, l.at), l});
        std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        candidates.clear(); candAmp.clear();
        for (const auto& r : ranked) {
            const int k = r.second.at;
            const double a = std::log(p(k - 1) + 1e-30), b = std::log(p(k) + 1e-30), c = std::log(p(k + 1) + 1e-30);
            const double den = a - 2 * b + c, d = std::fabs(den) > 1e-9 ? std::max(-0.5, std::min(0.5, 0.5 * (a - c) / den)) : 0.0;
            candidates.push_back((k + d) * binHz);
            candAmp.push_back((float)(std::sqrt(p(k) / kAcqBlocks) / kAcqFft));
        }
        candAt = 0;
    }

    void tryCandidate() {
        cfo = candidates[candAt];
        ampAcq = ampTrk = candAmp[candAt];
        setRot();
        pPhase = pFreq = 0;
        sumRe = sumIm = sumPow = 0; blockN = 0; weakBlocks = 0; carrierMetric = 0;
        sinceCand = 0;
        acq = false;
        resetSymbols();
    }

    void acquire(cf32 v) {
        acqBuf.push_back(v);
        if ((int)acqBuf.size() < kAcqFft) return;
        fft->forward(acqBuf.data());
        for (int i = 0; i < kAcqFft; i++) acqSpec[(size_t)i] += std::norm(acqBuf[(size_t)i]);
        acqBuf.clear();
        if (++acqBlocks < kAcqBlocks) return;
        // the spectrum was taken after the offset set by hand but before any of ours
        findCarrier();
        std::fill(acqSpec.begin(), acqSpec.end(), 0.f);
        acqBlocks = 0;
        if (!candidates.empty()) tryCandidate();
    }

    // one decimated sample after acquisition: the loop on the carrier, then the quadrature part down from the subcarrier
    void track(cf32 d) {
        const cf32 z = d * cf32((float)std::cos(pPhase), (float)-std::sin(pPhase));
        ampTrk += (float)(30.0 / fs2) * (z.real() - ampTrk);
        const float amp = std::max(ampTrk, 0.6f * ampAcq);
        const float e = std::max(-4.f, std::min(4.f, z.imag() / (amp + 1e-12f)));
        pPhase += pAlpha * e + pFreq;
        pFreq += pBeta * e;
        if (pPhase > kPi) pPhase -= 2 * kPi; else if (pPhase < -kPi) pPhase += 2 * kPi;

        sumRe += z.real(); sumIm += z.imag(); sumPow += std::norm(z);
        if (++blockN == kLockBlock) {
            const float m = sumPow > 0 ? (sumRe * sumRe - sumIm * sumIm) / sumPow : 0.f;
            carrierMetric += 0.3f * (m - carrierMetric);
            sumRe = sumIm = sumPow = 0; blockN = 0;
            const bool l = carrierMetric > 6.f;
            if (l && !carrierLock && !carrierReported) {
                carrierReported = true;
                char b[96]; snprintf(b, sizeof b, "GGAK: carrier locked, offset %.1f kHz", carrierHz() / 1000);
                addLog(b, true);
            }
            carrierLock = l;
            weakBlocks = carrierMetric < 2.f ? weakBlocks + 1 : 0;
        }

        const cf32 m = cf32((float)sub.real(), (float)sub.imag()) * z.imag();
        sub *= subRot;
        if (++subCount >= 1024) { sub /= std::abs(sub); subCount = 0; }
        box.push(m);
        y.push_back(box.out());
    }

    // give up on a carrier that gives no frames and take the next candidate, or look again
    void checkProgress() {
        if (acq) return;
        const bool silent = bits - lastFrameBit > (int64_t)(12 * kGgakFrameBits) && sinceCand > (int64_t)(5 * fs2);
        if (weakBlocks > (int)(3 * fs2 / kLockBlock) || silent) {
            if (++candAt < candidates.size()) tryCandidate();
            else { cfo = 0; setRot(); resetAcq(); resetSymbols(); }
            lastFrameBit = bits;
        }
    }

    // ---- frames
    static void toBytes(const std::vector<float>& soft, uint8_t* out) {
        std::memset(out, 0, kGgakFrameBytes);
        for (int i = 0; i < kGgakFrameBits; i++) if (soft[(size_t)i] > 0) out[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
    }

    void logToFile(const GgakFrame& f, bool combined) {
        if (logPath.empty()) return;
        FILE* o = dect2::saveFopen(logPath.c_str(), "ab");
        if (!o) return;
        std::fseek(o, 0, SEEK_END);
        if (std::ftell(o) == 0) std::fputs("unix_time,crc_ok,two_copies,snr_db,frame_hex\n", o);
        const float n2 = std::max(1e-9f, 2 * meanIm2);
        std::fprintf(o, "%lld,%d,%d,%.1f,", (long long)std::time(nullptr), f.crcOk ? 1 : 0, combined ? 1 : 0, 10 * std::log10(std::max(1e-6f, meanAbs * meanAbs / n2)));
        for (int i = 0; i < kGgakFrameBytes; i++) std::fprintf(o, "%02x", f.raw[i]);
        std::fputc('\n', o);
        std::fclose(o);
    }

    void publishFrame(const GgakFrame& f, bool combined) {
        if (f.crcOk) {
            if (haveLast && std::memcmp(last, f.raw, kGgakFrameBytes) == 0) { dup++; return; }   // FEC-ski: the identical second copy
            std::memcpy(last, f.raw, kGgakFrameBytes);
            haveLast = true;
            ok++;
        } else bad++;
        logToFile(f, combined);
        if (f.crcOk && f.magOk) {
            auto push = [](std::deque<float>& h, float v) { h.push_back(v); if (h.size() > kHist) h.pop_front(); };
            push(bxH, f.bx); push(byH, f.by); push(bzH, f.bz);
        }
        frames.push_front(f);
        while (frames.size() > kFramesMax) frames.pop_back();
        if (!frameReported) {
            frameReported = true;
            char b[96];
            snprintf(b, sizeof b, "GGAK: frames locked (marker %d)", frames.front().marker);
            addLog(b, true);
        }
        frameLock = true;
    }

    void frameDone() {
        cur.resize((size_t)kGgakFrameBits);
        const size_t ring = softRing.size();
        for (int i = 0; i < kGgakFrameBits; i++) cur[(size_t)i] = (float)polarity * softRing[(size_t)((frameAt + i) % (int64_t)ring)];
        GgakFrame f;
        toBytes(cur, f.raw);
        f.timeSec = nIn / std::max(1.0, rate);
        ggakParse(f);
        bool combined = false;
        if (!f.crcOk && prev.size() == cur.size()) {
            int same = 0;
            for (int i = 32; i < kGgakFrameBits; i++) same += (prev[(size_t)i] > 0) == (cur[(size_t)i] > 0);
            if (same > (kGgakFrameBits - 32) * 3 / 4) {   // the second copy of the same frame: add what the two say
                std::vector<float> sum(cur);
                for (size_t i = 0; i < sum.size(); i++) sum[i] += prev[i];
                GgakFrame g = f;
                toBytes(sum, g.raw);
                ggakParse(g);
                if (g.crcOk || !f.crcOk) { f = g; combined = true; }
            }
        }
        prev = cur;
        holding = false;
        if (f.crcOk) publishFrame(f, combined);
        else { held = f; holding = true; }
    }

    void bit(float soft) {   // positive: a 1, before the polarity is known
        const size_t ring = softRing.size();
        softRing[(size_t)(bits % (int64_t)ring)] = soft;
        bitReg = (bitReg << 1) | (uint32_t)(soft > 0);
        const int64_t at = bits++;
        const int e = __builtin_popcount(bitReg ^ kGgakAsm), ei = 32 - e;
        if (!synced) {
            if (at >= 31 && (e <= 2 || ei <= 2)) {
                synced = true; misses = 0; polarity = e <= 2 ? 1 : -1;
                frameAt = at - 31;
            }
            return;
        }
        if (at == frameAt + 31) {            // where the next frame's sync word ends
            if (std::min(e, ei) <= 6) {
                polarity = e < ei ? 1 : -1;
                misses = 0;
                lastFrameBit = bits;
                if (holding) { publishFrame(held, false); holding = false; }
            } else if (++misses > 3) {
                synced = false; frameLock = false; holding = false; prev.clear();
                return;
            } else holding = false;
        }
        if (at == frameAt + kGgakFrameBits - 1) {
            frameDone();
            if (!holding) lastFrameBit = bits;
            frameAt += kGgakFrameBits;
        }
    }

    void symbol(cf32 v) {
        const cf32 z = v * cf32((float)std::cos(-cPhase), (float)std::sin(-cPhase));
        const float re = z.real(), im = z.imag();
        const float e = (re >= 0 ? im : -im);
        cPhase += cAlpha * e + cFreq;
        cFreq += cBeta * e;
        if (cPhase > kPi) cPhase -= 2 * kPi; else if (cPhase < -kPi) cPhase += 2 * kPi;
        const float p = re * re + im * im + 1e-12f;
        lockM += 0.002f * ((re * re - im * im) / p - lockM);
        meanAbs += 0.002f * (std::fabs(re) - meanAbs);
        meanIm2 += 0.002f * (im * im - meanIm2);
        constel.push_back(z);
        if (constel.size() > 256) constel.pop_front();
        if (++nSym == 4000) loopGains(0.004, 0.707, cAlpha, cBeta);
        bit(-re);
    }

    void timing() {
        if ((int)y.size() < 8) return;
        while (pos + 3 < (double)y.size() - 1) {
            const cf32 a = cubic(y.data(), pos);
            const cf32 b = cubic(y.data(), pos - spsEst / 2);
            const float err = (yprev.real() - a.real()) * b.real() + (yprev.imag() - a.imag()) * b.imag();
            yprev = a;
            const float p = std::norm(a);
            if (nSym < 200 && p > 1e-20f) agc = 1.f / std::sqrt(p);   // start at the right size: the carrier's amplitude can be anything
            else agc += 0.005f * agc * (1.f - agc * agc * p);
            const float e = std::isfinite(err) ? std::max(-2.f, std::min(2.f, err * agc * agc)) : 0.f;
            spsEst += tBeta * e;
            spsEst = std::max(sps * 0.995, std::min(sps * 1.005, spsEst));
            // a burst after silence or a damaged sample gives a wild error: the step stays between half a symbol and two, so the loop
            // always moves forward (a negative step hung it) and never jumps past the buffer (fuzz_engine_modes)
            const double step = spsEst + tAlpha * e * sps;
            pos += std::max(0.5 * spsEst, std::min(2.0 * spsEst, step));
            symbol(a * agc);
        }
        if (!(pos >= 0 && pos < 1e12)) pos = (double)y.size();   // never a NaN or a wild index into the cast below (UB) or into y
        const double dropD = std::floor(pos - spsEst - 4);
        const int drop = dropD > 0 && dropD < 2e9 ? (int)dropD : 0;
        if (drop > 0 && drop <= (int)y.size()) { y.erase(y.begin(), y.begin() + drop); pos -= drop; }
    }

    void feed(const cf32* x, size_t n) {
        const double off = offset.load();
        if (off != appliedOffset) { appliedOffset = off; setRot(); }
        if (logReq.exchange(false)) { std::lock_guard<std::mutex> lk(mu); logPath = logPathReq; }
        for (size_t i = 0; i < n; i++) {
            nco *= rot;
            if (++ncoCount >= 1024) { nco /= std::abs(nco); ncoCount = 0; }
            const cf32 v = x[i] * cf32((float)nco.real(), (float)nco.imag());
            levelAcc += std::norm(x[i]); levelN++;
            cf32 d = v;
            if (D > 1) {
                lpf.push(v);
                if (++decPhase < D) continue;
                decPhase = 0;
                d = lpf.out();
            }
            if (acq) acquire(d);
            else {
                track(d);
                sinceCand++;
                if (y.size() >= 4096) timing();
            }
        }
        timing();
        checkProgress();
    }

    void report() {
        GgakTelemetry t;
        t.state = frameLock ? 2 : carrierLock ? 1 : 0;
        t.cfoHz = carrierHz();
        const float n2 = std::max(1e-9f, 2 * meanIm2);
        t.snrDb = (float)(10 * std::log10(std::max(1e-6f, meanAbs * meanAbs / n2)));
        t.levelDb = levelN ? (float)(10 * std::log10(std::max(1e-20, levelAcc / levelN))) : -200.f;
        levelAcc = 0; levelN = 0;
        t.dataValid = t.state >= 2;
        t.blocksOk = ok; t.blocksBad = bad;
        t.timeSec = nIn / std::max(1.0, rate);
        t.inputRate = rate;
        t.symbolRate = fs2 / std::max(1e-9, spsEst);
        t.carrierLock = carrierLock || frameLock;
        t.frameLock = frameLock;
        t.lockMetric = std::max(0.f, lockM);
        t.constellation.assign(constel.begin(), constel.end());
        auto push = [](std::deque<float>& h, float v) { h.push_back(v); if (h.size() > kHist) h.pop_front(); };
        push(snrH, t.snrDb);
        t.snrHist.assign(snrH.begin(), snrH.end());
        t.bxHist.assign(bxH.begin(), bxH.end());
        t.byHist.assign(byH.begin(), byH.end());
        t.bzHist.assign(bzH.begin(), bzH.end());
        t.frames.assign(frames.begin(), frames.end());
        t.log.assign(logLines.begin(), logLines.end());
        if (!frames.empty()) {
            t.lastMarker = frames.front().marker;
            t.lastSub = frames.front().sub;
            t.lastTimestamp = frames.front().timestamp;
            t.bx = frames.front().bx; t.by = frames.front().by; t.bz = frames.front().bz;
            t.magOk = frames.front().magOk;
            t.bmag = std::sqrt(t.bx * t.bx + t.by * t.by + t.bz * t.bz);
        }
        std::lock_guard<std::mutex> lk(mu);
        t.seq = ++seq;
        pub = std::move(t);
    }
};

GgakReceiver::GgakReceiver() : p_(std::make_unique<Impl>()) {}
GgakReceiver::~GgakReceiver() = default;

void GgakReceiver::configure(double r) {
    { std::lock_guard<std::mutex> lk(p_->mu); p_->rateSet = r; }
    if (r <= 0) return;
    p_->setup(r);
    p_->nIn = 0; p_->nextReport = 0.25 * r;
}
void GgakReceiver::setSignalOffset(double hz) { p_->offset = hz; }
bool GgakReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rateSet >= p_->minInputRate() - 1; }
void GgakReceiver::reset() { p_->resetReq = true; }
void GgakReceiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->pub.frames.clear(); p_->pub.log.clear(); p_->frames.clear(); p_->logLines.clear();
    p_->ok = p_->bad = p_->dup = 0; p_->haveLast = false; p_->pub.seq++;
    p_->clearReq = true;
}
void GgakReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false) && m.rate > 0) m.resetState();
    if (m.clearReq.exchange(false)) { m.frames.clear(); m.logLines.clear(); m.ok = m.bad = m.dup = 0; m.haveLast = false; }
    if (m.rate <= 0 || n == 0) return;
    size_t i = 0;
    while (i < n) {
        const size_t left = (size_t)std::max<int64_t>(1, (int64_t)m.nextReport - m.nIn);
        const size_t k = std::min(n - i, left);
        if (m.rate >= m.minInputRate() - 1) m.feed(x + i, k);
        m.nIn += (int64_t)k;
        i += k;
        if ((double)m.nIn >= m.nextReport) { m.nextReport += 0.25 * m.rate; m.report(); }
    }
}
bool GgakReceiver::telemetry(GgakTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}
void GgakReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->logCb = std::move(cb); }
void GgakReceiver::setLogFile(const std::string& path) { std::lock_guard<std::mutex> lk(p_->mu); p_->logPathReq = path; p_->logReq = true; }

namespace {
struct GgakRec { uint8_t raw[kGgakFrameBytes]{}; int marker = 0, sub = 0; uint64_t timestamp = 0; bool crcOk = false; };
}
std::string GgakReceiver::saveResults() const {
    std::vector<GgakRec> v;
    { std::lock_guard<std::mutex> lk(p_->mu); for (const auto& f : p_->frames) { GgakRec r; std::memcpy(r.raw, f.raw, kGgakFrameBytes); r.marker = f.marker; r.sub = f.sub; r.timestamp = f.timestamp; r.crcOk = f.crcOk; v.push_back(r); if (v.size() > 40) break; } }
    return results::pack(v);
}
bool GgakReceiver::loadResults(const std::string& blob) {
    std::vector<GgakRec> v;
    if (!results::unpack(blob, v)) return false;
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->frames.clear();
    for (const auto& r : v) {
        GgakFrame f;
        std::memcpy(f.raw, r.raw, kGgakFrameBytes);
        ggakParse(f);
        f.crcOk = r.crcOk;
        p_->frames.push_back(f);
    }
    p_->pub.seq++;
    return true;
}

struct GgakGenerator::Impl {
    // PCM/PM: the bits are split-phase (Manchester) coded, one cycle of a 5 kHz square wave each, and shift the phase of a carrier by
    // +-modIndex. What is left of the carrier is cos(modIndex) of the signal.
    GgakGenConfig c;
    double spsEff = 0, t = 0, phase = 0;
    int64_t symNow = -1;
    float level = 1;
    int bitI = 0, copy = 0, marker = 0;
    uint8_t frame[kGgakFrameBytes]{};
    genutil::NoiseSource noise;
    uint64_t ts = 1, n = 0;
    int16_t bx = 12000, by = -3400, bz = 4100;

    explicit Impl(const GgakGenConfig& cfg) : c(cfg), noise(cfg.seed) {
        spsEff = c.rate / c.symbolRate / (1.0 + c.sroPpm * 1e-6);
        nextFrame();
    }
    void nextFrame() {
        ggakBuildTestFrame(frame, marker, marker == 7 ? 7 : 0, ts, bx, by, bz);
        marker = (marker + 1) & 7;
        ts++;
        bitI = 0;
    }
    int nextBit() {
        const int byte = bitI / 8, bit = 7 - (bitI % 8);
        const int b = (frame[byte] >> bit) & 1;
        bitI++;
        if (bitI >= kGgakFrameBits) {
            bitI = 0;
            copy++;
            if (copy >= 2) { copy = 0; nextFrame(); }   // FEC-ski: send twice
        }
        return b;
    }
    void generate(cf32* out, size_t count) {
        const float amp = (float)c.amplitude;
        const double nVar = c.snrDb >= 99 ? 0 : amp * amp * std::pow(10.0, -c.snrDb / 10.0);
        for (size_t i = 0; i < count; i++, n++) {
            const double u = t / spsEff;
            const int64_t k = (int64_t)u;
            if (k != symNow) { symNow = k; level = nextBit() ? -1.f : 1.f; }
            const float chip = u - (double)k < 0.5 ? level : -level;
            const double f = c.cfoHz + c.driftHzPerS * (double)n / c.rate;
            phase += 2 * kPi * f / c.rate;
            if (phase > 2 * kPi) phase -= 2 * kPi; else if (phase < -2 * kPi) phase += 2 * kPi;
            const double ph = phase + c.modIndex * chip;
            cf32 v(amp * (float)std::cos(ph), amp * (float)std::sin(ph));
            if (nVar > 0) v += noise.next((float)std::sqrt(nVar));
            out[i] = v;
            t += 1;
        }
    }
};

GgakGenerator::GgakGenerator(const GgakGenConfig& c) : p_(std::make_unique<Impl>(c)) {}
GgakGenerator::~GgakGenerator() = default;
void GgakGenerator::generate(cf32* out, size_t n) { p_->generate(out, n); }

} // namespace dect2
