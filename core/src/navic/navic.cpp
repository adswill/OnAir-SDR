// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NavIC L5 SPS receiver (see navic.h).
#include "dect2/navic/navic.h"
#include "dect2/common/bits.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/gnss/gnss_corr.h"
#include "dect2/gnss/gnss_msg.h"
#include "dect2/gnss/gnss_track.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <mutex>
#include <random>

namespace dect2 {

namespace {
// Table 7: the initial state of the G2 register for each PRN (L5, S), written as in the ICD: bit 1 first. The first ten chips of each are the ICD's check column.
const char* const kG2L5[14] = {"1110100111", "0000100110", "1000110100", "0101110010", "1110110000", "0001101011", "0000010100", "0100110000", "0010011000", "1101100100", "0001001100", "1101111100", "1011010010", "0111101010"};
const char* const kG2S[14] = {"0011101111", "0101111101", "1000110001", "0010101011", "1010010001", "0100101100", "0010001110", "0100100110", "1100001110", "1010111110", "1110010001", "1101101001", "0101000101", "0100001101"};

void gold(const char* g2init, uint8_t* out) {
    int g1[11], g2[11];
    for (int i = 1; i <= 10; i++) { g1[i] = 1; g2[i] = g2init[10 - i] == '1'; }   // the table's bit 1 is the output stage: the check column of Table 7 shows it
    for (int c = 0; c < 1023; c++) {
        out[c] = (uint8_t)(g1[10] ^ g2[10]);
        const int f1 = g1[3] ^ g1[10];
        const int f2 = g2[2] ^ g2[3] ^ g2[6] ^ g2[8] ^ g2[9] ^ g2[10];
        for (int i = 10; i > 1; i--) { g1[i] = g1[i - 1]; g2[i] = g2[i - 1]; }
        g1[1] = f1; g2[1] = f2;
    }
}

constexpr uint8_t kSync[16] = {1, 1, 1, 0, 1, 0, 1, 1, 1, 0, 0, 1, 0, 0, 0, 0};   // EB90

// Rate 1/2, K = 7, G1 = 171, G2 = 133 (octal), the 292 bits end in six tail zeros
constexpr uint8_t kPar171 = 0171, kPar133 = 0133;

void viterbi(const float* soft, int nBits, uint8_t* out) {
    const int S = 64;
    std::vector<float> cost(S, 1e9f), next(S);
    std::vector<uint8_t> tb((size_t)nBits * S);
    cost[0] = 0;
    for (int n = 0; n < nBits; n++) {
        std::fill(next.begin(), next.end(), 1e30f);
        for (int s = 0; s < S; s++) {
            if (cost[(size_t)s] > 1e29f) continue;
            for (int b = 0; b < 2; b++) {
                const unsigned reg = (unsigned)((b << 6) | s);
                const int c1 = bits::parity32(reg & kPar171), c2 = bits::parity32(reg & kPar133);
                const float d = (c1 ? soft[2 * n] : -soft[2 * n]) + (c2 ? soft[2 * n + 1] : -soft[2 * n + 1]);
                const int ns = (reg >> 1) & 63;
                const float v = cost[(size_t)s] + d;
                if (v < next[(size_t)ns]) { next[(size_t)ns] = v; tb[(size_t)(n * S + ns)] = (uint8_t)((s << 1) | b); }
            }
        }
        cost.swap(next);
    }
    int s = 0;
    for (int n = nBits - 1; n >= 0; n--) {
        const int e = tb[(size_t)(n * S + s)];
        out[n] = (uint8_t)(e & 1);
        s = e >> 1;
    }
}
} // namespace

bool navicChips(int prn, uint8_t* chips, bool s) {
    if (prn < 1 || prn > kNavicMaxPrn) return false;
    gold((s ? kG2S : kG2L5)[prn - 1], chips);
    return true;
}

unsigned navicFirst10Octal(int prn, bool s) {
    uint8_t c[1023];
    if (!navicChips(prn, c, s)) return 0;
    unsigned v = 0;
    for (int i = 0; i < 10; i++) v = (v << 1) | c[i];
    return v;
}

void navicSetCrcTail(uint8_t* b) {
    const uint32_t c = crc24q(b, 262);
    for (int i = 0; i < 24; i++) b[262 + i] = (uint8_t)((c >> (23 - i)) & 1);
    for (int i = 286; i < 292; i++) b[i] = 0;
}

bool navicCrcOk(const uint8_t* b) {
    const uint32_t c = crc24q(b, 262);
    uint32_t got = 0;
    for (int i = 0; i < 24; i++) got = (got << 1) | b[262 + i];
    return c == got;
}

void navicEncodeSubframe(const uint8_t* bits, uint8_t* sym) {
    std::memcpy(sym, kSync, 16);
    uint8_t coded[kNavicCoded];
    unsigned st = 0;
    for (int i = 0; i < kNavicBits; i++) {
        const unsigned reg = ((unsigned)bits[i] << 6) | st;
        coded[2 * i] = (uint8_t)bits::parity32(reg & kPar171);
        coded[2 * i + 1] = (uint8_t)bits::parity32(reg & kPar133);
        st = (reg >> 1) & 63;
    }
    // Table 9: written in columns (73 x 8), read in rows
    for (int r = 0; r < 8; r++) for (int c = 0; c < 73; c++) sym[16 + r * 73 + c] = coded[c * 8 + r];
}

bool navicDecodeSymbols(const float* soft, uint8_t* bits) {
    float de[kNavicCoded];
    for (int r = 0; r < 8; r++) for (int c = 0; c < 73; c++) de[c * 8 + r] = soft[r * 73 + c];
    viterbi(de, kNavicBits, bits);
    return navicCrcOk(bits);
}

static uint32_t field(const uint8_t* b, int first1, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) v = (v << 1) | b[first1 - 1 + i]; return v; }

void navicParse(const uint8_t* b, NavicFields& f) {
    f.towc = field(b, 9, 17);
    f.alert = b[25]; f.autonav = b[26];
    f.subframeId = (int)field(b, 28, 2) + 1;   // Table 10
    if (f.subframeId == 1) f.wn = (int)field(b, 31, 10);
    if (f.subframeId >= 3) { f.msgId = (int)field(b, 31, 6); f.prnId = (int)field(b, 257, 6); }
}

namespace {
struct Channel {
    int prn = 0;
    const float* half = nullptr;      // its code in steps of half a chip (Impl::half)
    double codePhase = 0, codeRate = 1.023e6, phase = 0, doppler = 0;
    double pllI = 0, dllI = 0;
    double ie = 0, ip = 0, il = 0, qe = 0, qp = 0, ql = 0;
    double prevI = 0, prevQ = 0;
    bool havePrev = false, prevSign = false;
    int ms = 0;
    // bit sync
    std::array<int, 20> hist{};
    int histN = 0, bitEdge = -1, msInBit = 0;
    double symI = 0;
    std::vector<float> soft;          // since the last check
    uint64_t symbols = 0, sinceSync = 0;
    bool haveSync = false;
    uint32_t frames = 0, bad = 0;
    NavicSat rep;
    float cn0 = 0;
    double nsSum = 0, nbSum = 0; int cn0N = 0;
    double lostAcc = 0; int lostN = 0;
    bool lost = false;
};
} // namespace

struct NavicReceiver::Impl {
    std::mutex mu;
    double rate = 0;
    std::atomic<bool> resetReq{false};
    uint64_t nIn = 0, nextPub = 0, seq = 0, okN = 0, badN = 0;
    NavicTelemetry pub;
    double resampT = 0;
    cf32 prev{0, 0};
    std::function<void(const std::string&)> logCb;

    static constexpr int N = 4096, kLog2N = 12;     // samples of one code period
    static constexpr int kBlocks = 10;              // code periods of one search
    static constexpr int kOffsets = 4;              // Doppler steps of 250 Hz in one bin of the transform (1 kHz)
    static constexpr int kDopplers = 81;            // -10 .. +10 kHz
    // The search does three steps (a satellite at one Doppler) every 4 ms whatever the block size, a round of all satellites in 1.5 s; after five
    // rounds two steps, a round in 2.3 s.
    static constexpr int kStepEvery = 16384, kSteps = 3, kStepsLater = 2, kFirstRounds = 5;
    // Two code periods are added in phase, five such pairs in power. The noise passes this limit about as often as it passes 4.0 with ten single periods.
    static constexpr float kFound = 5.8f;
    struct Spectrum { std::vector<float> re, im; };
    float half[kNavicMaxPrn][2 * 1023 + 4];         // [h + 1]: the code (+-1) in half chip h, h = -1 .. 2047
    std::vector<Spectrum> codeFft;                  // by PRN
    std::vector<Spectrum> spec;                     // of the search samples: by Doppler offset, then pair of code periods
    std::vector<cf32> turn;                         // exp(-j 2 pi 250 d n / fs) by offset d, n = 0 .. N - 1
    GnssCorrelator corr;
    std::vector<cf32> acqBuf, recent, chunk;
    std::vector<float> rep;                         // the late, prompt and early replicas of one stretch
    size_t recentPos = 0, chunkFill = 0;
    uint64_t sampleCount = 0;
    size_t acqFill = 0;
    bool acqReady = false, haveSpec = false;
    int acqPrn = 1, acqDop = 0, rounds = 0;
    std::vector<float> acqSum;
    float bestPk = 0, bestFloor = 1; double bestDop = 0;
    std::vector<Channel> chans;

    Impl() {
        corr.init(kLog2N);
        codeFft.resize(kNavicMaxPrn);
        for (int p = 0; p < kNavicMaxPrn; p++) {
            uint8_t chips[1023];
            navicChips(p + 1, chips);
            for (int h = -1; h <= 2 * 1023 + 2 - 1; h++) half[p][h + 1] = chips[((h + 2046) / 2) % 1023] ? -1.f : 1.f;
            Spectrum& c = codeFft[(size_t)p];
            c.re.resize((size_t)N); c.im.assign((size_t)N, 0.f);
            for (int i = 0; i < N; i++) c.re[(size_t)i] = chips[(int)((double)i * 1023.0 / N)] ? -1.f : 1.f;
            fftSplit(c.re.data(), c.im.data(), kLog2N, false);
        }
        turn.resize((size_t)(kOffsets * N));
        for (int d = 0; d < kOffsets; d++) for (int i = 0; i < N; i++) {
            const double a = -2 * M_PI * 250.0 * d * i / kNavicFs;
            turn[(size_t)(d * N + i)] = cf32((float)std::cos(a), (float)std::sin(a));
        }
        spec.resize((size_t)(kOffsets * kBlocks / 2));
        for (auto& v : spec) { v.re.resize((size_t)N); v.im.resize((size_t)N); }
        chunk.resize((size_t)N); rep.resize(3 * (size_t)N);
        init();
    }

    void init() {
        recent.assign((size_t)(N * kBlocks), cf32(0, 0)); recentPos = 0; sampleCount = 0; chunkFill = 0;
        acqBuf.assign((size_t)(N * kBlocks), cf32(0, 0)); acqFill = 0; acqReady = false; haveSpec = false; acqPrn = 1; acqDop = 0; rounds = 0;
        acqSum.assign((size_t)N, 0.f); bestPk = 0; bestFloor = 1; bestDop = 0;
        chans.clear(); nIn = 0; nextPub = 0; okN = 0; badN = 0; resampT = 0; prev = cf32(0, 0);
        pub = NavicTelemetry{};
    }

    static double dopOfBin(int k) { return -10000 + k * 250.0; }

    // The peak and the mean of the correlation power
    static float peakOf(const std::vector<float>& p, float* mean, int* at) {
        float pk; double sum;
        gnssPeakAndSum(p.data(), N, pk, *at, sum);
        *mean = (float)(sum / N);
        return pk;
    }

    // The spectra of the search samples, once for all satellites: four offsets of the Doppler, the whole kilohertz are a shift of the spectrum
    void makeSpectra() {
        alignas(64) float re[N], im[N];
        for (int d = 0; d < kOffsets; d++) for (int m = 0; m < kBlocks; m++) {
            const cf32* w = &turn[(size_t)(d * N)];
            const cf32* x = &acqBuf[(size_t)(m * N)];
            for (int i = 0; i < N; i++) {
                const float a = x[i].real(), b = x[i].imag(), c = w[i].real(), s = w[i].imag();
                re[i] = a * c - b * s; im[i] = a * s + b * c;
            }
            fftSplit(re, im, kLog2N, false);
            Spectrum& o = spec[(size_t)(d * kBlocks / 2 + m / 2)];
            if (m % 2 == 0) { std::copy(re, re + N, o.re.begin()); std::copy(im, im + N, o.im.begin()); continue; }
            // the second period of the pair is d quarter turns on
            const float qc = d == 0 ? 1.f : d == 2 ? -1.f : 0.f, qs = d == 1 ? -1.f : d == 3 ? 1.f : 0.f;
            for (int i = 0; i < N; i++) { o.re[(size_t)i] += re[i] * qc - im[i] * qs; o.im[(size_t)i] += re[i] * qs + im[i] * qc; }
        }
        haveSpec = true;
    }

    // One step of the search: one PRN at one Doppler.
    void acqStep() {
        if (!acqReady || chans.size() >= 8) return;     // confirm() takes no more than eight
        const int prn = acqPrn;
        const bool tracked = std::any_of(chans.begin(), chans.end(), [&](const Channel& c) { return c.prn == prn; });
        if (!tracked) {
            if (!haveSpec) makeSpectra();
            std::fill(acqSum.begin(), acqSum.end(), 0.f);
            const Spectrum& code = codeFft[(size_t)prn - 1];
            for (int m = 0; m < kBlocks / 2; m++) {
                const Spectrum& x = spec[(size_t)(acqDop % kOffsets * kBlocks / 2 + m)];
                corr.addPower(x.re.data(), x.im.data(), code.re.data(), code.im.data(), acqDop / kOffsets - 10, acqSum.data());
            }
            float mean; int at;
            const float pk = peakOf(acqSum, &mean, &at);
            if (pk > bestPk) { bestPk = pk; bestFloor = mean; bestDop = dopOfBin(acqDop); }
        }
        if (++acqDop >= kDopplers) {
            acqDop = 0;
            if (bestPk > kFound * bestFloor) confirm(prn, bestDop);
            bestPk = 0; bestFloor = 1;
            acqPrn = acqPrn % kNavicMaxPrn + 1;
            if (acqPrn == 1) { if (rounds < kFirstRounds) rounds++; acqFill = 0; acqReady = false; haveSpec = false; }
        }
    }

    // Search again around the found Doppler in the newest samples (the search buffer is old by now) and start a channel there
    void confirm(int prn, double dop0) {
        const Spectrum& code = codeFft[(size_t)prn - 1];
        std::vector<float> sum((size_t)N);
        alignas(64) float re[N], im[N];
        float best = 0, mean = 1; int pos = 0; double bd = dop0;
        for (double dop = dop0 - 250; dop <= dop0 + 250; dop += 50) {
            std::fill(sum.begin(), sum.end(), 0.f);
            std::vector<cf32> w((size_t)N);
            for (int i = 0; i < N; i++) { const double a = -2 * M_PI * dop * i / kNavicFs; w[(size_t)i] = cf32((float)std::cos(a), (float)std::sin(a)); }
            for (int m = 0; m < kBlocks; m++) {
                for (int i = 0; i < N; i++) {
                    const cf32 v = recent[(recentPos + (size_t)(m * N + i)) % recent.size()] * w[(size_t)i];
                    re[i] = v.real(); im[i] = v.imag();
                }
                fftSplit(re, im, kLog2N, false);
                corr.addPower(re, im, code.re.data(), code.im.data(), 0, sum.data());
            }
            float mn; int p;
            const float pk = peakOf(sum, &mn, &p);
            if (pk > best) { best = pk; mean = mn; pos = p; bd = dop; }
        }
        if (best < 3.5f * mean) return;
        Channel c;
        c.prn = prn; c.half = half[prn - 1]; c.doppler = bd; c.pllI = bd;
        c.codeRate = 1.023e6 * (1 + bd / kNavicL5Hz);
        // the code epoch is pos samples into the newest samples; carry it to the current position
        const double elapsed = (double)(N * kBlocks - pos);
        c.codePhase = std::fmod(elapsed * c.codeRate / kNavicFs, 1023.0);
        chans.push_back(c);
    }

    void trackEpoch(Channel& c) {
        const double I = c.ip, Q = c.qp;
        const double e = std::hypot(c.ie, c.qe), l = std::hypot(c.il, c.ql);
        // DLL
        if (e + l > 0) {
            const double err = (e - l) / (e + l);
            c.dllI += err * 0.04;
            c.codeRate = 1.023e6 * (1 + c.doppler / kNavicL5Hz) + c.dllI * 30 + err * 80;
        }
        // PLL (Costas) with FLL aid for the first half second
        const double dt = 1e-3;
        const double err = I >= 0 ? std::atan2(Q, std::max(I, 1e-12)) : std::atan2(-Q, std::max(-I, 1e-12));
        double fErr = 0;
        if (c.havePrev && c.ms < 500) {
            const double dot = I * c.prevI + Q * c.prevQ, cross = c.prevI * Q - c.prevQ * I;
            fErr = std::atan2(cross, std::fabs(dot) > 1e-12 ? std::fabs(dot) : 1e-12) * (dot >= 0 ? 1 : -1);
            fErr /= 2 * M_PI * dt;
            c.pllI += 0.08 * fErr;
        }
        const double bw = c.ms < 500 ? 40 : 22, w0 = bw * 1.89;
        c.pllI += w0 * w0 * dt * err / (2 * M_PI);
        c.doppler = c.pllI + 1.414 * w0 * err / (2 * M_PI);
        c.prevI = I; c.prevQ = Q; c.havePrev = true;
        c.ms++;
        // C/N0 over 20 ms blocks
        c.nbSum += I; c.nsSum += I * I + Q * Q; c.cn0N++;
        c.lostAcc += std::hypot(I, Q); c.lostN++;
        if (c.cn0N == 20) {
            const double np = (c.nbSum * c.nbSum) / std::max(c.nsSum, 1e-20);
            const double cn = 1000.0 * (np - 1) / std::max(20.0 - np, 1e-6);
            if (cn > 0) c.cn0 = c.cn0 == 0 ? (float)(10 * std::log10(cn)) : 0.9f * c.cn0 + 0.1f * (float)(10 * std::log10(cn));
            c.nbSum = 0; c.nsSum = 0; c.cn0N = 0;
            if (c.ms > 2000 && c.cn0 < 22) c.lost = true;
        }
        // bit sync: sign changes per 1 ms position modulo 20
        const bool tr = c.prevSign != (I >= 0);
        c.prevSign = I >= 0;
        if (c.ms > 500 && c.bitEdge < 0) {
            if (tr) c.hist[(size_t)(c.ms % 20)]++;
            if (++c.histN >= 1200) {
                int best = 0, sum = 0;
                for (int i = 0; i < 20; i++) { sum += c.hist[(size_t)i]; if (c.hist[(size_t)i] > c.hist[(size_t)best]) best = i; }
                if (sum > 10 && c.hist[(size_t)best] * 2 > sum) { c.bitEdge = best; c.msInBit = 0; c.symI = 0; }
                else { c.hist.fill(0); c.histN = 0; }
            }
        } else if (c.bitEdge >= 0) {
            if (c.ms % 20 == c.bitEdge && c.msInBit > 0) { pushSymbol(c); c.symI = 0; c.msInBit = 0; }
            c.symI += I; c.msInBit++;
        }
        c.ie = c.ip = c.il = c.qe = c.qp = c.ql = 0;
    }

    void pushSymbol(Channel& c) {
        const float s = (float)(c.symI);
        c.soft.push_back(s);   // logic 0 is +1 on the carrier; a Costas loop may be inverted, the sync word tells
        c.symbols++;
        // Keep the last 16+584 symbols; look for the sync word
        if (c.soft.size() >= (size_t)kNavicSymbolsPerSubframe) {
            size_t n = c.soft.size();
            const float* w = &c.soft[n - kNavicSymbolsPerSubframe];
            int m1 = 0, m2 = 0;
            for (int i = 0; i < 16; i++) { const bool b = w[i] < 0; if (b == (kSync[i] != 0)) m1++; if (b != (kSync[i] != 0)) m2++; }
            if (m1 >= 15 || m2 >= 15) {
                float sc[kNavicCoded];
                const float sign = m2 > m1 ? -1.f : 1.f;   // positive favours 0 after this
                float rms = 0;
                for (int i = 0; i < kNavicCoded; i++) { sc[i] = sign * w[16 + i]; rms += sc[i] * sc[i]; }
                rms = std::sqrt(rms / kNavicCoded) + 1e-9f;
                for (int i = 0; i < kNavicCoded; i++) sc[i] /= rms;
                uint8_t bits[kNavicBits];
                if (navicDecodeSymbols(sc, bits)) {
                    NavicFields f; navicParse(bits, f);
                    std::lock_guard<std::mutex> lk(mu);
                    c.frames++; okN++;
                    c.rep.towc = f.towc; c.rep.lastSubframe = f.subframeId; c.rep.alert = f.alert;
                    if (f.wn >= 0) c.rep.wn = f.wn;
                    c.soft.clear();
                } else { c.bad++; badN++; }
            }
            if (c.soft.size() > (size_t)kNavicSymbolsPerSubframe) c.soft.erase(c.soft.begin());
        }
    }

    // n samples (up to N) through one channel: the correlators run to the end of a code period or of the samples
    void track(Channel& c, const cf32* x, int n) {
        for (int at = 0; at < n && !c.lost;) {
            const double rc = c.codeRate / kNavicFs, turnStep = c.doppler / kNavicFs;
            const int left = std::max(1, (int)std::ceil((1023 - c.codePhase) / rc));
            const int m = std::min(left, n - at);
            // early and late are half a chip either side: neighbours of the prompt in the table of half chips
            float *l = rep.data(), *p = l + N, *e = p + N;
            const float* t = c.half;
            const uint64_t step = (uint64_t)(2 * rc * 4294967296.0);
            uint64_t h = (uint64_t)(2 * c.codePhase * 4294967296.0);
            for (int i = 0; i < m; i++, h += step) { const float* v = t + (h >> 32); l[i] = v[0]; p[i] = v[1]; e[i] = v[2]; }
            float o[6];
            gnssCorrelateEpl(x + at, m, c.phase + turnStep, turnStep, p, e, l, o);
            c.ie += o[0]; c.qe += o[1]; c.ip += o[2]; c.qp += o[3]; c.il += o[4]; c.ql += o[5];
            c.phase += m * turnStep;
            c.phase -= std::floor(c.phase);
            c.codePhase += m * rc;
            at += m;
            if (m == left) { c.codePhase = std::max(0.0, c.codePhase - 1023); trackEpoch(c); }
        }
    }

    // The samples collected so far (at most N, never across a turn of the search)
    void flush() {
        const size_t n = chunkFill;
        if (n == 0) return;
        chunkFill = 0;
        const size_t a = std::min(n, recent.size() - recentPos);
        std::copy_n(chunk.begin(), a, recent.begin() + (long)recentPos);
        std::copy_n(chunk.begin() + (long)a, n - a, recent.begin());
        recentPos = (recentPos + n) % recent.size();
        if (!acqReady) {
            const size_t k = std::min(n, acqBuf.size() - acqFill);
            std::copy_n(chunk.begin(), k, acqBuf.begin() + (long)acqFill);
            acqFill += k;
            acqReady = acqFill == acqBuf.size();
        }
        for (auto& c : chans) track(c, chunk.data(), (int)n);
        chans.erase(std::remove_if(chans.begin(), chans.end(), [](const Channel& c) { return c.lost; }), chans.end());
        sampleCount += n;
        if (sampleCount % kStepEvery == 0) for (int k = rounds < kFirstRounds ? kSteps : kStepsLater; k > 0; k--) acqStep();
    }
    size_t room() const { return (size_t)N - (size_t)(sampleCount % N) - chunkFill; }
    void sample(const cf32& x) { chunk[chunkFill++] = x; if (room() == 0) flush(); }

    // Samples at the receiver's own rate pass through as they are
    void copyIn(const cf32* x, size_t n) {
        while (n > 0) {
            const size_t k = std::min(n, room());
            cf32* o = chunk.data() + chunkFill;
            std::memcpy(static_cast<void*>(o), x, k * sizeof(cf32));
            uint32_t bad = 0;
            const float* f = reinterpret_cast<const float*>(o);
            for (size_t i = 0; i < 2 * k; i++) { uint32_t b; std::memcpy(&b, f + i, 4); bad |= (uint32_t)((b & 0x7f800000u) == 0x7f800000u); }
            if (bad) for (size_t i = 0; i < k; i++) if (!std::isfinite(o[i].real()) || !std::isfinite(o[i].imag())) o[i] = cf32(0, 0);
            chunkFill += k; x += k; n -= k;
            if (room() == 0) flush();
        }
    }

    void publish() {
        pub.seq = ++seq;
        pub.timeSec = (double)nIn / rate; pub.inputRate = rate; pub.searchPrn = acqPrn;
        pub.sats.clear();
        float best = 0; double dop = 0;
        for (const auto& c : chans) {
            NavicSat s = c.rep;
            s.prn = c.prn; s.cn0 = c.cn0; s.dopplerHz = c.doppler; s.frames = c.frames; s.bad = c.bad;
            s.state = c.frames ? 3 : c.bitEdge >= 0 ? 2 : 1;
            if (s.cn0 > best) { best = s.cn0; dop = s.dopplerHz; }
            pub.sats.push_back(s);
        }
        pub.state = okN ? 2 : chans.empty() ? 0 : 1;
        pub.dataValid = okN > 0; pub.blocksOk = okN; pub.blocksBad = badN; pub.snrDb = best; pub.cfoHz = dop;
    }
};

NavicReceiver::NavicReceiver() : p_(std::make_unique<Impl>()) {}
NavicReceiver::~NavicReceiver() = default;
void NavicReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->rate = r; p_->init(); }
bool NavicReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rate > 0; }
void NavicReceiver::reset() { p_->resetReq = true; }
void NavicReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->logCb = std::move(cb); }

void NavicReceiver::feed(const cf32* x, size_t n) {
    Impl& m = *p_;
    if (m.resetReq.exchange(false)) { std::lock_guard<std::mutex> lk(m.mu); m.init(); }
    if (m.rate <= 0 || n == 0) return;
    const double step = m.rate / kNavicFs;
    size_t i = 0;
    for (; i < n; i++) {
        if (step == 1.0 && m.resampT == 1.0) break;     // no sample falls between two others
        const cf32 cur = std::isfinite(x[i].real()) && std::isfinite(x[i].imag()) ? x[i] : cf32(0, 0);
        while (m.resampT <= 1.0) {
            const float a = (float)m.resampT;
            m.sample(m.prev * (1 - a) + cur * a);
            m.resampT += step;
        }
        m.resampT -= 1.0;
        m.prev = cur;
    }
    if (i < n) {
        m.copyIn(x + i, n - i);
        m.prev = std::isfinite(x[n - 1].real()) && std::isfinite(x[n - 1].imag()) ? x[n - 1] : cf32(0, 0);
    }
    m.flush();
    m.nIn += n;
    if (m.nIn >= m.nextPub) {
        std::lock_guard<std::mutex> lk(m.mu);
        m.nextPub = m.nIn + (uint64_t)(0.25 * m.rate);
        m.publish();
    }
}

bool NavicReceiver::telemetry(NavicTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq == 0 || p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    return true;
}

ModeTuning navicTuning() {
    ModeTuning t;
    t.stdMode = 563; t.id = "navic"; t.name = "NavIC";
    t.minMhz = 1100; t.maxMhz = 2600; t.defMhz = 1176.45;
    t.sampleRate = kNavicFs; t.minSampleRate = 2.2e6; t.bandwidthMhz = 3.5;
    return t;
}

// ---- Test signal
struct NavicGenerator::Impl {
    struct Sat { int prn; uint8_t chips[1023]; double code, codeRate, ph, dop; uint8_t sym[kNavicSymbolsPerSubframe]; int symPos, sub, ms; uint32_t towc; };
    NavicGenConfig c;
    std::vector<Sat> s;
    std::mt19937 g;
    std::normal_distribution<float> n{0.f, 1.f};
    float sigma = 0.1f; double amp = 0;
    void makeSub(Sat& v) {
        uint8_t b[kNavicBits] = {};
        for (int i = 0; i < 17; i++) b[8 + i] = (uint8_t)((v.towc >> (16 - i)) & 1);
        b[27] = (uint8_t)((v.sub >> 1) & 1); b[28] = (uint8_t)(v.sub & 1);
        for (int i = 30; i < 262; i++) b[i] = (uint8_t)(g() & 1);
        if (v.sub == 0) for (int i = 0; i < 10; i++) b[30 + i] = (uint8_t)((1234 >> (9 - i)) & 1);
        navicSetCrcTail(b);
        navicEncodeSubframe(b, v.sym);
        v.symPos = 0; v.sub = (v.sub + 1) & 3; v.towc++;
    }
};

NavicGenerator::NavicGenerator(const NavicGenConfig& c) : p_(std::make_unique<Impl>()) {
    p_->c = c; p_->g.seed(c.seed);
    p_->amp = p_->sigma * std::sqrt(2.0 * std::pow(10.0, c.cn0Db / 10) / c.rate);
    const int prns[] = {2, 5, 9, 3, 11, 7, 13};
    for (int i = 0; i < std::min(c.nSats, 7); i++) {
        Impl::Sat v{};
        v.prn = prns[i]; navicChips(v.prn, v.chips);
        v.dop = c.dopplerHz * (i == 0 ? 1 : i == 1 ? -0.5 : 0.25 * i);
        v.code = 37.5 * (i + 1); v.codeRate = 1.023e6 * (1 + v.dop / kNavicL5Hz); v.towc = 5000 + (uint32_t)i;
        p_->makeSub(v);
        p_->s.push_back(v);
    }
}
NavicGenerator::~NavicGenerator() = default;

void NavicGenerator::generate(cf32* out, size_t n) {
    Impl& m = *p_;
    for (size_t i = 0; i < n; i++) {
        cf32 x(0, 0);
        for (auto& v : m.s) {
            const int chip = (int)v.code;
            double a = v.chips[chip] ? -m.amp : m.amp;
            if (v.sym[v.symPos]) a = -a;
            x += cf32((float)(a * std::cos(v.ph)), (float)(a * std::sin(v.ph)));
            v.ph += 2 * M_PI * v.dop / m.c.rate;
            if (v.ph > M_PI) v.ph -= 2 * M_PI; else if (v.ph < -M_PI) v.ph += 2 * M_PI;
            v.code += v.codeRate / m.c.rate;
            if (v.code >= 1023) {
                v.code -= 1023;
                if (++v.ms == 20) { v.ms = 0; if (++v.symPos == kNavicSymbolsPerSubframe) m.makeSub(v); }
            }
        }
        out[i] = x + cf32(m.n(m.g) * m.sigma, m.n(m.g) * m.sigma);
    }
}

} // namespace dect2

namespace dect2 {
namespace {
class NavicSynth : public ModeSynth {
public:
    NavicSynth(const SynthConfig& s, double rate) : rate_(rate), gen_(cfg(s, rate)) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override { gen_.generate(out, n); }
private:
    static NavicGenConfig cfg(const SynthConfig& s, double rate) { NavicGenConfig c; c.rate = rate; c.nSats = 4; c.cn0Db = std::min(s.snrDb + 20, 55.0); c.dopplerHz = 2500; return c; }
    double rate_;
    NavicGenerator gen_;
};
}
std::unique_ptr<ModeSynth> makeNavicSynth(const SynthConfig& cfg, double sampleRate) { return std::make_unique<NavicSynth>(cfg, sampleRate); }
}
