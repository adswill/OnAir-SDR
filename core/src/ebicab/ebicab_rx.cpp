// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// EBICab / Eurobalise up-link receiver, see ebicab_rx.h
#include "dect2/ebicab/ebicab_rx.h"
#include "dect2/ebicab/ebicab_proto.h"
#include "dect2/ebicab/ebicab_tel.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/timecompat.h"
#include "dect2/dsp/simd.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstring>
#include <deque>
#include <mutex>
#include <vector>

namespace dect2 {

namespace {

constexpr double kTargetRate = 3.0e6;         // the decimated rate, at least
constexpr double kLowpassHz = 900e3;
constexpr double kDevHz = 0.5 * (ebicab::kFreqOneHz - ebicab::kFreqZeroHz);   // 282.5 kHz

std::string bitsHex(const std::vector<uint8_t>& b, size_t maxBits) {
    static const char* hx = "0123456789ABCDEF";
    std::string s;
    const size_t n = std::min(b.size(), maxBits);
    for (size_t i = 0; i < n; i += 4) {
        int v = 0; for (size_t j = 0; j < 4; j++) v = v << 1 | (i + j < n ? b[i + j] : 0);
        s += hx[v];
    }
    return s;
}

// ---------------------------------------------------------------- the front end: mixer and decimating low-pass, real and imaginary parts apart

constexpr int kChunk = 1024;   // input samples per round, the length of the oscillator's table

// Four floats in every copy: GCC takes eight through memory on a processor whose registers hold four. U is the same type in memory, at any address.
typedef float V4 __attribute__((vector_size(16)));
typedef float U4 __attribute__((vector_size(16), aligned(4), may_alias));
#define EBI_LOAD(p) (*(const U4*)(p))

// y = x * table * c; x holds pairs
DECT2_SIMD_BODY void ebiMixBody(const float* x, const float* tr, const float* ti, float cr, float ci, float* yr, float* yi, int n) {
    int i = 0;
    for (; i + 4 <= n; i += 4) {
        const float* q = x + 2 * i;
        const V4 a = {q[0], q[2], q[4], q[6]}, b = {q[1], q[3], q[5], q[7]};
        const V4 c = EBI_LOAD(tr + i), d = EBI_LOAD(ti + i);
        const V4 wr = c * cr - d * ci, wi = c * ci + d * cr;
        *(U4*)(yr + i) = a * wr - b * wi; *(U4*)(yi + i) = a * wi + b * wr;
    }
    for (; i < n; i++) {
        const float a = x[2 * i], b = x[2 * i + 1], wr = tr[i] * cr - ti[i] * ci, wi = tr[i] * ci + ti[i] * cr;
        yr[i] = a * wr - b * wi; yi[i] = a * wi + b * wr;
    }
}
DECT2_AVX2_DISPATCH(void, ebiMix, (const float* x, const float* tr, const float* ti, float cr, float ci, float* yr, float* yi, int n), (x, tr, ti, cr, ci, yr, yi, n))

// n outputs, one per D inputs, of a filter whose length is a multiple of 4; also their powers. Returns the sum of the powers.
DECT2_SIMD_BODY float ebiFirBody(const float* re, const float* im, int D, const float* h, int taps, float* yr, float* yi, float* pw, int n) {
    float sum = 0;
    for (int i = 0; i < n; i++, re += D, im += D) {
        V4 r0 = {}, r1 = {}, i0 = {}, i1 = {};
        int k = 0;
        for (; k + 8 <= taps; k += 8) {
            const V4 a = EBI_LOAD(h + k), b = EBI_LOAD(h + k + 4);
            r0 += a * EBI_LOAD(re + k); r1 += b * EBI_LOAD(re + k + 4);
            i0 += a * EBI_LOAD(im + k); i1 += b * EBI_LOAD(im + k + 4);
        }
        if (k < taps) { const V4 a = EBI_LOAD(h + k); r0 += a * EBI_LOAD(re + k); i0 += a * EBI_LOAD(im + k); }
        r0 += r1; i0 += i1;
        const float a = (r0[0] + r0[1]) + (r0[2] + r0[3]), b = (i0[0] + i0[1]) + (i0[2] + i0[3]);
        yr[i] = a; yi[i] = b; pw[i] = a * a + b * b; sum += pw[i];
    }
    return sum;
}
DECT2_AVX2_DISPATCH(float, ebiFir, (const float* re, const float* im, int D, const float* h, int taps, float* yr, float* yi, float* pw, int n), (re, im, D, h, taps, yr, yi, pw, n))

// The angle of (x, y), within 1e-6 rad (Abramowitz and Stegun 4.4.49)
inline float angleOf(float y, float x) {
    const float ax = std::fabs(x), ay = std::fabs(y), hi = std::max(ax, ay);
    if (!(hi > 0)) return 0;
    const float t = std::min(ax, ay) / hi, u = t * t;
    float a = t * (1.f + u * (-0.3333314528f + u * (0.1999355085f + u * (-0.1420889944f + u * (0.1065626393f + u * (-0.0752896400f + u * (0.0429096138f + u * (-0.0161657367f + u * 0.0028662257f))))))));
    if (ay > ax) a = (float)(math::kPi / 2) - a;
    if (x < 0) a = (float)math::kPi - a;
    return y < 0 ? -a : a;
}

// 10 log10(x) of a normal positive number, within 1e-5 dB
inline float dbOf(float x) {
    uint32_t b; std::memcpy(&b, &x, 4);
    const uint32_t k = b - 0x3F3504F3u;                // from sqrt(1/2): the mantissa then lies in [sqrt(1/2), sqrt(2))
    const int e = (int32_t)k >> 23;
    b -= (uint32_t)e << 23;
    float m; std::memcpy(&m, &b, 4);
    const float s = (m - 1.f) / (m + 1.f), u = s * s;
    return 3.01029996f * (float)e + 8.68588964f * s * (1.f + u * (1.f / 3 + u * (1.f / 5 + u * (1.f / 7))));
}

} // namespace

struct EbicabReceiver::Impl {
    std::mutex mu, telMu;
    std::function<void(const std::string&)> log;
    double fs = 0, offsetHz = 0;
    bool running = false;
    // front end
    int D = 1;
    double r2 = 0, sps = 6;
    std::complex<double> rot{1, 0}, rotBlock{1, 0};   // the oscillator at the start of the table, and its turn over one table
    std::vector<float> tr, ti;    // the oscillator's table
    int tpos = 0;
    std::vector<float> taps;      // in front filled up with zeros to a multiple of 4
    std::vector<float> re, im;    // taps - 1 mixed samples of the past, then those of the round
    std::vector<float> yr, yi, pw;
    int dcount = 0;
    float prevR = 1, prevI = 0;
    uint64_t nIn = 0, nOut = 0, nextReport = 0;
    // slicer
    std::vector<float> box;
    size_t bpos = 0;
    double bsum = 0, boxInv = 1;
    float dec = 0, phStep = 0, radHz = 0;
    float hi = (float)kDevHz, lo = -(float)kDevHz, ph = -0.5f;
    bool lev = false, prevLev = false;
    // burst
    float pe = 0, nf = 0;
    bool nfInit = false, inBurst = false;
    int below = 0;
    uint64_t burstStartOut = 0, burstId = 0;
    std::vector<uint8_t> burstBits;
    int telegramsInBurst = 0;
    double midSum = 0; uint64_t midN = 0;
    float burstSnr = 0;
    ebicab::Stream stream;
    // results
    std::deque<EbicabTelegram> telegrams;
    std::deque<EbicabBurst> bursts;
    std::deque<EbicabBalise> balises;
    uint64_t ok = 0, bad = 0, nBursts = 0, nLong = 0, nShort = 0, nInv = 0;
    double lastTelegramSec = -1e9, lastBurstSec = -1e9, lastRate = 0, lastCfo = 0;
    uint64_t lastBurstIdForTelegram = ~0ull;
    double powAcc = 0; uint64_t powN = 0;
    float snrEma = 0;
    uint64_t seq = 0;
    EbicabTelemetry pub;

    void say(const std::string& s) { if (log) log(s); }
    double nowSec() const { return r2 > 0 ? (double)nOut / r2 : 0; }

    void rebuild() {
        running = fs >= ebicabTuning().minSampleRate - 1;
        if (!running) { if (fs > 0) say("Balise: the sample rate is too low (4 Msps at least)"); return; }
        D = std::max(1, (int)(fs / kTargetRate));
        r2 = fs / D;
        sps = r2 / ebicab::kBitRate;
        const int N = (int)(3.5 * fs / 700e3) | 1;
        const size_t pad = (size_t)((4 - N % 4) % 4), Np = (size_t)N + pad;
        taps.assign(Np, 0.f);
        const double fc = kLowpassHz / fs;
        double sum = 0;
        for (int i = 0; i < N; i++) {
            const double x = i - (N - 1) / 2.0;
            const double s = x == 0 ? 2 * fc : std::sin(2 * math::kPi * fc * x) / (math::kPi * x);
            const double w = 0.54 - 0.46 * std::cos(2 * math::kPi * i / (N - 1));
            taps[pad + (size_t)i] = (float)(s * w); sum += s * w;
        }
        for (auto& t : taps) t = (float)(t / sum);
        re.assign(Np - 1 + kChunk, 0.f); im.assign(Np - 1 + kChunk, 0.f); dcount = 0;
        yr.assign((size_t)(kChunk / D + 1), 0.f); yi = yr; pw = yr;
        const double w = -2 * math::kPi * offsetHz / fs;
        tr.resize(kChunk); ti.resize(kChunk);
        for (int i = 0; i < kChunk; i++) { tr[(size_t)i] = (float)std::cos(w * i); ti[(size_t)i] = (float)std::sin(w * i); }
        rot = 1; rotBlock = std::polar(1.0, w * kChunk); tpos = 0;
        box.assign((size_t)std::max(1.0, std::round(sps * 0.5)), 0.f); bpos = 0; bsum = 0;
        boxInv = 1.0 / (double)box.size(); dec = (float)(1.0 / (sps * 40.0)); phStep = (float)(1.0 / sps); radHz = (float)(r2 / (2 * math::kPi));
        hi = (float)kDevHz; lo = -(float)kDevHz; ph = -0.5f; lev = prevLev = false;
        pe = nf = 0; nfInit = false; inBurst = false; below = 0;
        nIn = nOut = 0; nextReport = 0; prevR = 1; prevI = 0;
        stream.reset();
        say("Balise: listening for the Eurobalise up-link (FSK around 4.234 MHz, 564.48 kbit/s); EBICab formats are not decoded");
    }

    void endBurst() {
        inBurst = false;
        const size_t trim = (size_t)std::lround(below / sps);   // the bits decided while the signal was already gone
        burstBits.resize(burstBits.size() > trim ? burstBits.size() - trim : 0);
        const double dur = (double)(nOut - burstStartOut - (uint64_t)below) / r2;
        const int bits = (int)burstBits.size();
        if (telegramsInBurst == 0 && bits >= 24) {
            bad++;
            EbicabBurst b;
            b.utc = unixNow(); b.timeSec = nowSec(); b.durationUs = dur * 1e6; b.bits = bits; b.head = bitsHex(burstBits, 256); b.snrDb = burstSnr;
            if (bits >= 26 && bits <= 40) b.hint = "about the length of an EBICab 700 telegram (32 bits)";
            else if (bits >= 235 && bits <= 275) b.hint = "about the length of an EBICab 900 telegram (255 bits)";
            else if (bits >= 300 && bits <= 360) b.hint = "short Eurobalise telegram length, but no valid telegram (errors?)";
            else if (bits >= 900) b.hint = "long Eurobalise telegram length, but no valid telegram (errors?)";
            bursts.push_front(b);
            if (bursts.size() > kEbicabBurstsMax) bursts.pop_back();
        }
        if (bits >= 24 && dur > 0) lastRate = bits / dur;
        if (midN) lastCfo = midSum / (double)midN;
    }

    void onTelegram() {
        const ebicab::Telegram& t = stream.last();
        ok++;
        t.longFmt ? nLong++ : nShort++;
        if (t.inverted) nInv++;
        telegramsInBurst++;
        lastTelegramSec = nowSec();
        const int64_t utc = unixNow();
        if (!telegrams.empty() && lastBurstIdForTelegram == burstId && telegrams.front().hex == t.hex && telegrams.front().longFmt == t.longFmt) {
            telegrams.front().repeats++;
            return;
        }
        lastBurstIdForTelegram = burstId;
        EbicabTelegram e;
        e.utc = utc; e.timeSec = nowSec(); e.longFmt = t.longFmt; e.inverted = t.inverted; e.header = t.header; e.packets = t.packets; e.hex = t.hex; e.snrDb = burstSnr;
        telegrams.push_front(e);
        if (telegrams.size() > kEbicabTelegramsMax) telegrams.pop_back();
        if (t.header.valid) {
            EbicabBalise* b = nullptr;
            for (auto& x : balises) if (x.nidC == t.header.nidC && x.nidBg == t.header.nidBg && x.nPig == t.header.nPig) { b = &x; break; }
            if (!b) {
                balises.push_front(EbicabBalise());
                b = &balises.front();
                b->nidC = t.header.nidC; b->nidBg = t.header.nidBg; b->nPig = t.header.nPig; b->firstSeen = utc;
                if (balises.size() > kEbicabBalisesMax) balises.pop_back();
            }
            b->nTotal = t.header.nTotal; b->mVersion = t.header.mVersion; b->count++; b->lastSeen = utc;
        }
        say(std::string("Balise: ") + (t.longFmt ? "long" : "short") + " telegram" + (t.header.valid ? ", NID_C " + std::to_string(t.header.nidC) + " NID_BG " + std::to_string(t.header.nidBg) : ""));
    }

    void onBit(int b) {
        burstBits.push_back((uint8_t)b);
        if (stream.bit(b)) onTelegram();
    }

    float snrNow() const { return dbOf(std::max(1e-3f, pe / std::max(nf, 1e-20f) - 1)); }

    void startBurst() {
        inBurst = true; below = 0; burstStartOut = nOut; burstId++; telegramsInBurst = 0; burstBits.clear();
        midSum = 0; midN = 0; stream.reset();
        hi = (float)kDevHz; lo = -(float)kDevHz; ph = -0.5f; lev = prevLev = false;
        std::fill(box.begin(), box.end(), 0.f); bsum = 0;
        burstSnr = snrNow();
        nBursts++; lastBurstSec = nowSec();
    }

    // Outputs from i on while there is no burst: only their power counts. Returns the first one that belongs to a burst.
    int idle(int i, int cnt) {
        for (; i < cnt && !nfInit; i++) {
            nOut++;
            pe += (pw[(size_t)i] - pe) * 0.05f;
            nf = pe;
            if (nOut > 2000) nfInit = true;
        }
        const float* p = pw.data();
        float e = pe, f = nf;
        const int i0 = i;
        bool on = false;
        while (i < cnt && !on) {
            e += (p[i++] - e) * 0.05f;
            f += (e - f) * (e < f ? 0.01f : 1e-5f);
            on = e > 8.f * f + 1e-12f;
        }
        pe = e; nf = f; nOut += (uint64_t)(i - i0);
        if (on) startBurst();
        return i;
    }

    // One output inside a burst, r0 and i0 the one before it
    void sample(float r, float im1, float r0, float i0, float p) {
        nOut++;
        const float d = angleOf(im1 * r0 - r * i0, r * r0 + im1 * i0) * radHz;   // discriminator
        pe += (p - pe) * 0.05f;
        nf += (pe - nf) * (pe < nf ? 0.01f : 1e-5f);
        const float off = 4.f * nf + 1e-12f;
        if (pe < off) { if (++below >= (int)(30e-6 * r2)) { endBurst(); return; } } else below = 0;
        burstSnr = 0.98f * burstSnr + 0.02f * snrNow();
        snrEma = burstSnr;
        // slicer
        bsum += d - box[bpos]; box[bpos] = d;
        if (++bpos == box.size()) bpos = 0;
        const float v = (float)(bsum * boxInv);
        if (v > hi) hi = v; else hi += (v - hi) * dec;
        if (v < lo) lo = v; else lo += (v - lo) * dec;
        hi = std::min(hi, 3.f * (float)kDevHz); lo = std::max(lo, -3.f * (float)kDevHz);
        const float mid = 0.5f * (hi + lo);
        midSum += mid; midN++;
        lev = v > mid;
        if (lev != prevLev) ph *= 0.75f;
        prevLev = lev;
        ph += phStep;
        if (ph >= 0.5f) { ph -= 1.f; onBit(lev ? 1 : 0); }
    }

    void process(const cf32* x, size_t n) {
        const DenormalsOff guard;   // the averages decay towards zero on silence
        const size_t past = taps.size() - 1;
        nIn += n;
        while (n > 0) {
            const int m = (int)std::min<size_t>(n, (size_t)(kChunk - tpos));
            ebiMix((const float*)x, tr.data() + tpos, ti.data() + tpos, (float)rot.real(), (float)rot.imag(), re.data() + past, im.data() + past, m);
            x += m; n -= (size_t)m;
            if ((tpos += m) == kChunk) { tpos = 0; rot *= rotBlock; rot /= std::abs(rot); }
            const int first = D - 1 - dcount, cnt = (dcount + m) / D;
            dcount = (dcount + m) % D;
            if (cnt) {
                powAcc += ebiFir(re.data() + first, im.data() + first, D, taps.data(), (int)taps.size(), yr.data(), yi.data(), pw.data(), cnt); powN += (uint64_t)cnt;
                for (int i = 0; i < cnt;) {
                    if (!inBurst) { i = idle(i, cnt); continue; }
                    const size_t k = (size_t)i++;
                    sample(yr[k], yi[k], k ? yr[k - 1] : prevR, k ? yi[k - 1] : prevI, pw[k]);
                }
                prevR = yr[(size_t)cnt - 1]; prevI = yi[(size_t)cnt - 1];
                if (inBurst) lastBurstSec = nowSec();
            }
            std::memmove(re.data(), re.data() + m, past * sizeof(float));
            std::memmove(im.data(), im.data() + m, past * sizeof(float));
        }
    }

    void publish() {
        const double t = nowSec();
        EbicabTelemetry o;
        o.timeSec = t; o.inputRate = fs;
        o.dataValid = t - lastTelegramSec < 30.0;
        o.state = o.dataValid ? 2 : (t - lastBurstSec < 30.0 ? 1 : 0);
        o.cfoHz = lastCfo; o.snrDb = snrEma;
        o.levelDb = powN ? (float)(10 * std::log10(powAcc / (double)powN + 1e-20)) : -200.f;
        powAcc = 0; powN = 0;
        o.blocksOk = ok; o.blocksBad = bad; o.bursts = nBursts; o.longTelegrams = nLong; o.shortTelegrams = nShort; o.invertedTelegrams = nInv;
        o.parityHits = stream.parityHits(); o.bitRate = lastRate;
        o.telegrams.assign(telegrams.begin(), telegrams.end());
        o.burstLog.assign(bursts.begin(), bursts.end());
        o.balises.assign(balises.begin(), balises.end());
        o.seq = ++seq;
        std::lock_guard<std::mutex> lk(telMu);
        pub = std::move(o);
    }
};

EbicabReceiver::EbicabReceiver() : p_(std::make_unique<Impl>()) {}
EbicabReceiver::~EbicabReceiver() = default;

void EbicabReceiver::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->fs = r; p_->rebuild(); }
void EbicabReceiver::setSignalOffset(double hz) { std::lock_guard<std::mutex> lk(p_->mu); if (hz != p_->offsetHz) { p_->offsetHz = hz; if (p_->fs > 0) p_->rebuild(); } }
bool EbicabReceiver::ready() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->running; }
void EbicabReceiver::reset() { std::lock_guard<std::mutex> lk(p_->mu); if (p_->fs > 0) p_->rebuild(); }
void EbicabReceiver::setLogCallback(std::function<void(const std::string&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->log = std::move(cb); }

void EbicabReceiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    m.telegrams.clear(); m.bursts.clear(); m.balises.clear();
    m.ok = m.bad = m.nBursts = m.nLong = m.nShort = m.nInv = 0; m.lastTelegramSec = m.lastBurstSec = -1e9;
    m.publish();
}

void EbicabReceiver::feed(const cf32* x, size_t n) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    if (!m.running || n == 0) return;
    m.process(x, n);
    while ((double)m.nIn >= m.nextReport) {
        m.nextReport += 0.25 * m.fs;
        m.publish();
    }
}

void EbicabReceiver::flush() {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->inBurst) p_->endBurst();
    p_->publish();
}

bool EbicabReceiver::telemetry(EbicabTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->telMu);
    if (p_->pub.seq <= lastSeq) return false;
    out = p_->pub;
    return true;
}

ModeTuning ebicabTuning() {
    ModeTuning t;
    t.stdMode = 209; t.id = "ebicab"; t.name = "EBICab / Eurobalise";
    t.minMhz = 1; t.maxMhz = 30; t.defMhz = ebicab::kCentreHz / 1e6;
    t.sampleRate = 10e6;
    t.basebandHz = 0;
    t.bandwidthMhz = 1.8;
    t.minSampleRate = 4e6;
    t.tuneOffsetHz = 1.0e6;   // the radio sits 1 MHz above 4.234 MHz: the up-link (+-0.9 MHz) stays clear of the DC spike
    return t;
}

} // namespace dect2
