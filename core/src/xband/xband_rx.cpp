// See xband_rx.h. Link parameters from SatDump's pipelines (GPL-3.0, Copyright Aang23 and contributors); code written for OnAir.
#include "dect2/common/incognito.h"
#include "dect2/common/bits.h"
#include "dect2/xband/kanopus_deframer.h"
#include "dect2/xband/xband_kernels.h"
#include "dect2/xband/xband_rx.h"
#include "dect2/xband/xband_proto.h"
#include "dect2/xband/xband_products.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/timecompat.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/fir_dot.h"
#include "dect2/dsp/fast_sincos.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/dsp/viterbi27_block.h"
#include "dect2/hrpt/hrpt_proto.h"
#include "dect2/wxsat/wxsat_proto.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <cstdlib>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

namespace dect2 {

namespace {
using math::kPi;
using cfp = std::complex<float>;

void loopGains(double bl, double zeta, double& a, double& b) {
    const double w = bl / (zeta + 1.0 / (4 * zeta));
    const double d = 1 + 2 * zeta * w + w * w;
    a = 4 * zeta * w / d; b = 4 * w * w / d;
}

// Decimating FIR over blocks: the last n - 1 samples stay in front of the new ones, one dot product (firDot) for each output
struct FirDec {
    std::vector<float> h2;
    std::vector<cfp> hist;
    int n = 0, dec = 1;
    size_t next = 0;   // where in hist the filter of the next output starts
    void design(int ratio, double cutoffNorm) {
        dec = std::max(1, ratio);
        n = std::max(3, 12 * dec + 1);
        std::vector<float> taps((size_t)n, 0);
        double sum = 0;
        for (int i = 0; i < n; i++) {
            const double t = i - (n - 1) / 2.0;
            const double s = t == 0 ? 2 * cutoffNorm : std::sin(2 * kPi * cutoffNorm * t) / (kPi * t);
            taps[(size_t)i] = (float)(s * (0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1))));
            sum += taps[(size_t)i];
        }
        for (auto& v : taps) v /= (float)sum;   // symmetric: the order of the samples does not matter
        h2 = firDoubleTaps(taps.data(), n);
        clear();
    }
    void clear() { hist.assign((size_t)std::max(0, n - 1), cfp(0, 0)); next = (size_t)(dec - 1); }
    void block(const cfp* x, size_t len, std::vector<cfp>& out) {
        hist.insert(hist.end(), x, x + len);
        for (; next + (size_t)n <= hist.size(); next += (size_t)dec) out.push_back(firDot(h2.data(), &hist[next], n));
        const size_t cut = std::min(next, hist.size() - (size_t)(n - 1));
        hist.erase(hist.begin(), hist.begin() + (std::ptrdiff_t)cut);
        next -= cut;
    }
};

struct Rrc {
    std::vector<float> h, h2;
    std::vector<cfp> ring;
    int n = 0, pos = 0;
    void design(double sps, double alpha) {
        const int half = std::max(4, (int)std::ceil(4 * sps));
        n = 2 * half + 1;
        h.resize((size_t)n);
        double e = 0;
        for (int i = 0; i < n; i++) { h[(size_t)i] = (float)dsp::rrc((i - half) / sps, alpha); e += h[(size_t)i] * h[(size_t)i]; }
        for (auto& v : h) v /= (float)std::sqrt(e);
        h2 = firDoubleTaps(h.data(), n);
        ring.assign((size_t)n * 2, cfp(0, 0));
        pos = 0;
    }
    void clear() { std::fill(ring.begin(), ring.end(), cfp(0, 0)); pos = 0; }
    cfp push(cfp x) {
        pos = (pos == 0 ? n : pos) - 1;
        ring[(size_t)pos] = ring[(size_t)pos + n] = x;
        return firDot(h2.data(), &ring[(size_t)pos], n);
    }
};

class Demod {
public:
    double inRate = 0, sym = 0, offsetHz = 0, decRate = 0;
    XbMod mod = kXbQpsk;
    bool acquired = false;
    double cfoCoarse = 0;
    float carrierLock() const { return trk_.carrierLock; }
    // the SNR from the spread of the symbol magnitudes, worked out when it is reported (not a log10 every symbol)
    float snrDb() const { return 10.f * (float)std::log10(std::max(1e-3f, trk_.meanAbs * trk_.meanAbs / std::max(1e-6f, 2 * trk_.varAbs))); }
    std::vector<std::pair<float, float>> cons;
    size_t consPos = 0;

    void configure(double rate, double symbolRate, XbMod m, double alpha) {
        inRate = rate; sym = symbolRate; mod = m; alpha_ = alpha;
        int ratio = (int)std::floor(rate / (4.0 * sym));
        if (ratio < 2) ratio = 1;
        ratio_ = ratio;
        decRate = rate / ratio;
        if (ratio > 1) fir_.design(ratio, 0.5 / ratio * 0.95);
        spsNom_ = decRate / sym;
        bank_.design((std::max(4, (int)std::ceil(4 * spsNom_)) + 1) & ~1, [&](double t) { return dsp::rrc(t / spsNom_, alpha); });
        trk_.mod = m; trk_.spsNom = spsNom_;
        loopGains(m == kXbBpsk ? 0.008 : 0.005, 0.707, trk_.cA, trk_.cB);
        loopGains(0.006, 0.9, trk_.tA, trk_.tB);
        resetAll();
    }
    void setOffset(double hz) { offsetHz = hz; updateStep(); }
    void resetAll() {
        fir_.clear();
        mixer_.ph = 0; startTracking();
        acquired = false; acq_.clear(); acq_.reserve(kAcq); cfoCoarse = 0; idle = false; skipLeft_ = 0; updateStep();
        trk_.sps = spsNom_;
        trk_.agc = 0.1f; trk_.carrierLock = 0; trk_.meanAbs = 0; trk_.varAbs = 0;
        cons.clear(); consPos = 0;
    }
    // Back to the search, from the carrier `cfo`: the loops wander on noise, by hundreds of kHz in a second, and would not find a signal that comes back.
    void reacquire(double cfo) { acquired = false; acq_.clear(); idle = false; skipLeft_ = 0; cfoCoarse = cfo; updateStep(); }
    double currentCfo() const { return cfoCoarse + trk_.freq * decRate / (2 * kPi); }

    // Rest on noise: with no carrier line in a search block (the power-law spectrum of noise is flat) the receiver looks at one block every
    // kLookEvery of signal (slow links: one block in kIdleEvery) and skips the rest, until a line shows.
    static constexpr int kIdleEvery = 8;
    static constexpr double kLookEvery = 0.08;
    // The line against the spectrum next to it, over four transforms. White and band-shaped noise reads 3 to 5, the weakest
    // signal that still gave a frame (2 dB) read 24;
    // a false wake costs kGiveUp seconds of the whole chain, a line that is missed only costs the wait for the next look.
    static constexpr double kGatePeak = 7.0;
    float lastPeak = 0;
    bool idle = false;
    bool mayRest = true;       // false: frames came a moment ago, every block is searched and none skipped
    uint64_t skipped = 0;

    template<class S> void feed(const cf32* x, size_t n, S&& sink) {
        for (size_t i = 0; i < n;) {
            if (skipLeft_ > 0) { const size_t k = (size_t)std::min<uint64_t>(skipLeft_, n - i); skipLeft_ -= k; skipped += k; i += k; continue; }
            size_t k = std::min(n - i, (size_t)kChunk);
            if (!acquired) k = std::min(k, ((size_t)kAcq - acq_.size()) * (size_t)ratio_);   // the search block ends with the chunk: the offset it finds holds from the next one on
            std::vector<cfp>& to = acquired ? buf_ : acq_;
            if (ratio_ == 1) { const size_t at = to.size(); to.resize(at + k); xband::mixBlock(mixer_, x + i, k, to.data() + at); }
            else { mixed_.resize(k); xband::mixBlock(mixer_, x + i, k, mixed_.data()); fir_.block(mixed_.data(), k, to); }
            i += k;
            if (acquired) track(sink);
            else if (acq_.size() >= (size_t)kAcq) { acquire(); acq_.clear(); }
        }
    }

private:
    static constexpr int kAcq = 1 << 17;
    uint64_t skipLeft_ = 0;
    std::vector<cfp> acq_;
    FirDec fir_;
    dsp::StrobeBank bank_;
    std::vector<cfp> buf_, mixed_;   // the samples the clock has not passed yet (with the filter's reach before them); a mixed chunk before the decimator
    int ratio_ = 1;
    double alpha_ = 0.5;
    double spsNom_ = 2;
    xband::TrackState trk_;           // the loops; pos: where in buf_ the next mid-symbol strobe is
    std::vector<float> symI_, symQ_;  // the symbols of one call
    static constexpr int kChunk = 4096;
    dsp::BlockMixer mixer_;
    void updateStep() { mixer_.set(inRate > 0 ? -2 * kPi * (offsetHz + cfoCoarse) / inRate : 0); }
    void startTracking() {
        buf_.assign((size_t)bank_.half, cfp(0, 0));
        trk_.phase = 0; trk_.freq = 0; trk_.pos = bank_.half + spsNom_ / 2;
        trk_.lastRe = trk_.lastIm = trk_.midIm = 0;
    }

    struct Line { double peak = 0, local = 0, off = 0; };   // the peak to the mean of the whole range and of the bins around it, the offset in Hz
    // Peak of a power spectrum over carrier bins, for the power law (mult) and optional doublet spacing (side, bins)
    Line scan(int mult, int side, const std::vector<cfp>& src, int log2n, double rate) {
        const int N = 1 << log2n;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N, 0.f), win((size_t)N);
        for (int i = 0; i < N; i++) win[(size_t)i] = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / N);
        const int blocks = (int)(src.size() / (size_t)N);
        for (int b = 0; b < blocks; b++) {
            const float* v = reinterpret_cast<const float*>(src.data() + (size_t)b * (size_t)N);
            for (int i = 0; i < N; i++) {
                float a = v[2 * i], c = v[2 * i + 1];
                for (int m = mult; m > 1; m /= 2) { const float t = a * a - c * c; c = 2 * a * c; a = t; }
                const float g = win[(size_t)i] / std::max(1e-7f, std::sqrt(a * a + c * c));
                re[(size_t)i] = a * g; im[(size_t)i] = c * g;
            }
            fftSplit(re.data(), im.data(), log2n, false);
            for (int i = 0; i < N; i++) pow[(size_t)i] += re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        }
        const double maxHz = std::min(0.45 * rate / mult, 1.5e6);
        const int maxBin = (int)(maxHz * mult / rate * N);
        int best = 0; float bv = 0;
        double total = 0;
        const auto metric = [&](int k) { return side == 0 ? pow[(size_t)((k + 2 * N) % N)] : pow[(size_t)((k + side + 2 * N) % N)] + pow[(size_t)((k - side + 2 * N) % N)]; };
        for (int k = -maxBin; k <= maxBin; k++) { const float v = metric(k); total += v; if (v > bv) { bv = v; best = k; } }
        // noise that a filter has shaped has a hump, not a line: only the bins next to a line tell them apart
        constexpr int kGuard = 16, kNear = 256;
        double near = 0;
        for (int d = kGuard + 1; d <= kNear; d++) near += metric(best - d) + metric(best + d);
        const float l = metric(best - 1), c = bv, r = metric(best + 1);
        const double d = 2 * c - l - r;
        const double delta = d > 0 ? 0.5 * (r - l) / d : 0;
        Line out;
        out.peak = bv / std::max(1e-9, total / (2 * maxBin + 1));
        out.local = bv / std::max(1e-9, near / (2 * (kNear - kGuard)));
        out.off = (best + delta) * rate / N / mult;
        return out;
    }

    void acquire() {
        // a matched filter first: at many samples a symbol the power law works on the noise of the whole band otherwise
        { Rrc f; f.design(spsNom_, alpha_); for (auto& v : acq_) v = f.push(v); }
        constexpr int kLog = 15, N = 1 << kLog;
        Line line;
        if (mod == kXbBpsk) line = scan(2, 0, acq_, kLog, decRate);
        else if (mod == kXbQpsk) line = scan(4, 0, acq_, kLog, decRate);
        else {
            Line l4;
            if (spsNom_ < 3) {
                // at about 2 samples a symbol the fourth power of OQPSK has almost no line: interpolate by two first
                std::vector<float> re((size_t)N), im((size_t)N), re2((size_t)2 * N), im2((size_t)2 * N);
                std::vector<cfp> up(acq_.size() * 2);
                for (size_t at = 0; at + (size_t)N <= acq_.size(); at += (size_t)N) {
                    for (int i = 0; i < N; i++) { re[(size_t)i] = acq_[at + (size_t)i].real(); im[(size_t)i] = acq_[at + (size_t)i].imag(); }
                    fftSplit(re.data(), im.data(), kLog, false);
                    std::fill(re2.begin(), re2.end(), 0.f); std::fill(im2.begin(), im2.end(), 0.f);
                    for (int i = 0; i < N / 2; i++) { re2[(size_t)i] = re[(size_t)i]; im2[(size_t)i] = im[(size_t)i]; re2[(size_t)(2 * N - N / 2 + i)] = re[(size_t)(N / 2 + i)]; im2[(size_t)(2 * N - N / 2 + i)] = im[(size_t)(N / 2 + i)]; }
                    fftSplit(re2.data(), im2.data(), kLog + 1, true);
                    for (int i = 0; i < 2 * N; i++) up[2 * at + (size_t)i] = cfp(re2[(size_t)i], im2[(size_t)i]);
                }
                l4 = scan(4, 0, up, kLog + 1, decRate * 2);
            } else l4 = scan(4, 0, acq_, kLog, decRate);
            const Line l2 = scan(2, (int)std::lround(sym * 0.5 / decRate * N), acq_, kLog, decRate);
            line = l4.peak >= l2.peak ? l4 : l2;
        }
        lastPeak = (float)line.local;
        const bool seen = line.local >= kGatePeak;
        if (!seen) {   // noise: stay in the search, skip ahead
            idle = true;
            if (!mayRest) return;
            const uint64_t block = (uint64_t)kAcq * (uint64_t)ratio_, every = (uint64_t)(kLookEvery * inRate);
            skipLeft_ = std::max<uint64_t>((uint64_t)(kIdleEvery - 1) * block, every > block ? every - block : 0);
            return;
        }
        idle = false;
        cfoCoarse += line.off;
        updateStep();
        startTracking();
        acquired = true;
    }

    // The clock and carrier loops over the samples at hand, then the symbols to the sink
    template<class S> void track(S&& sink) {
        recentre();
        const size_t room = (size_t)((double)buf_.size() / (spsNom_ * 0.99)) + 2 * xband::kTrackBlock;
        if (symI_.size() < room) { symI_.resize(room); symQ_.resize(room); }
        const size_t n = xband::trackSymbols(trk_, bank_, buf_.data(), buf_.size(), symI_.data(), symQ_.data());
        const int64_t cut = std::clamp<int64_t>((int64_t)trk_.pos - bank_.half - 1, 0, (int64_t)buf_.size());
        buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)cut);
        trk_.pos -= (double)cut;

        constexpr size_t kCons = 256;
        if (n > 0 && cons.size() < kCons) cons.resize(kCons);
        const size_t from = n > kCons ? n - kCons : 0;
        for (size_t k = from; k < n; k++) cons[(consPos + k) % kCons] = {symI_[k], mod == kXbBpsk ? 0.f : symQ_[k]};
        consPos = (consPos + n) % kCons;
        if (n > 0) sink(symI_.data(), symQ_.data(), n);
    }

    // The matched filter sees the samples before the carrier loop: when the loop has moved (Doppler over a pass), its frequency goes into the
    // coarse offset, and the samples already mixed are turned to match, so that neither the phase nor the filter's band jumps.
    void recentre() {
        if (std::fabs(trk_.freq) * spsNom_ < 0.001 * 2 * kPi) return;
        const double f = trk_.freq, end = (double)buf_.size();
        for (size_t k = 0; k < buf_.size(); k++) { const double w = f * (end - (double)k); buf_[k] *= cfp((float)std::cos(w), (float)std::sin(w)); }
        trk_.phase += f * (end - trk_.pos);
        trk_.phase = std::remainder(trk_.phase, 2 * kPi);
        cfoCoarse += f * decRate / (2 * kPi);
        trk_.freq = 0;
        updateStep();
    }
};

// 90 degree steps (t & 3) and the Q rail inverted (t & 4)
inline void xform(int t, float a, float b, float& oa, float& ob) {
    if (t & 4) b = -b;
    switch (t & 3) { case 0: oa = a; ob = b; break; case 1: oa = -b; ob = a; break; case 2: oa = -a; ob = -b; break; default: oa = b; ob = -a; break; }
}

} // namespace

// ---------------------------------------------------------------------------------------------------------------------------
struct XbandReceiver::Impl {
    const int P;
    const XbLink L;
    mutable std::mutex mu;
    std::function<void(const std::string&)> logCb;
    double rate = 0, offset = 0;
    std::atomic<bool> resetReq{false}, clearReq{false};
    XbTelemetry tel, pub;
    Demod dem;
    xband::Cadu cadu;
    xband::Store store;
    xband::Instruments inst;
    bool haveRate = false;

    // the ambiguity search
    std::vector<float> symI, symQ;
    bool locked = false;
    int hypT = 0, hypAlign = 0, frameSyms = 0;
    int sinceSearch = 0;
    uint64_t lastHits = 0;
    double lastFrameT = 0;          // seconds of signal (now()): a recording read at any speed behaves as the radio does
    double lastGoodT = -1e9;        // the last frame that decoded
    double goodCfo = 0;             // the carrier then, or none yet: 0
    static constexpr double kGiveUp = 8, kStayAwake = 20;
    static constexpr double kLost = 3e6;   // symbols
    double now() const { return rate > 0 ? (double)nIn / rate : 0; }
    // a deframer that still holds its sync
    bool holdsSync() const { return P == kXbDmsp ? def.locked() : P == kXbKanopus ? kan.locked() : P == kXbOceansat2 ? osDef[0].locked() || osDef[1].locked() : locked; }
    // the locked path
    bool altVit = false;
    float pendingSoft = 0;
    bool havePending = false;
    int prevI = 0, prevQ = 0, nrzPrev = 0;
    dsp::BlockViterbi27 vit;
    std::vector<int8_t> soft;      // the soft pairs of a block
    std::vector<uint64_t> decided;
    std::vector<float> half[2];     // the first and the second symbols of the pairs (BPSK)
    wxsat::Deframer def;
    std::vector<uint8_t> frameTmp;

    double tStart = 0, lastPub = 0;
    int64_t nIn = 0;

    explicit Impl(int p) : P(std::clamp(p, 0, (int)kXbNumProfiles - 1)), L(xbLink(P)), cadu(L), inst(P, store) {
        tel.profile = pub.profile = P;
        def.onFrame = [this](const uint8_t* f) { frame(f); };
        kan.onFrame = [this](uint8_t* f) {
            tel.blocksOk++; tel.state = 3; good();
            std::lock_guard<std::mutex> g(store.mu);
            inst.kanopusFrame(f);
        };
    }

    void say(const std::string& s) { if (logCb) logCb(std::string("xband ") + L.id + ": " + s); }

    int symsPerFrame() const {
        const int bits = L.caduBytes * 8;
        if (L.fec == kXbFecConv) return L.mod == kXbBpsk ? bits * 2 : bits;
        return L.mod == kXbBpsk ? bits : bits / 2;
    }

    void setup() {
        haveRate = rate >= L.minRate - 1;
        if (haveRate) { dem.configure(rate, L.symbolRate, L.mod, L.alpha); dem.setOffset(offset); }
        if (L.caduBytes > 0) def.configure(xband::kAsm, 32, L.caduBytes * 8, 3, 10, true);
        if (P == kXbDmsp) { def.configure(0b1010110011111, 13, 150, 0, 5, true); def.onFrame = [this](const uint8_t* f) { dmspFrame(f); }; }
        if (P == kXbOceansat2) for (int k = 0; k < 2; k++) { osDef[k].configure(0b0000000111111011111000010011001101ull, 34, 737760, 2, 6, false); osDef[k].setConfirm(true); osDef[k].onFrame = [this](const uint8_t* f) { oceansatFrame(f); }; }
        if (P == kXbKanopus) kan.reset();
        frameSyms = L.caduBytes > 0 ? symsPerFrame() : 0;
        resetState();
    }
    void resetState() {
        if (haveRate) dem.resetAll();
        locked = false; symI.clear(); symQ.clear(); sinceSearch = 0;
        def.reset(); vit.reset(); havePending = false; prevI = prevQ = nrzPrev = 0; lastHits = 0;
        lastFrameT = now(); lastGoodT = -1e9; goodCfo = 0;
        tel.state = 0; tel.frameLock = false;
    }

    // ---- bits after the (optional) convolutional decoder ----
    void outBit(int b) {
        if (L.nrzm) { const int d = b ^ nrzPrev; nrzPrev = b; b = d; }
        def.push(b);
    }
    // 64 of them, the first one at the top
    void outWord(uint64_t w) {
        if (L.nrzm) { const uint64_t d = w ^ (w >> 1 | (uint64_t)nrzPrev << 63); nrzPrev = (int)(w & 1); w = d; }
        def.pushBits((uint32_t)(w >> 32), 32); def.pushBits((uint32_t)w, 32);
    }
    static uint64_t packBits(const uint8_t* m) {   // 64 bytes of 0 or 1, the first one to the top bit
        uint64_t w = 0;
        for (int i = 0; i < 8; i++) { uint64_t v; std::memcpy(&v, m + 8 * i, 8); w = w << 8 | (v * 0x8040201008040201ull) >> 56; }
        return w;
    }
    // Coded pairs. G2 is inverted on the link and the decoder expects it not inverted: hence the sign of gb.
    static constexpr float kSoftGain = 14;
    void vitPairs(const float* a, float ga, const float* b, float gb, size_t n) {
        soft.resize(2 * n);
        xband::softPairs(a, ga * kSoftGain, b, -gb * kSoftGain, dsp::BlockViterbi27::kMax, n, soft.data());
        decided.clear();
        vit.push(soft.data(), n, decided);
        for (uint64_t w : decided) outWord(w);
    }
    void vitPush(float a, float b) { vitPairs(&a, 1, &b, 1, 1); }
    // the end of the signal: the bits that still wait in the decoder
    void vitFlush() {
        if (L.fec != kXbFecConv || !locked || resetReq) return;
        std::vector<uint8_t> rest;
        vit.flush(rest);
        for (uint8_t x : rest) outBit(x);
    }

    // the symbol path under a hypothesis (t: ambiguity 0..7, align: coded pairing 0 / 1)
    void pathSymbol(float I, float Q) {
        if (L.mod == kXbOqpsk) {
            const float a0 = (hypT & 1) ? -I : I, b0 = (hypT & 2) ? -Q : Q;
            if (L.fec == kXbFecConv) {
                serialCoded(a0); serialCoded(b0);
            } else {
                int bi = a0 > 0, bq = b0 > 0;
                if (L.railDiff) { const int di = bi ^ prevI, dq = bq ^ prevQ; prevI = bi; prevQ = bq; bi = di; bq = dq; }
                outBit(bi); outBit(bq);
            }
            return;
        }
        if (L.fec == kXbFecConv) {
            if (L.mod == kXbBpsk) {
                float s = I;
                if (hypAlign == 1 && !havePending && !alignDone) { alignDone = true; return; }
                if (!havePending) { pendingSoft = s; havePending = true; return; }
                havePending = false;
                float a = pendingSoft, b = s;
                if (hypT & 1) { a = -a; b = -b; }
                if (hypT & 2) std::swap(a, b);
                vitPush(a, b);
                return;
            }
            float ta, tb; xform(hypT, I, Q, ta, tb);
            if (hypAlign == 0) { vitPush(ta, tb); return; }
            if (havePending) { vitPush(pendingSoft, ta); }
            pendingSoft = tb; havePending = true;
            return;
        }
        // uncoded
        if (L.mod == kXbBpsk) { outBit(I > 0 ? 1 : 0); return; }
        float ta, tb; xform(hypT, I, Q, ta, tb);
        int bi = ta > 0 ? 1 : 0, bq = tb > 0 ? 1 : 0;
        if (L.railDiff) { const int di = bi ^ prevI, dq = bq ^ prevQ; prevI = bi; prevQ = bq; bi = di; bq = dq; }
        outBit(bi); outBit(bq);
    }
    // n symbols through pathSymbol; the pairs of the convolutional code a block at a time
    void pathBlock(const float* I, const float* Q, size_t n) {
        size_t k = 0;
        if (L.fec == kXbFecConv && L.mod == kXbBpsk) {
            while (k < n && (havePending || (hypAlign == 1 && !alignDone))) { pathSymbol(I[k], Q[k]); k++; }
            const size_t pairs = (n - k) / 2;
            for (auto& h : half) h.resize(pairs);
            for (size_t j = 0; j < pairs; j++) { half[0][j] = I[k + 2 * j]; half[1][j] = I[k + 2 * j + 1]; }
            const float g = hypT & 1 ? -1.f : 1.f;
            const int first = hypT & 2 ? 1 : 0;
            vitPairs(half[first].data(), g, half[1 - first].data(), g, pairs);
            k += 2 * pairs;
        } else if (L.fec == kXbFecConv) {
            // the two rails of the hypothesis: which one comes first, and the signs (OQPSK: only signs)
            const bool oqpsk = L.mod == kXbOqpsk, swap = !oqpsk && (hypT & 1);
            float gi = 1, gq = 1;
            if (oqpsk) { gi = hypT & 1 ? -1.f : 1.f; gq = hypT & 2 ? -1.f : 1.f; }
            else { float a, b; xform(hypT, 1, 1, a, b); gi = swap ? b : a; gq = swap ? a : b; }
            const float *a = swap ? Q : I, *b = swap ? I : Q;
            const float ga = swap ? gq : gi, gb = swap ? gi : gq;
            if (hypAlign == 0) { vitPairs(a, ga, b, gb, n); return; }
            if (n == 0) return;
            pathSymbol(I[0], Q[0]);   // completes the pair that waits
            vitPairs(b, gb, a + 1, ga, n - 1);
            pendingSoft = b[n - 1] * gb;
            return;
        } else if (L.mod == kXbBpsk) {
            uint8_t m[64];
            for (; k + 64 <= n; k += 64) {
                for (size_t j = 0; j < 64; j++) m[j] = I[k + j] > 0;
                outWord(packBits(m));
            }
        } else {   // no code: the signs are the bits, 32 symbols at a time
            const bool swap = L.mod != kXbOqpsk && (hypT & 1);
            float ga = hypT & 1 ? -1.f : 1.f, gb = hypT & 2 ? -1.f : 1.f;
            if (L.mod != kXbOqpsk) xform(hypT, 1, 1, ga, gb);
            const float *a = swap ? Q : I, *b = swap ? I : Q;
            uint8_t m[64];
            for (; k + 32 <= n; k += 32) {
                for (size_t j = 0; j < 32; j++) { m[2 * j] = a[k + j] * ga > 0; m[2 * j + 1] = b[k + j] * gb > 0; }
                uint64_t w = packBits(m);
                if (L.railDiff) { const uint64_t d = w ^ (w >> 2 | (uint64_t)(prevI << 1 | prevQ) << 62); prevI = (int)(w >> 1 & 1); prevQ = (int)(w & 1); w = d; }
                outWord(w);
            }
        }
        for (; k < n; k++) pathSymbol(I[k], Q[k]);
    }
    bool alignDone = false;
    void serialCoded(float v) {
        if (hypAlign == 1 && !alignDone) { alignDone = true; return; }
        if (!havePending) { pendingSoft = v; havePending = true; return; }
        havePending = false;
        vitPush(pendingSoft, v);
    }

    void symbols(const float* I, const float* Q, size_t n) {
        size_t k = 0;
        if (L.caduBytes == 0) { for (; k < n; k++) special(I[k], Q[k]); return; }
        for (; k < n && !locked; k++) searchSymbol(I[k], Q[k]);
        if (k < n) pathBlock(I + k, Q + k, n - k);
    }
    void searchSymbol(float I, float Q) {
        symI.push_back(I); symQ.push_back(Q);
        const size_t cap = (size_t)frameSyms * 3 + 800;
        // trim in steps of a frame: cutting one symbol off the front each symbol moved the whole buffer every symbol (on noise, where it
        // never locks, that cost more than the rest of the receiver)
        if (symI.size() > cap + (size_t)std::max(frameSyms, 1000)) { const size_t cut = symI.size() - cap; symI.erase(symI.begin(), symI.begin() + (std::ptrdiff_t)cut); symQ.erase(symQ.begin(), symQ.begin() + (std::ptrdiff_t)cut); }
        if (++sinceSearch >= std::max(frameSyms, 1000) && (int)symI.size() >= frameSyms * 2 + 800) { sinceSearch = 0; search(); }
    }

    void search() {
        static const uint32_t kAsmV = xband::kAsm;
        const int np = (int)symI.size();
        const int nT = (L.mod == kXbBpsk || L.mod == kXbOqpsk) ? 4 : 8;
        const int nAl = L.fec == kXbFecConv ? 2 : 1;
        for (int t = 0; t < nT; t++) for (int al = 0; al < nAl; al++) {
            std::vector<int> hits;
            if (L.fec == kXbFecConv) {
                // the encoded sync word, in code bits; the first 6 pairs depend on the bits before the sync
                const uint64_t pat0 = L.nrzm ? encodedAsm(false, true) : encodedAsm(false, false), pat1 = encodedAsm(true, true);
                const uint64_t mask = (1ull << 52) - 1;
                uint64_t w = 0;
                for (int i = 0; i < np; i++) {
                    float a, b;
                    if (L.mod == kXbOqpsk) {
                        // the rails in time order, the sign pattern is the ambiguity (a 90 degree step moves a rail by half a symbol)
                        const float s0 = (t & 1) ? -symI[(size_t)i] : symI[(size_t)i], s1 = (t & 2) ? -symQ[(size_t)i] : symQ[(size_t)i];
                        if (al == 0) { a = s0; b = s1; }
                        else { if (i == 0) { prevSeed_ = s1; continue; } a = prevSeed_; b = s0; prevSeed_ = s1; }
                    } else if (L.mod == kXbBpsk) {
                        if (2 * i + 1 + al >= np) break;
                        a = symI[(size_t)(2 * i + al)]; b = symI[(size_t)(2 * i + 1 + al)];
                        if (t & 1) { a = -a; b = -b; }
                        if (t & 2) std::swap(a, b);
                    } else {
                        float ta, tb; xform(t, symI[(size_t)i], symQ[(size_t)i], ta, tb);
                        if (al == 0) { a = ta; b = tb; }
                        else { if (i == 0) { w = 0; prevSeed_ = tb; continue; } a = prevSeed_; b = ta; prevSeed_ = tb; }
                    }
                    w = w << 2 | (uint64_t)(a > 0) << 1 | (uint64_t)(b > 0);
                    if (i >= 31) {
                        if (::dect2::bits::popcount((uint64_t)((w ^ pat0) & mask)) <= 10) hits.push_back(i);
                        else if (L.nrzm && ::dect2::bits::popcount((uint64_t)((w ^ pat1) & mask)) <= 10) hits.push_back(i);
                    }
                }
                const int wantFrameBits = L.caduBytes * 8;
                int at = -1;
                for (size_t x = 0; x < hits.size() && at < 0; x++) for (size_t y = x + 1; y < hits.size(); y++) if (hits[y] - hits[x] == wantFrameBits) { at = hits[y]; break; }
                if (at < 0) continue;
                if (lockOn(t, al, at + 1 - wantFrameBits)) return;
                continue;
            }
            // uncoded: look for the sync word in the bit stream of this ambiguity (both polarities: the deframer takes care of it)
            int pi = 0, pq = 0, nz = 0;
            uint32_t w = 0;
            std::vector<int> bitHits;
            const int nb = np * (L.mod == kXbBpsk ? 1 : 2);
            bitHits.reserve(64);
            const auto ob = [&](int b, int idx) {
                if (L.nrzm) { const int d = b ^ nz; nz = b; b = d; }
                w = w << 1 | (uint32_t)b;
                const int d0 = ::dect2::bits::popcount((uint32_t)(w ^ kAsmV)), d1 = ::dect2::bits::popcount((uint32_t)(~w ^ kAsmV));
                if (idx >= 31 && (d0 <= 2 || d1 <= 2)) bitHits.push_back(idx);
            };
            for (int i = 0; i < np; i++) {
                if (L.mod == kXbBpsk) { ob(symI[(size_t)i] > 0 ? 1 : 0, i); continue; }
                float ta, tb;
                if (L.mod == kXbOqpsk) { ta = (t & 1) ? -symI[(size_t)i] : symI[(size_t)i]; tb = (t & 2) ? -symQ[(size_t)i] : symQ[(size_t)i]; }
                else xform(t, symI[(size_t)i], symQ[(size_t)i], ta, tb);
                int bi = ta > 0, bq = tb > 0;
                if (L.railDiff) { const int di = bi ^ pi, dq = bq ^ pq; pi = bi; pq = bq; bi = di; bq = dq; }
                ob(bi, 2 * i); ob(bq, 2 * i + 1);
            }
            int at = -1;
            const int fb = L.caduBytes * 8;
            for (size_t x = 0; x < bitHits.size() && at < 0; x++) for (size_t y = x + 1; y < bitHits.size(); y++) if (bitHits[y] - bitHits[x] == fb) { at = bitHits[y]; break; }
            if (at < 0) continue;
            (void)nb;
            if (lockOn(t, 0, (at + 1 - fb) / (L.mod == kXbBpsk ? 1 : 2))) return;
        }
        if (!locked && symI.size() > (size_t)frameSyms * 3) tel.state = std::max(tel.state, 1);
    }
    float prevSeed_ = 0;

    // A hit can be a false one (a wrong pairing of a rate 1/2 BPSK stream looks like the sync word for one frame): replay the buffer and keep the hypothesis only when a frame decoded.
    bool lockOn(int t, int al, int from) {
        hypT = t; hypAlign = al;
        locked = true;
        vit.reset(); def.reset(); havePending = false; alignDone = false; prevI = prevQ = nrzPrev = 0;
        const uint64_t okBefore = tel.blocksOk, hitsBefore = tel.asmHits, badBefore = tel.blocksBad;
        const int np = (int)symI.size();
        int start = std::max(0, from - 200);
        if (L.mod == kXbBpsk && L.fec == kXbFecConv) { start = std::max(0, (from - 200) * 2) + al; alignDone = true; }
        if (start < np) pathBlock(&symI[(size_t)start], &symQ[(size_t)start], (size_t)(np - start));
        const bool good = tel.blocksOk > okBefore || (L.rsI == 0 && tel.asmHits >= hitsBefore + 2);
        if (!good) { locked = false; tel.blocksBad = badBefore; return false; }
        symI.clear(); symQ.clear();
        char b[120];
        snprintf(b, sizeof b, "sync word found, ambiguity %d, pairing %d", t, al);
        tel.phase = b;
        say(b);
        lastFrameT = now();
        return true;
    }

    // ---- frames ----
    void frame(const uint8_t* f) {
        frameTmp.assign(f, f + L.caduBytes);
        tel.asmHits++;
        int e = cadu.decode(frameTmp.data());
        if (e < 0 && P == kXbProbaS) {
            // Proba-1 and Proba-2 are not randomised
            frameTmp.assign(f, f + L.caduBytes);
            XbLink nr = L; nr.derand = false;
            e = xband::Cadu(nr).decode(frameTmp.data());
        }
        if (e < 0) { tel.blocksBad++; tel.state = std::max(tel.state, 2); return; }
        tel.rsCorrected += (uint64_t)e;
        accept();
    }
    void good() { lastFrameT = lastGoodT = now(); goodCfo = dem.currentCfo(); }
    void accept() {
        tel.blocksOk++; tel.state = 3; tel.frameLock = true; good();
        xband::Header h;
        xband::parseHeader(L, frameTmp.data(), h);
        tel.scid = h.scid; tel.vcid = h.vcid;
        tel.vcidFrames[h.vcid & 63]++;
        {
            std::lock_guard<std::mutex> g(store.mu);
            inst.frame(frameTmp.data());
        }
    }

    // Oceansat-2: DQPSK, one bit a symbol, tried with the two rail orders
    wxsat::Deframer osDef[2];
    int osPrev[2] = {0, 0};
    void oceansatFrame(const uint8_t* f) {
        tel.blocksOk++; tel.state = 3; good(); tel.asmHits++;
        std::vector<uint8_t> b(f, f + 92220);
        std::lock_guard<std::mutex> g(store.mu);
        inst.oceansatFrame(b.data());
    }
    xband::KanopusDeframer kan;

    void special(float I, float Q) {
        if (P == kXbDmsp) { def.push(I > 0 ? 1 : 0); tel.frameLock = def.locked(); }
        else if (P == kXbOceansat2) {
            const bool ia = I > 0, ib = Q > 0;
            const int v = ia ? (ib ? 0 : 3) : (ib ? 1 : 2);   // the quadrant, as SatDump's dqpsk_demod
            const int a[2] = {v, ((v & 1) << 1) | (v >> 1)};
            for (int k = 0; k < 2; k++) { const int d = (a[k] - osPrev[k]) & 3; osPrev[k] = a[k]; osDef[k].push((d >> 1) & 1); }
        } else if (P == kXbKanopus) {
            kan.symbol(I >= 0, Q >= 0);
        }
    }
    void dmspFrame(const uint8_t* f) {
        tel.blocksOk++; tel.state = 3; good(); tel.asmHits++;
        std::lock_guard<std::mutex> g(store.mu);
        inst.rawFrame(f);
    }

    // ---- feed ----
    void feed(const cf32* x, size_t n) {
        if (resetReq.exchange(false)) resetState();
        if (clearReq.exchange(false)) { std::lock_guard<std::mutex> g(store.mu); store.clear(); }
        if (!haveRate) { tel.rateTooLow = true; maybePublish(n); return; }
        double e = 0;
        const size_t st = std::max<size_t>(1, n / 64);
        for (size_t i = 0; i < n; i += st) e += (double)x[i].real() * x[i].real() + (double)x[i].imag() * x[i].imag();
        tel.levelDb = (float)(10 * std::log10(std::max(1e-12, e / std::max<size_t>(1, n / st))));
        dem.mayRest = now() - lastGoodT > kStayAwake;
        const bool rested = !dem.acquired;
        dem.feed(x, n, [this](const float* I, const float* Q, size_t k) { symbols(I, Q, k); });
        if (P == kXbKanopus && dem.acquired) { kan.flush(); tel.frameLock = kan.locked(); }
        nIn += (int64_t)n;
        const double t = now();
        if (rested && dem.acquired) lastFrameT = t;   // a wake has the whole of kGiveUp to find its frames
        if (dem.acquired) tel.state = std::max(tel.state, dem.carrierLock() > 0.5f ? 1 : 0);
        if (L.caduBytes == 0 && !def.locked() && P == kXbDmsp && tel.state == 3 && t - lastFrameT > 1) tel.state = 1;
        // counted in frames: on a fast link a second is ten thousand of them, all lost after one slip of the carrier
        if (locked && !def.locked() && t - lastFrameT > std::min(1.0, 40.0 * (double)frameSyms / L.symbolRate)) {
            locked = false; symI.clear(); symQ.clear(); tel.state = dem.carrierLock() > 0.5f ? 1 : 0; tel.frameLock = false;
        }
        // by the sync, not by tel.state: one false sync word on noise left that at 2 and the whole chain ran for ever
        // Frames came a moment ago: the signal is gone or the loops have lost it, and it can be back at any time. The search looks at every
        // block then and takes noise for a line now and then: that must not hold it up either.
        const double wait = t - lastGoodT < kStayAwake ? std::min(0.5, kLost / L.symbolRate) : kGiveUp;
        if (dem.acquired && !holdsSync() && t - lastFrameT > wait) { dem.reacquire(goodCfo); lastFrameT = t; }
        if (dem.idle) { tel.state = 0; tel.frameLock = false; }
        maybePublish(n);
    }

    void pushCaduFrame(const uint8_t* f) {
        if (resetReq.exchange(false)) resetState();
        if (clearReq.exchange(false)) { std::lock_guard<std::mutex> g(store.mu); store.clear(); }
        tel.asmHits++;
        frameTmp.assign(f, f + L.caduBytes);
        int e = cadu.decode(frameTmp.data());
        if (e < 0 && P == kXbProbaS) { frameTmp.assign(f, f + L.caduBytes); XbLink nr = L; nr.derand = false; e = xband::Cadu(nr).decode(frameTmp.data()); }
        if (e < 0) { tel.blocksBad++; tel.state = 2; maybePublish(0); return; }
        tel.rsCorrected += (uint64_t)e;
        accept();
        maybePublish(0);
    }

    // every 0.25 s, and at least every second of signal: a recording read faster than that (DMSP: 3 s in 0.24 s once the receiver got
    // cheaper) kept its first report to the end otherwise
    int64_t lastPubN = 0;
    void maybePublish(size_t) {
        const double now = steadyNowSec();
        if (now - lastPub < 0.25 && !(rate > 0 && (double)(nIn - lastPubN) >= rate)) return;
        lastPub = now; lastPubN = nIn;
        tel.packets = inst.packets();
        tel.lines = inst.lines();
        tel.satName = inst.satName();
        tel.scid = inst.lastScid() >= 0 ? inst.lastScid() : tel.scid;
        tel.cfoHz = dem.currentCfo();
        tel.snrDb = dem.snrDb(); tel.carrierLock = dem.carrierLock(); tel.acqPeak = dem.lastPeak; tel.idleSkipped = dem.skipped;
        tel.symbolRate = L.symbolRate; tel.inputRate = rate;
        tel.dataValid = tel.blocksOk > 0;
        tel.frameLock = tel.frameLock && def.locked();
        tel.constellation = dem.cons;
        tel.seq++;
        {
            std::lock_guard<std::mutex> g(store.mu);
            tel.channels = store.previews(1600);
        }
        std::lock_guard<std::mutex> g(mu);
        pub = tel;
    }

    bool savePlanes(const std::string& folder, std::string* err) const;

    static uint64_t encodedAsm(bool nrz1, bool nrz) {
        hrpt::CcsdsEncoder e;
        uint64_t v = 0;
        int nz = nrz1 ? 1 : 0;
        for (int i = 31; i >= 0; i--) {
            int b = (int)(xband::kAsm >> i & 1);
            if (nrz) { nz ^= b; b = nz; }
            uint8_t a, bb;
            e.push(b, a, bb);
            v = v << 2 | (uint64_t)a << 1 | (uint64_t)bb;
        }
        return v;
    }
};

XbandReceiver::XbandReceiver(int p) : p_(std::make_unique<Impl>(p)) {}
XbandReceiver::~XbandReceiver() = default;
void XbandReceiver::configure(double r) { p_->rate = r; p_->setup(); }
void XbandReceiver::setSignalOffset(double hz) { p_->offset = hz; if (p_->haveRate) p_->dem.setOffset(hz); }
bool XbandReceiver::ready() const { return p_->rate > 0; }
void XbandReceiver::reset() { p_->resetReq = true; }
void XbandReceiver::clearImage() { p_->clearReq = true; }
void XbandReceiver::feed(const cf32* x, size_t n) { p_->feed(x, n); }
bool XbandReceiver::telemetry(XbTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> g(p_->mu);
    if (p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    return true;
}
void XbandReceiver::clearResults() { p_->clearReq = true; }
void XbandReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }
int XbandReceiver::profile() const { return p_->P; }
void XbandReceiver::pushCadu(const uint8_t* cadu) { p_->pushCaduFrame(cadu); }
void XbandReceiver::finish() { p_->vitFlush(); { std::lock_guard<std::mutex> g(p_->store.mu); p_->inst.finish(); } p_->lastPub = 0; p_->maybePublish(0); }
std::vector<uint8_t> XbandReceiver::loopGif(const std::vector<XbProductImage>& frames, int delayCs) const {
    std::vector<xband::XbProduct> v;
    for (const auto& f : frames) { xband::XbProduct p; p.width = f.width; p.height = f.height; p.rgba = f.rgba; v.push_back(std::move(p)); }
    return xband::makeLoopGif(v, delayCs);
}
std::vector<XbProductImage> XbandReceiver::products(int maxWidth) const {
    std::vector<XbProductImage> out;
    std::lock_guard<std::mutex> g(p_->store.mu);
    for (auto& v : xband::makeProducts(p_->store, p_->P, p_->inst.avhrrCal(), maxWidth)) out.push_back({v.name, v.note, v.width, v.height, std::move(v.rgba)});
    return out;
}
bool XbandReceiver::readPlane(int c, int& w, int& h, std::vector<uint16_t>& px) const {
    std::lock_guard<std::mutex> g(p_->store.mu);
    if (c < 0 || c >= p_->store.count()) return false;
    const auto& pl = p_->store.plane(c);
    w = pl.width; h = pl.lines; px = pl.px;
    return true;
}
std::vector<XbProductImage> XbandReceiver::channelImages() const {
    std::vector<XbProductImage> out;
    std::lock_guard<std::mutex> g(p_->store.mu);
    for (int i = 0; i < p_->store.count(); i++) {
        const xband::Plane& pl = p_->store.plane(i);
        if (pl.lines == 0) continue;
        XbProductImage m; m.name = pl.name; m.width = pl.width; m.height = pl.lines;
        // stretch on the data range
        uint32_t lo = 65535, hi = 0;
        for (size_t k = 0; k < pl.px.size(); k += 11) if (pl.px[k]) { lo = std::min<uint32_t>(lo, pl.px[k]); hi = std::max<uint32_t>(hi, pl.px[k]); }
        if (hi <= lo) { lo = 0; hi = 65535; }
        m.rgba.resize((size_t)m.width * m.height);
        for (size_t k = 0; k < m.rgba.size(); k++) {
            const uint32_t v = (uint32_t)std::clamp<int64_t>((int64_t)((pl.px[k] - (int64_t)lo)) * 255 / std::max<int64_t>(1, (int64_t)hi - lo), 0, 255);
            m.rgba[k] = 0xFF000000u | v << 16 | v << 8 | v;
        }
        out.push_back(std::move(m));
    }
    return out;
}

// ---- recordings ---------------------------------------------------------------------------------------------------------------
struct XbFileRunner::Impl {
    std::thread th;
    std::atomic<bool> stop{false}, running{false};
    std::atomic<float> progress{0};
    std::mutex mu;
    std::string status;
    void say(std::string s) { std::lock_guard<std::mutex> g(mu); status = std::move(s); }
};
XbFileRunner::XbFileRunner() : p_(std::make_unique<Impl>()) {}
XbFileRunner::~XbFileRunner() { stop(); }
void XbFileRunner::stop() { p_->stop = true; if (p_->th.joinable()) p_->th.join(); p_->running = false; }
bool XbFileRunner::running() const { return p_->running; }
float XbFileRunner::progress() const { return p_->progress; }
std::string XbFileRunner::status() const { std::lock_guard<std::mutex> g(p_->mu); return p_->status; }

namespace {
enum Sample { kCu8, kCs8, kCs16, kCf32 };
bool sampleFmt(const std::string& ext, Sample& s) {
    if (ext == "cu8" || ext == "u8") { s = kCu8; return true; }
    if (ext == "cs8" || ext == "s8") { s = kCs8; return true; }
    if (ext == "cs16" || ext == "s16" || ext == "sc16") { s = kCs16; return true; }
    if (ext == "cf32" || ext == "fc32" || ext == "c64" || ext == "bin" || ext == "raw") { s = kCf32; return true; }
    return false;
}
std::string lowerExt(const std::string& p) {
    const size_t d = p.rfind('.');
    if (d == std::string::npos) return "";
    std::string e = p.substr(d + 1);
    for (auto& c : e) c = (char)std::tolower((unsigned char)c);
    return e;
}
// A SigMF metadata file: the two fields we need, by plain text search
bool readSigmf(const std::string& meta, Sample& s, double& rate) {
    std::ifstream f(meta);
    if (!f) return false;
    std::string t((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const auto field = [&](const char* k) { const size_t at = t.find(k); if (at == std::string::npos) return std::string(); size_t c = t.find(':', at + strlen(k)); if (c == std::string::npos) return std::string(); c++; while (c < t.size() && (t[c] == ' ' || t[c] == '"')) c++; size_t e = c; while (e < t.size() && t[e] != '"' && t[e] != ',' && t[e] != '}' && t[e] != '\n') e++; return t.substr(c, e - c); };
    const std::string dt = field("core:datatype");
    if (dt.find("cf32") == 0) s = kCf32; else if (dt.find("ci16") == 0 || dt.find("cu16") == 0) s = kCs16; else if (dt.find("ci8") == 0) s = kCs8; else if (dt.find("cu8") == 0) s = kCu8; else return false;
    const std::string sr = field("core:sample_rate");
    rate = sr.empty() ? 0 : std::atof(sr.c_str());
    return true;
}
}

bool XbFileRunner::start(XbandReceiver& rx, const XbFileJob& j, std::string* err) {
    stop();
    p_->stop = false;
    const auto fail = [&](const char* m) { if (err) *err = m; return false; };
    std::string path = j.path;
    std::string ext = lowerExt(path);
    Sample smp = kCs16;
    double rate = j.sampleRate;
    bool isCadu = ext == "cadu";
    int64_t dataOff = 0;
    bool wav = ext == "wav";
    const auto dot = path.rfind('.');
    if (ext == "sigmf-meta" || ext == "sigmf-data") {
        const std::string base = path.substr(0, dot);
        if (!readSigmf(base + ".sigmf-meta", smp, rate)) return fail("cannot read the SigMF metadata");
        path = base + ".sigmf-data";
        if (j.sampleRate > 0) rate = j.sampleRate;
    } else if (!isCadu && !wav) {
        if (!j.format.empty()) { if (!sampleFmt(j.format, smp)) return fail("unknown sample format"); }
        else if (!sampleFmt(ext, smp)) return fail("unknown file type: use .cadu, .wav, .sigmf or raw .cs8/.cu8/.cs16/.cf32 with a sample rate");
    }
    std::ifstream f(path, std::ios::binary);
    if (!f) return fail("cannot open the file");
    f.seekg(0, std::ios::end);
    const int64_t size = (int64_t)f.tellg();
    f.seekg(0);
    if (wav) {
        char h[44];
        f.read(h, 44);
        const int bits = (uint8_t)h[34] | ((uint8_t)h[35] << 8);
        const int fmt = (uint8_t)h[20] | ((uint8_t)h[21] << 8);
        rate = (double)((uint8_t)h[24] | ((uint8_t)h[25] << 8) | ((uint8_t)h[26] << 16) | ((uint32_t)(uint8_t)h[27] << 24));
        smp = bits == 8 ? kCu8 : (fmt == 3 ? kCf32 : kCs16);
        dataOff = 44;
    }
    if (!isCadu && rate <= 0) return fail("this file needs a sample rate");
    p_->running = true;
    p_->progress = 0;
    XbandReceiver* rp = &rx;
    const double r2 = rate, off2 = j.offsetHz;
    const int bytesS = isCadu ? 1 : smp == kCf32 ? 8 : smp == kCs16 ? 4 : 2;
    p_->th = std::thread([this, f = std::move(f), rp, isCadu, smp, r2, off2, size, dataOff, bytesS]() mutable {
        (void)dataOff;
        const XbLink& L = xbLink(rp->profile());
        int64_t done = 0;
        if (isCadu) {
            if (L.caduBytes <= 0) { p_->say("this link has no CADUs"); p_->running = false; return; }
            std::vector<uint8_t> b((size_t)L.caduBytes);
            while (!p_->stop && f.read((char*)b.data(), (std::streamsize)b.size())) {
                rp->pushCadu(b.data());
                done += L.caduBytes;
                p_->progress = (float)done / std::max<int64_t>(1, size);
            }
        } else {
            rp->configure(r2);
            if (off2 != 0) rp->setSignalOffset(off2);
            std::vector<uint8_t> raw((size_t)bytesS << 18);
            std::vector<cf32> buf((size_t)1 << 18);
            while (!p_->stop && f.read((char*)raw.data(), (std::streamsize)raw.size())) {
                for (size_t i = 0; i < buf.size(); i++) {
                    float a, b;
                    const uint8_t* s = &raw[i * bytesS];
                    if (smp == kCu8) { a = (s[0] - 127.5f) / 127.5f; b = (s[1] - 127.5f) / 127.5f; }
                    else if (smp == kCs8) { a = (int8_t)s[0] / 127.f; b = (int8_t)s[1] / 127.f; }
                    else if (smp == kCs16) { a = (int16_t)(s[0] | s[1] << 8) / 32768.f; b = (int16_t)(s[2] | s[3] << 8) / 32768.f; }
                    else { float fv[2]; std::memcpy(fv, s, 8); a = fv[0]; b = fv[1]; }
                    buf[i] = cf32(a, b);
                }
                rp->feed(buf.data(), buf.size());
                done += (int64_t)raw.size();
                p_->progress = (float)done / std::max<int64_t>(1, size);
            }
        }
        rp->finish();
        p_->progress = 1;
        p_->say(p_->stop ? "stopped" : "finished");
        p_->running = false;
    });
    return true;
}

ModeTuning xbandTuning(int p) {
    const XbLink& i = xbLink(p);
    ModeTuning t;
    t.stdMode = i.family + 2; t.id = i.id; t.name = i.name;
    t.minMhz = 1; t.maxMhz = 12000; t.defMhz = i.defMhz;
    t.sampleRate = i.sampleRate; t.basebandHz = 0;
    t.bandwidthMhz = i.symbolRate / 1e6 * 1.4;
    t.minSampleRate = i.minRate;
    return t;
}

} // namespace dect2
