// See wxsat_rx.h. Link parameters from SatDump's pipelines (GPL-3.0, Copyright Aang23 and contributors); code written for OnAir.
#include "dect2/common/bits.h"
#include "dect2/wxsat/wxsat_rx.h"
#include "dect2/wxsat/wxsat_proto.h"
#include "dect2/wxsat/filecast.h"
#include "dect2/dvbs/dvbs_rx.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/scalar_math.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/fir_dot.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/simd.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/dsp/fast_sincos.h"
#include "dect2/elektro/elektro_ggak.h"
#include "dect2/hrpt/hrpt_proto.h"
#include "dect2/meteor/meteor_proto.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstring>
#include <map>
#include <mutex>
#include <vector>

namespace dect2 {

namespace {
using math::kPi;
using cfp = std::complex<float>;
constexpr double kPubSec = 0.1;

// Decimating FIR, complex data, doubled ring
struct FirDec {
    std::vector<float> taps, re, im;
    int pos = 0, n = 0, dec = 1, cnt = 0;
    void design(int ratio, double cutoffNorm /* cycles a sample */) {
        dec = std::max(1, ratio);
        n = std::max(3, 12 * dec + 1);
        taps.assign((size_t)n, 0);
        double sum = 0;
        for (int i = 0; i < n; i++) {
            const double t = i - (n - 1) / 2.0;
            const double s = t == 0 ? 2 * cutoffNorm : std::sin(2 * kPi * cutoffNorm * t) / (kPi * t);
            const double w = 0.54 - 0.46 * std::cos(2 * kPi * i / (n - 1));
            taps[(size_t)i] = (float)(s * w);
            sum += taps[(size_t)i];
        }
        for (auto& v : taps) v /= (float)sum;
        re.assign((size_t)n * 2, 0); im.assign((size_t)n * 2, 0);
        pos = 0; cnt = 0;
    }
    void clear() { std::fill(re.begin(), re.end(), 0.f); std::fill(im.begin(), im.end(), 0.f); pos = 0; cnt = 0; }
    bool push(cfp x, cfp& out) {
        pos = (pos == 0 ? n : pos) - 1;
        re[(size_t)pos] = re[(size_t)pos + n] = x.real();
        im[(size_t)pos] = im[(size_t)pos + n] = x.imag();
        if (++cnt < dec) return false;
        cnt = 0;
        float a = 0, b = 0;
        const float* r = &re[(size_t)pos], *i2 = &im[(size_t)pos];
        for (int k = 0; k < n; k++) { a += taps[(size_t)k] * r[k]; b += taps[(size_t)k] * i2[k]; }
        out = {a, b};
        return true;
    }
};

// The same filter over blocks: the last n - 1 samples stay in front of the new ones, one dot product (firDot) for each output
struct FirBlock {
    std::vector<float> h2;
    std::vector<cfp> hist;
    int n = 0, dec = 1;
    size_t next = 0;   // where in hist the filter of the next output starts
    void design(int ratio, double cutoffNorm) {
        FirDec f; f.design(ratio, cutoffNorm);   // symmetric: the order of the samples does not matter
        n = f.n; dec = f.dec;
        h2 = firDoubleTaps(f.taps.data(), n);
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

enum Mod { Pm, Bpsk, Qpsk };

void loopGains(double bl, double zeta, double& a, double& b) {
    const double w = bl / (zeta + 1.0 / (4 * zeta));
    const double d = 1 + 2 * zeta * w + w * w;
    a = 4 * zeta * w / d; b = 4 * w * w / d;
}

// The receiver of all the links: the radio's samples are mixed in blocks; the matched filter (dsp::StrobeBank) runs only at the two strobes of
// a symbol; the clock and carrier loops take blocks of eight symbols (the carrier of the phase modulated links: eight samples, before the filter).
class Demod {
public:
    static constexpr int M = 8;           // symbols a block
    double inRate = 0, sym = 0, offsetHz = 0, decRate = 0;
    Mod mod = Bpsk;
    bool acquired = false;
    double cfoCoarse = 0;
    float agc = 1, carrierLock = 0;
    // No-signal gate (the wide links): when the acquisition finds no line (under kLineMin) the demodulator stays off and the next kGateSkip
    // blocks of input go by before another look. White noise peaks at about 10 times the mean, a signal at 0 dB Es/N0 at 2000 and more.
    // The line has to stand out from the bins around it as well (shaped noise has a hump, not a line), and must not come from a steady
    // carrier. A look that wakes the demodulator without a frame sync within kGiveUp ends in a rest, longer each time up to kRestMax.
    bool lineGate = false;
    // The rest on noise of the other links, set before configure(): every kLookEvery blocks of input one look for the line, the samples in
    // between are kept. A look that finds it goes back through them to where the signal began, and the demodulator starts there.
    bool rests = false;
    uint64_t wokeAt = 0;                  // rests: `seen` when the demodulator was last started
    bool synced = false;                  // set by the owner while it holds the frame sync
    uint64_t seen = 0;                    // input samples up to the end of the chunk in work, counted from configure()
    uint64_t gateSkipped = 0;             // input samples let go by (tests)
    std::vector<std::pair<float, float>> cons;
    size_t consPos = 0;
    double acqPeak = 0;

    void configure(double rate, double symbolRate, Mod m, double alpha) {
        inRate = rate; sym = symbolRate; mod = m;
        int ratio = (int)std::floor(rate / (4.0 * sym));
        if (ratio < 2) ratio = 1;
        ratio_ = ratio;
        decRate = rate / ratio;
        if (ratio > 1) fir_.design(ratio, 0.5 / ratio * 0.95);
        spsNom_ = decRate / sym;
        seen = drained_ = 0;
        bank_.design((std::max(4, (int)std::ceil(4 * spsNom_)) + 1) & ~1, [&](double t) { return dsp::rrc(t / spsNom_, alpha); });
        h1_.resize(bank_.h2.size() / 2);
        for (size_t k = 0; k < h1_.size(); k++) h1_[k] = bank_.h2[2 * k];
        // loop bandwidths per symbol
        loopGains(m == Pm ? 0.004 * (spsNom_ / 4.0) : 0.005, 0.707, cA_, cB_);
        const double carrierBl = 0.005, clockBl = m == Bpsk ? 0.003 : 0.006;   // BPSK has no error correction: every bit of jitter shows in its frames
        loopGains(clockBl, 0.9, tA_, tB_);
        for (int k = 0; k < 2; k++) {   // the calmer loops of a link that holds its frame sync (lineGate): Settle, then Steady
            const double by = k == 0 ? kSettleBy : kSteadyBy;
            loopGains(carrierBl / by, 0.707, calm_[k].cA, calm_[k].cB);
            loopGains(clockBl / by, 0.9, calm_[k].tA, calm_[k].tB);
        }
        resetAll();
        gate_ = false;
        for (const double w : {0.25, 0.15, 0.075}) if (rests && m == Qpsk && !gate_) { floorWidth_ = w; gate_ = humpShows(alpha); }
    }
    void setOffset(double hz) { if (hz != offsetHz) heldHz_ = NAN; offsetHz = hz; updateStep(); }
    void resetAll() {
        fir_.clear(); in_.clear(); mixer_.ph = 0;
        hold_.clear(); holdLen_ = blockIn();
        skip_ = 0; rests_ = 0; synced = false;
        reacquire();
        agc = 0.1f; carrierLock = 0; meanAbs_ = 0; varAbs_ = 0; acqPeak = 0;
        cons.clear(); consPos = 0;
    }
    // A good frame: the carrier is where the loop has it. From then on the loop stays within kHoldBy of the symbol rate (kHoldHz for the slow
    // links: the Doppler shift moves on between two frames) around it, until another
    // search: on the noise of a fade it wanders off, and the frames after the fade are lost until it is back.
    void goodFrame() { const double f = currentCfo(); heldHz_ = std::isnan(heldHz_) ? f : heldHz_ + 0.25 * (f - heldHz_); }
    void reacquire() { heldHz_ = NAN; acquired = false; acq_.clear(); acq_.reserve(kAcq + kChunk); cfoCoarse = 0; updateStep(); startTracking(); holdLen_ = blockIn(); }
    double currentCfo() const { return cfoCoarse + freq_ * decRate / (2 * kPi); }
    float snrDb() const { return meanAbs_ == 0 && varAbs_ == 0 ? 0.f : 10.f * (float)std::log10(std::max(1e-3f, meanAbs_ * meanAbs_ / std::max(1e-6f, 2 * varAbs_))); }

    // sink(I, Q): M symbols. The work goes in chunks of kChunk input samples counted from the start, whatever sizes the caller has.
    template<class S> void feed(const cf32* x, size_t n, S&& sink) {
        for (size_t i = 0; i < n;) {
            if (skip_) {   // the gate: no signal, this stretch goes by (it starts and ends between two chunks)
                const size_t k = (size_t)std::min<uint64_t>(skip_, n - i);
                skip_ -= k; gateSkipped += k; seen += k; i += k;
                continue;
            }
            if (rests && !acquired) {
                if (!in_.empty()) { hold_.insert(hold_.end(), in_.begin(), in_.end()); in_.clear(); }   // began before the last search was given up
                const size_t k = std::min(n - i, holdLen_ - hold_.size());
                hold_.insert(hold_.end(), x + i, x + i + k);
                i += k; seen += k;
                if (hold_.size() == holdLen_ && !wake(sink)) {
                    // nothing there: a signal that began in the last block shows in the next look
                    const size_t keep = blockIn(), gone = hold_.size() - keep;
                    gateSkipped += gone;
                    hold_.erase(hold_.begin(), hold_.begin() + (std::ptrdiff_t)gone);
                    holdLen_ = kLookEvery * keep;
                }
                continue;
            }
            if (in_.empty() && n - i >= kChunk) { seen += kChunk; chunk(x + i, sink); i += kChunk; continue; }
            const size_t k = std::min(n - i, kChunk - in_.size());
            in_.insert(in_.end(), x + i, x + i + k);
            i += k; seen += k;
            if (in_.size() == kChunk) { chunk(in_.data(), sink); in_.clear(); }
        }
    }

    // The end of a recording: what waits for a whole chunk, and in the filters' reach, comes out (`more`: symbols the decoder behind needs to
    // finish its last frame). The meters stay as they were, and the clock of the input does too.
    template<class S> void drain(int more, S&& sink) {
        if (rests && !acquired && hold_.size() > blockIn()) wake(sink);   // what a rest still holds
        if (!acquired || skip_ || seen == drained_) return;
        const float g = agc, lock = carrierLock, mean = meanAbs_, var = varAbs_;
        const auto points = cons;
        const uint64_t at = seen;
        const size_t at2 = consPos;
        const size_t zeros = (size_t)((2 * bank_.half + (more + 2 * M + (lineGate ? kLong : 0)) * spsNom_ + fir_.n) * ratio_);
        const std::vector<cf32> none(((in_.size() + zeros) / kChunk + 1) * kChunk - in_.size(), cf32(0, 0));
        // only the symbols the input still holds: a frame cut short must not be filled up with nothing
        const double held = (double)(buf_.size() + pm_.size()) + (double)(in_.size() + (size_t)fir_.n / 2) / ratio_ - pos_;
        int64_t left = (int64_t)(held / sps_ + 0.5) + more;
        feed(none.data(), none.size(), [&](const float* I, const float* Q) { if (left > 0) sink(I, Q); left -= M; });
        agc = g; carrierLock = lock; meanAbs_ = mean; varAbs_ = var; cons = points; consPos = at2;
        seen = drained_ = at;
    }

private:
    static constexpr size_t kChunk = 1024;
    static constexpr double kHoldBy = 0.0015, kHoldHz = 300;
    static constexpr int kAcqLog = 15, kAcq = 1 << kAcqLog;
    static constexpr double kLineMin = 40;
    static constexpr double kRestLine = 18;    // the same for a link that rests: noise alone gets there once in a thousand looks
    static constexpr size_t kLookEvery = 12;
    static constexpr int kGateSkip = 7;
    // Before the matched filters of a QPSK link that rests: a coarse power spectrum of the block. A signal is a hump of its symbol rate's width, 2 to 3
    // times the noise beside it at the weakest that decodes; without one of kHumpMin the filters do not run. kPieces short transforms, evenly over the
    // block up to its end. Nothing is learnt from one look for the next.
    static constexpr int kPieces = 16, kPieceLog = 10;
    static constexpr double kHumpMin = 1.5, kHumpSure = 1.8;   // kHumpSure: what a signal at 1 dB Es/N0 has to give, or the spectrum is not asked at all
    static constexpr double kHumpSpan = 0.4;                   // of the rate after the decimation, to each side: a radio's own filter falls off beyond
    // Before the whole look a quick one at its first kQuick samples: noise has no line of kQuickMin there (three looks in a thousand do, the whole
    // look then decides), a signal at 0 dB Es/N0 one of 250. It is so cheap that it comes twice as often: every kQuickEvery blocks of kAcq.
    static constexpr int kQuickLog = 12, kQuick = 1 << kQuickLog, kQuickEvery = 4;
    static constexpr float kQuickMin = 14;
    // A link with the line gate that holds its frame sync. The first sync word may be found while the clock still settles, or by chance: nothing
    // changes for kProven symbols, five frames, by when a wrong one is given up. Up to kSettled the loops are kSettleBy times narrower, then the clock and
    // the carrier are measured on the first eight of every kLong symbols only, with loops kSteadyBy times narrower (twice as much as the
    // symbols are fewer: no more bit errors than with all of them; still 6 kHz and more), and of the other symbols only the real part is worked out.
    static constexpr int kLong = 64, kProven = 5 * 8192, kSettled = kProven + 8192;
    static constexpr double kSettleBy = 4, kSteadyBy = 16;
    struct Gains { double cA = 0, cB = 0, tA = 0, tB = 0; };
    Gains calm_[2];
    int held_ = 0;                        // symbols since the frame sync, up to kSettled
    std::vector<float> h1_;               // the taps of bank_, once each
    std::vector<float> turnedRe_, turnedIm_;
    static constexpr double kGiveUp = 0.04, kRestMax = 0.16;   // s
    static constexpr double kPmStep = 0.02;    // phase modulation: the most the carrier may turn a sample before the mixer takes it over (rad)
    static constexpr double kAcqStep = 0.15;   // of the symbol rate
    static constexpr float kAbsurd = 1e8f;
    static constexpr float kClip = 4;          // times the median amplitude
    uint64_t skip_ = 0, since_ = 0;       // since_: input samples since the last frame sync
    int rests_ = 0;
    bool sawLine_ = false;                // the last search saw a line, before the steady carriers were taken out
    uint64_t drained_ = 0;                // seen at the last drain
    std::vector<cfp> in_, clean_, mixed_, acq_, buf_;   // buf_: the samples the clock has not passed yet, with the filter's reach before them
    std::vector<cf32> hold_;              // rests: the input since the block before the last look, whole blocks when a look is due
    size_t holdLen_ = 0;
    bool gate_ = false;                   // the power spectrum decides whether the matched filters look
    double floorWidth_ = 0.25;            // of the symbol rate: the stretch that stands for the noise beside a signal, as wide as the room there
    std::vector<float> outI_, outQ_;
    FirBlock fir_;
    dsp::StrobeBank bank_;
    dsp::BlockMixer mixer_;
    int ratio_ = 1;
    double spsNom_ = 2, sps_ = 2, cA_ = 0.01, cB_ = 1e-4, tA_ = 0, tB_ = 0;
    double heldHz_ = NAN;                 // the carrier at the last good frames; not a number: none since the search
    double phase_ = 0, freq_ = 0;         // the carrier at pos_ (phase modulation: at the next sample) and its step a sample
    double pos_ = 0;                      // where in buf_ the next mid-symbol strobe is
    float lastRe_ = 0, lastIm_ = 0;
    float meanAbs_ = 0, varAbs_ = 0;
    std::vector<cfp> pm_;                 // phase modulation: samples that wait for a block of eight
    void updateStep() { mixer_.set(inRate > 0 ? -2 * kPi * (offsetHz + cfoCoarse) / inRate : 0); }
    void startTracking() {
        buf_.assign((size_t)bank_.half, cfp(0, 0)); pm_.clear();
        phase_ = 0; freq_ = 0; sps_ = spsNom_; pos_ = bank_.half + spsNom_ / 2;
        lastRe_ = lastIm_ = 0; since_ = 0; held_ = 0;
    }

    size_t blockIn() const { return (size_t)kAcq * (size_t)ratio_; }   // input samples of one look

    int pieceLog() const { int l = kPieceLog; while ((1 << (l - kPieceLog)) < ratio_ && l < kAcqLog) l++; return l; }
    // The highest stretch of a power spectrum of the input (a quarter of the symbol rate wide) against its lowest (floorWidth_ wide), around
    // the offset. A single bin counts for three times the median at most: a steady carrier is no hump.
    double hump(const std::vector<float>& pow) const {
        const int n = (int)pow.size(), half = (int)(kHumpSpan * decRate / inRate * n), count = 2 * half + 1;
        const int64_t mid = std::llround(offsetHz / inRate * n);
        std::vector<float> p((size_t)count);
        for (int k = 0; k < count; k++) p[(size_t)k] = pow[(size_t)(((mid + k - half) % n + n) % n)];
        std::vector<float> q = p;
        std::nth_element(q.begin(), q.begin() + half, q.end());
        const float most = 3 * q[(size_t)half];
        std::vector<double> sum((size_t)count + 1, 0.0);
        for (int k = 0; k < count; k++) sum[(size_t)k + 1] = sum[(size_t)k] + std::min(p[(size_t)k], most);
        const int wide = std::clamp((int)(0.25 * sym / inRate * n), 1, count), thin = std::clamp((int)(floorWidth_ * sym / inRate * n), 1, count);
        double high = 0, low = 1e300;
        for (int k = 0; k + wide <= count; k++) high = std::max(high, (sum[(size_t)(k + wide)] - sum[(size_t)k]) / wide);
        for (int k = 0; k + thin <= count; k++) low = std::min(low, (sum[(size_t)(k + thin)] - sum[(size_t)k]) / thin);
        return high > 0 ? high / std::max(low, 1e-9 * high) : 0;
    }
    // Does a weak signal stand out of the spectrum at this rate, wherever in the range of the search it is? At a low rate it fills the band.
    bool humpShows(double alpha) const {
        const int n = 1 << pieceLog();
        const double maxHz = 0.45 * decRate / 4;
        std::vector<float> pow((size_t)n);
        for (const double at : {-maxHz, 0.0, maxHz}) {
            for (int k = 0; k < n; k++) {
                const double f = std::fabs(std::remainder((double)k / n * inRate - offsetHz - at, inRate)) / sym, a = (1 - alpha) / 2, b = (1 + alpha) / 2;
                pow[(size_t)k] = (float)(1 + 1.26 * (f <= a ? 1 : f >= b ? 0 : 0.5 + 0.5 * std::cos(kPi * (f - a) / alpha)));
            }
            if (hump(pow) < kHumpSure) return false;
        }
        return true;
    }
    // Could there be a signal in this block of input?
    bool humpIn(const cf32* x) const {
        const int lg = pieceLog(), n = 1 << lg;
        const size_t every = blockIn() / kPieces;
        const auto power = [](cfp c) { const float p = std::norm(c); return p < kAbsurd * kAbsurd ? p : 0.f; };   // not a number: nothing, as in front()
        // impulses: no sample counts more than a few times the median
        std::vector<float> some;
        some.reserve(1024);
        for (size_t i = 0; i < 1024; i++) some.push_back(power(x[i * (blockIn() / 1024)]));
        std::nth_element(some.begin(), some.begin() + 512, some.end());
        const float most = some[512] > 0 ? kClip * kClip * some[512] : kAbsurd * kAbsurd;
        const std::vector<float>& win = hann();
        std::vector<float> re((size_t)n), im((size_t)n), pow((size_t)n, 0.f);
        for (size_t s = 0; s < (size_t)kPieces; s++) {
            const cf32* v = x + (s + 1) * every - n;
            for (int i = 0; i < n; i++) {
                const float p = power(v[i]);
                const float g = p > most ? std::sqrt(most / p) : 1.f;
                const cfp c = p > 0 ? cfp(v[i]) * (g * win[(size_t)i << (kAcqLog - lg)]) : cfp(0, 0);
                re[(size_t)i] = c.real(); im[(size_t)i] = c.imag();
            }
            fftSplit(re.data(), im.data(), lg, false);
            for (int i = 0; i < n; i++) pow[(size_t)i] += re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        }
        return hump(pow) >= kHumpMin;
    }

    // One look at a block of input, on its own: the mixer and the filter start anew
    bool lookAt(const cf32* x, double& hz) {
        if (gate_ && !humpIn(x)) { acqPeak = 0; return false; }
        cfoCoarse = 0; updateStep(); mixer_.ph = 0; fir_.clear(); acq_.clear();
        for (size_t i = 0; i < blockIn(); i += kChunk) front(x + i, acq_);
        double tuned = 0;
        Line l;
        const bool found = search(kRestLine, l, tuned);
        acqPeak = l.peak;
        hz = lineHz(l, tuned);
        acq_.clear();
        return found;
    }
    // Is there a signal in the last block of hold_? Then all of hold_ from a block before the first one that shows the same line goes through
    // the demodulator, and hold_ is empty.
    template<class S> bool wake(S&& sink) {
        const size_t one = blockIn(), end = hold_.size();
        double hz = 0, at = 0;
        if (!lookAt(&hold_[end - one], hz)) { cfoCoarse = 0; updateStep(); return false; }
        const double peak = acqPeak;
        size_t from = end - one;
        for (size_t b = 0; b + one < end; b += one) if (lookAt(&hold_[b], at) && std::fabs(at - hz) < 0.002 * sym) { from = b; break; }
        from -= std::min(from, one);
        acqPeak = peak;
        cfoCoarse = hz; updateStep(); mixer_.ph = 0; fir_.clear();
        startTracking();
        acquired = true;
        std::vector<cf32> v;
        v.swap(hold_);
        gateSkipped += from;
        const uint64_t now = seen;
        wokeAt = now;
        for (size_t i = from; i < end; i += kChunk) { seen = now - (end - i) + kChunk; chunk(&v[i], sink); }
        seen = now;
        v.clear(); hold_.swap(v);         // keeps its memory
        return true;
    }

    // The front of the receiver: a chunk of input, mixed and decimated, goes to the end of `to`
    void front(const cf32* x, std::vector<cfp>& to) {
        const float* v = reinterpret_cast<const float*>(x);
        int bad = 0;
        for (size_t k = 0; k < 2 * kChunk; k++) bad |= (int)!(std::fabs(v[k]) < kAbsurd);
        if (bad) {   // not a number, or a size no radio gives: counts as nothing
            clean_.assign(x, x + kChunk);
            for (auto& c : clean_) if (!(std::fabs(c.real()) < kAbsurd && std::fabs(c.imag()) < kAbsurd)) c = cfp(0, 0);
            x = clean_.data();
        }
        if (ratio_ == 1) { const size_t at = to.size(); to.resize(at + kChunk); mixer_.mix(x, kChunk, to.data() + at); }
        else { mixed_.resize(kChunk); mixer_.mix(x, kChunk, mixed_.data()); fir_.block(mixed_.data(), kChunk, to); }
    }

    template<class S> void chunk(const cf32* x, S&& sink) {
        front(x, !acquired ? acq_ : mod == Pm ? pm_ : buf_);
        if (!acquired && lineGate && acq_.size() == (size_t)kQuick && !quickLine()) {
            acq_.clear(); acqPeak = 0; rests_ = 0;
            skip_ = (uint64_t)(kQuickEvery * kAcq - kQuick) * (uint64_t)ratio_;
            return;
        }
        if (!acquired) { if (acq_.size() >= (size_t)kAcq) { acquire(); acq_.clear(); } return; }
        if (mod == Pm) { recentre(pm_, 0, kPmStep); carrierPm(); } else recentre(buf_, pos_, 0.001 * 2 * kPi / spsNom_);
        size_t n = 0;
        const size_t most = (size_t)((double)buf_.size() / (spsNom_ * 0.99)) + 2 * M;
        if (outI_.size() < most) { outI_.resize(most); outQ_.resize(most); }
        if (!lineGate || !synced) held_ = 0;
        const bool steady = held_ >= kSettled;
#if defined(DECT2_X86_DISPATCH)
        if (cpuHasAvx2()) n = steady ? steadyAvx2() : trackAvx2(); else
#endif
        n = steady ? steadyBody() : trackBody();
        if (lineGate && synced && !steady) held_ += (int)n;
        if (!std::isnan(heldHz_)) {
            const double by = std::max(kHoldBy * sym, kHoldHz);
            freq_ = (std::clamp(currentCfo(), heldHz_ - by, heldHz_ + by) - cfoCoarse) * 2 * kPi / decRate;
        }
        for (size_t k = 0; k < n; k += M) sink(&outI_[k], &outQ_[k]);
        const int64_t cut = std::clamp<int64_t>((int64_t)pos_ - bank_.half - 1, 0, (int64_t)buf_.size());
        buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)cut);
        pos_ -= (double)cut;
        if (!lineGate) return;
        if (synced) { since_ = 0; rests_ = 0; return; }
        since_ += kChunk;
        if ((double)since_ < kGiveUp * inRate) return;
        skip_ = (uint64_t)(std::min(kGiveUp * (double)(1 << rests_), kRestMax) * inRate);
        rests_ = std::min(rests_ + 1, 4);
        reacquire();
    }

    static const std::vector<float>& hann() {
        static const std::vector<float> w = [] { std::vector<float> h((size_t)kAcq); for (int i = 0; i < kAcq; i++) h[(size_t)i] = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / kAcq); return h; }();
        return w;
    }
    // Is there anything like a line in the square of the first kQuick samples of acq_?
    bool quickLine() const {
        const std::vector<float>& win = hann();
        std::vector<float> re((size_t)kQuick), im((size_t)kQuick);
        const float* v = reinterpret_cast<const float*>(acq_.data());
        for (int i = 0; i < kQuick; i++) {
            const float a = v[2 * i], b = v[2 * i + 1], g = win[(size_t)(i * (kAcq / kQuick))] / std::max(1e-24f, a * a + b * b);
            re[(size_t)i] = (a * a - b * b) * g; im[(size_t)i] = 2 * a * b * g;
        }
        fftSplit(re.data(), im.data(), kQuickLog, false);
        float most = 0; double total = 0;
        for (int i = 0; i < kQuick; i++) { const float p = re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i]; total += p; most = std::max(most, p); }
        return (double)most * kQuick >= kQuickMin * total;
    }
    struct Line { int bin = 0; double peak = 0, local = 0, delta = 0; };   // the strongest bin, against the mean of the range and of the bins around it
    static Line strongest(const std::vector<float>& pow, int maxBin) {
        constexpr int N = kAcq, kGuard = 16, kNear = 256;
        const auto at = [&](int k) { return pow[(size_t)((k + 2 * N) % N)]; };
        Line l; float bv = 0; double total = 0, near = 0;
        for (int k = -maxBin; k <= maxBin; k++) { const float v = at(k); total += v; if (v > bv) { bv = v; l.bin = k; } }
        for (int d = kGuard + 1; d <= kNear; d++) near += at(l.bin - d) + at(l.bin + d);
        l.peak = bv / std::max(1e-9, total / (2 * maxBin + 1));
        l.local = bv / std::max(1e-9, near / (2 * (kNear - kGuard)));
        const float a = at(l.bin - 1), b = at(l.bin + 1);
        const double d = 2 * bv - a - b;
        l.delta = d > 0 ? 0.5 * (b - a) / d : 0;
        return l;
    }
    static void spectrum(std::vector<float>& re, std::vector<float>& im, std::vector<float>& pow) {
        fftSplit(re.data(), im.data(), kAcqLog, false);
        for (int i = 0; i < kAcq; i++) pow[(size_t)i] = re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
    }
    // The line of the samples' power law (each sample with the size taken off: limits strong interference)
    Line look(const std::vector<cfp>& src, int mult, int maxBin, std::vector<float>& re, std::vector<float>& im, std::vector<float>& pow) const {
        const std::vector<float>& win = hann();
        const float* v = reinterpret_cast<const float*>(src.data());
        for (int i = 0; i < kAcq; i++) {
            float a = v[2 * i], b = v[2 * i + 1];
            const float g = 1.f / std::max(1e-12f, std::sqrt(a * a + b * b));
            a *= g; b *= g;
            for (int m = mult; m > 1; m /= 2) { const float t = a * a - b * b; b = 2 * a * b; a = t; }
            re[(size_t)i] = a * win[(size_t)i]; im[(size_t)i] = b * win[(size_t)i];
        }
        spectrum(re, im, pow);
        return strongest(pow, maxBin);
    }
    // Takes the steady carriers (a DC spike, an interferer) out of the search block; true when there was one
    bool notch(std::vector<cfp>& s, std::vector<float>& re, std::vector<float>& im, std::vector<float>& pow) const {
        constexpr int N = kAcq;
        const std::vector<float>& win = hann();
        // an impulse would come out of this spread over the whole block, over the signal: no sample counts more than a few times the median
        for (int i = 0; i < N; i++) pow[(size_t)i] = std::norm(s[(size_t)i]);
        std::nth_element(pow.begin(), pow.begin() + N / 2, pow.end());
        const float most = kClip * kClip * pow[(size_t)N / 2];
        for (cfp& c : s) { const float p = std::norm(c); if (p > most) c *= std::sqrt(most / p); }
        for (int i = 0; i < N; i++) { re[(size_t)i] = s[(size_t)i].real() * win[(size_t)i]; im[(size_t)i] = s[(size_t)i].imag() * win[(size_t)i]; }
        spectrum(re, im, pow);
        bool any = false;
        for (int t = 0; t < 4; t++) {
            const Line l = strongest(pow, N / 2 - 1);
            if (l.local < kLineMin) break;
            any = true;
            for (int d = -16; d <= 16; d++) { const size_t k = (size_t)((l.bin + d + 2 * N) % N); re[k] = im[k] = pow[k] = 0; }
        }
        if (!any) return false;
        fftSplit(re.data(), im.data(), kAcqLog, true);
        for (int i = 0; i < N; i++) s[(size_t)i] = cfp(re[(size_t)i], im[(size_t)i]);
        return true;
    }

    double lineHz(const Line& l, double tuned) const { return tuned + (l.bin + l.delta) * decRate / kAcq / (mod == Pm ? 1 : mod == Bpsk ? 2 : 4); }

    // The line of the block in acq_; tuned: the middle of the matched filter that showed it (Hz). True when it stands out by `least` (0: always).
    bool search(double least, Line& l, double& tuned) {
        constexpr int N = kAcq;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N);
        const int mult = mod == Pm ? 1 : mod == Bpsk ? 2 : 4;
        const double maxHz = mod == Pm ? std::min(0.45 * decRate, 0.45 * sym) : 0.45 * decRate / mult;
        const int maxBin = (int)(maxHz * mult / decRate * N);
        const auto strong = [&] {
        l = Line{}; tuned = 0;
        if (mod == Qpsk) {
            // The matched filter first: the fourth power works on the noise of the whole band otherwise. One filter for each kAcqStep of the
            // symbol rate over the range (a filter at the centre alone cuts a signal that is far off), each looks for the line around its own middle.
            const double step = kAcqStep * sym;
            const int side = std::max(0, (int)std::ceil(maxHz / step - 0.5)), near = (int)(0.6 * step * mult / decRate * N);
            std::vector<cfp> pad((size_t)(N + 2 * bank_.half), cfp(0, 0)), out((size_t)N);
            for (int t = -side; t <= side; t++) {
                dsp::BlockMixer turn;
                turn.set(-2 * kPi * t * step / decRate);
                turn.mix(acq_.data(), (size_t)N, &pad[(size_t)bank_.half]);
                for (int i = 0; i < N; i++) { float a, b; bank_.at(pad.data(), (int64_t)(i + bank_.half) * dsp::StrobeBank::kPhases, a, b); out[(size_t)i] = cfp(a, b); }
                const Line x = look(out, mult, near, re, im, pow);
                if (x.peak > l.peak) { l = x; tuned = t * step; }
            }
        } else l = look(acq_, mult, maxBin, re, im, pow);
        return l.peak >= least && l.local >= least;
        };
        sawLine_ = strong();
        if (least <= 0 || !sawLine_) return least <= 0;
        // a steady carrier has a line in every power: the line of a signal is still there without it (phase modulation: the carrier is the line)
        return mod == Pm || !notch(acq_, re, im, pow) || strong();
    }

    void acquire() {
        double tuned = 0;
        Line l;
        const bool found = search(lineGate ? kLineMin : 0, l, tuned);
        if (lineGate && !found) {   // nothing there: look again later
            if (!sawLine_) rests_ = 0;
            acqPeak = l.peak;
            skip_ = (uint64_t)kGateSkip * kAcq * (uint64_t)ratio_;
            return;
        }
        acqPeak = l.peak;
        if (acqPeak > 6) cfoCoarse += lineHz(l, tuned);
        updateStep();
        startTracking();
        acquired = true;
    }

    typedef float V4f __attribute__((vector_size(16)));
    typedef int32_t V4i __attribute__((vector_size(16)));
    static inline __attribute__((always_inline)) V4f load4(const float* p) { V4f v; std::memcpy(&v, p, 16); return v; }
    static inline __attribute__((always_inline)) V4f pick(V4i m, V4f a, V4f b) { return (V4f)((m & (V4i)a) | (~m & (V4i)b)); }

    // Phase modulation: the residual carrier is followed on the samples, in blocks of eight; what the matched filter gets is the sine of the phase
    void carrierPm() {
        const size_t blocks = pm_.size() / M, at = buf_.size();
        buf_.resize(at + blocks * M);
        static constexpr float kStep[M] = {0, 1, 2, 3, 4, 5, 6, 7};
        for (size_t b = 0; b < blocks; b++) {
            const float* v = reinterpret_cast<const float*>(&pm_[b * M]);
            float* o = reinterpret_cast<float*>(&buf_[at + b * M]);
            const cfp base = FastSinCos::get().polar(1.f, -phase_);
            const float br = base.real(), bi = base.imag(), dw = (float)-freq_;
            float e[M], l[M];
            for (int k = 0; k < M; k += 4) {   // four samples at a time: the compilers leave this loop scalar
                const V4f w = dw * load4(kStep + k), w2 = w * w, c = 1 - w2 * (0.5f - w2 * (1.f / 24)), s = w * (1 - w2 * (1.f / 6 - w2 * (1.f / 120)));
                const V4f tr = br * c - bi * s, ti = br * s + bi * c;
                const V4f v0 = load4(v + 2 * k), v1 = load4(v + 2 * k + 4);
                const V4f re = __builtin_shufflevector(v0, v1, 0, 2, 4, 6), im = __builtin_shufflevector(v0, v1, 1, 3, 5, 7);
                const V4f x = re * tr - im * ti, y = re * ti + im * tr, none = {};
                const V4f out0 = __builtin_shufflevector(y, none, 0, 4, 1, 5), out1 = __builtin_shufflevector(y, none, 2, 6, 3, 7);
                std::memcpy(o + 2 * k, &out0, 16); std::memcpy(o + 2 * k + 4, &out1, 16);
                // atan2(y, x), within 0.0003
                const V4f ax = (V4f)((V4i)x & 0x7fffffff), ay = (V4f)((V4i)y & 0x7fffffff), hi = pick(ax > ay, ax, ay), lo = pick(ax > ay, ay, ax);
                const V4f q = lo / (hi + 1e-20f), z = q * q;
                V4f r = ((-0.0464964749f * z + 0.15931422f) * z - 0.327622764f) * z * q + q;
                r = pick(ay > ax, (float)(kPi / 2) - r, r);
                r = pick(x < none, (float)kPi - r, r);
                r = pick(y < none, -r, r);
                const V4f part = x * x / (x * x + y * y + 1e-30f);
                std::memcpy(e + k, &r, 16); std::memcpy(l + k, &part, 16);
            }
            float es = 0, ls = 0;
            for (int k = 0; k < M; k++) { es += e[k]; ls += l[k]; }
            carrierLock += 0.0005f * (ls - M * carrierLock);
            phase_ = phase_ + M * freq_ + cA_ * 0.5 * es;
            if (std::fabs(phase_) > 2 * kPi) phase_ = std::remainder(phase_, 2 * kPi);
            else if (phase_ > kPi) phase_ -= 2 * kPi;   // exact, as the remainder is
            else if (phase_ < -kPi) phase_ += 2 * kPi;
            freq_ += cB_ * 0.5 * es;
        }
        pm_.erase(pm_.begin(), pm_.begin() + (std::ptrdiff_t)(blocks * M));
    }

    // The strobes of a block are taken with the clock and the carrier known at its start, the two loops then get the sum of the block's errors:
    // eight symbols are short against both loops, and nothing in a block waits for the symbol before it. Returns the symbols in outI_, outQ_.
#if defined(DECT2_X86_DISPATCH)
    DECT2_AVX2_TARGET size_t trackAvx2() { return trackBody(); }
#endif
    DECT2_SIMD_MEMBER_BODY size_t trackBody() {
        const double reach = bank_.half + 1;
        const float useQ = mod == Qpsk ? 1.f : 0.f;
        const Gains g0 = held_ >= kProven ? calm_[0] : Gains{cA_, cB_, tA_, tB_};
        const cfp* x = buf_.data();
        if (mod == Pm) { turnedRe_.resize(buf_.size()); for (size_t k = 0; k < buf_.size(); k++) turnedRe_[k] = x[k].real(); }
        size_t n = 0;
        for (; pos_ + (M + 1) * sps_ + reach < (double)buf_.size(); n += M) {
            float mr[M], mi[M], ar[M + 1], ai[M + 1];   // [0]: the last symbol of the block before
            ar[0] = lastRe_; ai[0] = lastIm_;
            const double hs = sps_ * 0.5, p0 = pos_ * dsp::StrobeBank::kPhases + 0.5, ps = hs * dsp::StrobeBank::kPhases;
            if (mod == Pm) {   // the samples are real: half the products, the same sums as at2() gives
                float o[2 * M];
                for (int k = 0; k < 2 * M; k += 4) {
                    const float *h[4], *v[4];
                    for (int j = 0; j < 4; j++) {
                        const int32_t q = (int32_t)(p0 + (k + j) * ps);
                        h[j] = h1_.data() + (size_t)(q & (dsp::StrobeBank::kPhases - 1)) * (size_t)bank_.len;
                        v[j] = turnedRe_.data() + (q >> 7) - bank_.half + 1;
                    }
                    const V4f r = dots<0>(h, v, bank_.len);
                    std::memcpy(o + k, &r, 16);
                }
                for (int k = 0; k < M; k++) { mr[k] = o[2 * k]; ar[k + 1] = o[2 * k + 1]; mi[k] = ai[k + 1] = 0; }
            } else for (int k = 0; k < M; k++) bank_.at2(x, (int32_t)(p0 + 2 * k * ps), (int32_t)(p0 + (2 * k + 1) * ps), &mr[k], &mi[k], &ar[k + 1], &ai[k + 1]);
            if (mod != Pm) {
                static constexpr float kStep[M] = {0, 1, 2, 3, 4, 5, 6, 7};
                const cfp base = FastSinCos::get().polar(1.f, -phase_);
                const float br = base.real(), bi = base.imag(), dw = (float)(-freq_ * hs);
                const auto turn = [&](float* re, float* im, float first) {
                    for (int k = 0; k < M; k++) {
                        const float w = dw * (2 * kStep[k] + first), w2 = w * w;   // at most a few degrees: the series is exact to 1e-7
                        const float c = 1 - w2 * (0.5f - w2 * (1.f / 24)), s = w * (1 - w2 * (1.f / 6 - w2 * (1.f / 120)));
                        const float tr = br * c - bi * s, ti = br * s + bi * c;
                        const float r = re[k] * tr - im[k] * ti, i = re[k] * ti + im[k] * tr;
                        re[k] = r; im[k] = i;
                    }
                };
                turn(mr, mi, 0.f); turn(ar + 1, ai + 1, 1.f);
            }
            float* I = &outI_[n]; float* Q = &outQ_[n];
            float et[M], ec[M], ab[M], mag[M];
            const float g = 1 / agc, ge = g * g;
            const auto unit = [](float v) { v = v > 1.f ? 1.f : v; return v < -1.f ? -1.f : v; };
            for (int k = 0; k < M; k++) {
                I[k] = ar[k + 1] * g; Q[k] = ai[k + 1] * g;
                et[k] = unit(((ar[k] - ar[k + 1]) * mr[k] + useQ * (ai[k] - ai[k + 1]) * mi[k]) * ge);
            }
            if (mod == Qpsk) for (int k = 0; k < M; k++) {
                ec[k] = unit((I[k] > 0 ? Q[k] : -Q[k]) - (Q[k] > 0 ? I[k] : -I[k]));
                ab[k] = 0.5f * (std::fabs(I[k]) + std::fabs(Q[k])); mag[k] = std::sqrt((I[k] * I[k] + Q[k] * Q[k]) * 0.5f);
            } else for (int k = 0; k < M; k++) {
                ec[k] = unit(I[k] > 0 ? Q[k] : -Q[k]); ab[k] = std::fabs(I[k]); mag[k] = std::sqrt(I[k] * I[k] + Q[k] * Q[k]);
            }
            float t4[4], c4[4], l4[4], a4[4], v4[4], m4[4];
            for (int k = 0; k < 4; k++) {
                t4[k] = et[k] + et[k + 4]; c4[k] = ec[k] + ec[k + 4]; l4[k] = std::fabs(ec[k]) + std::fabs(ec[k + 4]);
                a4[k] = ab[k] + ab[k + 4]; m4[k] = mag[k] + mag[k + 4];
                const float d0 = ab[k] - meanAbs_, d1 = ab[k + 4] - meanAbs_;
                v4[k] = d0 * d0 + d1 * d1;
            }
            const auto sum = [](const float* v) { return (v[0] + v[1]) + (v[2] + v[3]); };
            const double es = sum(t4), cs = sum(c4);
            agc = std::max(1e-9f, agc + 0.002f * agc * (sum(m4) - M));
            varAbs_ += 0.003f * (sum(v4) - M * varAbs_);
            meanAbs_ += 0.003f * (sum(a4) - M * meanAbs_);
            if (mod != Pm) {
                carrierLock += 0.002f * ((M - sum(l4)) - M * carrierLock);
                phase_ += M * sps_ * freq_ + g0.cA * cs;
                if (phase_ > 2 * kPi) phase_ -= 2 * kPi; else if (phase_ < -2 * kPi) phase_ += 2 * kPi;
                freq_ += g0.cB * cs / spsNom_;
            }
            pos_ += M * sps_ + g0.tA * es * spsNom_ * 0.5;
            sps_ = std::clamp(sps_ + g0.tB * es * spsNom_, spsNom_ * 0.992, spsNom_ * 1.008);
            lastRe_ = ar[M]; lastIm_ = ai[M];
        }
        showLast(n);
        return n;
    }

    void showLast(size_t n) {
        if (n == 0) return;   // the last symbols for the constellation
        if (cons.size() < 256) cons.resize(256);
        for (size_t k = n > 256 ? n - 256 : 0; k < n; k++) { cons[consPos] = {outI_[k], mod == Qpsk ? outQ_[k] : 0.f}; consPos = (consPos + 1) % 256; }
    }

    // Four sums of L products (L 0: len) of the taps at h[k] with the samples at x[k]
    template<int L> static inline __attribute__((always_inline)) V4f dots(const float* const* h, const float* const* x, int len) {
        V4f a = load4(h[0]) * load4(x[0]), b = load4(h[1]) * load4(x[1]), c = load4(h[2]) * load4(x[2]), d = load4(h[3]) * load4(x[3]);
        for (int k = 4, n = L ? L : len; k < n; k += 4) {
            a += load4(h[0] + k) * load4(x[0] + k); b += load4(h[1] + k) * load4(x[1] + k);
            c += load4(h[2] + k) * load4(x[2] + k); d += load4(h[3] + k) * load4(x[3] + k);
        }
        const V4f ab = __builtin_shufflevector(a, b, 0, 1, 4, 5) + __builtin_shufflevector(a, b, 2, 3, 6, 7);
        const V4f cd = __builtin_shufflevector(c, d, 0, 1, 4, 5) + __builtin_shufflevector(c, d, 2, 3, 6, 7);
        return __builtin_shufflevector(ab, cd, 0, 2, 4, 6) + __builtin_shufflevector(ab, cd, 1, 3, 5, 7);
    }
    // n strobes (a multiple of four), the first at q, step apart (in 2^-kFine samples), of the real samples at x, to o
    static constexpr int kFine = 32;
    template<int L> inline __attribute__((always_inline)) void strobes(const float* x, int64_t q, int64_t step, int n, float* o) const {
        const float* taps = h1_.data();
        const int len = L ? L : bank_.len;
        for (int k = 0; k < n; k += 4) {
            const float *h[4], *v[4];
            for (int j = 0; j < 4; j++, q += step) { h[j] = taps + (size_t)(q >> (kFine - 7) & 127) * (size_t)len; v[j] = x + (q >> kFine); }
            const V4f r = dots<L>(h, v, len);
            std::memcpy(o + k, &r, 16);
        }
    }

    // trackBody() for a two phase link that holds its frame sync, in blocks of kLong symbols (see there)
#if defined(DECT2_X86_DISPATCH)
    DECT2_AVX2_TARGET size_t steadyAvx2() { return steadyBody(); }
#endif
    DECT2_SIMD_MEMBER_BODY size_t steadyBody() { return bank_.len == 12 ? steadyOf<12>() : steadyOf<0>(); }
    template<int L> DECT2_SIMD_MEMBER_BODY size_t steadyOf() {
        const Gains& G = calm_[1];
        const double reach = bank_.half + 1;
        size_t n = 0;
        for (; pos_ + (kLong + 1) * sps_ + reach < (double)buf_.size(); n += kLong) {
            // the samples the block's filters reach, turned by the carrier: the real part of all, the imaginary part for the first eight symbols
            const int64_t from = (int64_t)pos_ - bank_.half + 1;
            const int all = (int)(kLong * sps_) + bank_.len + 2, some = (int)(M * sps_) + bank_.len + 2;
            if (turnedRe_.size() < (size_t)all + 8) { turnedRe_.resize((size_t)all + 8); turnedIm_.resize((size_t)all + 8); }
            const int mid = all / 2;
            const cfp base = FastSinCos::get().polar(1.f, -(phase_ + freq_ * ((double)(from + mid) - pos_)));
            const float br = base.real(), bi = base.imag(), dw = (float)-freq_;
            const float* v = reinterpret_cast<const float*>(&buf_[(size_t)from]);
            float *re = turnedRe_.data(), *im = turnedIm_.data();
            for (int k = 0; k < all; k++) {
                const float w = dw * (float)(k - mid), w2 = w * w;   // a fifth of a turn at most: the series is exact to 1e-6
                const float c = 1 - w2 * (0.5f - w2 * (1.f / 24)), s = w * (1 - w2 * (1.f / 6 - w2 * (1.f / 120)));
                re[k] = v[2 * k] * (br * c - bi * s) - v[2 * k + 1] * (br * s + bi * c);
            }
            for (int k = 0; k < some; k++) {
                const float w = dw * (float)(k - mid), w2 = w * w;
                const float c = 1 - w2 * (0.5f - w2 * (1.f / 24)), s = w * (1 - w2 * (1.f / 6 - w2 * (1.f / 120)));
                im[k] = v[2 * k] * (br * s + bi * c) + v[2 * k + 1] * (br * c - bi * s);
            }
            constexpr double kOne = (double)((int64_t)1 << kFine);
            const int64_t step = (int64_t)(sps_ * kOne);
            const int64_t q0 = (int64_t)((pos_ - (double)(from + bank_.half - 1) + 0.5 / dsp::StrobeBank::kPhases) * kOne), q1 = q0 + step / 2;
            float mr[M], Q[M], *I = &outI_[n];
            strobes<L>(re, q1, step, kLong, I);
            strobes<L>(re, q0, step, M, mr);
            strobes<L>(im, q1, step, M, Q);
            const float g = 1 / agc, ge = g * g, last = I[kLong - 1];
            float es = 0, cs = 0, off = 0, mags = 0, sizes = 0, vars = 0, prev = lastRe_;
            for (int k = 0; k < M; k++) {
                const float i = I[k] * g, q = Q[k] * g, a = std::fabs(i), e = std::clamp(I[k] > 0 ? q : -q, -1.f, 1.f), d = a - meanAbs_;
                es += std::clamp((prev - I[k]) * mr[k] * ge, -1.f, 1.f);
                prev = I[k];
                cs += e; off += std::fabs(e); sizes += a; mags += std::sqrt(i * i + q * q); vars += d * d;
            }
            for (int k = 0; k < kLong; k++) I[k] *= g;
            agc = std::max(1e-9f, agc + 0.002f * agc * (mags - M));
            varAbs_ += 0.003f * (vars - M * varAbs_);
            meanAbs_ += 0.003f * (sizes - M * meanAbs_);
            carrierLock += 0.002f * ((M - off) - M * carrierLock);
            constexpr double kFor = kLong / M;   // the eight stand for all of the block
            phase_ += kLong * sps_ * freq_ + kFor * G.cA * cs;
            if (phase_ > 2 * kPi) phase_ -= 2 * kPi; else if (phase_ < -2 * kPi) phase_ += 2 * kPi;
            freq_ += kFor * G.cB * cs / spsNom_;
            pos_ += kLong * sps_ + kFor * G.tA * es * spsNom_ * 0.5;
            sps_ = std::clamp(sps_ + kFor * G.tB * es * spsNom_, spsNom_ * 0.992, spsNom_ * 1.008);
            lastRe_ = last; lastIm_ = 0;
        }
        showLast(n);
        return n;
    }

    // The matched filter sees the samples before the carrier loop: when the loop has moved (Doppler over a pass), its frequency goes into the
    // coarse offset, and the samples already mixed are turned to match, so that neither the phase nor the filter's band jumps.
    // Phase modulation: the loop comes before the filter, here it keeps the angles in a block of eight samples small (carrierPm's series).
    void recentre(std::vector<cfp>& s, double at, double most) {   // at: where in s phase_ belongs to
        if (std::fabs(freq_) < most) return;
        const double f = freq_, end = (double)s.size();
        for (size_t k = 0; k < s.size(); k++) { const double w = f * (end - (double)k); s[k] *= cfp((float)std::cos(w), (float)std::sin(w)); }
        phase_ = std::remainder(phase_ + f * (end - at), 2 * kPi);
        cfoCoarse += f * decRate / (2 * kPi);
        freq_ = 0;
        updateStep();
    }
};

} // namespace

// ---------------------------------------------------------------------------------------------------------------------------
struct WxsatReceiver::Impl {
    const int P;
    const WxProfileInfo info;
    mutable std::mutex mu;
    std::function<void(const std::string&)> logCb;
    double rate = 0, offset = 0, setRate = 0;
    std::atomic<bool> resetReq{false}, clearReq{false};
    WxsatTelemetry tel, pub;

    Demod dem;
    // APT
    FirDec aptFir;
    cfp aptPrev{1, 0};
    double aptAudioRate = 0;
    // 4.1: FM feedback demodulator (threshold extension): at 240 kHz or more, the channel is mixed with a local oscillator that follows kFbG times
    // the demodulated frequency, so the deviation left is 1 / (1 + kFbG) of it and passes a narrower filter (two poles at kFbHz); the
    // discriminator after it times (1 + kFbG) is the audio. setAptFmFeedback(true); off by default
    static constexpr double kFbG = 2.0, kFbHz = 14000.0;
    std::atomic<bool> aptFb{false};
    bool aptFbOn = false;
    FirDec aptFirF;
    double fbPh = 0, fbA = 1, fbAcc = 0, fbRateHz = 0;
    int fbN = 0;
    cfp fbL1{0, 0}, fbL2{0, 0}, fbPrev{1, 0};
    wxsat::AptDecoder apt;
    std::vector<float> aptBuf;
    double aptCfo = 0;
    GgakReceiver ggak;
    uint64_t ggakSeq = 0;

    // chips (Manchester)
    bool manchester = false;
    float prevChip = 0;
    int chipN = 0;
    int alignment = -1;
    wxsat::Deframer def[2];   // the two chip pairings until one locks
    uint64_t maskedHits = 0;
    int defUse = -1;
    // NRZ-M
    int nrzPrev = 0;
    float headSize[wxsat::kRdasSoft] = {};   // RDAS: |symbol| of the header of the running frame
    // QPSK Viterbi
    std::vector<int8_t> pairs;
    int pairsDone = 0;                        // how many of them the search for the sync word has seen; its shift registers and finds, for each ambiguity
    uint64_t asmBits[8] = {};
    std::vector<int> asmHits[8];
    int pairsSince = 0, xt = 0, symsLost = 0;
    bool searchLock = false;
    hrpt::Viterbi vit;
    wxsat::Deframer defCcsds, msu, visDef[3], irDef;
    wxsat::AwsDemux aws[64];
    int msgLast = -1;
    uint64_t cyclesDone = 0;
    // file broadcasts: the DVB-S/S2 receiver of the app and the file layer behind it
    std::unique_ptr<DvbsReceiver> dvb;
    std::unique_ptr<wxsat::FilecastLayer> files;
    std::atomic<double> fcSymbols{0};
    std::atomic<bool> fcSymbolsSet{false};
    std::atomic<bool> fileBlocking{false};    // a recording: wait for the decoder rather than lose frames
    uint64_t dvbSeq = 0;
    bool isFilecast() const { return P == kWxHimawariCast || P == kWxGeoNetCast; }
    // the DVB-S2 receiver's own limit, at the rate it is told to expect
    bool fileRateOk() const { const double hz = fcSymbols.load(); return dvbsMaxSymbolRate(rate, 0.35) * 1.02 >= (hz > 0 ? hz : info.symbolRate); }
    wxsat::MwrDecoder mwr;
    wxsat::HirsDecoder hirs;
    double lastGood = 0, lastAcq = 0, tStart = 0;
    bool newLock = false;   // the first frame since a report without frame sync: shown at once, not at the next report
    int64_t nIn = 0, nextPub = 0;

    // pictures
    std::shared_ptr<WxImage> im[2];
    std::map<int, std::shared_ptr<WxLine>> edit[2];
    std::vector<int> dirty[2];
    bool imgDirty[2] = {false, false};
    uint64_t imgId = 0;
    bool haveMs = false;
    uint32_t lastMs = 0;
    int lastIdx = -1;
    int lineCount = 0, visEdit = -1;
    float mmn[32], mmx[32];
    bool mwrInit = false;

    // The DVB-S2 receiver's worker threads hand packets to `files` (the packet callback holds a pointer to it): stop them first. Left to
    // the member order, `files` went first and a worker still delivering wrote into freed memory (the custom_bandwidth_all segfault).
    ~Impl() { dvb.reset(); }
    explicit Impl(int p) : P(std::clamp(p, 0, (int)kWxNumProfiles - 1)), info(wxProfile(P)) {
        tel.profile = pub.profile = P;
        if (isFilecast()) files = std::make_unique<wxsat::FilecastLayer>(P);
        apt.onLine = [this](int idx, const uint8_t* px) { setLine(0, idx, px, 2080); };
    }

    void say(const std::string& s) { if (logCb) logCb(std::string("wxsat ") + info.id + ": " + s); }

    void initImages() {
        const auto mk = [&](int w, int c, const char* n) { auto i = std::make_shared<WxImage>(); i->name = n; i->width = w; i->channels = c; i->id = ++imgId; return i; };
        im[0].reset(); im[1].reset();
        switch (P) {
        case kWxApt: im[0] = mk(2080, 1, "APT"); break;
        case kWxNoaaHrpt: im[0] = mk(kHrptWidth, kHrptChannels, "AVHRR"); im[1] = mk(wxsat::kHirsWidth, wxsat::kHirsChannels, "HIRS"); break;
        case kWxNoaaGac: im[0] = mk(wxsat::kGacWidth, kHrptChannels, "AVHRR GAC"); im[1] = mk(wxsat::kHirsWidth, wxsat::kHirsChannels, "HIRS"); break;
        case kWxNoaaDsb: im[0] = mk(wxsat::kHirsWidth, wxsat::kHirsChannels, "HIRS"); break;
        case kWxMeteorHrpt: im[0] = mk(wxsat::kMsuMrWidth, wxsat::kMsuMrChannels, "MSU-MR"); break;
        case kWxElektroRdas: case kWxArktikaRdas:
            im[0] = mk(wxsat::kMsuGsIrWidth, wxsat::kMsuGsIrChannels, "MSU-GS IR");
            im[1] = mk(wxsat::kMsuGsVisWidth, 3, "MSU-GS visible (reduced)");
            break;
        case kWxAws: im[0] = mk(wxsat::kMwrWidth, wxsat::kMwrChannels, "MWR"); break;
        case kWxMsgRaw: im[0] = mk(wxsat::kSeviriNrmOutW, wxsat::kSeviriNrmChannels, "SEVIRI"); im[1] = mk(wxsat::kSeviriHrvOutW, 1, "SEVIRI HRV"); break;
        default: break;
        }
        for (auto& e : edit) e.clear();
        for (auto& d : dirty) d.clear();
        haveMs = false; lastIdx = -1; lineCount = 0; mwrInit = false;
    }

    void setup() {
        double alpha = 0.5;
        Mod mod = Bpsk;
        manchester = false;
        switch (P) {
        case kWxNoaaHrpt: case kWxMeteorHrpt: mod = Pm; alpha = 1.0; manchester = true; break;
        case kWxNoaaDsb: mod = Pm; alpha = 1.0; manchester = true; break;
        case kWxNoaaGac: mod = Bpsk; alpha = 0.5; break;
        case kWxElektroRdas: case kWxArktikaRdas: mod = Bpsk; alpha = 0.5; break;
        case kWxAws: mod = Qpsk; alpha = 0.45; break;
        case kWxMsgRaw: mod = Qpsk; alpha = 0.35; break;
        default: break;
        }
        if (P == kWxApt) {
            const int ratio = std::max(1, (int)std::floor(rate / 40000.0));
            aptAudioRate = rate / ratio;
            aptFir.design(ratio, 18000.0 / rate);
            apt.configure(aptAudioRate);
            aptPrev = {1, 0};
            {   // 4.1 FM feedback path: the largest divisor of the decimation that leaves 240 kHz or more
                int dv = 1;
                for (int k = ratio; k >= 1; k--) if (ratio % k == 0 && rate / k >= 240e3) { dv = k; break; }
                aptFirF.design(dv, 18000.0 / rate);
                fbRateHz = rate / dv;
                fbA = 1 - std::exp(-2 * kPi * kFbHz / fbRateHz);
                fbPh = 0; fbAcc = 0; fbN = 0; fbL1 = fbL2 = cfp(0, 0); fbPrev = cfp(1, 0);
            }
            return;
        }
        if (P == kWxArktikaGgak) { ggak.configure(rate); ggak.setSignalOffset(offset); return; }
        if (isFilecast()) { if (dvb) configureDvb(); return; }
        dem.rests = P == kWxNoaaHrpt || P == kWxNoaaGac || P == kWxMeteorHrpt || P == kWxAws || P == kWxMsgRaw;
        if (rate >= info.minRate - 1) { dem.configure(rate, info.symbolRate, mod, alpha); dem.setOffset(offset); dem.lineGate = P == kWxElektroRdas || P == kWxArktikaRdas; }
        const auto frameCb = [this](const uint8_t* f) { frame(f); };
        for (int k = 0; k < 2; k++) def[k].onFrame = frameCb;
        defCcsds.onFrame = frameCb;
        switch (P) {
        case kWxNoaaHrpt: for (int k = 0; k < 2; k++) def[k].configure(hrpt::noaaSync60(), 60, hrpt::kNoaaWords * 10, 8, 14); break;
        case kWxNoaaDsb: for (int k = 0; k < 2; k++) def[k].configure(wxsat::kDsbSync, 16, wxsat::kDsbBytes * 8, 0, 4); break;
        // these two have no check of their own: a frame counts when the next sync word follows it, with few enough errors that noise does not
        case kWxMeteorHrpt: for (int k = 0; k < 2; k++) { def[k].configure(meteor::kAsm, 32, wxsat::kCadu * 8, 3, 5); def[k].setConfirm(true); } break;
        case kWxNoaaGac: def[0].configure(wxsat::kGacSync, 32, wxsat::kGacBits, 3, 5); def[0].setConfirm(true); break;
        case kWxElektroRdas: case kWxArktikaRdas: def[0].configure(meteor::kAsm, 32, wxsat::kCadu * 8, 2, 8); break;
        case kWxAws: case kWxMsgRaw: defCcsds.configure(meteor::kAsm, 32, wxsat::kAwsCadu * 8, 3, 10); break;
        default: break;
        }
        msu.configure(wxsat::kMsuSync, 64, wxsat::kMsuMrFrame * 8, 10, 14);
        msu.onFrame = [this](const uint8_t* f) { msuMr(f); };
        irDef.configure(wxsat::kMsuSync, 64, wxsat::kMsuGsIrFrame * 8, 10, 14);
        irDef.onFrame = [this](const uint8_t* f) { ir(f); };
        for (int v = 0; v < 3; v++) { visDef[v].configure(wxsat::kMsuSync, 64, wxsat::kMsuGsVisFrame * 8, 10, 14); visDef[v].onFrame = [this, v](const uint8_t* f) { vis(v, f); }; }
        for (auto& a : aws) { a.reset(); a.onPacket = [this](const wxsat::AwsPacket& p) { awsPacket(p); }; }
    }

    void resetState() {
        if (P == kWxApt) { apt.reset(); aptFir.clear(); aptPrev = {1, 0}; aptBuf.clear(); aptFirF.clear(); fbPh = 0; fbAcc = 0; fbN = 0; fbL1 = fbL2 = cfp(0, 0); fbPrev = cfp(1, 0); }
        else if (P == kWxArktikaGgak) { ggak.reset(); }
        else if (isFilecast()) { if (dvb) dvb->reset(); files->reset(); }
        else if (rate >= info.minRate - 1) dem.resetAll();
        chipN = 0; alignment = -1; defUse = -1; prevChip = 0; nrzPrev = 0;
        for (auto& d : def) d.reset();
        defCcsds.reset(); msu.reset(); irDef.reset(); for (auto& d : visDef) d.reset(); for (auto& a : aws) a.reset();
        dropSearch(); symsLost = 0; vit.reset();
        lastGood = lastAcq = now();
        tel.state = 0; tel.frameLock = false;
    }

    double now() const { return (double)nIn / std::max(1.0, rate); }   // the time of the signal: a recording runs at any speed

    // ---- bits ----
    // the signs of eight symbols, the first one at the top; 1: above nothing
    static inline __attribute__((always_inline)) unsigned signs8(const float* v) {
        typedef float F4 __attribute__((vector_size(16)));
        typedef int32_t I4 __attribute__((vector_size(16)));
        static_assert(Demod::M == 8);
        F4 a, b;
        std::memcpy(&a, v, 16); std::memcpy(&b, v + 4, 16);
        const F4 none = {};
        const I4 w = ((I4)(a > none) & I4{128, 64, 32, 16}) | ((I4)(b > none) & I4{8, 4, 2, 1});
        const I4 h = w | __builtin_shufflevector(w, w, 2, 3, 0, 1);
        return (unsigned)(h[0] | h[1]);
    }
    void symbols(const float* I, const float* Q) {
        if (P == kWxElektroRdas || P == kWxArktikaRdas || P == kWxNoaaGac) {   // hard bits, a block at a time
            unsigned b = signs8(I);
            if (P != kWxNoaaGac) { const unsigned d = b ^ (b >> 1 | (unsigned)nrzPrev << (Demod::M - 1)); nrzPrev = (int)(b & 1); b = d;
                const int at = def[0].position();
                if (at >= 32 && at < wxsat::kRdasSoft) for (int k = 0; k < Demod::M && at + k < wxsat::kRdasSoft; k++) headSize[at + k] = std::fabs(I[k]);
            }
            def[0].pushBits(b, Demod::M);
            dem.synced = def[0].locked();
            return;
        }
        for (int k = 0; k < Demod::M; k++) symbol(I[k], Q[k]);
    }

    void chip(float c) {
        // two possible pairings of the chips into bits, tried side by side until one finds the sync
        chipN++;
        const int pair = chipN & 1;
        if (defUse < 0) {
            def[pair].push(prevChip - c > 0 ? 1 : 0);
            if (def[pair].locked()) { defUse = pair; alignment = pair; say("frame sync (Manchester pairing " + std::to_string(pair) + ")"); }
        } else if (pair == defUse) {
            def[defUse].push(prevChip - c > 0 ? 1 : 0);
            if (!def[defUse].locked()) { defUse = -1; alignment = -1; tel.frameLock = false; }
        }
        prevChip = c;
    }

    void symbol(float I, float Q) {
        switch (P) {
        case kWxNoaaHrpt: case kWxNoaaDsb: case kWxMeteorHrpt: chip(I); break;
        case kWxAws: case kWxMsgRaw: qpskPair(dsp::softBit8(I * 40), dsp::softBit8(Q * 40)); break;
        default: break;
        }
    }

    // QPSK: the encoded sync word settles the phase ambiguity
    static void xform(int t, int a, int b, int& oa, int& ob) {
        if (t & 4) b = -b;
        switch (t & 3) { case 0: oa = a; ob = b; break; case 1: oa = -b; ob = a; break; case 2: oa = -a; ob = -b; break; default: oa = b; ob = -a; break; }
    }
    void qpskPair(int8_t a, int8_t b) {
        if (searchLock) {
            int oa, ob; xform(xt, a, b, oa, ob); vitPush(oa, ob);
            // After a fade the carrier loop may hold on a quarter turn off: the frame sync is lost for good at this ambiguity, all are open again
            symsLost = defCcsds.locked() ? 0 : symsLost + 1;
            if (symsLost < wxsat::kAwsCadu * 10) return;   // a frame and a quarter
            symsLost = 0; dropSearch();
            return;
        }
        pairs.push_back(a); pairs.push_back(b);
        pairsSince++;
        const int frameSyms = wxsat::kAwsCadu * 8, need = 2 * frameSyms + 64;
        if ((int)pairs.size() / 2 > 3 * need) {
            const int gone = (int)pairs.size() / 2 - need;
            pairs.erase(pairs.begin(), pairs.begin() + (std::ptrdiff_t)gone * 2);
            pairsDone -= gone;
            for (auto& h : asmHits) { for (int& i : h) i -= gone; h.erase(std::remove_if(h.begin(), h.end(), [](int i) { return i < 31; }), h.end()); }
        }
        if (pairsSince >= frameSyms / 2 && (int)pairs.size() / 2 >= frameSyms + 64) { pairsSince = 0; search(frameSyms); }
    }
    void dropSearch() { searchLock = false; pairsSince = 0; clearPairs(); }
    void clearPairs() {
        pairs.clear(); pairsDone = 0;
        for (int t = 0; t < 8; t++) { asmBits[t] = 0; asmHits[t].clear(); }
    }
    void search(int frameSyms) {
        static const uint64_t pat = meteor::encodedAsm();
        const uint64_t mask = (1ull << 52) - 1;
        const int np = (int)(pairs.size() / 2);
        for (int t = 0; t < 8; t++) {   // only the pairs that are new; the places found before are kept
            uint64_t w = asmBits[t];
            std::vector<int>& hits = asmHits[t];
            for (int i = pairsDone; i < np; i++) {
                int oa, ob; xform(t, pairs[(size_t)i * 2], pairs[(size_t)i * 2 + 1], oa, ob);
                w = w << 2 | (uint64_t)(oa > 0) << 1 | (uint64_t)(ob > 0);
                if (i >= 31 && ::dect2::bits::popcount((uint64_t)((w ^ pat) & mask)) <= 7) hits.push_back(i);
            }
            asmBits[t] = w;
        }
        pairsDone = np;
        for (int t = 0; t < 8; t++) {
            const std::vector<int>& hits = asmHits[t];
            int at = -1;
            for (size_t x = 0; x < hits.size() && at < 0; x++)
                for (size_t y = x + 1; y < hits.size(); y++) if (hits[y] - hits[x] == frameSyms) { at = hits[y]; break; }
            if (at < 0) continue;
            searchLock = true; xt = t;
            vit.reset(); defCcsds.reset();
            const int from = std::max(0, at - 31 - frameSyms - 40);
            for (int i = from; i < np; i++) { int oa, ob; xform(xt, pairs[(size_t)i * 2], pairs[(size_t)i * 2 + 1], oa, ob); vitPush(oa, ob); }
            clearPairs();
            say("sync word found, ambiguity " + std::to_string(t));
            return;
        }
    }
    void vitPush(int a, int b) {
        vit.push(a, b);
        auto& o = vit.out();
        for (uint8_t bb : o) defCcsds.push(bb);
        o.clear();
    }

    // ---- frames ----
    void good() { dem.goodFrame(); newLock = newLock || !tel.frameLock; tel.blocksOk++; tel.asmHits++; lastGood = (double)dem.seen / std::max(1.0, rate); }   // not now(): that is where the caller's block began

    void frame(const uint8_t* f) {
        switch (P) {
        case kWxNoaaHrpt: noaaHrpt(f); break;
        case kWxNoaaGac: gac(f); break;
        case kWxNoaaDsb: dsb(f); break;
        case kWxMeteorHrpt: meteorCadu(f); break;
        case kWxElektroRdas: case kWxArktikaRdas: rdas(f); break;
        case kWxAws: case kWxMsgRaw: awsCadu(f); break;
        default: break;
        }
    }

    void noaaHrpt(const uint8_t* f) {
        uint16_t w[hrpt::kNoaaWords];
        wxsat::unpack10(f, hrpt::kNoaaWords, w);
        hrpt::Line L;
        if (!hrpt::decodeNoaaFrame(w, L)) { tel.blocksBad++; return; }
        good();
        tel.scid = wxsat::noaaScid(w);
        tel.satName = wxsat::noaaSatName(tel.scid);
        int idx = 0;
        if (haveMs) { double d = (double)L.ms - lastMs; if (d < -43200000.0) d += 86400000.0; const long n = std::lround(d / hrpt::kLineMs); idx = (n <= 0 || n > 20000) ? lastIdx + 1 : lastIdx + (int)n; }
        haveMs = true; lastMs = L.ms; lastIdx = idx;
        setLine16(0, idx, L.px.data(), 2);
        wxsat::noaaTipBlocks(w, false, [this](const uint8_t* t) { tip(t); });
    }

    void gac(const uint8_t* f) {
        uint8_t b[wxsat::kGacBytes];
        std::memcpy(b, f, sizeof b);
        wxsat::gacScramble(b);
        uint16_t w[wxsat::kGacWords];
        wxsat::unpack10(b, wxsat::kGacWords, w);
        good();
        tel.scid = wxsat::noaaScid(w);
        tel.satName = wxsat::noaaSatName(tel.scid);
        std::vector<uint16_t> px;
        wxsat::gacDecodeLine(w, px);
        setLine16(0, lineCount++, px.data(), 2);
        wxsat::noaaTipBlocks(w, true, [this](const uint8_t* t) { tip(t); });
    }

    void tip(const uint8_t* t) {
        tel.tipFrames++;
        std::vector<uint16_t> ln; int idx = 0;
        if (hirs.push(t, ln, idx)) setLine16(im[1] ? 1 : 0, idx, ln.data(), 5);
    }

    void dsb(const uint8_t* f) {
        good();
        tel.scid = f[2] & 15;
        tel.satName = wxsat::noaaSatName(tel.scid);
        tip(f);
    }

    void meteorCadu(const uint8_t* f) {
        good();
        uint8_t pl[wxsat::kMeteorPayload];
        wxsat::meteorPayload(f, pl);
        for (int i = 0; i < wxsat::kMeteorPayload; i++) msu.pushBits(pl[i], 8);
    }

    void msuMr(const uint8_t* f) {
        tel.packets++;
        std::vector<uint16_t> px;
        wxsat::msuMrDecodeFrame(f, px);
        setLine16(0, lineCount++, px.data(), 2);
    }

    void rdas(const uint8_t* f) {
        uint8_t c[wxsat::kCadu];
        std::memcpy(c, f, wxsat::kCadu);
        meteor::pnXor(c + 4, wxsat::kCadu - 4);
        good();
        const int vc = wxsat::rdasVcid(c, headSize);
        tel.vcid = vc; tel.vcidFrames[vc & 63]++;
        tel.scid = c[4] << 2 | c[5] >> 6;
        const uint8_t* p = c + 24;
        const auto feed = [&](wxsat::Deframer& d) { for (int i = 0; i < wxsat::kRdasPayload; i++) d.pushBits(p[i], 8); };
        if (vc == 2) feed(visDef[0]); else if (vc == 5) feed(visDef[1]); else if (vc == 3) feed(visDef[2]); else if (vc == 4) feed(irDef);
    }

    void ir(const uint8_t* f) {
        tel.packets++;
        wxsat::MsuGsIr o;
        wxsat::msuGsIrDecode(f, o);
        if (!o.valid) return;
        WxLine& ln = editLine(0, o.counter);
        const int seg = o.segment / 2;
        for (int c = 0; c < wxsat::kMsuGsIrChannels; c++)
            for (int x = 0; x < 183; x++) ln.px[(size_t)c * wxsat::kMsuGsIrWidth + (size_t)seg * 183 + (size_t)x] = (uint8_t)(o.seg[(size_t)c * 183 + (size_t)x] >> 2);
        touch(0, o.counter);
    }

    void vis(int v, const uint8_t* f) {
        tel.packets++;
        std::vector<uint16_t> a, b;
        const int counter = wxsat::msuGsVisDecode(f, a, b);
        if (counter < 0 || counter % wxsat::kMsuGsVisDecim != 0) return;
        const int y = counter / wxsat::kMsuGsVisDecim;
        WxLine& ln = editLine(1, y);
        for (int x = 0; x < wxsat::kMsuGsVisWidth; x++) ln.px[(size_t)v * wxsat::kMsuGsVisWidth + (size_t)x] = (uint8_t)(a[(size_t)x * wxsat::kMsuGsVisDecim] >> 2);
        touch(1, y);
    }

    void awsCadu(const uint8_t* f) {
        uint8_t v[wxsat::kAwsVcdu];
        const int e = wxsat::awsDecodeCadu(f + 4, v);
        if (e < 0) { tel.blocksBad++; return; }
        good(); tel.rsCorrected += (uint64_t)e;
        tel.scid = v[0] << 2 | v[1] >> 6;
        tel.vcid = v[1] & 63;
        tel.vcidFrames[tel.vcid]++;
        aws[tel.vcid].push(v);
    }

    // SEVIRI lands by the time in the packet; north is at the top, so the first scan line of a disc (the south) is the last row. Standard channels 2:1, HRV 3:1.
    void msgPacket(const wxsat::AwsPacket& p) {
        tel.packets++;
        if (tel.vcid != 0 || p.apid != wxsat::kSeviriApid) return;
        const wxsat::SeviriPacket s = wxsat::seviriDecode(tel.scid, p);
        if (!s.valid) return;
        tel.satName = wxsat::seviriSatName(tel.scid);
        if (s.chunk == 0) {
            // a new disc: the scan position has jumped back
            if (msgLast >= 0 && s.line + 1000 < msgLast) discDone();
            msgLast = s.line;
        }
        if (s.chunk < 11) {
            for (int k = 0; k < 3; k++) {
                const int row = s.line + k;
                if (row & 1 || row >= wxsat::kSeviriNrmLines) continue;
                const int y = wxsat::kSeviriNrmOutH - 1 - row / 2;
                WxLine& ln = editLine(0, y);
                const int c = wxsat::seviriChannelSwapped(s.chunk) ? 2 - k : k;
                uint8_t* out = &ln.px[(size_t)s.chunk * wxsat::kSeviriNrmOutW];
                for (int x = 0; x < wxsat::kSeviriNrmOutW; x++) out[wxsat::kSeviriNrmOutW - 1 - x] = (uint8_t)(s.px[(size_t)c * wxsat::kSeviriNrmWidth + (size_t)x * 2] >> 2);
                touch(0, y);
                if (s.chunk == 0) { tel.lines++; }
            }
        } else {
            const int n = s.chunk < 15 ? 2 : 1;
            for (int k = 0; k < n; k++) {
                const int row = s.line + k;
                if (row % 3 || row >= wxsat::kSeviriHrvLines) continue;
                const int y = wxsat::kSeviriHrvOutH - 1 - row / 3;
                WxLine& ln = editLine(1, y);
                for (int x = 0; x < wxsat::kSeviriHrvOutW; x++) ln.px[(size_t)(wxsat::kSeviriHrvOutW - 1 - x)] = (uint8_t)(s.px[(size_t)k * wxsat::kSeviriHrvWidth + (size_t)x * 3] >> 2);
                touch(1, y);
            }
        }
    }

    void discDone() {
        flushEdits();
        tel.imageDone = im[0] ? std::make_shared<WxImage>(*im[0]) : nullptr;
        tel.image2Done = im[1] ? std::make_shared<WxImage>(*im[1]) : nullptr;
        tel.cyclesDone = ++cyclesDone;
        initImages();
        tel.lines = 0;
        say("a full disc is finished");
    }

    void configureDvb() {
        dvb->configure(rate);
        dvb->setStandardHint(2);
        const double hz = fcSymbols.load();
        dvb->setSymbolRate(hz > 0 ? hz : info.symbolRate);
    }

    void startDvb() {
        if (dvb) { if (fcSymbolsSet.exchange(false)) configureDvb(); return; }
        dvb = std::make_unique<DvbsReceiver>();
        dvb->setBlocking(fileBlocking.load());
        dvb->setLogCallback(logCb);
        wxsat::FilecastLayer* fl = files.get();
        dvb->setPacketCallback([fl](const uint8_t* pk, size_t n, double secs) { fl->pushTs(pk, n, secs); });
        configureDvb();
    }

    void awsPacket(const wxsat::AwsPacket& p) {
        if (P == kWxMsgRaw) { msgPacket(p); return; }
        tel.packets++;
        std::vector<uint16_t> px;
        if (tel.vcid == 3 && mwr.push(p, px)) {
            // rolling contrast per channel (16-bit counts)
            if (!mwrInit) { for (int c = 0; c < wxsat::kMwrChannels; c++) { mmn[c] = 65535; mmx[c] = 0; } mwrInit = true; }
            std::vector<uint8_t> out(px.size());
            for (int c = 0; c < wxsat::kMwrChannels; c++) {
                float lo = 65535, hi = 0;
                for (int x = 0; x < wxsat::kMwrWidth; x++) { const float v = px[(size_t)c * wxsat::kMwrWidth + (size_t)x]; lo = std::min(lo, v); hi = std::max(hi, v); }
                mmn[c] = std::min(mmn[c] * 0.98f + lo * 0.02f, lo); mmx[c] = std::max(mmx[c] * 0.98f + hi * 0.02f, hi);
                const float r = std::max(1.f, mmx[c] - mmn[c]);
                for (int x = 0; x < wxsat::kMwrWidth; x++) out[(size_t)c * wxsat::kMwrWidth + (size_t)x] = (uint8_t)std::clamp((int)std::lround((px[(size_t)c * wxsat::kMwrWidth + (size_t)x] - mmn[c]) / r * 255.f), 0, 255);
            }
            setLine(0, lineCount++, out.data(), (int)out.size());
        }
    }

    // ---- pictures ----
    void growLines(int w, int idx) {
        if ((int)im[w]->line.size() <= idx) im[w]->line.resize((size_t)idx + 1);
        im[w]->lines = std::max(im[w]->lines, idx + 1);
    }
    void setLine16(int w, int idx, const uint16_t* px, int shift) {
        if (!im[w] || idx < 0 || idx > 50000) return;
        const size_t n = (size_t)im[w]->width * (size_t)im[w]->channels;
        auto ln = std::make_shared<WxLine>();
        ln->idx = idx; ln->px.resize(n);
        for (size_t i = 0; i < n; i++) ln->px[i] = (uint8_t)std::min(255, px[i] >> shift);
        growLines(w, idx);
        im[w]->line[(size_t)idx] = ln;
        imgDirty[w] = true;
        tel.lines = (uint64_t)im[w]->lines;
    }
    void setLine(int w, int idx, const uint8_t* px, int n) {
        if (!im[w] || idx < 0 || idx > 50000) return;
        auto ln = std::make_shared<WxLine>();
        ln->idx = idx; ln->px.assign(px, px + std::min(n, im[w]->width * im[w]->channels));
        growLines(w, idx);
        im[w]->line[(size_t)idx] = ln;
        imgDirty[w] = true;
        tel.lines = (uint64_t)im[w]->lines;
    }
    WxLine& editLine(int w, int y) {
        auto it = edit[w].find(y);
        if (it != edit[w].end()) return *it->second;
        auto l = std::make_shared<WxLine>();
        l->idx = y;
        l->px.assign((size_t)im[w]->width * (size_t)im[w]->channels, 0);
        growLines(w, y);
        if ((size_t)y < im[w]->line.size() && im[w]->line[(size_t)y]) *l = *im[w]->line[(size_t)y];
        edit[w][y] = l;
        return *l;
    }
    void touch(int w, int y) { dirty[w].push_back(y); imgDirty[w] = true; }
    void flushEdits() {
        for (int w = 0; w < 2; w++) {
            if (dirty[w].empty()) continue;
            std::sort(dirty[w].begin(), dirty[w].end());
            dirty[w].erase(std::unique(dirty[w].begin(), dirty[w].end()), dirty[w].end());
            for (int y : dirty[w]) {
                auto it = edit[w].find(y);
                if (it == edit[w].end()) continue;
                im[w]->line[(size_t)y] = std::make_shared<const WxLine>(*it->second);
            }
            tel.lines = (uint64_t)im[w]->lines;
            dirty[w].clear();
            if (edit[w].size() > 800) edit[w].clear();
        }
    }

    void report() {
        flushEdits();
        tel.inputRate = rate;
        tel.symbolRate = info.symbolRate;
        tel.timeSec = nIn / std::max(1.0, rate);
        if (P == kWxArktikaGgak) {
            GgakTelemetry g;
            if (ggak.telemetry(g, ggakSeq)) { ggakSeq = g.seq; tel.ggak = std::move(g); }
            tel.state = tel.ggak.state >= 2 ? 3 : tel.ggak.state;
            tel.blocksOk = tel.ggak.blocksOk; tel.blocksBad = tel.ggak.blocksBad; tel.cfoHz = tel.ggak.cfoHz; tel.snrDb = tel.ggak.snrDb; tel.frameLock = tel.ggak.frameLock;
        } else if (isFilecast()) {
            if (fileRateOk() && dvb) {
                DvbsTelemetry d;
                if (dvb->telemetry(d, dvbSeq)) {
                    dvbSeq = d.seq;
                    tel.cfoHz = d.cfoHz; tel.snrDb = d.snrDb;
                    tel.blocksOk = d.blocksOk; tel.blocksBad = d.blocksBad;
                    tel.frameLock = d.state >= 2;
                    tel.carrierLock = d.state >= 1 ? 1.f : 0.f;
                    tel.symbolRate = d.symbolRate;
                    tel.state = d.dataValid ? 3 : d.state >= 2 ? 2 : d.state;
                    tel.hint = d.signalNote;
                }
            } else if (!fileRateOk()) {
                char b[160];
                snprintf(b, sizeof b, "this link needs %.1f Msps or more (a recording works)", info.minRate / 1e6);
                tel.hint = b;
            }
            if (files) tel.files = files->telemetry();
        } else if (P == kWxApt) {
            tel.state = apt.locked() ? 3 : apt.carrierLevel() > 0.02f ? 1 : 0;
            tel.frameLock = apt.locked();
            tel.blocksOk = apt.linesOut();
            tel.cfoHz = aptCfo; tel.symbolRate = 4160;
        } else if (rate >= info.minRate - 1) {
            tel.cfoHz = dem.currentCfo();
            tel.snrDb = dem.snrDb();
            tel.carrierLock = dem.carrierLock;
            tel.constellation = dem.cons;
            bool fl = false;
            for (auto& d : def) fl = fl || d.locked();
            fl = fl || defCcsds.locked();
            tel.frameLock = fl;
            const double since = now() - lastGood;
            tel.state = tel.blocksOk > 0 && since < 3 ? 3 : fl ? 2 : (dem.acquired && dem.carrierLock > 0.3f ? 1 : 0);
            const double again = dem.rests ? 0.5 : 2.5;   // s without a frame: another search. A link that rests: three frames or more, a wrong line must not hold
            if (dem.rests) lastAcq = (double)dem.wokeAt / std::max(1.0, rate);
            if (!dem.lineGate && (dem.acquired || !dem.rests) && !fl && now() - lastAcq > again && since > again) { dem.reacquire(); dropSearch(); lastAcq = now(); }
        } else tel.hint = "the sample rate is below what this link needs";
        tel.dataValid = tel.state >= 3;
        tel.seq++;
        for (int w = 0; w < 2; w++) {
            if (!imgDirty[w] || !im[w]) continue;
            auto copy = std::make_shared<WxImage>(*im[w]);
            (w == 0 ? tel.image : tel.image2) = copy;
            imgDirty[w] = false;
            tel.imageSeq++;
        }
        std::lock_guard<std::mutex> lk(mu);
        pub = tel;
    }

    bool usesDem() const { return P != kWxApt && P != kWxArktikaGgak && !isFilecast() && rate >= info.minRate - 1; }
    void drain() {   // the QPSK links: the Viterbi decoder's bits come about 96 symbols late
        if (usesDem() && !resetReq.load()) dem.drain(dem.mod == Qpsk ? 160 : 0, [this](const float* I, const float* Q) { symbols(I, Q); });
    }
    void feed(const cf32* x, size_t n) {
        if (rate <= 0 || n == 0) return;
        if (resetReq.exchange(false)) resetState();
        if (clearReq.exchange(false)) { initImages(); tel.image.reset(); tel.image2.reset(); tel.lines = 0; msgLast = -1; }
        if (P == kWxArktikaGgak) ggak.feed(x, n);
        else if (isFilecast()) {
            if (fileRateOk()) { startDvb(); dvb->feed(x, n); }
        } else if (P == kWxApt) {
            aptFbOn = aptFb.load(std::memory_order_relaxed);
            for (size_t i = 0; i < n; i++) {
                cfp y;
                const cfp xin = cfp(x[i].real(), x[i].imag()) * aptRot;
                if (aptFbOn) {
                    cfp u;
                    if (aptFirF.push(xin, u)) {
                        const cfp v = u * cfp((float)std::cos(fbPh), (float)-std::sin(fbPh));
                        fbL1 += (float)fbA * (v - fbL1);
                        fbL2 += (float)fbA * (fbL1 - fbL2);
                        const double fd = std::arg(fbL2 * std::conj(fbPrev));   // radians a sample at fbRateHz
                        fbPrev = fbL2;
                        fbPh += kFbG * fd;
                        if (fbPh > kPi) fbPh -= 2 * kPi; else if (fbPh < -kPi) fbPh += 2 * kPi;
                        fbAcc += (1 + kFbG) * fd * fbRateHz; fbN++;   // Hz
                    }
                }
                if (!aptFir.push(xin, y)) { aptRot *= aptStep; continue; }
                aptRot *= aptStep;
                const float d = std::arg(y * std::conj(aptPrev));
                aptPrev = y;
                aptMean += 0.001f * (d - aptMean);
                aptCfo = aptMean * aptAudioRate / (2 * kPi);
                if (aptFbOn && fbN > 0) { aptBuf.push_back((float)(fbAcc / fbN / 17000.0)); fbAcc = 0; fbN = 0; }
                else aptBuf.push_back(d / (float)(2 * kPi * 17000.0 / aptAudioRate));
                if (aptBuf.size() >= 4096) { apt.pushAudio(aptBuf.data(), aptBuf.size()); aptBuf.clear(); }
            }
            const float m = math::mag(aptRot); if (m > 0) aptRot /= m;
        } else if (rate >= info.minRate - 1) {
            // up to each report on its own: what a report decides (another search) does not depend on the caller's blocks
            while (n > 0) {
                const size_t k = (size_t)std::min<int64_t>((int64_t)n, std::max<int64_t>(1, nextPub - nIn));
                dem.feed(x, k, [this](const float* I, const float* Q) { symbols(I, Q); });
                x += k; n -= k; nIn += (int64_t)k;
                if (nIn >= nextPub) { nextPub = nIn + (int64_t)(kPubSec * rate); report(); }
                else if (newLock) report();
                newLock = false;
            }
            return;
        }
        nIn += (int64_t)n;
        if (nIn >= nextPub) { nextPub = nIn + (int64_t)(kPubSec * rate); report(); }
    }

    cfp aptRot{1, 0}, aptStep{1, 0};
    float aptMean = 0;
    void setAptStep() { const double w = -2 * kPi * offset / std::max(1.0, rate); aptStep = cfp((float)std::cos(w), (float)std::sin(w)); }
};

WxsatReceiver::WxsatReceiver(int profile) : p_(std::make_unique<Impl>(profile)) {}
WxsatReceiver::~WxsatReceiver() = default;

void WxsatReceiver::configure(double r) {
    Impl& m = *p_;
    m.rate = r; m.setRate = r; m.nIn = 0; m.nextPub = 0;
    m.setAptStep();
    if (!m.im[0]) m.initImages();
    m.setup();
    m.resetState();
}
void WxsatReceiver::setSignalOffset(double hz) {
    Impl& m = *p_;
    m.offset = hz;
    if (m.P == kWxApt) m.setAptStep();
    else if (m.P == kWxArktikaGgak) m.ggak.setSignalOffset(hz);
    else if (m.isFilecast()) {}   // the DVB-S2 receiver works on the carrier nearest the centre, wherever it is
    else if (m.rate >= m.info.minRate - 1) m.dem.setOffset(hz);
}
bool WxsatReceiver::ready() const { return p_->isFilecast() ? p_->fileRateOk() : p_->rate >= p_->info.minRate - 1; }
void WxsatReceiver::reset() { p_->resetReq = true; }
void WxsatReceiver::clearImage() {
    { std::lock_guard<std::mutex> lk(p_->mu); p_->pub.image.reset(); p_->pub.image2.reset(); p_->pub.imageSeq++; p_->pub.seq++; }
    p_->clearReq = true;
}
void WxsatReceiver::feed(const cf32* x, size_t n) { p_->feed(x, n); }
uint64_t WxsatReceiver::idleInputSamples() const { return p_->dem.gateSkipped + (p_->dvb ? p_->dvb->idleInputSamples() : 0); }
bool WxsatReceiver::telemetry(WxsatTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->pub.seq == lastSeq) return false;
    out = p_->pub;
    return true;
}
void WxsatReceiver::clearResults() { clearImage(); }
void WxsatReceiver::setSaveDir(const std::string& dir) { if (p_->files) p_->files->setSaveDir(dir); }
void WxsatReceiver::setFilecastSymbolRate(double hz) { p_->fcSymbols = hz; p_->fcSymbolsSet = true; }
void WxsatReceiver::setFilecastPid(int pid) { if (p_->files) p_->files->setPid(pid); }
void WxsatReceiver::setAptNoiseFilter(bool on) { p_->apt.setNoiseFilter(on); }
void WxsatReceiver::setAptFmFeedback(bool on) { p_->aptFb = on; }
void WxsatReceiver::setBlocking(bool b) { p_->fileBlocking = b; }
void WxsatReceiver::flush() { p_->drain(); if (p_->dvb) { p_->dvb->flush(); } if (p_->files) p_->files->flush(); p_->report(); }
int WxsatReceiver::profile() const { return p_->P; }
void WxsatReceiver::setLogCallback(std::function<void(const std::string&)> cb) { p_->logCb = std::move(cb); }

static void putU32(std::string& s, uint32_t v) { for (int i = 0; i < 4; i++) s.push_back((char)(v >> (8 * i))); }
static uint32_t getU32(const std::string& s, size_t& p) { uint32_t v = 0; for (int i = 0; i < 4; i++) v |= (uint32_t)(uint8_t)s[p++] << (8 * i); return v; }

std::string WxsatReceiver::saveResults() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    std::string s = "WXS1";
    for (const auto& im : {p_->pub.image, p_->pub.image2}) {
        if (!im) { putU32(s, 0); continue; }
        putU32(s, 1); putU32(s, (uint32_t)im->width); putU32(s, (uint32_t)im->channels); putU32(s, (uint32_t)im->lines);
        putU32(s, (uint32_t)im->name.size()); s += im->name;
        for (const auto& l : im->line) {
            if (!l) { s.push_back(0); continue; }
            s.push_back(1);
            s.append(reinterpret_cast<const char*>(l->px.data()), l->px.size());
        }
    }
    return s;
}

bool WxsatReceiver::loadResults(const std::string& s) {
    if (s.size() < 8 || s.compare(0, 4, "WXS1") != 0) return false;
    size_t p = 4;
    std::shared_ptr<WxImage> out[2];
    for (auto& o : out) {
        if (p + 4 > s.size()) return false;
        if (getU32(s, p) == 0) continue;
        if (p + 16 > s.size()) return false;
        auto im = std::make_shared<WxImage>();
        im->width = (int)getU32(s, p); im->channels = (int)getU32(s, p); im->lines = (int)getU32(s, p);
        const uint32_t nl = getU32(s, p);
        if (im->width <= 0 || im->channels <= 0 || im->lines < 0 || im->lines > 50000 || nl > 200 || p + nl > s.size()) return false;
        im->name.assign(s, p, nl); p += nl;
        const size_t perLine = (size_t)im->width * (size_t)im->channels;
        im->line.resize((size_t)im->lines);
        for (int y = 0; y < im->lines; y++) {
            if (p >= s.size()) return false;
            if (s[p++] == 0) continue;
            if (p + perLine > s.size()) return false;
            auto l = std::make_shared<WxLine>();
            l->idx = y;
            l->px.assign(s.begin() + (std::ptrdiff_t)p, s.begin() + (std::ptrdiff_t)(p + perLine));
            p += perLine;
            im->line[(size_t)y] = l;
        }
        o = im;
    }
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->pub.image = out[0]; p_->pub.image2 = out[1]; p_->pub.imageSeq++; p_->pub.seq++;
    return true;
}

ModeTuning wxsatTuning(int p) {
    const WxProfileInfo& i = wxProfile(p);
    ModeTuning t;
    t.stdMode = i.family + 2; t.id = i.id; t.name = i.name;
    t.minMhz = 1; t.maxMhz = 12000; t.defMhz = i.defMhz;
    t.sampleRate = i.sampleRate; t.basebandHz = 0;
    t.bandwidthMhz = p == kWxHimawariCast ? 3.2 : p == kWxGeoNetCast ? 36 : p == kWxApt ? 0.05 : p == kWxNoaaDsb || p == kWxArktikaGgak ? 0.05 : p == kWxElektroRdas || p == kWxArktikaRdas ? 45 : i.symbolRate / 1e6 * 1.4;
    t.minSampleRate = i.minRate;
    t.tuneOffsetHz = (p == kWxApt || p == kWxNoaaDsb) ? 100000 : 0;
    t.carrierAtCentre = (p == kWxNoaaHrpt || p == kWxNoaaDsb || p == kWxMeteorHrpt);
    return t;
}

} // namespace dect2
