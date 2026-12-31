// Demodulator of the SatDump tier 3 links: a copy of the one in wxsat_rx.cpp (kept separate: that file is changing on other branches) with OQPSK and FSK added.
// Written for OnAir; link parameters from SatDump (GPL-3.0, Copyright Aang23 and contributors).
#pragma once
#include "dect2/common/mathconst.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/rrc.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <complex>
#include <cstdint>
#include <functional>
#include <vector>

namespace dect2::sd3 {
using math::kPi;
using cfp = std::complex<float>;

// sum of h[k] x[k], k < n, in eight running sums (they vectorise and pipeline; one running sum waited on each add: 4.1, docs/CPU-4.1.md)
inline float dot8(const float* h, const float* x, int n) {
    float a[8] = {};
    int k = 0;
    for (; k + 8 <= n; k += 8)
        for (int j = 0; j < 8; j++) a[j] += h[k + j] * x[k + j];
    for (; k < n; k++) a[0] += h[k] * x[k];
    return ((a[0] + a[1]) + (a[2] + a[3])) + ((a[4] + a[5]) + (a[6] + a[7]));
}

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
    void put(cfp x) {
        pos = (pos == 0 ? n : pos) - 1;
        re[(size_t)pos] = re[(size_t)pos + n] = x.real();
        im[(size_t)pos] = im[(size_t)pos + n] = x.imag();
    }
    bool push(cfp x, cfp& out) {
        put(x);
        if (++cnt < dec) return false;
        cnt = 0;
        out = {dot8(taps.data(), &re[(size_t)pos], n), dot8(taps.data(), &im[(size_t)pos], n)};
        return true;
    }
};

// Symmetric matched filter
struct Rrc {
    std::vector<float> h, re, im;
    int n = 0, pos = 0;
    void design(double sps, double alpha) {
        const int half = std::max(4, (int)std::ceil(4 * sps));
        n = 2 * half + 1;
        h.resize((size_t)n);
        double e = 0;
        for (int i = 0; i < n; i++) { h[(size_t)i] = (float)dsp::rrc((i - half) / sps, alpha); e += h[(size_t)i] * h[(size_t)i]; }
        for (auto& v : h) v /= (float)std::sqrt(e);
        re.assign((size_t)n * 2, 0); im.assign((size_t)n * 2, 0);
        pos = 0;
    }
    void clear() { std::fill(re.begin(), re.end(), 0.f); std::fill(im.begin(), im.end(), 0.f); pos = 0; }
    inline __attribute__((always_inline)) cfp push(cfp x, bool complexIn) {
        pos = (pos == 0 ? n : pos) - 1;
        re[(size_t)pos] = re[(size_t)pos + n] = x.real();
        const float a = dot8(h.data(), &re[(size_t)pos], n);
        if (!complexIn) return {a, 0};
        im[(size_t)pos] = im[(size_t)pos + n] = x.imag();
        return {a, dot8(h.data(), &im[(size_t)pos], n)};
    }
};

constexpr size_t kCheck = 1024;
inline bool nonFinite(float v) { return (std::bit_cast<uint32_t>(v) & 0x7F800000u) == 0x7F800000u; }
inline bool allFinite(const cf32* x, size_t n) {
    const float* f = reinterpret_cast<const float*>(x);
    uint32_t most = 0;
    for (size_t i = 0; i < 2 * n; i++) most = std::max(most, std::bit_cast<uint32_t>(f[i]) & 0x7F800000u);
    return most != 0x7F800000u;
}
inline void zeroNonFinite(cf32* x, size_t n) {
    for (size_t at = 0; at < n; at += kCheck) {
        const size_t end = std::min(n, at + kCheck);
        if (allFinite(x + at, end - at)) continue;
        for (size_t i = at; i < end; i++) if (nonFinite(x[i].real()) || nonFinite(x[i].imag())) x[i] = cf32(0, 0);
    }
}

enum Mod { Pm, Bpsk, Qpsk, Oqpsk, Fsk };

inline void loopGains(double bl, double zeta, double& a, double& b) {
    const double w = bl / (zeta + 1.0 / (4 * zeta));
    const double d = 1 + 2 * zeta * w + w * w;
    a = 4 * zeta * w / d; b = 4 * w * w / d;
}

// The input of a rest: mixed to the offset and decimated by the filter of the loops, in blocks. The samples behind the filter come out as
// from FirDec; the last ones before it stay here, for the loops to go on with. The caller's blocks make no difference, not in the last digit
// either: loops that find no signal go another way from there. desamp() rounds by how many samples it is asked for, so what is mixed waits
// for the end of its kMix samples, or for settle().
class Narrow {
public:
    void configure(const FirDec& f, int ratio) { ratio_ = ratio; taps_ = ratio > 1 ? f.taps : std::vector<float>(); hist_ = ratio > 1 ? taps_.size() - 1 : 0; clear(); }
    void setStep(double w) {   // radians a sample; what is in the filter is turned along. After settle() or clear()
        if (w == w_) return;
        for (size_t i = 0; i < hist_ && i < re_.size(); i++) {
            const cfp v = cfp(re_[i], im_[i]) * std::polar(1.f, (float)std::remainder((w - w_) * ((double)i - (double)hist_), 2 * kPi));
            re_[i] = v.real(); im_[i] = v.imag();
        }
        base_ = phasor(); at_ = 0; w_ = w;
        for (size_t i = 0; i < kMix; i++) { tr_[i] = (float)std::cos(w * (double)i); ti_[i] = (float)std::sin(w * (double)i); }
    }
    void clear() { std::fill(re_.begin(), re_.end(), 0.f); std::fill(im_.begin(), im_.end(), 0.f); cnt_ = 0; fill_ = 0; base_ = 1; at_ = 0; }
    size_t ready() const { return ((size_t)cnt_ + fill_) / (size_t)ratio_; }        // samples that settle() gives
    int waiting() const { return (int)(((size_t)cnt_ + fill_) % (size_t)ratio_); }   // samples since the last one that came out
    size_t history() const { return hist_; }
    cfp past(size_t i) const { return {re_[i], im_[i]}; }   // of the last history() samples, mixed, the oldest first; after settle()
    std::complex<double> phasor() const { return base_ * std::polar(1.0, w_ * (double)at_); }   // of the next sample
    void push(const cf32* x, size_t n, std::vector<cfp>& out) {
        cf32 clean[kMix];
        for (size_t k; n > 0; x += k, n -= k) {
            k = std::min(n, kMix - at_);
            const cf32* from = x;
            if (!allFinite(x, k)) { std::copy(x, x + k, clean); zeroNonFinite(clean, k); from = clean; }
            const float* v = reinterpret_cast<const float*>(from);
            if (re_.size() < hist_ + kMix) { re_.resize(hist_ + kMix, 0.f); im_.resize(hist_ + kMix, 0.f); }
            float *re = re_.data() + hist_ + fill_, *im = im_.data() + hist_ + fill_;   // fill_ <= at_
            const float br = (float)base_.real(), bi = (float)base_.imag(), *tr = tr_ + at_, *ti = ti_ + at_;
            if (w_ == 0) for (size_t i = 0; i < k; i++) { re[i] = v[2 * i]; im[i] = v[2 * i + 1]; }
            else for (size_t i = 0; i < k; i++) {
                const float c = br * tr[i] - bi * ti[i], s = br * ti[i] + bi * tr[i];
                re[i] = v[2 * i] * c - v[2 * i + 1] * s; im[i] = v[2 * i] * s + v[2 * i + 1] * c;
            }
            const bool full = (at_ += k) == kMix;
            if (full) { at_ = 0; base_ *= std::polar(1.0, w_ * (double)kMix); base_ /= std::abs(base_); }
            if (ratio_ == 1) { for (size_t i = 0; i < k; i++) out.emplace_back(re[i], im[i]); continue; }
            fill_ += k;
            if (full) settle(out);
        }
    }
    void settle(std::vector<cfp>& out) {
        if (fill_ == 0) return;
        const int first = ratio_ - 1 - cnt_, m = (int)ready();   // first: the newest sample of the first one out
        if (m > 0) {
            float a[kMix], b[kMix];
            dect2::desamp(re_.data() + first, ratio_, taps_.data(), a, m, (int)taps_.size());
            dect2::desamp(im_.data() + first, ratio_, taps_.data(), b, m, (int)taps_.size());
            for (int i = 0; i < m; i++) out.emplace_back(a[i], b[i]);
        }
        cnt_ = waiting();
        const auto from = (std::ptrdiff_t)fill_, to = (std::ptrdiff_t)(fill_ + hist_);
        std::copy(re_.begin() + from, re_.begin() + to, re_.begin());
        std::copy(im_.begin() + from, im_.begin() + to, im_.begin());
        fill_ = 0;
    }
private:
    static constexpr size_t kMix = 1024;
    std::vector<float> taps_, re_, im_;
    float tr_[kMix] = {}, ti_[kMix] = {};
    size_t hist_ = 0, at_ = 0, fill_ = 0;   // fill_: samples mixed and not yet filtered
    int ratio_ = 1, cnt_ = 0;
    double w_ = 0;
    std::complex<double> base_{1, 0};
};

class Demod {
public:
    double inRate = 0, sym = 0, offsetHz = 0, decRate = 0;
    Mod mod = Bpsk;
    bool acquired = false, acqPending = false;
    double cfoCoarse = 0;
    float agc = 1, carrierLock = 0, snrDb = 0;
    float turns = 0;                    // how often a symbol has the other sign than the one before: half of them with data, none on a carrier
    std::vector<std::pair<float, float>> cons;
    size_t consPos = 0;
    double acqPeak = 0;
    std::function<void(float)> onFsk;   // FSK: the discriminator output, before the matched filter and the clock

    // Rest on noise (canRest, set before configure): the samples are only decimated and kept, and every kLookEvery of signal the power-law spectrum of the
    // last few milliseconds is looked at. With a carrier line in it the loops start on the samples kept, so the start of a signal is not lost.
    static constexpr double kLookEvery = 0.05;
    // the line against the spectrum next to it, over kLookBlocks transforms: noise shaped by a filter has a hump there, not a line
    static constexpr double kGatePeak = 7.0;
    static constexpr double kSameLineRest = 2.0;   // seconds a line that is not ours is left alone, unless it grows
    static constexpr double kWatchEvery = 0.25;    // awake without frames (watch): seconds between two looks
    // everyLink (S-band CCSDS, GVAR, MDL and CDA, set before configure): links that decode far below where the fourth power shows a line. See signalLine().
    static constexpr double kGateLine = 8.0, kGateClock = 6.0, kGatePair = 5.0;   // about one wake an hour on noise, each
    static constexpr double kWeakLine = 6.0;   // with a clock, a line this high is where the loops start: noise has one in about 300 looks
    static constexpr double kLookSec = 0.11, kRound = 3, kRoundSec = 0.2;   // a slow link gets shorter transforms; the time from look to look, in looks and at most
    bool everyLink = false;
    bool canRest = false, resting = false, watch = false;
    int gone = 0;                       // looks in a row that found no line while watching
    double linePeak = 0;                // the line of the last look that found one
    uint64_t worked = 0;                // input samples that went through the loops
    std::function<void()> onWake;       // before the first symbol after a rest
    // everyLink: where the last frames were received has precedence over a stronger line elsewhere, for as long as it takes Doppler and longer. While
    // nothing is there another line gets a turn, and then the place again: the signal may be back too weak to show. Away from the place it is
    // looked at all the time, and what was kept is received there when the signal is back. A line at the place that gives no frames is left
    // for a stronger one too, but seldom. Of several lines, also before the first frame, the strongest comes first and then the others.
    static constexpr double kDrift = 1000, kDriftMost = 120000;   // Hz a second since the last frame, and at most: a whole pass
    static constexpr double kHold = 4, kGrown = 1.5;              // turns; times the line that was left
    static constexpr double kClockBack = 0.5;     // of kGateClock: QPSK with a stronger signal next to it, one in a hundred on noise costs one turn
    double turnSec = 0.5;               // long enough for the first frames
    std::function<void(double)> onRestart;   // the loops are about to start, at this carrier
    bool away() const { return away_; }
    void seen(double cfo) { known_ = true; away_ = false; knownOff_ = cfo; knownAge_ = turn_ = 0; tried_.clear(); }   // a signal of this link, there
    // rest again. remember: the line is not ours, it does not wake the loops for a while
    void giveUp(bool remember) {
        resting = true; keep_.clear(); narrow_.clear(); need_ = lookLen_;
        failLeft_ = remember ? (int64_t)(kSameLineRest * inRate) : 0; failOff_ = lineOff_; failPeak_ = linePeak;
        cfoCoarse = 0; startLoops(); watch = false; gone = 0; tried_.clear();
        carrierLock = 0; snrDb = 0; turns = 0; cons.clear(); consPos = 0;
    }

    void configure(double rate, double symbolRate, Mod m, double alpha) {
        inRate = rate; sym = symbolRate; mod = m; alpha_ = alpha;
        int ratio = (int)std::floor(rate / (4.0 * sym));
        if (ratio < 2) ratio = 1;
        ratio_ = ratio;
        decRate = rate / ratio;
        if (ratio > 1) fir_.design(ratio, 0.5 / ratio * 0.95);
        spsNom_ = decRate / sym;
        rrc_.design(spsNom_, alpha);
        // loop bandwidths per symbol
        loopGains(m == Pm ? 0.004 * (spsNom_ / 4.0) : m == Bpsk ? 0.008 : 0.005, 0.707, cA_, cB_);
        tBl_ = m == Fsk ? 0.02 : 0.006;
        lookLog_ = kAcqLog;
        if (everyLink) while (lookLog_ > 12 && (double)kLookBlocks * (1 << lookLog_) / decRate > kLookSec) lookLog_--;
        lookLen_ = (size_t)kLookBlocks << lookLog_;
        roundLen_ = std::max(lookLen_, (size_t)(kLookEvery * decRate));
        if (everyLink && ratio > 1) roundLen_ = std::max(roundLen_, (size_t)std::min(kRound * (double)lookLen_, kRoundSec * decRate));
        win_.resize((size_t)1 << lookLog_);
        for (size_t i = 0; i < win_.size(); i++) win_[i] = 0.5f - 0.5f * (float)std::cos(2 * kPi * (double)i / (double)win_.size());
        narrow_.configure(fir_, ratio);
        std::vector<cfp>().swap(keep_);
        resetAll();
    }
    void setOffset(double hz) {
        if (hz != offsetHz) failLeft_ = 0;   // the line left alone was at the old offset
        const double by = hz - offsetHz;
        if (std::fabs(by) <= loopReach()) knownOff_ -= by; else { known_ = away_ = false; tried_.clear(); }   // another signal is wanted
        offsetHz = hz; updateStep();
        if (by != 0) narrow_.settle(keep_);
        narrow_.setStep(-2 * kPi * hz / inRate);
        if (by == 0 || keep_.empty()) return;
        if (std::fabs(by) > 0.05 * decRate) { keep_.clear(); narrow_.clear(); need_ = std::max(lookLen_, need_ - lookLen_ * (size_t)again_); again_ = false; return; }   // what is kept is of another channel
        for (size_t i = 0; i < keep_.size(); i++) keep_[i] *= std::polar(1.f, (float)std::remainder(-2 * kPi * by / inRate * keptAt(i), 2 * kPi));
    }
    void resetAll() {
        fir_.clear(); rrc_.clear();
        rot_ = 1; for (auto& h : h_) h = 0;
        acquired = (mod == Fsk); acq_.clear(); acq_.reserve(kAcq); cfoCoarse = 0; updateStep();
        prevFsk_ = {1, 0}; fskDc_ = 0; fskAvg_ = 0; prevI_ = 0; oqHave_ = false;
        startLoops();
        resting = canRest; keep_.clear(); narrow_.clear(); narrow_.setStep(-2 * kPi * offsetHz / inRate); need_ = lookLen_; again_ = false; failLeft_ = 0; failOff_ = 0; failPeak_ = linePeak = lineOff_ = 0; worked = 0; watch = false; gone = 0;
        known_ = away_ = false; knownOff_ = 0; knownAge_ = turn_ = 0; tried_.clear();
        carrierLock = 0; snrDb = 0; turns = 0; meanAbs_ = 0; varAbs_ = 0;
        cons.clear(); consPos = 0;
    }
    bool carrierSeen() const { return carrierSeen_; }
    size_t kept() const { return keptCount() * (size_t)ratio_ + (size_t)narrow_.waiting(); }   // samples of the input
    void reacquire() { acquired = (mod == Fsk); acq_.clear(); }
    double currentCfo() const { return cfoCoarse + freq_ * decRate / (2 * kPi); }

    template<class S> void feed(const cf32* x, size_t n, S&& sink) {
        while (resting && n > 0) {
            const size_t k = std::min(n, untilKept(need_));
            keep(x, k); pass(k);
            x += k; n -= k; failLeft_ = std::max<int64_t>(0, failLeft_ - (int64_t)k);
            if (keptCount() < need_) return;
            narrow_.settle(keep_);
            double off = 0;
            const double peak = look(keep_.data() + (keep_.size() - lookLen_), lookLen_, off);
            if (peak >= gate() && !ignored(off, peak)) {
                // A signal that has just begun may show its clock and not yet its carrier, and the loops would start off it: one more look, nothing is lost
                if (!carrierSeen_ && !again_) { again_ = true; need_ += lookLen_; } else wake(off, peak, sink);
            } else {   // the end stays: a signal may have begun in it, too short to show
                keep_.erase(keep_.begin(), keep_.end() - (std::ptrdiff_t)lookLen_);
                need_ = lookLen_ + roundLen_; again_ = false;
            }
        }
        if (n == 0) return;
        if (!canRest || !watch) { if (canRest) { keep_.clear(); narrow_.clear(); toWatch_ = 0; need_ = lookLen_; gone = 0; } run(x, n, sink); pass(n); return; }
        while (n > 0) {
            size_t k = (size_t)std::min<int64_t>((int64_t)n, toWatch_);
            if (toWatch_ == 0) { if (keptCount() == 0 && narrow_.waiting() == 0) narrow_.clear(); k = std::min(n, untilKept(need_)); keep(x, k); } else toWatch_ -= (int64_t)k;
            run(x, k, sink); pass(k);
            x += k; n -= k;
            if (keptCount() < need_) continue;
            narrow_.settle(keep_);
            double off = 0;
            const double peak = look(keep_.data() + (keep_.size() - lookLen_), lookLen_, off);
            if (peak >= gate() || !tried_.empty()) { gone = 0; linePeak = peak; lineOff_ = off; } else gone++;
            if (everyLink) takeTurns(sink);
            else if (gone == 0 && offLine(off)) { cfoCoarse = off; startLoops(); }   // the loops ran away from the line
            if (away_ && !keep_.empty()) { keep_.erase(keep_.begin(), keep_.end() - (std::ptrdiff_t)lookLen_); need_ = lookLen_ + roundLen_; }
            else { keep_.clear(); need_ = lookLen_; toWatch_ = away_ || turn_ == 0 ? 0 : (int64_t)(kWatchEvery * inRate); }
        }
    }

    // The recording ends: what is kept since the last look gets one too. whole: nothing but these samples was ever fed; they are
    // demodulated in any case when they are too few for a look. Without a line nothing changes, more samples may follow.
    template<class S> void flush(bool whole, S&& sink) {
        if (!resting) return;
        narrow_.settle(keep_);
        if (keep_.empty() || keep_.size() == lookLen_) return;   // that one was looked at
        const size_t n = std::min(keep_.size(), lookLen_);
        double off = 0;
        const double peak = look(keep_.data() + (keep_.size() - n), n, off);
        if (n < lookLen_ && whole) wake(off, peak, sink);
        else if (peak >= (n < lookLen_ ? gate() * kGateShort / kGatePeak : gate()) && !ignored(off, peak)) wake(off, peak, sink);
    }

private:
    double gate() const { return everyLink ? 1.0 : kGatePeak; }   // signalLine() gives its lines in units of their gates
    static constexpr double kSamePlace = 2000;   // Hz
    struct Line { double peak = 0, off = 0; };   // in units of its gate, and Hz
    Line here_, there_;                 // of the last look: at the known place, and the strongest one that is not that and not in tried_
    std::vector<double> tried_;         // lines that had their turn, Hz
    bool known_ = false, away_ = false;
    double knownOff_ = 0, leftPeak_ = 0;
    double clock_ = 0, leftClock_ = 0;  // QPSK: a clock without a carrier at the place, with one elsewhere
    int64_t knownAge_ = 0, turn_ = 0;   // samples since the last frame, and since the loops came where they are
    void pass(size_t n) { knownAge_ += (int64_t)n; turn_ += (int64_t)n; }
    double loopReach() const { return std::max(kSamePlace, 0.005 * sym); }
    double placeReach() const { return loopReach() + std::min(kDriftMost, kDrift * (double)knownAge_ / inRate); }
    bool offLine(double off) const { return std::fabs(off - currentCfo()) > 0.005 * sym; }

    // awake without frames, after a look
    template<class S> void takeTurns(S&& sink) {
        const bool here = here_.peak >= 1, there = there_.peak >= 1;
        const double turn = turnSec * inRate, place = here && carrierSeen_ ? here_.off : knownOff_;
        const bool done = there && (double)turn_ >= turn;
        if (!there) tried_.clear();   // each had its turn: all over again
        if (!known_) {
            if (done) { tried_.push_back(there_.off); turn_ = 0; }   // the next look finds another line, or none
            else if (there && carrierSeen_ && offLine(there_.off)) { turn_ = 0; restart(there_.off, sink); }
        } else if (away_) {
            if (done) tried_.push_back(there_.off);
            if (!there || (double)turn_ >= turn || (here && here_.peak >= kGrown * leftPeak_) || clock_ >= std::max(kClockBack, 2 * leftClock_)) { away_ = false; turn_ = 0; restart(place, sink); }
            else if (offLine(there_.off)) restart(there_.off, sink);
        } else if (there && (here ? there_.peak >= here_.peak && (double)turn_ >= kHold * turn : (double)turn_ >= turn)) {
            away_ = true; turn_ = 0; leftPeak_ = here ? here_.peak : 0; leftClock_ = clock_;
            restart(there_.off, sink);
        } else if (here && carrierSeen_ && offLine(place)) restart(place, sink);
    }
    static constexpr double kGateShort = 20;     // fewer transforms to average: the peaks of noise are higher
    bool ignored(double off, double peak) const { return failLeft_ > 0 && std::fabs(off - failOff_) < kSamePlace && peak < 1.5 * failPeak_; }
    void keep(const cf32* x, size_t n) {
        if (keep_.capacity() < std::max(need_, lookLen_)) keep_.reserve(std::max(need_, lookLen_));
        narrow_.push(x, n, keep_);
    }
    size_t keptCount() const { return keep_.size() + narrow_.ready(); }
    // samples of the input until this many are kept
    size_t untilKept(size_t len) const { return (len - keptCount()) * (size_t)ratio_ - (size_t)narrow_.waiting(); }
    // the time of a kept sample, in samples of the input before the next one: the middle of the filter
    double keptAt(size_t i) const {
        return -(1.0 + narrow_.waiting()) - (double)(keep_.size() - 1 - i) * ratio_ - (double)narrow_.history() / 2;
    }
    template<class S> void wake(double off, double peak, S&& sink) {
        linePeak = peak; lineOff_ = off;
        resting = false; acquired = true;
        away_ = known_ && here_.peak < 1 && there_.peak >= 1; turn_ = 0; leftPeak_ = 0; leftClock_ = clock_;
        if (onWake) onWake();
        restart(off, sink);
    }
    template<class S> void restart(double off, S&& sink) { if (onRestart) onRestart(off); begin(off, sink); }
    // the loops start at this carrier, on the samples kept
    template<class S> void begin(double off, S&& sink) {
        cfoCoarse = off; startLoops();
        const size_t from = signalStart();
        worked += kept() - from * (size_t)ratio_;
        // The loops take the kept samples from behind their filter, turned to the carrier. The filter then gets the input before the next
        // sample, turned the same way: what follows joins without a gap or a jump of the phase.
        const double w = -2 * kPi * cfoCoarse / inRate;
        const auto turn = [w](double at) { return cfp(std::polar(1.0, std::remainder(w * at, 2 * kPi))); };
        for (size_t i = from; i < keep_.size(); i++) sample(keep_[i] * turn(keptAt(i)), sink);
        if (ratio_ > 1) {
            for (size_t i = 0; i < narrow_.history(); i++) fir_.put(narrow_.past(i) * turn((double)i - (double)narrow_.history()));
            fir_.cnt = narrow_.waiting();
        }
        rot_ = cfp(narrow_.phasor()) * std::conj(step_);   // loops() turns it by a step first
        keep_.clear(); narrow_.clear(); need_ = lookLen_; toWatch_ = 0; again_ = false;
    }

    // a NaN or an infinite sample would stay in the filters and the loops for good
    template<class S> void run(const cf32* x, size_t n, S&& sink) {
        worked += n;
        cf32 clean[kCheck];
        for (size_t k; n > 0; x += k, n -= k) {
            k = std::min(n, kCheck);
            const cf32* from = x;
            if (!allFinite(x, k)) { std::copy(x, x + k, clean); zeroNonFinite(clean, k); from = clean; }
            loops(from, k, sink);
        }
    }

    template<class S> void loops(const cf32* x, size_t n, S&& sink) {
        for (size_t i = 0; i < n; i++) {
            rot_ *= step_;
            if (((++renorm_) & 4095) == 0) rot_ /= std::abs(rot_);
            cfp v = cfp(x[i].real(), x[i].imag()) * rot_;
            cfp y;
            if (ratio_ == 1) y = v; else if (!fir_.push(v, y)) continue;
            sample(y, sink);
        }
    }

    static constexpr int kAcqLog = 15, kAcq = 1 << kAcqLog, kLookBlocks = 4;
    int lookLog_ = kAcqLog;             // of the transforms of a look
    bool carrierSeen_ = true;           // the last look gives the carrier too, not only that there is a signal
    std::vector<cfp> keep_;             // the samples since the last look, and that look's, mixed to offsetHz and decimated
    Narrow narrow_;
    std::vector<float> win_;            // Hann, one transform long
    size_t lookLen_ = 0, roundLen_ = 0, need_ = 0;   // of kept samples
    int64_t failLeft_ = 0, toWatch_ = 0;   // samples of the input
    double failOff_ = 0, failPeak_ = 0, lineOff_ = 0;
    bool lastUp_ = false;
    bool again_ = false;                // the clock of a signal was seen: this look is for its carrier
    std::vector<cfp> acq_;
    FirDec fir_;
    Rrc rrc_;
    int ratio_ = 1;
    double spsNom_ = 2, sps_ = 2, alpha_ = 0.5, cA_ = 0.01, cB_ = 1e-4, tBl_ = 0.005;
    double phase_ = 0, freq_ = 0, t_ = 1;
    std::complex<double> rotD_{1, 0};
    cfp rot_{1, 0}, step_{1, 0};
    uint32_t renorm_ = 0;
    cfp h_[4];
    int strobePh_ = 0;
    cfp lastStrobe_{0, 0}, mid_{0, 0};
    float meanAbs_ = 0, varAbs_ = 0;
    cfp prevFsk_{1, 0};
    float fskDc_ = 0, fskAvg_ = 0, prevI_ = 0;
    bool oqHave_ = false;
    void updateStep() {
        const double w = -2 * kPi * (offsetHz + cfoCoarse) / inRate;
        step_ = cfp((float)std::cos(w), (float)std::sin(w));
    }

    void startLoops() {
        fir_.clear(); rrc_.clear();
        for (auto& h : h_) h = 0;
        rot_ = 1; updateStep();
        phase_ = 0; freq_ = 0; t_ = spsNom_ / 2; strobePh_ = 0; lastStrobe_ = 0; mid_ = 0; sps_ = spsNom_;
        oqHave_ = false; agc = 0.1f; meanAbs_ = 0; varAbs_ = 0;
    }

    // The line of the signal in these kept samples, against the spectrum next to it (under kGatePeak: none). off: its carrier against offsetHz.
    // The one at the known place comes first.
    double look(const cfp* x, size_t n, double& off) {
        std::vector<cfp> y(x, x + n);
        if (everyLink) {
            here_ = Line(); clock_ = 0;
            there_.peak = signalLine(y, there_.off);
            const Line& l = here_.peak >= 1 ? here_ : there_;
            off = l.off;
            return l.peak;
        }
        if (powerLine(y, off) < kGatePeak) return 0;
        // a steady carrier has a line in every power: without the carriers the line of a signal is still there
        dropCarriers(y);
        return powerLine(y, off);
    }

    // Where in keep_ the signal just found begins: the loops wander on the noise before it and then take longer. The line is followed back in
    // short pieces (1: noise); the start is where the sum of what they have above a quarter of the line is largest. Not clear: everything.
    size_t signalStart() {
        constexpr size_t kPiece = 4096;
        if (ratio_ > 1 && !everyLink) return 0;   // the line is buried in the noise of the whole band there
        if (!carrierSeen_) return 0;
        return lineStart(keep_, cfoCoarse / decRate, ratio_ > 1 ? (size_t)1 << (lookLog_ - 4) : kPiece);
    }
    // in x; carrier: in cycles a sample
    size_t lineStart(const std::vector<cfp>& x, double carrier, size_t kPiece) const {
        const int mult = mod == Pm ? 1 : mod == Bpsk ? 2 : 4;   // a residual carrier is a line itself
        const double w = -2 * kPi * std::remainder(mult * carrier, 1.0);
        const cfp st((float)std::cos(w), (float)std::sin(w));
        const size_t pieces = x.size() / kPiece;
        std::vector<double> m(pieces);
        for (size_t p = 0; p < pieces; p++) {
            cfp rot(1, 0), sum(0, 0);
            for (size_t i = p * kPiece; i < (p + 1) * kPiece; i++) {
                cfp v = x[i] / std::sqrt(std::norm(x[i]) + 1e-20f);
                for (int k = mult; k > 1; k /= 2) v *= v;
                sum += v * rot; rot *= st;
            }
            m[p] = (double)std::norm(sum) / kPiece;
        }
        const size_t inLook = std::min(pieces, lookLen_ / kPiece);
        double line = 0;
        for (size_t p = pieces - inLook; p < pieces; p++) line += m[p] / (double)inLook;
        if (line < 4) return 0;
        double acc = 0, top = 0;
        size_t from = pieces;
        for (size_t p = pieces; p-- > 0;) { acc += std::min(m[p], line) - (1 + (line - 1) / 4); if (acc > top) { top = acc; from = p; } }
        return from == pieces || from < 2 ? 0 : (from - 1) * kPiece;   // a piece early
    }

    // The strongest line in the power-law spectrum against the bins next to it
    double powerLine(const std::vector<cfp>& y, double& off) {
        const int N = 1 << lookLog_;
        constexpr int kGuard = 16, kNear = 256;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N, 0.f);
        const float* win = win_.data();
        const int mult = mod == Pm ? (everyLink ? 2 : 1) : mod == Bpsk ? 2 : 4;
        for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)N) {
            const float* v = reinterpret_cast<const float*>(y.data() + at);
            for (int i = 0; i < N; i++) {
                float a = v[2 * i], c = v[2 * i + 1];
                const float g = 1.f / std::sqrt(a * a + c * c + 1e-20f);   // by the amplitude first: the power of a weak input is not lost
                a *= g; c *= g;
                for (int m = mult; m > 1; m /= 2) { const float t = a * a - c * c; c = 2 * a * c; a = t; }
                re[(size_t)i] = a * win[i]; im[(size_t)i] = c * win[i];
            }
            fftSplit(re.data(), im.data(), lookLog_, false);
            for (int i = 0; i < N; i++) pow[(size_t)i] += re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        }
        const auto bin = [&](int k) { return pow[(size_t)((k + 2 * N) % N)]; };
        const int maxBin = (int)(0.45 * N);
        const auto line = [&](int best, double& at) {
            double side = 0;
            for (int d = kGuard + 1; d <= kNear; d++) side += bin(best - d) + bin(best + d);
            const double l = bin(best - 1), c = bin(best), r = bin(best + 1), d = 2 * c - l - r;
            at = (best + (d > 0 ? 0.5 * (r - l) / d : 0)) * decRate / N / mult;
            return c / std::max(1e-9, side / (2 * (kNear - kGuard)));
        };
        const Skip skip = atPlace(bin, line, N, mult, maxBin, kGateLine);
        const auto strongest = [&](int most) {
            int best = 0;
            float top = -1;
            for (int i = 0; i <= 2 * most; i++) {   // 0, 1 .. most, -most .. -1
                const int k = i <= most ? i : i - 2 * most - 1;
                if (!skip.has(k, N) && bin(k) > top) { top = bin(k); best = k; }
            }
            return best;
        };
        // PM of which nothing is known: what is less than half a symbol rate off comes before a stronger line further out
        if (everyLink && mod == Pm && !known_) {
            const double peak = line(strongest(std::min(maxBin, (int)(0.45 * sym * mult / decRate * N))), off);
            if (peak >= kGateLine) return peak;
        }
        return line(strongest(maxBin), off);
    }

    // Bins of a spectrum in which carriers are mult times as far: the line at the known place goes to here_. It and
    // those that had their turn are left out of the search for another.
    struct Skip {
        std::vector<int> mid;
        int by = 0;
        bool has(int k, int N) const { for (int m : mid) { const int d = (((k - m) % N) + N) % N; if (std::min(d, N - d) <= by) return true; } return false; }
    };
    template<class B, class L> Skip atPlace(B&& bin, L&& line, int N, int mult, int most, double gateOf) {
        const double perHz = mult * (double)N / decRate;
        Skip skip;
        skip.by = std::max(4, (int)std::ceil(loopReach() * perHz));
        for (double hz : tried_) skip.mid.push_back((int)std::lround(hz * perHz));
        if (!known_) return skip;
        int best = (int)std::lround(knownOff_ * perHz);
        skip.mid.push_back(best);
        const int by = std::min(most, (int)std::ceil(placeReach() * perHz));
        for (int k = skip.mid.back() - by; k <= skip.mid.back() + by; k++) if (bin(k) > bin(best)) best = k;
        here_.peak = line(best, here_.off) / gateOf;
        if (here_.peak >= 1) skip.mid.back() = best;
        return skip;
    }

    // everyLink: a signal in the channel is told by what only its data make, steady carriers are taken out first. At least 1: there is one.
    //   BPSK: the line at twice the carrier. PM with a residual carrier: the same line of its data, a carrier alone may be anybody's.
    //   QPSK: the line at four times the carrier, or that of the envelope at the symbol rate, which is there at lower levels.
    //   OQPSK: the square has two lines, a symbol rate above and below twice the carrier.
    double signalLine(std::vector<cfp>& y, double& off) {
        limitPeaks(y);
        dropCarriers(y);
        carrierSeen_ = true;
        if (mod == Oqpsk) return clockPair(y, off) / kGatePair;
        const double line = powerLine(y, off) / kGateLine;
        if (mod != Qpsk || here_.peak >= 1 || (!known_ && (line >= 1 || !tried_.empty()))) return line;
        clock_ = clockLine(y) / kGateClock;
        if (line >= 1) return line;
        carrierSeen_ = false;
        if (line * kGateLine < kWeakLine) off = 0;
        if (!known_) return clock_;
        here_ = {clock_, knownOff_};   // nothing tells where it is: there, most likely
        return line;
    }

    // Impulses: the lines are looked for in squares, where a short one far above the signal would bury them. No sample of a transform stays above
    // three times the median amplitude (of a thousand of them); noise and signals are above it once in 500 samples.
    void limitPeaks(std::vector<cfp>& y) const {
        constexpr size_t kPick = 1024, kPiece = 32;
        const size_t N = (size_t)1 << lookLog_, by = N / kPick;
        float m[kPick];
        for (size_t at = 0; at + N <= y.size(); at += N) {
            for (size_t i = 0; i < kPick; i++) m[i] = std::norm(y[at + i * by]);
            std::nth_element(m, m + kPick / 2, m + kPick);
            const float top = 9 * m[kPick / 2];
            if (!(top > 0)) continue;   // half of it is silence
            for (size_t i = at; i < at + N; i += kPiece) {
                float* v = reinterpret_cast<float*>(y.data() + i);
                int over = 0;
                for (size_t k = 0; k < kPiece; k++) over += v[2 * k] * v[2 * k] + v[2 * k + 1] * v[2 * k + 1] > top;
                if (over == 0) continue;
                for (size_t k = i; k < i + kPiece; k++) { const float p = std::norm(y[k]); if (p > top) y[k] *= std::sqrt(top / p); }
            }
        }
    }

    // Spectrum of y^2, or of y times the sample after it: the transforms of a look added up. y has the window of dropCarriers.
    std::vector<float> squareSpectrum(const std::vector<cfp>& y, bool next) const {
        const int N = 1 << lookLog_;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N, 0.f);
        for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)N) {
            const float* v = reinterpret_cast<const float*>(y.data() + at);
            const float* u = next ? v + 2 : v;
            const int m = next ? N - 1 : N;
            for (int i = 0; i < m; i++) {
                re[(size_t)i] = v[2 * i] * u[2 * i] - v[2 * i + 1] * u[2 * i + 1];
                im[(size_t)i] = v[2 * i] * u[2 * i + 1] + v[2 * i + 1] * u[2 * i];
            }
            if (next) re[(size_t)N - 1] = im[(size_t)N - 1] = 0;
            addPower(re, im, pow);
        }
        return pow;
    }
    void addPower(std::vector<float>& re, std::vector<float>& im, std::vector<float>& pow) const {
        fftSplit(re.data(), im.data(), lookLog_, false);
        for (size_t i = 0; i < pow.size(); i++) pow[i] += re[i] * re[i] + im[i] * im[i];
    }

    // The line of |y|^2 at the symbol rate. It is real: two transforms go as one, their powers are those at a bin and its mirror image together.
    // At two samples a symbol the two are one bin, where the line comes and goes with the timing and noise has higher peaks: there the product
    // with the next sample is added, which has the line when |y|^2 has not.
    double clockLine(const std::vector<cfp>& y) const {
        constexpr int kGuard = 16, kNear = 256;
        const int N = 1 << lookLog_, mid = (int)std::lround(sym / decRate * N);
        const bool twice = std::abs(N - 2 * mid) <= kSameBins;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N, 0.f);
        for (int kind = 0; kind < (twice ? 2 : 1); kind++) for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)(2 * N)) {
            for (int half = 0; half < 2; half++) {
                std::vector<float>& to = half ? im : re;
                if (at + (size_t)((half + 1) * N) > y.size()) { std::fill(to.begin(), to.end(), 0.f); continue; }
                const float* v = reinterpret_cast<const float*>(y.data() + at + (size_t)(half * N));
                const float* u = kind ? v + 2 : v;
                for (int i = 0; i < N - kind; i++) to[(size_t)i] = v[2 * i] * u[2 * i] + v[2 * i + 1] * u[2 * i + 1];
                if (kind) to[(size_t)N - 1] = 0;
            }
            addPower(re, im, pow);
        }
        const auto bin = [&](int k) { return (double)pow[(size_t)((k + 2 * N) % N)] + (double)pow[(size_t)((2 * N - k) % N)]; };
        double top = 0, side = 0;
        for (int k = -2; k <= 2; k++) top = std::max(top, bin(mid + k));
        for (int d = kGuard + 1; d <= kNear; d++) side += bin(mid - d) + bin(mid + d);
        return side > 0 ? top / (side / (2 * (kNear - kGuard))) : 0;
    }

    static constexpr int kSameBins = 4;   // two lines this close share their bins (the window's main lobe)

    double clockPair(const std::vector<cfp>& y, double& off) {
        const int N = 1 << lookLog_, step = (int)std::lround(sym / decRate * N), maxBin = (int)(0.45 * N / 2), n = 2 * maxBin + 1;
        std::vector<float> pow = squareSpectrum(y, false), a((size_t)n), b((size_t)n);
        around(pow, -step - maxBin, a);
        // At two samples a symbol both lines fall on one bin: no pair, and in y^2 they cancel at some timings. y times the next sample has
        // them a quarter turn further, there they add up then; in noise the two are independent.
        if (std::abs(N - 2 * step) <= kSameBins) { pow = squareSpectrum(y, true); around(pow, -step - maxBin, b); }
        else around(pow, step - maxBin, b);
        for (int i = 0; i < n; i++) a[(size_t)i] = 0.5f * (a[(size_t)i] + b[(size_t)i]);
        const auto bin = [&](int k) { return k < -maxBin || k > maxBin ? 0.f : a[(size_t)(k + maxBin)]; };
        const auto line = [&](int best, double& at) { at = (double)best * decRate / N / 2; return (double)bin(best); };
        const Skip skip = atPlace(bin, line, N, 2, maxBin, kGatePair);
        int best = 0;
        float top = -1;
        for (int k = -maxBin; k <= maxBin; k++) if (!skip.has(k, N) && bin(k) > top) { top = bin(k); best = k; }
        return line(best, off);
    }
    // out: the bins from this one on, each against the 256 around it
    static void around(const std::vector<float>& pow, int from, std::vector<float>& out) {
        constexpr int kNear = 128;
        const int N = (int)pow.size(), n = (int)out.size();
        std::vector<float> p((size_t)(n + 2 * kNear));
        for (int i = 0, k = ((from - kNear) % N + N) % N; i < (int)p.size(); k = 0) {   // around the end of the spectrum
            const int m = std::min((int)p.size() - i, N - k);
            std::copy(pow.begin() + k, pow.begin() + k + m, p.begin() + i);
            i += m;
        }
        std::vector<float> near256((size_t)n);
        double sum = 0;
        for (int i = 0; i < 2 * kNear; i++) sum += p[(size_t)i];
        for (int i = 0; i < n; i++) { near256[(size_t)i] = (float)sum; sum += (double)p[(size_t)(i + 2 * kNear)] - (double)p[(size_t)i]; }
        for (int i = 0; i < n; i++) out[(size_t)i] = p[(size_t)(i + kNear)] * (float)(2 * kNear) / (near256[(size_t)i] + 1e-30f);
    }

    // y gets the window. Bins that stand far above their neighbours are carriers and taken out (a modulated signal is flat over so few bins)
    void dropCarriers(std::vector<cfp>& y) const {
        const int N = 1 << lookLog_;
        constexpr int kGuard = 16, kNear = 64;
        std::vector<float> re((size_t)N), im((size_t)N), p((size_t)(N + 2 * kNear)), side((size_t)N);
        for (size_t at = 0; at + (size_t)N <= y.size(); at += (size_t)N) {
            float* v = reinterpret_cast<float*>(y.data() + at);
            for (int i = 0; i < N; i++) { re[(size_t)i] = v[2 * i] *= win_[(size_t)i]; im[(size_t)i] = v[2 * i + 1] *= win_[(size_t)i]; }
            fftSplit(re.data(), im.data(), lookLog_, false);
            for (int k = 0; k < N; k++) p[(size_t)(k + kNear)] = re[(size_t)k] * re[(size_t)k] + im[(size_t)k] * im[(size_t)k];
            std::copy(p.begin() + N, p.begin() + N + kNear, p.begin());
            std::copy(p.begin() + kNear, p.begin() + 2 * kNear, p.begin() + N + kNear);
            double lo = 0, hi = 0;   // the bins k - 64 to k - 17 and k + 16 to k + 63
            for (int i = 0; i < kNear - kGuard; i++) { lo += p[(size_t)i]; hi += p[(size_t)(kNear + kGuard + i)]; }
            for (int k = 0; k < N; k++) {
                side[(size_t)k] = (float)(lo + hi);
                lo += (double)p[(size_t)(k + kNear - kGuard)] - (double)p[(size_t)k];
                hi += (double)p[(size_t)(k + 2 * kNear)] - (double)p[(size_t)(k + kNear + kGuard)];
            }
            int drop = 0;
            for (int k = 0; k < N; k++) drop += p[(size_t)(k + kNear)] * (float)(2 * (kNear - kGuard)) > 30 * side[(size_t)k];
            if (drop == 0) continue;
            for (int k = 0; k < N; k++) if (p[(size_t)(k + kNear)] * (float)(2 * (kNear - kGuard)) > 30 * side[(size_t)k]) re[(size_t)k] = im[(size_t)k] = 0;
            fftSplit(re.data(), im.data(), lookLog_, true);
            const float g = 1.f / (float)N;   // as large as the transforms nothing was taken from
            for (int i = 0; i < N; i++) { v[2 * i] = re[(size_t)i] * g; v[2 * i + 1] = im[(size_t)i] * g; }
        }
    }

    void acquire() {
        const int log2n = 15, N = 1 << log2n;
        std::vector<float> re((size_t)N), im((size_t)N), pow((size_t)N);
        const int mult = mod == Pm ? 1 : mod == Bpsk ? 2 : 4;   // OQPSK: the fourth power still shows the line at 4 fc (weaker)
        for (int i = 0; i < N; i++) {
            cfp v = acq_[(size_t)i];
            cfp w = mod == Pm ? v : mod == Bpsk ? v * v : (v * v) * (v * v);
            w /= std::max(1e-7f, std::abs(w));   // limits strong interference
            const float win = 0.5f - 0.5f * (float)std::cos(2 * kPi * i / N);
            re[(size_t)i] = w.real() * win; im[(size_t)i] = w.imag() * win;
        }
        fftSplit(re.data(), im.data(), log2n, false);
        for (int i = 0; i < N; i++) pow[(size_t)i] = re[(size_t)i] * re[(size_t)i] + im[(size_t)i] * im[(size_t)i];
        const double maxHz = std::min(0.45 * decRate / mult * 1.0, mod == Pm ? 0.45 * sym : 0.45 * decRate / mult);
        const int maxBin = (int)(maxHz * mult / decRate * N);
        int best = 0; float bv = 0;
        double total = 0;
        for (int k = -maxBin; k <= maxBin; k++) { const float v = pow[(size_t)((k + N) % N)]; total += v; if (v > bv) { bv = v; best = k; } }
        acqPeak = bv / std::max(1e-9, total / (2 * maxBin + 1));
        double delta = 0;
        if (acqPeak > 6) {
            const float l = pow[(size_t)((best - 1 + N) % N)], c = bv, r = pow[(size_t)((best + 1 + N) % N)];
            const double d = 2 * c - l - r;
            delta = d > 0 ? 0.5 * (r - l) / d : 0;
            cfoCoarse += (best + delta) * decRate / N / mult;
        }
        updateStep();
        phase_ = 0; freq_ = 0;
        acquired = true;
    }

    // Built into the loops at both its calls: as a function of its own it costs them two fifths (GCC)
    template<class S> inline __attribute__((always_inline)) void sample(cfp y, S&& sink) {
        if (!acquired) {
            acq_.push_back(y);
            if ((int)acq_.size() >= kAcq) { acquire(); acq_.clear(); }
            return;
        }
        cfp v;
        if (mod == Fsk) {                                        // discriminator, a slow mean for the Doppler, the matched filter
            const cfp d = y * std::conj(prevFsk_);
            prevFsk_ = y;
            float f = std::atan2(d.imag(), d.real()) * (float)(decRate / (kPi * sym));
            const float dcA = (float)std::min(0.5, 1.0 / (60.0 * spsNom_));
            fskDc_ += dcA * (f - fskDc_);
            f -= fskDc_;
            if (onFsk) { onFsk(f); return; }
            fskAvg_ += 0.002f * (std::fabs(f) - fskAvg_);
            carrierLock += 0.0005f * (std::min(1.f, fskAvg_ * 2.f) - carrierLock);
            h_[0] = h_[1]; h_[1] = h_[2]; h_[2] = h_[3]; h_[3] = rrc_.push(cfp(f, 0), false);
            t_ -= 1.0;
            while (t_ <= 0) {
                const float dt = (float)-t_;
                const float mu = 1.f - dt;
                const cfp a = interp(mu);
                event(a, sink);
            }
            return;
        }
        // carrier
        const cfp nco((float)std::cos(phase_), (float)-std::sin(phase_));
        v = y * nco;
        if (mod == Pm) {
            const float e = std::atan2(v.imag(), v.real());
            freq_ += cB_ * e * 0.5f;
            phase_ += freq_ + cA_ * e * 0.5f;
            carrierLock += 0.0005f * (std::cos(e) * std::cos(e) - carrierLock);
            v = rrc_.push(cfp(v.imag(), 0), false);
        } else {
            phase_ += freq_;
            v = rrc_.push(v, true);
        }
        if (phase_ > 2 * kPi) phase_ -= 2 * kPi; else if (phase_ < -2 * kPi) phase_ += 2 * kPi;
        h_[0] = h_[1]; h_[1] = h_[2]; h_[2] = h_[3]; h_[3] = v;
        t_ -= 1.0;
        while (t_ <= 0) {
            const float d = (float)-t_;
            const float mu = 1.f - d;
            const cfp a = interp(mu);
            event(a, sink);
        }
    }

    cfp interp(float mu) const {
        const float c0 = -mu * (mu - 1) * (mu - 2) / 6, c1 = (mu + 1) * (mu - 1) * (mu - 2) / 2, c2 = -(mu + 1) * mu * (mu - 2) / 2, c3 = (mu + 1) * mu * (mu - 1) / 6;
        return h_[0] * c0 + h_[1] * c1 + h_[2] * c2 + h_[3] * c3;
    }

    template<class S> void event(cfp a, S&& sink) {
        if (strobePh_ == 0) { mid_ = a; strobePh_ = 1; t_ += sps_ * 0.5; return; }
        strobePh_ = 0;
        const float mag2 = std::max(1e-9f, std::abs(a) * std::abs(a));
        agc += 0.002f * (std::sqrt(mag2 / (mod == Qpsk ? 2 : 1)) - agc);
        const float midI = mid_.real(), midQ = mid_.imag();
        // Gardner
        float e;
        if (mod == Qpsk) e = (lastStrobe_.real() - a.real()) * midI + (lastStrobe_.imag() - a.imag()) * midQ;
        else e = (lastStrobe_.real() - a.real()) * midI;
        e /= std::max(1e-6f, agc * agc);
        lastStrobe_ = a;
        e = std::clamp(e, -1.f, 1.f);
        double wA, wB;
        loopGains(tBl_, 0.9, wA, wB);
        sps_ = std::clamp(sps_ + wB * e * spsNom_, spsNom_ * 0.992, spsNom_ * 1.008);
        t_ += sps_ * 0.5 + wA * e * spsNom_ * 0.5;
        // carrier (BPSK, QPSK)
        const float I = a.real() / agc;
        const float Q = (mod == Oqpsk ? midQ : a.imag()) / agc;   // OQPSK: the Q rail is half a symbol away from I
        if (mod == Fsk) { const float snrAbs = std::fabs(I); meanAbs_ += 0.003f * (snrAbs - meanAbs_); varAbs_ += 0.003f * ((snrAbs - meanAbs_) * (snrAbs - meanAbs_) - varAbs_); snrDb = 10.f * (float)std::log10(std::max(1e-3f, meanAbs_ * meanAbs_ / std::max(1e-6f, 2 * varAbs_))); if (cons.size() < 256) cons.emplace_back(I, 0.f); else { cons[consPos] = {I, 0.f}; consPos = (consPos + 1) % 256; } sink(I, 0.f); return; }
        if (mod != Pm) {
            const float ec = mod == Bpsk ? std::clamp((I > 0 ? 1.f : -1.f) * Q, -1.f, 1.f)
                                         : std::clamp((I > 0 ? 1.f : -1.f) * Q - (Q > 0 ? 1.f : -1.f) * I, -1.f, 1.f);
            freq_ += cB_ * ec / spsNom_;
            phase_ += cA_ * ec;
            carrierLock += 0.002f * ((1.f - std::fabs(ec)) - carrierLock);
        }
        turns += 0.002f * (((I > 0) != lastUp_ ? 1.f : 0.f) - turns); lastUp_ = I > 0;
        const float ab = (mod == Qpsk || mod == Oqpsk) ? 0.5f * (std::fabs(I) + std::fabs(Q)) : std::fabs(I);
        meanAbs_ += 0.003f * (ab - meanAbs_);
        varAbs_ += 0.003f * ((ab - meanAbs_) * (ab - meanAbs_) - varAbs_);
        snrDb = 10.f * (float)std::log10(std::max(1e-3f, meanAbs_ * meanAbs_ / std::max(1e-6f, 2 * varAbs_)));
        const bool two = mod == Qpsk || mod == Oqpsk;
        if (cons.size() < 256) cons.emplace_back(I, two ? Q : 0.f);
        else { cons[consPos] = {I, two ? Q : 0.f}; consPos = (consPos + 1) % 256; }
        if (mod == Oqpsk) { if (oqHave_) sink(prevI_, Q); prevI_ = I; oqHave_ = true; }   // I of the last strobe with the Q between the strobes
        else sink(I, Q);
    }
};


} // namespace dect2::sd3
