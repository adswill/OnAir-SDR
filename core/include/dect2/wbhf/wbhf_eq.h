// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Channel estimate and equaliser of wideband HF data (MIL-STD-188-110D Appendix D). No search: the caller knows the mode and where the frames start.
// Input everywhere: complex baseband behind the matched filter (root raised cosine 35 %) at two samples a symbol, sample 2k on symbol k.
//  Equalizer, WID 1 - 13: the channel from the mini-probes, smoothed over several of them and led through the data in between; then a decision
//             feedback equaliser for each data frame, calculated for the whole frame at once (MMSE, banded LDL^H).
// It follows carrier and delay itself. Only the sampling instants are the caller's: see Tracking::advance.
#pragma once
#include "dect2/wbhf/wbhf_codec.h"
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace dect2::wbhf {

struct Tracking {
    double advance = 0;      // symbols: take the next frame this much later than a whole number of symbols after the last one
    double timing = 0;       // symbols: how far the paths have moved since the start although advance was followed
    double frequency = 0;    // Hz: carrier offset of the newest input
    double drift = 0;        // Hz/s
    double snrDb = 0;        // in the bandwidth of the waveform, as in Table D-LXIV
    double fadingHz = 0;     // the Doppler spread that explains the channel estimates best
};

// The delay profile: mean power by delay, half a symbol a step.
struct DelayProfile {
    std::span<const float> power;
    double firstSymbols = 0;   // delay of power[0] against the assumed start, in symbols
};

namespace eq {

// Estimates of a tapped delay line at equal distances in time, smoothed over the last few of them. Every tap is smoothed for its own signal to
// noise ratio; the fading rate is the one that predicts each estimate best from the others.
class TapTrack {
public:
    void configure(int taps, int window, double dt);   // dt: seconds from one estimate to the next
    void reset();
    int count() const { return n_; }
    bool full() const { return n_ == cap_; }
    float* push();                          // the place for the newest estimate, real parts then imaginary; the oldest leaves when full
    float* row(int i) { return &h_[(size_t)((head_ + i) % cap_ * 2 * stride_)]; }
    int stride() const { return stride_; }
    void learn();                           // the newest estimate into the profile
    void moveTaps(int by);                  // the profile when tap m becomes m - by
    void fit(bool first);                   // active taps, fading rate and noise from the estimates at hand
    // the channel at time t (estimates are at 0 .. count() - 1); returns the sum of the error variances of its taps
    double channel(double t, float* re, float* im);
    double noise() const { return noise_; }          // of one tap of one estimate
    void setNoise(double v) { noise_ = v; }
    double fadingHz() const;
    const std::vector<float>& profile() const { return prof_; }
    int first() const { return lo_; }
    int last() const { return hi_; }
    double signal() const { return signal_; }        // sum over the active taps, without noise
    double centroid() const { return centroid_; }    // in taps
private:
    static constexpr int kRates = 8, kClasses = 20, kMax = 16;
    const double* inverse(int rate, int cls);
    int taps_ = 0, cap_ = 1, stride_ = 0, n_ = 0, head_ = 0, rate_ = 2, lo_ = 0, hi_ = 0, inverseFor_ = 0;
    double dt_ = 1, noise_ = 0, signal_ = 0, centroid_ = 0, seen_ = 0;
    double cost_[kRates] = {};
    std::vector<float> h_, prof_;
    std::vector<int8_t> cls_;               // class of signal to noise ratio, -1: nothing there
    std::vector<double> inv_;
    std::vector<uint8_t> have_;
};

// Carrier loop: the phase of the input is turned back by what the channel estimates have shown so far.
struct Carrier {
    double phase = 0, hz = 0, rate = 0;     // rate: Hz/s
    void turn(const cf32* x, size_t n, double sampleRate, float* re, float* im);
};

}   // namespace eq

class Equalizer {
public:
    struct Frame {
        int64_t index = 0;               // data frames since the start
        std::span<const cf32> symbols;   // U equalised symbols, mean power 1: for BlockCodec::demap and for a plot
        std::span<const float> noise;    // E|n|^2 of each piece of `piece` symbols (the last piece may be shorter)
        int piece = 1;
        float ratio = 1;                 // noise found / noise expected from the channel: far above 1 when the frame is not the expected signal
    };

    bool configure(const Mode& m, const TableOptions& o = {});   // false: no such mode, or WID 0
    void reset();
    int dataSymbols() const { return u_; }
    int probeSymbols() const { return k_; }
    int frameSymbols() const { return u_ + k_; }
    int delayFrames() const;                                     // how many frames after its push a data frame comes out

    // First the mini-probe ahead of the data (2K samples), then frames of data and the mini-probe behind it (2 (U + K) samples).
    // marked: this probe marks the long interleaver boundary. After every push call next() until it says false; the spans live until the next call.
    void start(const cf32* probe, bool marked = false);
    void push(const cf32* frame, bool marked = false);
    void finish();                                               // no more input: next() gives the frames that waited for later probes
    bool next(Frame& f);

    const Tracking& tracking() const { return track_; }
    DelayProfile delayProfile() const { return {taps_.profile(), -(double)early_}; }

private:
    void append(const cf32* y, int symbols, bool marked);
    void estimate(int i);
    void follow();
    void begin();
    void turnAll(double hz, double rate, double at);
    double settle(int early);
    double equalise(int a);
    float decide(int k, float yr, float yi, float noise);

    Mode mode_;
    int u_ = 0, k_ = 0, base_ = 0, window_ = 0, keep_ = 0, early_ = 0;
    double rate_ = 0, frameSec_ = 0, sampleNoise_ = 1;   // sampleNoise_: noise of a sample / noise of a tap measured on one probe
    std::vector<float> key_[2], known_[2];     // what the probe is correlated with, and the probe: [marked], real then imaginary
    std::vector<float> re_, im_;               // the input from the oldest probe kept to the newest
    std::vector<uint8_t> marked_;
    int probes_ = 0, out_ = 0;                 // probes kept; the next data frame to give, counted from the oldest probe
    int64_t index_ = 0;
    bool begun_ = false, finished_ = false;
    eq::TapTrack taps_;
    eq::Carrier nco_;
    Tracking track_;
    double level_ = 0, trust_ = 1, fit_ = 0;      // fit_: mean noise expected of the last frame equalised

    static constexpr int kMaxKnots = 24;
    std::vector<float> hr_, hi_, gr_, gi_, nu_;   // at the knots: channel, its correlation, noise
    int colStride_ = 0;
    std::vector<float> lr_, li_, d_;           // the triangular matrix by columns
    std::vector<float> zr_, zi_, mr_, mi_, mv_;
    std::vector<float> ptr_, pti_;             // constellation, filled up to a multiple of 4 with points far away
    std::vector<cf32> turn_;                   // scrambling of PSK
    std::vector<cf32> eq_;
    std::vector<float> var_, found_, pieceNoise_;   // by symbol: noise expected, distance found
};

}   // namespace dect2::wbhf
