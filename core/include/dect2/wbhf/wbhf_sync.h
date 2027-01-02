// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// Wideband HF data: from the samples of the radio to a known start. Front brings any sample rate to a power of two times 9600 Hz around the sub-carrier;
// Watch looks there for preambles (wbhf_search.h), reads the count and the waveform of each and tells where the data begins.
#pragma once
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/group_decimator.h"
#include "dect2/wbhf/wbhf_codec.h"
#include "dect2/wbhf/wbhf_search.h"
#include <vector>

namespace dect2::wbhf {

class Front {
public:
    enum class Place { Centred, Upper, Lower };   // offsetHz is the middle of the signal, or the dial frequency of a sideband radio
    struct Config {
        double rate = 0;
        Place place = Place::Centred;
        double offsetHz = 0;   // from the centre of the input
        int kHz = 0;           // 0: automatic, every bandwidth that fits into the input
    };
    bool configure(const Config& c);   // false: no such bandwidth, or it does not fit into the input
    void reset();
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends; works in steps of about 10 ms, so the result does not depend on the block size
    double rate() const { return out_; }                             // 76,800 samples/s with all bandwidths
    const std::vector<SearchBand>& bands() const { return bands_; }  // where each sits in the output

private:
    void step(std::vector<cf32>& out);
    Config c_;
    double out_ = 0;
    size_t chunk_ = 0;
    std::vector<SearchBand> bands_;
    std::vector<cf32> wait_;
    GroupDecimator dec_;
    dsp::BlockMixer mix_;   // in place of dec_ when the input is hardly faster than the output
    ExactResampler res_;
    double mid_ = 0, span_ = 0;
};

struct Found {
    Mode mode;              // bandwidth, waveform, interleaver length, constraint length
    int count = 0;          // super-frames still to come
    double dataStart = 0;   // middle of the first symbol after the preamble (WID 1 - 13: of the mini-probe), samples of the stream from 0
    double hz = 0;          // frequency error; with the lower sideband, in the turned spectrum
    float snrDb = 0;        // in the bandwidth of the waveform; echoes count as noise
    float score = 0;        // energy of the known symbols over that of noise: kMinScore and up
    bool shortFixed = false;   // seen by the last fixed symbol alone
    bool update = false;    // the same preamble again, closer to the data or stronger: replaces the last one with this data start
};

class Watch {
public:
    static constexpr float kMinScore = 40.f;
    void configure(double rate, std::vector<SearchBand> bands);   // as Front gives them
    void reset();
    // Appends what was found. A preamble is reported 60 ms after its last symbol at the latest: keep 100 ms of the stream to decode from dataStart.
    void feed(const cf32* x, size_t n, std::vector<Found>& out);
    int64_t taken() const { return base_ + (int64_t)hist_.size(); }   // samples so far

private:
    static constexpr int kSymbols = 18, kSides = 8;   // channel symbols of a super-frame; chips on each side of the matched filter
    static constexpr int kPhases = 32, kMostHits = 24;
    struct Band {
        const Bandwidth* bw;
        double centreHz, chip;      // chip: in samples
        int half, stride;           // taps
        std::vector<float> bank;    // kPhases + 1 matched filters
        std::vector<uint8_t> wids;  // the defined ones of the 128: wid * 8 + intl * 2 + (k == 9)
    };
    struct Pending { Search::Hit hit; double need; };
    struct Last { int band; double dataStart; int count; float score; };
    using Dibits = std::array<std::complex<double>, 4>;
    void chips(const Band& b, double from, double hz, int n);   // y_: n outputs of the matched filter, half a chip apart
    Dibits symbol(const Band& b, int s, const cf32* y) const;
    bool check(const Search::Hit& h, Found& f);
    bool look(const Search::Hit& h, Found& f);
    void report(int band, Found f, std::vector<Found>& out);

    double rate_ = 0, symbol_ = 0;
    Search search_;
    std::vector<Band> bands_;
    std::vector<cf32> hist_;
    int64_t base_ = 0, next_ = 0;   // stream place of hist_[0]; of the next block
    std::vector<Pending> pending_;
    std::vector<Last> last_;
    std::vector<Search::Hit> hits_;
    std::array<std::array<cf32, 256>, 3> pn_;   // conjugated scrambling of the three sections
    std::vector<cf32> cut_, y_;
    std::vector<float> re_, im_;
};

}   // namespace dect2::wbhf
