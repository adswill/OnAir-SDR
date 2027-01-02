// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wideband HF data: the cheap watch for a preamble in every bandwidth at once. One transform of the stream serves all of them; the middle 9.6 kHz of each
// is multiplied with the channel symbols of the fixed section and turned back, for five frequencies (nine at 3 kHz). A hit is only a place worth a closer look.
#pragma once
#include "dect2/dsp/fftutil.h"
#include "dect2/wbhf/wbhf_tables.h"
#include <memory>
#include <vector>

namespace dect2::wbhf {

inline constexpr double kSymbolMs = 40.0 / 3;   // a preamble channel symbol lasts as long in every bandwidth
inline constexpr double kRollOff = 0.35;

struct SearchBand {
    const Bandwidth* bw;
    double centreHz;   // in the stream
};

class Search {
public:
    struct Hit {
        int band;
        bool single;   // false: the three 0 symbols (1, 2 and 7) of the long fixed section, at = the first; true: the symbol 3 that ends or is the section
        double at;     // stream sample of its first chip
        double hz;     // frequency error
        float score;   // power over the mean, summed
    };
    void configure(double rate, std::vector<SearchBand> bands);   // rate: 9600 times a power of two
    void reset();
    int blockLen() const { return n_; }
    int hop() const { return n_ / 8 * 5; }
    double stepSamples(int band) const { return (double)n_ / bands_[(size_t)band].m; }   // from one tried place to the next
    double stepHz(int band) const;                                                      // from one tried frequency to the next
    void block(const cf32* x, int64_t start, std::vector<Hit>& hits);   // blockLen() samples, every hop() of them

private:
    static constexpr int kMaxFreqs = 9;
    static constexpr float kTriple = 17.f, kSingle = 12.f;   // in noise: some false hits a second in each
    struct Band {
        int m = 0, half = 0, shift = 0;     // outputs of a block, bins used on each side, middle bin
        int freqs = 5, freqBins = 2;        // tried frequencies, bins between them
        float triple = kTriple;
        std::vector<cf32> tmpl[2];          // the 0 and the 3 symbol, conjugated, bins -half .. half
        std::vector<float> past[kMaxFreqs];    // powers, for the symbols 1 and 6 further on
    };
    void peaks(const float* s, const uint8_t* f, int n, float limit, int band, bool single, double first, std::vector<Hit>& hits) const;

    double rate_ = 0;
    int n_ = 0;
    std::vector<SearchBand> sel_;
    std::vector<Band> bands_;
    std::unique_ptr<Fft> fwd_, small_[2];   // 256 and 512
    std::vector<cf32> x_;
    std::vector<float> best_, pow_;
    std::vector<uint8_t> which_;
};

}   // namespace dect2::wbhf
