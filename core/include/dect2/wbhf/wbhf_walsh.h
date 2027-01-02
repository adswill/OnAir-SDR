// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// Receiver of wideband HF data, WID 0 (MIL-STD-188-110D Appendix D): Walsh symbols of 32 or 64 chips and no known symbols after the preamble.
// The channel is measured over groups of 53 ms, first on the preamble, then on the chips decided; a rake collects the paths.
// Input: complex baseband behind the matched filter (root raised cosine 35 %) at two samples a chip, sample 2k on chip k.
#pragma once
#include "dect2/wbhf/wbhf_codec.h"
#include "dect2/wbhf/wbhf_eq.h"
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace dect2::wbhf {

class WalshReceiver {
public:
    struct Unit {
        int64_t block = 0;              // interleaver blocks since the start
        int index = 0;                  // place in the block
        bool last = false;              // the block ends here: decode
        Intl len = Intl::Short;         // the interleaver as the block ends show it; differs from the mode's when the preamble was misread
        float noise = 0;                // E|n|^2 of a chip
        float end = 0;                  // log likelihood ratio that this symbol is of the alternate set, the one that ends a block
        std::span<const float> soft;    // unitBits() values for BlockCodec::decode
        std::span<const cf32> chips;    // the paths combined, amplitude 1 and still scrambled: for BlockCodec::demapWalsh and a plot
    };

    bool configure(const Mode& m);      // false: not WID 0, or no such mode
    void reset();
    int groupChips() const { return n_; }
    int startChips(bool shortFixed = false) const { return n_ / 4 * (shortFixed ? 10 : 18); }
    int delayGroups() const { return kDelay + 1; }   // how many groups after its push a group comes out

    // First the last super-frame of the preamble (2 startChips() samples, up to the first data chip), good to 2 Hz; then groups of data
    // (2 groupChips() samples). After every push call next() until it says false; the spans live until the next call.
    void start(const cf32* preamble, bool shortFixed = false);
    void push(const cf32* group);
    void finish();                      // no more input: next() gives the groups that waited
    bool next(Unit& u);

    const Tracking& tracking() const { return track_; }   // advance: for the next group
    DelayProfile delayProfile() const { return {taps_.profile(), -(double)early_}; }
    // How far the best Walsh sequence stands above what noise alone gives, in standard deviations of the noise, mean of the last 0.6 s.
    double presence() const { return presence_; }
    bool gone() const { return seen_ >= 15 && presence_ < 0.5; }   // not before 0.8 s

private:
    static constexpr int kDelay = 3, kSlots = 8, kData = 5, kRows = 12;   // groups; kData: the slot of the first data group
    struct Group { int64_t block = 0; int first = 0; bool end = false; Intl len = Intl::Short; };

    void store(const cf32* x, int chips, int at);
    void append(const cf32* group);
    void begin();
    void process(int slot);
    void estimate(int slot, float* row, bool subtract);
    void rake(int slot, double t);
    void demap(const Group& g, int unit, bool alternate, float* soft, float& best) const;
    void follow();
    void centre();
    int unitsOf(Intl len) const { return unitsOf_[(int)len]; }

    Mode mode_;
    BlockCodec codec_;
    int n_ = 0, chips_ = 0, bits_ = 0, perGroup_ = 0, unitsOf_[4] = {};   // chips of a group and of a symbol, bits of a symbol, symbols of a group
    double rate_ = 0;
    int window_ = 0, early_ = 0;             // tap m of the channel is the delay m / 2 - early_ chips, m < 2 window_
    std::vector<float> yr_[2], yi_[2];       // the input by slots: [on the chips, half a chip later]
    std::vector<float> sr_, si_;             // the chips sent as far as known; 0: not known
    std::vector<float> scr_[2], walsh_;      // scrambling, real and imaginary; signs by [alternate][value][chip]
    std::vector<cf32> first_;                // preamble and first group as they came
    Group info_[kSlots];
    Group at_;                               // the next group to process
    int filled_ = 0, done_ = 0, out_ = 0, unit_ = 0, pre_ = 0;   // slots: filled up to, processed up to, next to give; symbol in it; preamble groups
    bool started_ = false, begun_ = false, finished_ = false, sure_ = false;
    eq::TapTrack taps_;
    eq::Carrier nco_;
    Tracking track_;
    std::vector<float> hr_, hi_, rr_, ri_;   // channel, rest of the input
    std::vector<float> zr_, zi_;
    std::vector<cf32> chip_;
    float amp_[4] = {}, power_[4] = {}, noise_[4] = {};   // of each quarter of the group in chip_
    double level_ = 0, seenNoise_ = 0, rakeNoise_ = 0, presence_ = 0;
    int seen_ = 0;
    float soft_[4] = {};
};

}   // namespace dect2::wbhf
