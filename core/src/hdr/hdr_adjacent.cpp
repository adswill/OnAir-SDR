// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Neighbouring FM stations under the digital sidebands of HD Radio (see hdr_adjacent.h)
#include "dect2/hdr/hdr_adjacent.h"
#include "dect2/common/mathconst.h"
#include "dect2/hdr/hdr_fec.h"
#include <algorithm>
#include <cmath>

namespace dect2 { namespace hdr {

namespace {

constexpr int kHalfSize = AdjacentCanceller::kSize / 2;      // one side of the spectrum, worked on at half the rate
constexpr int kRounds = 12;
constexpr double kMirrorRatio = 10;       // up to here the neighbour counts as the stronger one there
constexpr float kEnvelope = 0.18f;      // an OFDM signal or noise gives 0.21 in clean(), and an FM signal alone 0
// Where the neighbour's band starts, and where the part that is not the neighbour does. A strong neighbour reaches further in, and there it
// is well above the station's own analog signal; under a weak one that signal would only be in the way.
struct Reach { double wide, wideEdge, narrow, narrowEdge; };
constexpr Reach kReach[AdjacentCanceller::kReaches] = {{112000, 14000, 100000, 1500}, {80000, 20000, 70000, 10000}};
constexpr double kBin = kRateFm / AdjacentCanceller::kSize;
constexpr double kOuterEdge = 200500;
constexpr double kPi = 3.14159265358979323846;

// 1 from lo to hi Hz, with raised cosine edges of `edge` Hz outside that
float band(double f, double lo, double hi, double edge) {
    const double out = f < lo ? lo - f : f > hi ? f - hi : 0.0;
    return out >= edge ? 0.f : (float)(0.5 + 0.5 * std::cos(kPi * out / edge));
}

}

AdjacentCanceller::AdjacentCanceller() : big_(kSize), small_(kHalfSize) {
    window_.resize((size_t)kSize);
    for (int i = 0; i < kSize; i++) window_[(size_t)i] = (float)std::sin(kPi * (i + 0.5) / kSize);
    for (int r = 0; r < kReaches; r++) {
        wide_[r].resize((size_t)kHalfSize);
        narrow_[r].resize((size_t)kHalfSize);
        for (int b = 0; b < kHalfSize; b++) {
            wide_[r][(size_t)b] = band(b * kBin, kReach[r].wide, 330000, kReach[r].wideEdge);
            narrow_[r][(size_t)b] = band(b * kBin, kReach[r].narrow, kOuterEdge, kReach[r].narrowEdge);   // with room for a carrier offset
        }
    }
    reset();
}

void AdjacentCanceller::reset() {
    in_.assign((size_t)kHop, cf32(0, 0));
    tail_.assign((size_t)kHop, cf32(0, 0));
    on_[0] = on_[1] = false;
}

void AdjacentCanceller::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    while (n) {
        const size_t take = std::min(n, (size_t)kSize - in_.size());
        in_.insert(in_.end(), x, x + take);
        x += take;
        n -= take;
        if (in_.size() < (size_t)kSize) return;
        piece();
        for (int i = 0; i < kHop; i++) out.push_back(tail_[(size_t)i] + spec_[(size_t)i]);
        std::copy(spec_.begin() + kHop, spec_.end(), tail_.begin());
        in_.erase(in_.begin(), in_.begin() + kHop);
    }
}

// one windowed piece: in_ to spec_ (time domain again, windowed twice, ready to overlap)
void AdjacentCanceller::piece() {
    spec_ = in_;
    big_.forward(spec_.data());
    for (int side = 0; side < 2; side++) on_[side] = clean(side);
    if (!on_[0] && !on_[1]) {
        for (int i = 0; i < kSize; i++) spec_[(size_t)i] = in_[(size_t)i] * (window_[(size_t)i] * window_[(size_t)i]);
        return;
    }
    big_.inverse(spec_.data());
    for (int i = 0; i < kSize; i++) spec_[(size_t)i] *= window_[(size_t)i] * window_[(size_t)i] / (float)kSize;
}

bool AdjacentCanceller::clean(int side) {
    // the bins of this side counted outwards; the lower side is worked on mirrored, which changes nothing about envelopes
    auto bin = [&](int b) -> cf32& { return spec_[(size_t)(side ? b : (kSize - b) % kSize)]; };
    const float norm = 1.f / kHalfSize;
    // which reach: a neighbour is as strong 100 to 120 kHz below its own carrier, where the station's analog signal ends, as it is above it
    double inner = 0, outer = 0;
    for (int b = (int)(80000 / kBin); b < (int)(100000 / kBin); b++) {
        inner += std::norm(bin(b));
        outer += std::norm(bin((int)(400000 / kBin) - b));
    }
    const int reach = inner < kMirrorRatio * outer ? 1 : 0;
    z_.assign((size_t)kHalfSize, cf32(0, 0));
    for (int b = 1; b < kHalfSize; b++) z_[(size_t)b] = bin(b) * wide_[reach][(size_t)b];
    small_.inverse(z_.data());
    double m1 = 0, m2 = 0;
    for (cf32& v : z_) { v *= norm; m1 += math::mag(v); m2 += std::norm(v); }
    m1 /= kHalfSize;
    m2 /= kHalfSize;
    if (m2 <= 0 || 1 - m1 * m1 / m2 > kEnvelope) return false;
    const std::vector<float>& narrow = narrow_[reach];

    d_.assign((size_t)kHalfSize, cf32(0, 0));
    w_.resize((size_t)kHalfSize);
    spectrum_.assign((size_t)kHalfSize, cf32(0, 0));
    for (int round = 0; round < kRounds; round++) {
        // the neighbour is what is left without the digital part, at its slowly changing level
        float level = 0;
        for (int i = 0; i < kHalfSize; i++) level += math::mag(z_[(size_t)i] - d_[(size_t)i]);
        level /= kHalfSize;
        for (int i = 0; i < kHalfSize; i++) {
            const cf32 rest = z_[(size_t)i] - d_[(size_t)i];
            const float a = math::mag(rest);
            w_[(size_t)i] = a > 0 ? rest * (1.f - level / a) : cf32(0, 0);
        }
        small_.forward(w_.data());
        for (int b = 0; b < kHalfSize; b++) {
            spectrum_[(size_t)b] += w_[(size_t)b] * narrow[(size_t)b];
            d_[(size_t)b] = spectrum_[(size_t)b] * norm;
        }
        small_.inverse(d_.data());
    }
    for (int b = 1; b < kHalfSize; b++) {
        const float g = narrow[(size_t)b];
        if (b * kBin > kOuterEdge) bin(b) = spectrum_[(size_t)b] * g;      // nothing of the station itself is out there
        else if (g > 0) bin(b) = bin(b) * (1.f - g) + spectrum_[(size_t)b] * g;
    }
    return true;
}

}}
