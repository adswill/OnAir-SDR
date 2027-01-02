// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared first stage for receivers that watch several channels inside one capture: the capture is mixed to the middle of the channel group and
// low-passed / decimated ONCE (a polyphase FIR, the SIMD desamp kernel), and every channel then runs at the low rate. Before this each channel
// mixed and filtered every input sample on its own, which cost (channels x input rate); now it costs (input rate) plus (channels x output rate).
#pragma once
#include "dect2/common/ring.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <vector>

namespace dect2 {

class GroupDecimator {
public:
    // rate: input rate; midHz: the middle of the group (Hz from the capture's centre, where the channels' offsets are measured); halfSpanHz: half the
    // width of the group including every channel's own bandwidth; D: the decimation. Returns false (and stays off) when the transition band left
    // between halfSpanHz and rate / D - halfSpanHz is narrower than minTransHz.
    bool configure(double rate, double midHz, double halfSpanHz, int D, double minTransHz = 20e3, int maxTaps = 1201) {
        on_ = false;
        const double fo = rate / D, stop = fo - halfSpanHz;
        if (D < 2 || stop - halfSpanHz < minTransHz) return false;
        int nt = (int)std::ceil(5.5 * rate / (stop - halfSpanHz));
        nt = std::min(nt, maxTaps) | 1;
        const double cutoff = 0.5 * (halfSpanHz + stop) / rate;       // Blackman windowed sinc, unity gain at DC
        h_.resize((size_t)nt);
        double sum = 0;
        const int m = nt / 2;
        for (int i = 0; i < nt; i++) {
            const double k = i - m;
            const double s = k == 0 ? 2 * cutoff : std::sin(2 * math::kPi * cutoff * k) / (math::kPi * k);
            const double w = 0.42 - 0.5 * std::cos(2 * math::kPi * i / (nt - 1)) + 0.08 * std::cos(4 * math::kPi * i / (nt - 1));
            h_[(size_t)i] = (float)(s * w); sum += s * w;
        }
        for (auto& v : h_) v = (float)(v / sum);
        D_ = D; outRate_ = fo;
        re_.assign(h_.size() - 1, 0.f); im_.assign(h_.size() - 1, 0.f);
        st_ = 0;
        mix_.ph = 0;
        mix_.set(-2 * math::kPi * midHz / rate);
        on_ = true;
        return true;
    }
    bool on() const { return on_; }
    double outRate() const { return outRate_; }
    // n input samples in; the decimated samples are returned (valid until the next call)
    const std::vector<cf32>& process(const cf32* x, size_t n) {
        const size_t L = h_.size(), H = L - 1;
        re_.resize(H + n); im_.resize(H + n);
        float* re = re_.data() + H;
        float* im = im_.data() + H;
        cf32 v[256];
        for (size_t i = 0; i < n; i += 256) {
            const size_t m = std::min<size_t>(256, n - i);
            mix_.mix(x + i, m, v);
            float bad[8] = {};                     // stays at zero unless a value is not finite
            for (size_t k = 0; k < m; k++) { re[i + k] = v[k].real(); im[i + k] = v[k].imag(); }
            size_t k = 0;
            for (; k + 8 <= m; k += 8) for (size_t l = 0; l < 8; l++) bad[l] += (re[i + k + l] + im[i + k + l]) * 0.f;
            for (; k < m; k++) bad[0] += (re[i + k] + im[i + k]) * 0.f;
            if (bad[0] + bad[1] + bad[2] + bad[3] + bad[4] + bad[5] + bad[6] + bad[7] == 0.f) continue;
            for (k = i; k < i + m; k++) if (!std::isfinite(re[k]) || !std::isfinite(im[k])) re[k] = im[k] = 0;
        }
        const size_t T = H + n;
        out_.clear();
        if (T >= L + st_) {
            const size_t cnt = (T - L - st_) / (size_t)D_ + 1;
            ore_.resize(cnt); oim_.resize(cnt);
            desamp(re_.data() + st_, D_, h_.data(), ore_.data(), (int)cnt, (int)L);
            desamp(im_.data() + st_, D_, h_.data(), oim_.data(), (int)cnt, (int)L);
            out_.resize(cnt);
            for (size_t i = 0; i < cnt; i++) out_[i] = cf32(ore_[i], oim_[i]);
            st_ = st_ + cnt * (size_t)D_ - n;
        } else {
            st_ -= n;
        }
        std::copy(re_.begin() + (std::ptrdiff_t)n, re_.end(), re_.begin());
        std::copy(im_.begin() + (std::ptrdiff_t)n, im_.end(), im_.begin());
        re_.resize(H); im_.resize(H);
        return out_;
    }
private:
    bool on_ = false;
    int D_ = 1;
    double outRate_ = 0;
    std::vector<float> h_, re_, im_, ore_, oim_;
    std::vector<cf32> out_;
    dsp::BlockMixer mix_;
    size_t st_ = 0;
};

} // namespace dect2
