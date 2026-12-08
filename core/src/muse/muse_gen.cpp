// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/muse/muse_gen.h"
#include "dect2/muse/muse_audio.h"
#include "dect2/muse/muse_dsp.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>

namespace dect2 {
namespace {

using namespace muse;
constexpr double kPi = 3.14159265358979323846;
constexpr int kLoopFrames = 6;   // 0.2 s: whole numbers of sound blocks, tone periods and sampling phases

// Writes the emphasised version of `want` (levels after the receiver's gamma removal) into columns [from, from+count)
void emphasise(float* line, int from, int count, bool chroma, const float* want) {
    std::vector<float> target((size_t)count), x((size_t)count + 6, 128.0f);
    for (int i = 0; i < count; i++) target[i] = chroma ? applyGammaC(want[i]) : applyGammaY(want[i]);
    if (chroma)
        for (int i = 0; i < 3; i++) x[i] = line[from - 3 + i];   // the sync's tail is read by the receiver's filter
    for (int i = 0; i < count; i++) x[i + 3] = target[i];
    // invert the linear de-emphasis (its gain lies between 0.25 and 1)
    std::vector<float> y((size_t)count);
    for (int it = 0; it < 30; it++) {
        for (int i = 0; i < count; i++) {
            const float* s = &x[i + 3];
            float v = kDeemph[0] * s[0];
            for (int k = 1; k < 4; k++) v += kDeemph[k] * (s[-k] + s[k]);
            y[i] = x[i + 3] + 1.6f * (target[i] - v);
        }
        std::copy(y.begin(), y.end(), x.begin() + 3);
    }
    for (int i = 0; i < count; i++) line[from + i] = std::clamp(nlEmphasis(x[i + 3]), 0.0f, 255.0f);
}

void yuv(double x, double y, float& luma, float& pb, float& pr) {
    float c[3];
    museTestColour(x, y, c);
    luma = kYr * c[0] + kYg * c[1] + kYb * c[2];
    pr = (c[0] - luma) / kPrScale;
    pb = (c[2] - luma) / kPbScale;
}

class MuseSynth : public ModeSynth {
public:
    MuseSynth(const SynthConfig& cfg, double fs) : fs_(fs), step_(2 * kPi * cfg.cfoHz / fs), rng_(0x4d555345u) {
        const std::vector<cf32> iq = museModulate(museTestLoop(), fs);
        loop_.resize(iq.size() * 2);
        for (size_t i = 0; i < iq.size(); i++) {
            loop_[2 * i] = (int16_t)std::lround(iq[i].real() * 32000);
            loop_[2 * i + 1] = (int16_t)std::lround(iq[i].imag() * 32000);
        }
        if (cfg.snrDb > -100) {
            // carrier to noise in 20 MHz; the noise fills the whole sample rate
            const double sigma = std::sqrt(std::pow(10.0, -cfg.snrDb / 10) * fs / 20e6 / 2);
            noise_.resize(kNoise);
            for (cf32& v : noise_) {
                const double u = (rng_() + 1.0) / 4294967297.0, a = 2 * kPi * (rng_() / 4294967296.0);
                const double r = sigma * std::sqrt(-2 * std::log(u));
                v = cf32((float)(r * std::cos(a)), (float)(r * std::sin(a)));
            }
        }
    }
    double sampleRate() const override { return fs_; }
    void generate(cf32* out, size_t n) override {
        constexpr float k = 1.0f / 32000;
        const size_t len = loop_.size() / 2;
        double c = std::cos(phase_), s = std::sin(phase_);
        const double cs = std::cos(step_), ss = std::sin(step_);
        for (size_t i = 0; i < n; i++) {
            float a = loop_[2 * pos_] * k, b = loop_[2 * pos_ + 1] * k;
            if (++pos_ == len) pos_ = 0;
            if (step_ != 0) {
                const float re = a * (float)c - b * (float)s;
                b = a * (float)s + b * (float)c;
                a = re;
                const double nc = c * cs - s * ss;
                s = c * ss + s * cs;
                c = nc;
            }
            if (!noise_.empty()) {
                if ((count_ & 1023) == 0) noisePos_ = rng_() % kNoise;
                const cf32 w = noise_[noisePos_];
                noisePos_ = (noisePos_ + 1) % kNoise;
                a += w.real();
                b += w.imag();
            }
            count_++;
            out[i] = cf32(0.5f * a, 0.5f * b);
        }
        phase_ = std::remainder(phase_ + step_ * (double)n, 2 * kPi);
    }

private:
    static constexpr size_t kNoise = 1 << 18;
    double fs_, step_, phase_ = 0;
    std::mt19937 rng_;
    std::vector<int16_t> loop_;
    std::vector<cf32> noise_;
    size_t pos_ = 0, noisePos_ = 0;
    uint64_t count_ = 0;
};

} // namespace

void museTestColour(double x, double y, float rgb[3]) {
    const double w = muse::kPicW, h = muse::kPicH;
    // upper half: eight bars with soft edges
    static constexpr float bar[8][3] = {{1, 1, 1}, {1, 1, 0}, {0, 1, 1}, {0, 1, 0}, {1, 0, 1}, {1, 0, 0}, {0, 0, 1}, {0, 0, 0}};
    const double p = std::clamp(x / w * 8 - 0.5, 0.0, 7.0);
    const int i = std::min((int)p, 6);
    double t = std::clamp((p - i - 0.5) * 5 + 0.5, 0.0, 1.0);
    t = t * t * (3 - 2 * t);
    float top[3];
    for (int k = 0; k < 3; k++) top[k] = (float)(0.15 + 0.6 * (bar[i][k] * (1 - t) + bar[i + 1][k] * t));
    // lower half: a grey zone pattern over a slow colour wash
    const double dx = x - w / 2, dy = y - 0.75 * h;
    const double z = 0.18 * std::cos((dx * dx + 2 * dy * dy) * kPi / 5000);
    const float low[3] = {(float)(0.35 + 0.3 * x / w + z), (float)(0.5 + z), (float)(0.65 - 0.3 * x / w + z)};
    const double m = std::clamp((y - h / 2) / 24 + 0.5, 0.0, 1.0);
    for (int k = 0; k < 3; k++) rgb[k] = (float)(top[k] * (1 - m) + low[k] * m);
}

std::vector<float> museTestFrame(int frameNo) {
    std::vector<float> frame(kFrameSamples, 128.0f);
    for (int r = 0; r < kLines; r++) {
        const float s = (float)syncPolarity(r);
        for (int c = 0; c < kSyncCols; c++) frame[r * kCols + c] = 128 + s * syncShape(c);
    }
    for (int r = 0; r < 2; r++) {
        const float v = r ? 16.0f : 239.0f;
        for (int c = kRefFrom; c < kRefTo; c++) frame[r * kCols + c] = v;
        for (int c = kPulseFrom; c < kPulseTo; c++) frame[r * kCols + c] = v;
    }
    for (int f = 0; f < 2; f++) {
        Control ctl;
        ctl.yPhase = (frameNo ^ f) & 1;
        ctl.yFramePhase = frameNo & 1;
        ctl.hVector = ctl.vVector = ctl.cFramePhase = ctl.sensitivity = ctl.edgeOff = ctl.motion = ctl.still = 0;
        writeControl(frame.data(), f, ctl);
        float want[kLumaN];
        for (int r = 0; r < kFieldRows; r++) {
            const double y = 2 * r + f;
            const int q = (ctl.yPhase + r + 1) & 1;
            for (int c = 0; c < kLumaN; c++) {
                float l, pb, pr;
                yuv(1.5 * (2 * c + q), y, l, pb, pr);
                want[c] = 16 + kLumaSpan * l;
            }
            emphasise(&frame[(kLumaRow[f] + r) * kCols], kLumaCol, kLumaN, false, want);
            const bool isR = (r & 1) == 0;
            for (int j = 0; j < kChromaN; j++) {
                const double centre = (j + 0.5) * kPicW / kChromaN - 0.5;
                float sum = 0;
                for (int k = 0; k < 12; k++) {
                    float l, pb, pr;
                    yuv(std::clamp(centre + k - 5.5, 0.0, kPicW - 1.0), y, l, pb, pr);
                    sum += isR ? pr : pb;
                }
                want[j] = 128 + kChromaSpan * sum / 12;
            }
            emphasise(&frame[(kChromaRow[f] + r) * kCols], kChromaCol, kChromaN, true, want);
        }
    }
    return frame;
}

std::vector<float> museTestLoop() {
    std::vector<std::vector<int16_t>> pcm(2, std::vector<int16_t>(48000 / 5));
    const double hz[2] = {kMuseToneLeftHz, kMuseToneRightHz};
    for (int ch = 0; ch < 2; ch++)
        for (size_t i = 0; i < pcm[ch].size(); i++)
            pcm[ch][i] = (int16_t)std::lround(kMuseToneAmplitude * std::sin(2 * kPi * hz[ch] * (double)i / 48000));
    const std::vector<uint8_t> bits = encodeSound(2, pcm);
    const std::vector<float> base[2] = {museTestFrame(0), museTestFrame(1)};
    std::vector<float> loop;
    loop.reserve((size_t)kLoopFrames * kFrameSamples);
    for (int f = 0; f < kLoopFrames; f++) {
        std::vector<float> frame = base[f & 1];
        writeSound(bits.data() + (size_t)f * kSoundBitsPerFrame, frame.data());
        loop.insert(loop.end(), frame.begin(), frame.end());
    }
    return loop;
}

std::vector<cf32> museModulate(const std::vector<float>& levels, double sampleRate, bool wobble) {
    const long count = (long)levels.size();
    const size_t n = (size_t)std::llround((double)count / kSymRate * sampleRate);
    const double perSample = (double)count / (double)n;   // symbols per output sample
    // The frequency of a sample is the mean of the shaped baseband over the interval that ends at it
    constexpr int kHalf = 16, kPhases = 512, kSize = 2 * kHalf + 2;
    std::vector<float> table((size_t)(kPhases + 1) * kSize);
    for (int p = 0; p <= kPhases; p++)
        for (int k = 0; k < kSize; k++) {
            const double t = (double)p / kPhases + kHalf - k;   // time from symbol (floor - kHalf + k)
            double acc = 0;
            for (int j = 0; j < 4; j++) acc += rrcPulse(t - perSample * (j + 0.5) / 4);
            const double e = std::min(1.0, std::fabs(t) / (kHalf + 1));
            table[(size_t)p * kSize + k] = (float)(acc / 4 * std::sqrt(0.5 + 0.5 * std::cos(kPi * e)));
        }
    // whole cycles per loop
    const double seconds = (double)count / kSymRate;
    const double slow = std::max(1.0, std::round(100 * seconds)), fast = std::max(1.0, std::round(15700 * seconds));

    std::vector<double> phase(n);
    double acc = 0;
    const double k = 2 * kPi * kDeviationHz / 112 / sampleRate;
    for (size_t i = 0; i < n; i++) {
        double t = (double)i * perSample;
        if (wobble) {
            const double u = (double)i / (double)n;
            t += kSymRate * (100e-9 * std::sin(2 * kPi * slow * u) + 20e-9 * std::sin(2 * kPi * fast * u));
        }
        const double fl = std::floor(t);
        const float* h = &table[(size_t)((t - fl) * kPhases + 0.5) * kSize];
        long s = ((long)fl - kHalf) % count;
        if (s < 0) s += count;
        float v = 0;
        for (int j = 0; j < kSize; j++) {
            v += h[j] * (levels[(size_t)s] - 128);
            if (++s == count) s = 0;
        }
        acc += k * v;
        phase[i] = acc;
    }
    // close the loop on a whole number of turns
    const double rest = std::remainder(acc, 2 * kPi);
    std::vector<cf32> out(n);
    for (size_t i = 0; i < n; i++) {
        const double p = phase[i] - rest * (double)(i + 1) / (double)n;
        out[i] = cf32((float)std::cos(p), (float)std::sin(p));
    }
    return out;
}

std::unique_ptr<ModeSynth> makeMuseSynth(const SynthConfig& cfg, double sampleRate) {
    if (sampleRate < 20e6 - 1) return nullptr;
    return std::make_unique<MuseSynth>(cfg, sampleRate);
}

} // namespace dect2
