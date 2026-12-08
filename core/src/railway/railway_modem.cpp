// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FFSK audio and IQ demodulation for KLW / TDCS.
#include "dect2/railway/railway_modem.h"
#include <algorithm>
#include <cmath>

namespace dect2::railway {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kStepHz = 3000.0;             // spacing of the narrow channels; one turn at 48 kHz is 16 samples
constexpr double kWideHz = 14000.0, kNarrowHz = 5500.0;
constexpr double kSameBurstSec = 0.25;

// mixer from 1500 Hz (one turn in 32 samples) and the bit-long smoothing window
struct Tables {
    std::array<float, 32> c{}, s{};
    std::array<float, 40> window{};
    Tables() {
        for (int i = 0; i < 32; i++) {
            c[size_t(i)] = float(std::cos(2 * kPi * i / 32));
            s[size_t(i)] = float(-std::sin(2 * kPi * i / 32));
        }
        for (int i = 0; i < 40; i++) window[size_t(i)] = float(0.5 - 0.5 * std::cos(2 * kPi * (i + 0.5) / 40));
    }
};

const Tables& tables() {
    static const Tables t;
    return t;
}

} // namespace

// The tones are 300 Hz either side of 1500 Hz and keep their phase: over one bit the phase of the mixed signal moves a
// quarter turn back for a 1 (1200 Hz) and forward for a 0 (1800 Hz).
void AudioDecoder::feed(const float* audio, size_t n, std::vector<Message>& out) {
    const Tables& t = tables();
    const double hp = std::exp(-2 * kPi * 200.0 / kAudioRate);
    for (size_t i = 0; i < n; i++) {
        const double in = std::isfinite(audio[i]) ? double(audio[i]) : 0.0;
        hpOut_ = hp * (hpOut_ + in - hpIn_);
        hpIn_ = in;
        if (std::fabs(hpOut_) < 1e-20) hpOut_ = 0;
        const int at = int(count_ % kSps), turn = int(count_ % 32);
        re_[size_t(at)] = float(hpOut_) * t.c[size_t(turn)];
        im_[size_t(at)] = float(hpOut_) * t.s[size_t(turn)];
        count_++;
        float re = 0, im = 0;
        for (int k = 0, j = (at + 1) % kSps; k < kSps; k++, j = j + 1 == kSps ? 0 : j + 1) {
            re += t.window[size_t(k)] * re_[size_t(j)];
            im += t.window[size_t(k)] * im_[size_t(j)];
        }
        const float cross = im * pastRe_[size_t(at)] - re * pastIm_[size_t(at)];
        pastRe_[size_t(at)] = re;
        pastIm_[size_t(at)] = im;
        const bool bit = cross < 0;
        // bit clock: decisions change half way between two sampling instants
        if (bit != last_) clock_ -= 0.1 * (clock_ - 0.5);
        last_ = bit;
        clock_ += kBaud / kAudioRate;
        if (clock_ >= 1.0) {
            clock_ -= 1.0;
            const size_t before = out.size();
            finder_.feed(bit, out);
            for (size_t m = before; m < out.size(); m++) out[m].timeSec = double(count_) / kAudioRate;
        }
    }
}

bool IqDemod::configure(double inputRate) {
    rate_ = inputRate;
    const bool ok = resampler_.configure(inputRate, kAudioRate, 8);
    reset();
    return ok;
}

void IqDemod::reset() {
    phase_ = power_ = cfo_ = 0;
    samples_ = work_ = syncs_ = failures_ = 0;
    resampler_.reset();
    seen_.clear();
    paths_.clear();
    auto add = [&](int shift, double width) {
        Path p;
        p.shift = shift;
        p.width = width;
        for (auto* pair : {&p.re, &p.im}) {
            (*pair)[0].lowpass(width, kAudioRate, 0.5412);
            (*pair)[1].lowpass(width, kAudioRate, 1.3066);
        }
        paths_.push_back(std::move(p));
    };
    add(0, kWideHz);
    for (int shift = -3; shift <= 3; shift++) add(shift, kNarrowHz);
}

double IqDemod::levelDb() const { return power_ > 0 ? 10 * std::log10(power_ + 1e-30) : -200; }

void IqDemod::feed(const cf32* x, size_t n, std::vector<Message>& out) {
    if (rate_ <= 0) return;
    // short blocks keep the copies of one burst from the different channels close together
    const size_t most = std::max<size_t>(1, size_t(rate_ / 20));
    for (size_t at = 0; at < n; at += most) block(x + at, std::min(most, n - at), out);
}

void IqDemod::block(const cf32* x, size_t n, std::vector<Message>& out) {
    mixed_.resize(n);
    const double step = -2 * kPi * offset_ / rate_;
    const double sr = std::cos(step), si = std::sin(step);
    double pr = std::cos(phase_), pi = std::sin(phase_);
    for (size_t i = 0; i < n; i++) {
        const float cr = float(pr), ci = float(pi);
        mixed_[i] = cf32(x[i].real() * cr - x[i].imag() * ci, x[i].real() * ci + x[i].imag() * cr);
        const double nr = pr * sr - pi * si;
        pi = pr * si + pi * sr;
        pr = nr;
    }
    phase_ = std::remainder(phase_ + step * double(n), 2 * kPi);
    samples_ += n;
    down_.clear();
    resampler_.process(mixed_.data(), n, down_);

    std::array<cf32, 16> turn;
    for (int i = 0; i < 16; i++) turn[size_t(i)] = cf32(float(std::cos(2 * kPi * i / 16)), float(-std::sin(2 * kPi * i / 16)));
    const double toHz = kAudioRate / (2 * kPi);
    std::vector<Message> found;
    uint64_t newSyncs = 0, newFailures = 0;
    for (Path& p : paths_) {
        p.audio.clear();
        for (size_t i = 0; i < down_.size(); i++) {
            const int k = int((int64_t(work_ + i) * p.shift % 16 + 16) % 16);
            const cf32 v = down_[i] * turn[size_t(k)];
            const double re = p.re[1].run(p.re[0].run(v.real())), im = p.im[1].run(p.im[0].run(v.imag()));
            const cf32 y{float(re), float(im)};
            const float hz = float(std::arg(y * std::conj(p.prev)) * toHz);
            p.prev = y;
            p.mean += (hz - p.mean) * 0.0005;
            p.audio.push_back(hz);
            if (p.width == kWideHz) power_ += (re * re + im * im - power_) * 0.0005;
        }
        const size_t before = found.size();
        p.decoder.feed(p.audio.data(), p.audio.size(), found);
        for (size_t m = before; m < found.size(); m++) cfo_ = p.shift * kStepHz + p.mean;
        newSyncs = std::max(newSyncs, p.decoder.syncWords() - p.seenSyncs);
        newFailures = std::max(newFailures, p.decoder.failures() - p.seenFailures);
        p.seenSyncs = p.decoder.syncWords();
        p.seenFailures = p.decoder.failures();
    }
    work_ += down_.size();
    syncs_ += newSyncs;
    if (found.empty()) failures_ += newFailures;      // a burst that another channel decoded is not a failure

    std::stable_sort(found.begin(), found.end(), [](const Message& a, const Message& b) {
        return a.correctedBits < b.correctedBits;
    });
    const double now = timeSec();
    std::erase_if(seen_, [&](const Seen& s) { return now - s.timeSec > 2.0; });
    const size_t first = out.size();
    for (Message& m : found) {
        const bool again = std::any_of(seen_.begin(), seen_.end(), [&](const Seen& s) {
            return s.raw == m.raw && std::fabs(s.timeSec - m.timeSec) <= kSameBurstSec;
        });
        if (again) continue;
        seen_.push_back({m.raw, m.timeSec});
        out.push_back(std::move(m));
    }
    std::stable_sort(out.begin() + std::ptrdiff_t(first), out.end(), [](const Message& a, const Message& b) { return a.timeSec < b.timeSec; });
}

} // namespace dect2::railway
