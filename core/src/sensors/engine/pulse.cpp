// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/sensors/subghz_pulse.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace dect2::subghz {

namespace {
constexpr int kMinSegment = 10;             // samples: shortest pulse and gap
constexpr size_t kMaxPulses = 1200;
constexpr int kSettle = 1024;               // idle samples before a package may start
constexpr int kFullScale = 16384;
constexpr size_t kMinFskPulses = 17;
constexpr int kToneJump = 3000;             // classic: deviation that reveals the second tone
constexpr int kToneSpread = 3000;           // min/max: distance between the extremes before they are trusted
constexpr int kQuickSamples = 9, kSkipSamples = 40, kExtremeStep = 10;

int fromDb(float db) { return (int)std::lround(std::pow(10.0, (db + 42.1442) / 10)); }

// A tone read on the discriminator's first-order arctangent (see demod.cpp), back on the true scale of pi = 32768.
int trueTone(int v) {
    const double f = std::abs(v) / 16384.0;
    const int t = (int)std::lround(std::atan2(1 - std::fabs(1 - f), 1 - f) * (32768 / 3.14159265358979));
    return v < 0 ? -t : t;
}
}

// ---------------------------------------------------------------- FSK

void FskSplitter::start(FskMode mode) {
    mode_ = mode;
    widths_.clear();
    len_ = seen_ = 0;
    high_ = low_ = max_ = min_ = 0;
    split_ = false;
}

void FskSplitter::feed(int sample) {
    if (mode_ == FskMode::Classic) feedClassic(sample);
    else feedMinMax(sample);
}

void FskSplitter::closeSegment() {
    widths_.push_back(len_);
    len_ = 0;
    if (widths_.size() >= 2 * kMaxPulses) widths_.erase(widths_.begin(), widths_.begin() + kMaxPulses);   // the oldest half
}

void FskSplitter::feedClassic(int s) {
    if (!split_) {
        // high_ holds the estimate of the one tone seen so far
        if (seen_ < kQuickSamples) {
            high_ = seen_ ? (high_ + s) / 2 : s;
        } else if (std::abs(s - high_) > kToneJump) {
            split_ = true;
            if (s < high_) {
                low_ = s;
            } else {
                low_ = high_;
                high_ = s;
                widths_.push_back(0);       // the burst opened on the lower tone
            }
            closeSegment();
            len_ = 1;
            return;
        } else {
            high_ += (s - high_) / 16;
        }
        seen_++;
        len_++;
        return;
    }
    const bool upper = std::abs(s - high_) <= std::abs(s - low_);
    const bool inUpper = widths_.size() % 2 == 0;
    if (upper == inUpper) {
        len_++;
    } else if (len_ >= kMinSegment) {
        closeSegment();
        len_ = 1;
    } else if (widths_.empty() || (widths_.size() == 1 && widths_[0] == 0)) {
        start(mode_);                       // nothing but a glitch was collected
        feedClassic(s);
        return;
    } else {
        len_ += widths_.back() + 1;         // a glitch: it and this sample belong to the segment before
        widths_.pop_back();
    }
    int& tone = upper ? high_ : low_;
    const bool outward = upper ? s > tone : s < tone;
    tone += (s - tone) / (outward ? 16 : 64);
}

void FskSplitter::feedMinMax(int s) {
    if (seen_++ < kSkipSamples) return;
    if (!split_) {
        if (!len_) max_ = min_ = s;
        max_ = std::max(max_, s);
        min_ = std::min(min_, s);
        if (max_ - min_ < kToneSpread) {
            len_++;
            return;
        }
        // The spread is there: this sample sits on one extreme, so the stretch before it was the other tone
        split_ = true;
        high_ = max_;
        low_ = min_;
        const bool nowUpper = s >= (max_ + min_) / 2;
        if (nowUpper) widths_.push_back(0);
        closeSegment();
        len_ = 1;
        return;
    }
    max_ = std::max(max_, s);
    min_ = std::min(min_, s);
    const bool upper = s > (max_ + min_) / 2;
    if (upper) max_ -= kExtremeStep;
    else min_ += kExtremeStep;
    if (upper == (widths_.size() % 2 == 0)) {
        len_++;
    } else {
        closeSegment();
        len_ = 1;
    }
    int& tone = upper ? high_ : low_;
    tone += (s - tone) / 64;
}

void FskSplitter::finish() {
    if (mode_ != FskMode::Classic || !split_) return;
    closeSegment();
}

void FskSplitter::fill(Package& p) const {
    p.pulse.clear();
    p.gap.clear();
    for (size_t i = 0; i < widths_.size(); i += 2) {
        p.pulse.push_back(widths_[i]);
        p.gap.push_back(i + 1 < widths_.size() ? widths_[i + 1] : 0);
    }
    p.tone1 = high_;
    p.tone2 = low_;
}

// ---------------------------------------------------------------- packages

void PulseDetector::setLevels(float fixedDb, float minDb, float ratioDb) {
    fixed_ = fixedDb < 0 ? std::max(1, fromDb(fixedDb)) : 0;
    min_ = std::max(1, fromDb(minDb));
    ratio_ = std::max(1, (int)std::lround(std::pow(10.0, ratioDb / 10.0)));
}

void PulseDetector::reset() {
    state_ = State::Idle;
    pkg_ = Package();
    held_.clear();
    noise_ = carrier_ = idle_ = 0;
    pulseLen_ = gapLen_ = maxPulse_ = 0;
    pos_ = 0;
}

void PulseDetector::emit(const PackageSink& sink) {
    state_ = State::Idle;
    if (pkg_.pulse.empty()) return;
    pkg_.fsk = false;
    pkg_.noise = noise_;
    pkg_.carrier = carrier_;
    pkg_.tone1 = trueTone(pkg_.tone1);
    sink(pkg_);
}

void PulseDetector::emitFsk(const PackageSink& sink) {
    state_ = State::Idle;
    Package p = pkg_;
    p.fsk = true;
    p.noise = noise_;
    p.carrier = carrier_;
    fsk_.fill(p);
    p.tone1 = trueTone(p.tone1);
    p.tone2 = trueTone(p.tone2);
    sink(p);
}

void PulseDetector::carrierSample(int env, int fm) {
    carrier_ = std::max(min_, carrier_ + (env - carrier_) / 64);
    pkg_.tone1 += (fm - pkg_.tone1) / 64;
}

void PulseDetector::process(const int32_t* envelope, const int16_t* fm, size_t n, uint32_t rate, const PackageSink& sink) {
    rate_ = rate;
    const int minEndGap = (int)(rate / 100), maxGap = (int)(rate / 10);   // 10 ms and 100 ms
    for (size_t k = 0; k < n; k++, pos_++) {
        const int env = envelope[k];
        const int threshold = fixed_ ? fixed_ : (noise_ + std::min(carrier_, kFullScale)) / 2;
        const bool above = env > threshold + threshold / 8, below = env < threshold - threshold / 8;
        switch (state_) {
        case State::Idle:
            if (above && idle_ > kSettle) {
                state_ = State::Pulse;
                pkg_ = Package();
                pkg_.rate = rate;
                pkg_.start = pos_;
                pulseLen_ = 1;
                maxPulse_ = 0;
                held_.clear();
                fsk_.start(mode_);
                fsk_.feed(fm[k]);
            } else {
                noise_ += (env - noise_) / 1024 + (env > noise_ ? 1 : -1);
                noise_ = std::max(noise_, 0);
                carrier_ = (int)std::min<int64_t>(std::max<int64_t>((int64_t)ratio_ * noise_, min_), INT32_MAX);
                if (idle_ <= kSettle) idle_++;
            }
            break;
        case State::Pulse:
            if (below) {
                if (pulseLen_ < kMinSegment) {
                    if (pkg_.pulse.size() <= 1) state_ = State::Idle;
                    else emit(sink);
                    break;
                }
                state_ = State::GapStart;
                gapLen_ = 1;
                if (pkg_.pulse.empty()) held_.assign(1, fm[k]);
            } else {
                pulseLen_++;
                carrierSample(env, fm[k]);
                if (pkg_.pulse.empty()) fsk_.feed(fm[k]);
            }
            break;
        case State::GapStart:
            if (above) {                     // too short to be a gap: the pulse goes on
                pulseLen_ += gapLen_ + 1;
                state_ = State::Pulse;
                if (pkg_.pulse.empty()) {
                    for (const int s : held_) fsk_.feed(s);
                    fsk_.feed(fm[k]);
                }
                break;
            }
            if (pkg_.pulse.empty()) held_.push_back(fm[k]);
            if (++gapLen_ < kMinSegment) break;
            state_ = State::Gap;
            if (pkg_.pulse.empty()) {        // the first carrier is over
                fsk_.finish();
                if (fsk_.pulses() >= kMinFskPulses) emitFsk(sink);
            }
            break;
        case State::Gap:
            if (above) {
                pkg_.pulse.push_back(pulseLen_);
                pkg_.gap.push_back(gapLen_);
                maxPulse_ = std::max(maxPulse_, pulseLen_);
                if (pkg_.pulse.size() >= kMaxPulses) {
                    emit(sink);
                    break;
                }
                state_ = State::Pulse;
                pulseLen_ = 1;
                break;
            }
            gapLen_++;
            if ((gapLen_ > minEndGap && gapLen_ > 10 * std::max(maxPulse_, pulseLen_)) || gapLen_ > maxGap) {
                pkg_.pulse.push_back(pulseLen_);
                pkg_.gap.push_back(gapLen_);
                emit(sink);
            }
            break;
        }
    }
}

void PulseDetector::flush(const PackageSink& sink) {
    if (state_ == State::Idle) return;
    if (pkg_.pulse.empty() && state_ != State::Gap) {
        fsk_.finish();
        if (fsk_.pulses() >= kMinFskPulses) {
            emitFsk(sink);
            return;
        }
    }
    if (state_ != State::Pulse || pulseLen_ >= kMinSegment) {
        pkg_.pulse.push_back(pulseLen_);
        pkg_.gap.push_back(state_ == State::Pulse ? 0 : gapLen_);
    }
    emit(sink);
}

}  // namespace dect2::subghz
