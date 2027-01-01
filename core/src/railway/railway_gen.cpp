// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KLW / TDCS test signal: one demonstration frame, repeated.
#include "dect2/railway/railway_gen.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gen_util.h"
#include <cmath>

namespace dect2::railway {

std::vector<uint8_t> demoFrame(Protocol protocol) {
    const bool klw = protocol == Protocol::Klw;
    std::vector<uint8_t> payload;
    if (klw) {
        payload = {0x23, 0x90, 0x03, 0x75, 0x00, 0x92, 0x12, 0x34, 0x56, 0x04, 0x86};
    } else {
        auto put = [&](uint32_t v, int bytes) {
            for (int i = 0; i < bytes; i++) payload.push_back(uint8_t(v >> (8 * i)));
        };
        put(3, 1);          // signal
        put(3, 1);          // semaphore
        put(1, 1);          // role
        put('T', 4);        // prefix
        put(112, 3);        // train number
        put(242, 2);        // locomotive type
        put(521, 2);        // serial
        put(1161011, 3);    // mileage, m
        put(124, 3);        // speed
        put(800, 2);        // weight
        put(410, 2);        // length x 10
        put(18, 1);         // cars
        put(130, 2);        // station
        put(4, 1);          // track
        put(5, 1);          // actual track
        put(123456, 3);     // driver
    }
    std::vector<uint8_t> f = {0x0C, uint8_t(payload.size() + 11), uint8_t(klw ? 0x41 : 0x00), 0x3F, 0x1F, 0x00, 0x00, 0x1F, 0x8C,
                              uint8_t(klw ? 0xA5 : 0x30), uint8_t(payload.size())};
    f.insert(f.end(), payload.begin(), payload.end());
    const uint16_t crc = crc16(f.data(), f.size());
    f.push_back(uint8_t(crc >> 8));
    f.push_back(uint8_t(crc));
    return f;
}

std::vector<uint8_t> airBits(const std::vector<uint8_t>& frame, bool inverted) {
    std::vector<uint8_t> bits;
    auto put = [&](uint32_t v, int n) {
        for (int i = n - 1; i >= 0; i--) bits.push_back(uint8_t((v >> i) & 1));
    };
    for (int i = 0; i < 160; i++) bits.push_back(uint8_t(i & 1));
    put(kSyncWord, 32);
    for (size_t i = 0; i < frame.size(); i += 2)
        put(codeWord(uint16_t((frame[i] << 8) | (i + 1 < frame.size() ? frame[i + 1] : 0))), kWordBits);
    if (inverted)
        for (auto& b : bits) b ^= 1;
    return bits;
}

} // namespace dect2::railway

namespace dect2 {
namespace {

constexpr double kTwoPi = 6.28318530717958647692;
constexpr float kAmplitude = 0.4f;

class RailwaySynth : public ModeSynth {
public:
    RailwaySynth(const SynthConfig& cfg, double rate, railway::Protocol protocol)
        : rate_(rate), carrierHz_(cfg.cfoHz - 50000.0), deviationHz_(cfg.modeOpt[4] > 0 ? cfg.modeOpt[4] : 2500.0),
          bits_(railway::airBits(railway::demoFrame(protocol), cfg.modeOpt[1] == 1)),
          noise_(uint32_t(cfg.modeOpt[3] > 0 ? cfg.modeOpt[3] : 1)) {
        period_ = uint64_t(std::llround((double(bits_.size()) / 1200.0 + 0.3) * rate_));
        if (cfg.snrDb > -100) sigma_ = float(kAmplitude * std::sqrt(rate_ / (2 * 25000.0 * std::pow(10.0, cfg.snrDb / 10.0))));
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        for (size_t i = 0; i < n; i++) {
            const size_t bit = size_t(double(pos_) * 1200.0 / rate_);
            if (bit < bits_.size()) {
                audio_ = math::wrapPhase(audio_ + kTwoPi * (bits_[bit] ? 1200.0 : 1800.0) / rate_);
                const double hz = carrierHz_ + deviationHz_ * double(genutil::fastPolar(audio_).imag());
                phase_ = math::wrapPhase(phase_ + kTwoPi * hz / rate_);
                out[i] = kAmplitude * genutil::fastPolar(phase_);
            } else {
                out[i] = cf32(0, 0);
            }
            if (++pos_ >= period_) {
                pos_ = 0;
                audio_ = 0;
            }
        }
        if (sigma_ > 0) noise_.add(out, n, sigma_);
    }

private:
    double rate_, carrierHz_, deviationHz_;
    std::vector<uint8_t> bits_;
    genutil::NoiseSource noise_;
    float sigma_ = 0;
    double audio_ = 0, phase_ = 0;
    uint64_t pos_ = 0, period_ = 1;
};

} // namespace

std::unique_ptr<ModeSynth> makeRailwaySynth(const SynthConfig& cfg, double rate, railway::Protocol protocol) {
    if (!std::isfinite(rate) || rate < 192000) return nullptr;
    return std::make_unique<RailwaySynth>(cfg, rate, protocol);
}

} // namespace dect2
