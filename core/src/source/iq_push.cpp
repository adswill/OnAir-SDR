// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/source/iq_push.h"
#include "dect2/common/thread_name.h"
#include "dect2/source/source.h"
#include "native_common.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2 {

namespace {

struct PushState {
    mutable std::mutex mu;
    std::vector<int8_t> samples;
    size_t head = 0;
    size_t count = 0;
    int rate = 0;
    uint64_t dropped = 0;
    IqPushControl control;
};

PushState& state() {
    static PushState s;
    return s;
}

void dropOldestLocked(PushState& s, size_t frames) {
    const size_t drop = std::min(frames, s.count);
    s.head = (s.head + drop * 2) % s.samples.size();
    s.count -= drop;
    s.dropped += drop;
}

} // namespace

void iqPushConfigure(int sampleRate, double seconds) {
    if (sampleRate <= 0) return;
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    const size_t frames = std::max<size_t>(32768, (size_t)std::llround(sampleRate * std::max(0.1, seconds)));
    s.samples.assign(frames * 2, 0);
    s.head = 0;
    s.count = 0;
    s.rate = sampleRate;
    s.control.sampleRate = sampleRate;
}

int iqPushRate() {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    return s.rate;
}

size_t iqPushWrite(const int8_t* interleaved, size_t frames) {
    if (!interleaved || frames == 0) return 0;
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    if (s.samples.empty()) return 0;
    const size_t capacity = s.samples.size() / 2;
    if (frames > capacity) {
        const size_t skip = frames - capacity;
        interleaved += skip * 2;
        s.dropped += skip;
        frames = capacity;
    }
    if (s.count + frames > capacity) dropOldestLocked(s, s.count + frames - capacity);
    size_t tail = (s.head + s.count * 2) % s.samples.size();
    const size_t first = std::min(frames * 2, s.samples.size() - tail);
    std::copy(interleaved, interleaved + first, s.samples.begin() + (ptrdiff_t)tail);
    if (first < frames * 2) std::copy(interleaved + first, interleaved + frames * 2, s.samples.begin());
    s.count += frames;
    return frames;
}

size_t iqPushRead(float* interleaved, size_t maxFrames) {
    if (!interleaved || maxFrames == 0) return 0;
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    const size_t n = std::min(maxFrames, s.count);
    if (n == 0) return 0;
    const size_t bytes = n * 2;
    const size_t first = std::min(bytes, s.samples.size() - s.head);
    auto convert = [&](size_t src, size_t count, size_t dst) {
        for (size_t i = 0; i < count; i++) interleaved[dst + i] = ((float)(uint8_t)s.samples[src + i] - 128.0f) / 128.0f;
    };
    convert(s.head, first, 0);
    if (first < bytes) convert(0, bytes - first, first);
    s.head = (s.head + bytes) % s.samples.size();
    s.count -= n;
    return n;
}

size_t iqPushAvailable() {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    return s.count;
}

uint64_t iqPushDropped() {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    return s.dropped;
}

void iqPushReset() {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    s.head = 0;
    s.count = 0;
    s.dropped = 0;
}

void iqPushSetControl(double centerHz, double sampleRate, double gainDb) {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    s.control.centerHz = centerHz;
    if (sampleRate > 0) s.control.sampleRate = sampleRate;
    s.control.gainDb = gainDb;
}

void iqPushSetHardwareAgc(bool on) {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    s.control.hardwareAgc = on;
}

IqPushControl iqPushControl() {
    PushState& s = state();
    std::lock_guard<std::mutex> lk(s.mu);
    return s.control;
}

namespace native {
namespace {

class IqPushSource : public IqSource {
public:
    explicit IqPushSource(DeviceInfo d) : dev_(std::move(d)) {}
    ~IqPushSource() override { stop(); }

    bool start(const TuneSettings& s, IqRing& ring, std::string& err) override {
        stop();
        int rate = (int)std::lround(s.sampleRate > 0 ? s.sampleRate : 2.4e6);
        if (rate != iqPushRate()) iqPushConfigure(rate);
        if (rate <= 0) {
            err = "The PlutoSDR input rate is not configured";
            return false;
        }
        iqPushReset();
        iqPushSetControl(s.centerHz, rate, s.gainDb);
        rate_ = rate;
        ring_ = &ring;
        run_ = true;
        th_ = namedThread("onair-plutoiq", [this] { loop(); });
        return true;
    }

    void stop() override {
        run_ = false;
        if (th_.joinable()) th_.join();
        ring_ = nullptr;
    }

    bool retune(const TuneSettings& s, std::string&) override {
        iqPushSetControl(s.centerHz, rate_, s.gainDb);
        return true;
    }

    double sampleRate() const override { return rate_; }
    bool realtimeHardware() const override { return true; }

    std::string statusNote() const override {
        const uint64_t d = iqPushDropped();
        if (d <= lastDropped_) return {};
        lastDropped_ = d;
        return "PlutoSDR IQ buffer overflow: " + std::to_string(d) + " samples dropped";
    }

private:
    void loop() {
        std::vector<float> raw(8192 * 2);
        std::vector<cf32> iq(8192);
        while (run_) {
            const size_t n = iqPushRead(raw.data(), 8192);
            if (n == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            for (size_t i = 0; i < n; i++) iq[i] = cf32(raw[2 * i], raw[2 * i + 1]);
            ring_->write(iq.data(), n);
        }
    }

    DeviceInfo dev_;
    IqRing* ring_ = nullptr;
    double rate_ = 0;
    std::atomic<bool> run_{false};
    std::thread th_;
    mutable uint64_t lastDropped_ = 0;
};

} // namespace

std::unique_ptr<IqSource> makeIqPush(const DeviceInfo& d) {
    return std::make_unique<IqPushSource>(d);
}

} // namespace native
} // namespace dect2
