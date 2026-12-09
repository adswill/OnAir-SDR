// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: a LIVE audio input for the KAAL-M transmitter (IAudioSource). A capture thread (the app's AudioIn: microphone, line-in, USB audio
// interface, a virtual loopback device) pushes frames into a lock-free ring; the generator thread reads them resampled to 48 kHz stereo through
// gain, an optional noise gate and a soft limiter. A late block is silence (counted), never a stall. The device side is replaceable: tests push()
// frames from a fake device and never open a microphone.
#pragma once
#include "kaalm_tx.h"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace kaalapp {

// Single producer, single consumer ring of stereo frames. Capacity is rounded up to a power of two. push() drops what does not fit.
class StereoRing {
public:
    explicit StereoRing(size_t frames = 1 << 16) { size_t n = 16; while (n < frames) n <<= 1; buf_.assign(n * 2, 0.f); mask_ = n - 1; }
    size_t capacity() const { return mask_ + 1; }
    size_t size() const { return (size_t)(w_.load(std::memory_order_acquire) - r_.load(std::memory_order_acquire)); }
    size_t push(const float* st, size_t frames) {   // returns frames accepted
        const uint64_t w = w_.load(std::memory_order_relaxed), r = r_.load(std::memory_order_acquire);
        const size_t room = capacity() - (size_t)(w - r), n = frames < room ? frames : room;
        for (size_t i = 0; i < n; i++) { const size_t k = (size_t)((w + i) & mask_) * 2; buf_[k] = st[i * 2]; buf_[k + 1] = st[i * 2 + 1]; }
        w_.store(w + n, std::memory_order_release);
        return n;
    }
    size_t pop(float* st, size_t frames) {          // returns frames delivered
        const uint64_t r = r_.load(std::memory_order_relaxed), w = w_.load(std::memory_order_acquire);
        const size_t have = (size_t)(w - r), n = frames < have ? frames : have;
        for (size_t i = 0; i < n; i++) { const size_t k = (size_t)((r + i) & mask_) * 2; st[i * 2] = buf_[k]; st[i * 2 + 1] = buf_[k + 1]; }
        r_.store(r + n, std::memory_order_release);
        return n;
    }
private:
    std::vector<float> buf_;
    size_t mask_ = 0;
    std::atomic<uint64_t> w_{0}, r_{0};
};

// Streaming linear resampler for stereo: the position carries over between calls, so block edges are seamless.
class StreamResampler {
public:
    void setRatio(double inRate, double outRate) { step_ = (inRate > 0 && outRate > 0) ? inRate / outRate : 1.0; }
    void reset() { have_ = false; pos_ = 0; }
    // pop(float st[2]) -> bool supplies the next input frame. Returns false (out untouched) when the input ran dry.
    template <class Pop> bool next(Pop&& pop, float out[2]) {
        if (!have_) { if (!pop(a_) || !pop(b_)) return false; have_ = true; pos_ = 0; }
        while (pos_ >= 1.0) { a_[0] = b_[0]; a_[1] = b_[1]; if (!pop(b_)) return false; pos_ -= 1.0; }
        const float f = (float)pos_;
        out[0] = a_[0] + (b_[0] - a_[0]) * f;
        out[1] = a_[1] + (b_[1] - a_[1]) * f;
        pos_ += step_;
        return true;
    }
private:
    double step_ = 1.0, pos_ = 0;
    bool have_ = false;
    float a_[2] = {0, 0}, b_[2] = {0, 0};
};

// Soft limiter: linear to `knee`, then a smooth tanh curve that approaches (never reaches) 1.0.
inline float softLimit(float x, float knee = 0.8f) {
    const float a = std::fabs(x);
    if (a <= knee) return x;
    const float y = knee + (1.f - knee) * std::tanh((a - knee) / (1.f - knee));
    return x < 0 ? -y : y;
}
inline float dbToGain(float db) { return std::pow(10.f, db / 20.f); }
inline float linToDb(float v) { return v > 1e-6f ? 20.f * std::log10(v) : -120.f; }

struct LiveLevel { float peakDb = -120, rmsDb = -120; bool clip = false; };

struct LiveSettings {
    std::string device;           // AudioIn device id, "" = the default input
    float gainDb = 0;             // -20 .. +20
    bool stereo = true;           // false: mono (both channels get the mix)
    bool monitor = false;         // hear the processed input on the speakers (default off)
    bool gate = false;            // noise gate (default off)
    float gateDb = -50;           // gate threshold, dBFS RMS of a block
    std::string text() const;
    static LiveSettings parse(const std::string& text);
    void sanitize();
};

class LiveAudioSource : public IAudioSource {
public:
    LiveAudioSource();
    ~LiveAudioSource() override;

    // ---- IAudioSource (generator thread). Always fills `frames`; shortfall is silence.
    size_t read(float* interleaved, size_t frames) override;
    int sampleRate() const override { return 48000; }
    int channels() const override { return 2; }

    // ---- the device side. push() takes stereo frames at the input rate (a fake device in tests, the capture thread in the app).
    void setInputRate(int hz) { inRate_.store(hz > 0 ? hz : 48000); rsDirty_.store(true); }
    size_t push(const float* stereo, size_t frames) { size_t n = ring_.push(stereo, frames); if (n < frames) overruns_ += frames - n; return n; }
    bool startCapture(const std::string& deviceId, std::string& err);   // opens the device through dect2::AudioIn (the OS asks for microphone permission here)
    void stopCapture();
    bool capturing() const { return capturing_.load(); }

    // ---- processing (any thread)
    void setGainDb(float db) { gainDb_.store(db < -20 ? -20 : db > 20 ? 20 : db); }
    void setStereo(bool s) { stereo_.store(s); }
    void setMonitor(bool m) { monitor_.store(m); }
    void setGate(bool on, float thresholdDb) { gateOn_.store(on); gateDb_.store(thresholdDb); }

    // ---- readouts
    LiveLevel level() const { return {peakDb_.load(), rmsDb_.load(), clip_.load()}; }
    void clearClip() { clip_.store(false); }
    uint64_t underruns() const { return underruns_.load(); }          // reads that found the ring short (silence inserted)
    uint64_t silenceFrames() const { return silence_.load(); }
    uint64_t overruns() const { return overruns_.load(); }            // frames the ring had no room for
    double bufferSeconds() const { return (double)ring_.size() / inRate_.load(); }
    // Capture to air: what waits in the ring plus the transmit chain's segment (segmentSuperframes x 2.4 s; the next segment is made while one is sent).
    double liveDelaySeconds(int segmentSuperframes = 12) const { return bufferSeconds() + segmentSuperframes * 2.4; }
    void resetCounters() { underruns_ = 0; silence_ = 0; overruns_ = 0; }

private:
    void process(float* st, size_t frames);
    StereoRing ring_;
    StreamResampler rs_;
    std::atomic<int> inRate_{48000};
    std::atomic<bool> rsDirty_{true}, capturing_{false}, stereo_{true}, gateOn_{false}, monitor_{false}, clip_{false}, stopReq_{false}, primed_{false};
    std::atomic<float> gainDb_{0}, gateDb_{-50}, peakDb_{-120}, rmsDb_{-120};
    std::atomic<uint64_t> underruns_{0}, silence_{0}, overruns_{0};
    float gateGain_ = 1.f;
    std::thread cap_;
    struct Mon;
    std::unique_ptr<Mon> mon_;
};

}  // namespace kaalapp
