// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "shared_audio.h"
#include "dect2/audio/audioout.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>
#include <vector>

namespace kaalapp {

struct SharedAudio::Impl {
    dect2::AudioOut out;
    std::thread th;
    std::atomic<bool> stop{false}, on{false};
    std::mutex mu;
    Source src;
    ~Impl() { stop = true; if (th.joinable()) th.join(); }
    void run() {
        constexpr int kChunk = 480, kTarget = 2400;   // 10 ms per write, 50 ms kept queued
        std::vector<float> buf((size_t)kChunk * 2);
        while (!stop.load()) {
            if (out.bufferedFrames() >= kTarget) { std::this_thread::sleep_for(std::chrono::milliseconds(4)); continue; }
            std::fill(buf.begin(), buf.end(), 0.f);
            Source s;
            { std::lock_guard<std::mutex> lk(mu); s = src; }
            if (s) s(buf.data(), kChunk);
            out.write(buf.data(), kChunk);
        }
    }
};

SharedAudio::SharedAudio() : p_(new Impl) {}
SharedAudio::~SharedAudio() = default;
SharedAudio& SharedAudio::instance() { static SharedAudio a; return a; }

bool SharedAudio::start() {
    if (p_->on.load()) return true;
    if (!p_->out.start(48000)) return false;
    p_->out.setStartThreshold(480);
    p_->on = true;
    p_->th = std::thread([this] { p_->run(); });
    return true;
}
void SharedAudio::setSource(Source s) { std::lock_guard<std::mutex> lk(p_->mu); p_->src = std::move(s); }
bool SharedAudio::running() const { return p_->on.load(); }

}  // namespace kaalapp
