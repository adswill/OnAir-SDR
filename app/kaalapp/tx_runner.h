// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the transmit loop. The KAAL generator of the main app (dect2::makeKaalTxGenerator) fed from the audio input (dect2::AudioIn: microphone,
// WAV / MP3 file, tone or silence), written to SimTX through the main app's network sink (dect2::makeNetTxSink, toListener).
#pragma once
#include "settings.h"
#include <atomic>
#include <mutex>
#include <string>
#include <thread>

namespace kaalapp {

class TxRunner {
public:
    ~TxRunner() { stop(); }
    bool start(const Settings& s, std::string& err);   // false: nothing started, err says why in plain words
    void stop();
    bool running() const { return running_.load(); }
    std::string status() const;                        // "stopped", "sending to 127.0.0.1:7355", or why it ended
    float peak() const { return peak_.load(); }        // peak of the last block of the transmit signal, 0 .. about 0.5 times the output level
    double seconds() const { return samples_.load() / (rate_.load() > 0 ? rate_.load() : 1.0); }
private:
    void run(Settings s, double rate);
    std::thread th_;
    std::atomic<bool> running_{false}, stopReq_{false};
    std::atomic<float> peak_{0};
    std::atomic<double> samples_{0}, rate_{0};
    mutable std::mutex mu_;
    std::string status_ = "stopped";
    void setStatus(const std::string& t) { std::lock_guard<std::mutex> l(mu_); status_ = t; }
};

}  // namespace kaalapp
