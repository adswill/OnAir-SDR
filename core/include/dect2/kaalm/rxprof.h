// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Per-stage CPU timers of the KAAL-M receive chain, for the receive bench (tests/kaalapp/kaalm_rx_bench.cpp). Off by default: a disabled RxStage costs one
// relaxed load. The totals are wall time inside the stage summed over all threads (stages do not nest, except Decode which contains Llr and Ldpc).
#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>

namespace dect2::kaalm::rxprof {

enum Stage { Resample, Sync, Demod, Aided, Llr, Ldpc, Codec, StageCount };
inline const char* const kNames[StageCount] = {"resample/decimate", "sync search", "OFDM demod (per symbol FFT, estimate, equalise)", "aided re-estimate", "LLR demap", "LDPC decode", "codec synthesis"};

struct State {
    std::atomic<bool> on{false};
    std::atomic<uint64_t> ns[StageCount] = {};
    std::atomic<uint64_t> calls[StageCount] = {};
};
inline State& state() { static State s; return s; }
inline void enable(bool on) { state().on = on; }
inline void reset() { for (int i = 0; i < StageCount; i++) { state().ns[i] = 0; state().calls[i] = 0; } }

class RxStage {
public:
    explicit RxStage(Stage s) : s_(s), on_(state().on.load(std::memory_order_relaxed)) { if (on_) t0_ = std::chrono::steady_clock::now(); }
    ~RxStage() {
        if (!on_) return;
        state().ns[s_] += (uint64_t)std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0_).count();
        state().calls[s_]++;
    }
    RxStage(const RxStage&) = delete;
    RxStage& operator=(const RxStage&) = delete;
private:
    Stage s_;
    bool on_;
    std::chrono::steady_clock::time_point t0_;
};

inline void print(double streamSec) {
    for (int i = 0; i < StageCount; i++) {
        const double s = (double)state().ns[i].load() * 1e-9;
        std::printf("    stage %-48s %8.3f s (%5.3f cpu s per stream s) %llu calls\n", kNames[i], s, s / streamSec, (unsigned long long)state().calls[i].load());
    }
}

}  // namespace dect2::kaalm::rxprof
