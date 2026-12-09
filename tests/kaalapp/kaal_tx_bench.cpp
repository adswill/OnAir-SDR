// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Developer tool: how fast does the onair-kaal transmitter make its signal? Through the controller with an unpaced stand-in sink.
//   kaal_tx_bench KBPS STATIONS STRONG(1|0) [SECONDS=60] [LINK_RATE_HZ=0 (0 = the profile's own rate)]
// Printed: seconds of signal per second of wall clock (the real-time factor), CPU use, underruns, the largest gap between two sink writes.
#include "kaalm_tx.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <thread>

using namespace kaalapp;
using namespace dect2;
using namespace dect2::kaalm;
using Clock = std::chrono::steady_clock;

namespace {
double cpuNow() { timespec ts; clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts); return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec; }

class NoiseSource : public IAudioSource {
public:
    explicit NoiseSource(uint32_t seed) : s_(seed) {}
    size_t read(float* x, size_t frames) override {
        for (size_t i = 0; i < frames; i++, n_++)
            for (int c = 0; c < 2; c++) {
                s_ = s_ * 1664525u + 1013904223u;
                lp_[c] = 0.9 * lp_[c] + 0.1 * ((double)(s_ >> 8) / 8388608.0 - 1.0);
                x[i * 2 + c] = (float)(1.5 * lp_[c] + 0.2 * std::sin(2 * M_PI * 440.0 * (double)n_ / 48000.0) + 0.1 * std::sin(2 * M_PI * 3000.0 * (double)n_ / 48000.0));
            }
        return frames;
    }
    int sampleRate() const override { return 48000; }
    int channels() const override { return 2; }
private:
    uint32_t s_; double lp_[2] = {0, 0}; uint64_t n_ = 0;
};

class NullSink : public TxSink {
public:
    bool open(const TxTune& t, std::string&) override { rate = t.sampleRate; return true; }
    bool write(const cf32*, size_t n, std::string&) override { samples += n; return true; }
    void close() override {}
    double sampleRate() const override { return rate; }
    bool realtime() const override { return false; }
    double rate = 0;
    size_t samples = 0;
};
}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) { fprintf(stderr, "usage: kaal_tx_bench KBPS STATIONS STRONG [SECONDS] [LINK_RATE_HZ]\n"); return 2; }
    const int kbps = atoi(argv[1]), stations = atoi(argv[2]);
    const bool strong = atoi(argv[3]) != 0;
    const double secs = argc > 4 ? atof(argv[4]) : 60;
    double link = argc > 5 ? atof(argv[5]) : 0;
    ProfileId id{};
    bool found = false;
    for (const auto& r : kaalmRows(stations, strong)) if (r.kbps == kbps && r.ok) { id = r.id; found = true; break; }
    if (!found) { fprintf(stderr, "no such row\n"); return 2; }
    const BroadcastProfile& p = profileById(id);
    if (link <= 0) link = p.sampleRate;
    KaalmTxConfig c;
    c.profile = id;
    for (int i = 0; i < p.slots && i < 8; i++) { c.slot[i].source = std::make_shared<NoiseSource>(100 + (uint32_t)i); c.slot[i].name = "Bench"; c.slot[i].callsign = "BENCH"; }
    c.seconds = secs;
    c.sampleRateHz = link;
    auto* sink = new NullSink;
    c.sinkFactory = [sink] { return std::unique_ptr<TxSink>(sink); };
    KaalmTxController ctl;
    std::string err;
    const double c0 = cpuNow();
    const auto t0 = Clock::now();
    if (!ctl.start(c, err)) { fprintf(stderr, "start: %s\n", err.c_str()); return 2; }
    while (ctl.running()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const double w = std::chrono::duration<double>(Clock::now() - t0).count(), cpu = cpuNow() - c0;
    printf("row %d kbit/s x %d %s (%.1f kHz, OFDM %d Hz, link %.0f Hz): %.1f s of signal in %.2f s wall = %.2fx real time, cpu %.2f s (%.2fx), underruns %llu\n",
           kbps, stations, strong ? "strong" : "weak", p.widthHz() / 1000, p.sampleRate, link, secs, w, secs / w, cpu, secs / cpu, (unsigned long long)ctl.underruns());
    return 0;
}
