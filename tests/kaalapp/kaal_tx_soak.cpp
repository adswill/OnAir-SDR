// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Developer tool: the real transmit controller sending to a loopback stand-in for SimTX (127.0.0.1, the real network sink, real pacing), with song changes,
// a picture update and optional CPU load, for as long as asked. Printed: the longest hole a radio at the other end would have had to send (starvation),
// the longest gap between two arrivals, and the dips of the signal's envelope (a dropout at a segment join or a song change).
//   kaal_tx_soak KBPS STATIONS STRONG [SECONDS=180] [LINK_RATE_HZ=0 (profile rate)] [paced=1] [LOAD_THREADS=0] [SEGMENT_SUPERFRAMES=12] [STALL_MS=0] [LEAD_SEC=0]
// STALL_MS: once, 20 s into the run, the sender's write is held for that long (a late wake-up of the sender thread, as App Nap or a loaded machine gives).
#include "kaalm_tx.h"
#include "loopback_simtx.h"
#include "playlist_source.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>

using namespace kaalapp;
using namespace dect2;
using namespace dect2::kaalm;

namespace {
void writeWav(const std::string& path, int seconds, double hz) {
    std::ofstream f(path, std::ios::binary);
    const int rate = 48000, n = rate * seconds;
    auto u32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
    auto u16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    f.write("RIFF", 4); u32(36 + (uint32_t)n * 4); f.write("WAVEfmt ", 8); u32(16); u16(1); u16(2); u32(rate); u32(rate * 4); u16(4); u16(16);
    f.write("data", 4); u32((uint32_t)n * 4);
    uint32_t s = 12345;
    for (int i = 0; i < n; i++)
        for (int c = 0; c < 2; c++) {
            s = s * 1664525u + 1013904223u;
            const double v = 0.4 * std::sin(2 * M_PI * hz * (c ? 1.5 : 1.0) * i / rate) + 0.15 * ((double)(s >> 8) / 8388608.0 - 1.0);
            u16((uint16_t)(int16_t)std::lrint(v * 32767));
        }
}

// forwards to the real network sink; once, a long hold in write(): a late wake-up of the sending thread
class StallSink : public TxSink {
public:
    StallSink(std::unique_ptr<TxSink> in, int ms, double atSec) : in_(std::move(in)), ms_(ms), at_(atSec) {}
    bool open(const TxTune& t, std::string& e) override { rate_ = t.sampleRate; return in_->open(t, e); }
    bool write(const cf32* x, size_t n, std::string& e) override {
        sent_ += n;
        if (ms_ > 0 && !done_ && (double)sent_ / rate_ >= at_) { done_ = true; std::this_thread::sleep_for(std::chrono::milliseconds(ms_)); }
        return in_->write(x, n, e);
    }
    void close() override { in_->close(); }
    double sampleRate() const override { return in_->sampleRate(); }
    bool realtime() const override { return in_->realtime(); }
private:
    std::unique_ptr<TxSink> in_;
    int ms_; double at_; double rate_ = 1; size_t sent_ = 0; bool done_ = false;
};
}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) { fprintf(stderr, "usage: kaal_tx_soak KBPS STATIONS STRONG [SECONDS] [LINK_RATE_HZ] [paced] [LOAD_THREADS] [SEGMENT_SUPERFRAMES] [STALL_MS] [LEAD_SEC]\n"); return 2; }
    const int kbps = atoi(argv[1]), stations = atoi(argv[2]);
    const bool strong = atoi(argv[3]) != 0;
    const double secs = argc > 4 ? atof(argv[4]) : 180;
    double link = argc > 5 ? atof(argv[5]) : 0;
    const bool paced = argc > 6 ? atoi(argv[6]) != 0 : true;
    const int load = argc > 7 ? atoi(argv[7]) : 0;
    const int segSf = argc > 8 ? atoi(argv[8]) : 12;
    const int stallMs = argc > 9 ? atoi(argv[9]) : 0;
    const double leadSec = argc > 10 ? atof(argv[10]) : 0;
    ProfileId id{};
    bool found = false;
    for (const auto& r : kaalmRows(stations, strong)) if (r.kbps == kbps && r.ok) { id = r.id; found = true; break; }
    if (!found) { fprintf(stderr, "no such row\n"); return 2; }
    const BroadcastProfile& p = profileById(id);
    if (link <= 0) link = p.sampleRate;
    const OfdmConfig oc = ofdmConfigFor(p);
    const std::string dir = "/tmp/kaaltxrt3-soak-" + std::to_string(getpid());
    system(("mkdir -p " + dir).c_str());
    const double hz[3] = {330, 523, 784};
    std::vector<std::string> tracks;
    for (int i = 0; i < 3; i++) { tracks.push_back(dir + "/t" + std::to_string(i) + ".wav"); writeWav(tracks.back(), 40, hz[i]); }

    kaaltest::LoopbackSimTx sim;
    kaaltest::SimTxOptions so;
    so.paced = paced; so.rate = link; so.symbolSamples = (int)std::lround((oc.fftSize + oc.cpLen) * link / oc.fs);
    const int port = sim.start(so);
    if (!port) { fprintf(stderr, "no loopback server\n"); return 2; }

    KaalmTxConfig c;
    c.profile = id;
    std::vector<std::shared_ptr<PlaylistSource>> pl;
    for (int i = 0; i < p.slots && i < 8; i++) {
        SlotConfig sc;
        sc.serviceName = "Soak" + std::to_string(i); sc.callsign = "SOAK";
        sc.tracks = tracks;
        sc.repeat = RepeatMode::List;
        auto src = std::make_shared<PlaylistSource>(sc);
        pl.push_back(src);
        c.slot[i].source = src; c.slot[i].name = sc.serviceName; c.slot[i].callsign = sc.callsign;
    }
    c.seconds = secs;
    c.sampleRateHz = link;
    c.segmentSuperframes = segSf;
    c.net.udp = false; c.net.toListener = true; c.net.host = "127.0.0.1"; c.net.port = port; c.net.leadSec = leadSec;
    if (stallMs > 0) { const TxNetConfig nc = c.net; c.sinkFactory = [nc, stallMs] { return std::unique_ptr<TxSink>(new StallSink(makeNetTxSink(nc), stallMs, 20.0)); }; }

    std::atomic<bool> spin{true};
    std::vector<std::thread> burners;
    for (int i = 0; i < load; i++) burners.emplace_back([&] { volatile double x = 1; while (spin) for (int k = 0; k < 100000; k++) x = x * 1.0000001 + 1e-9; });

    KaalmTxController ctl;
    std::string err;
    const auto t0 = std::chrono::steady_clock::now();
    if (!ctl.start(c, err)) { fprintf(stderr, "start: %s\n", err.c_str()); spin = false; for (auto& b : burners) b.join(); return 2; }
    bool nexted = false, prevd = false, pic = false;
    while (ctl.running()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        if (!nexted && t > secs * 0.33) { nexted = true; for (auto& s : pl) s->skip(); }
        if (!pic && t > secs * 0.5) { pic = true; ctl.setPictures({std::vector<uint8_t>(30000, 0x5a), std::vector<uint8_t>(20000, 0xa5)}); }
        if (!prevd && t > secs * 0.66) { prevd = true; for (auto& s : pl) s->previous(); }
    }
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    spin = false;
    for (auto& b : burners) b.join();
    sim.stop();
    const auto r = sim.result();
    printf("row %d x %d %s, OFDM %d Hz, link %.0f Hz, segment %d superframes, %s sink, load %d, stall %d ms: %.1f s run (%.1f s wall)\n", kbps, stations, strong ? "strong" : "weak", p.sampleRate, link, segSf,
           paced ? "radio-like" : "fast", load, stallMs, secs, wall);
    printf("  sender: underruns %llu, longest gap between writes %.1f ms, %.1f s sent\n", (unsigned long long)ctl.underruns(), ctl.maxWriteGapMs(), ctl.seconds());
    printf("  far end: %.1f s received, longest starvation (hole in the signal) %.1f ms in %d events (total %.1f ms), longest arrival gap %.1f ms\n", r.seconds, r.starveMaxMs, r.starveEvents, r.starveTotalMs, r.arrivalGapMaxMs);
    printf("  envelope: %d dips below half the running level, longest %.1f ms, lowest window %.2f of the level\n", r.dipEvents, r.dipMaxMs, r.dipMinRatio);
    printf("  zeros: longest run of exact-zero samples %.2f ms (at %.1f s of the stream)\n", r.zeroRunMaxMs, r.zeroRunAtSec);
    system(("rm -rf " + dir).c_str());
    return 0;
}
