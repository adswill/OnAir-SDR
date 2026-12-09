// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Warm stations across a retune (multi_rx): the table drops one station on request, a channelizer re-aimed with setOffset() keeps its phase
// (a carrier that moved by the same amount stays at 0 Hz), and MultiKaalDecoder::retuned() moves its centre so setCentreHz() does not clear.
#include "multi_rx.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <atomic>
#include <memory>
#include <vector>

using namespace kaalapp;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

// A decoder that is always locked and delivers a steady tone at 16 kHz (a different pitch for every instance): stands for a warm station.
namespace {
std::atomic<int> g_toneIdx{0};
class ToneDecoder : public dect2::KaalDecoder {
public:
    ToneDecoder() : hz_(300.0 + 200.0 * g_toneIdx++) {}
    const char* name() const override { return "tone"; }
    void configure(double r) override { rate_ = r; }
    void reset() override {}
    void feed(const dect2::cf32*, size_t n) override {
        acc_ += (double)n * 16000.0 / rate_;
        const size_t k = (size_t)acc_;
        acc_ -= (double)k;
        std::vector<int16_t> a(k);
        for (auto& v : a) { v = (int16_t)(8000.0 * std::sin(ph_)); ph_ += 2 * 3.14159265358979323846 * hz_ / 16000.0; }
        if (tap_ && k) tap_(a.data(), k);
    }
    bool status(dect2::KaalDecoderStatus& o) override { o = dect2::KaalDecoderStatus(); o.state = 2; o.snrDb = 20; return true; }
    std::vector<dect2::KaalSlotInfo> slots() const override { return {}; }
    int slotCount() const override { return 0; }
    void setPlaySlot(int) override {}
    void setVolume(float) override {}
    void setMuted(bool) override {}
    void setSilent(bool) override {}
    void setAudioTap(std::function<void(const int16_t*, size_t)> cb) override { tap_ = std::move(cb); }
private:
    double hz_, rate_ = 240e3, acc_ = 0, ph_ = 0;
    std::function<void(const int16_t*, size_t)> tap_;
};
}  // namespace

int main() {
    {   // table: drop reports the id through takeRemoved
        StationTable t;
        Detection d; d.offsetHz = 20e3; d.bwHz = 20e3; d.snrDb = 15;
        for (int i = 0; i < 3; i++) t.observe({d}, 144.8e6, 1.0 + i);
        CHECK(t.all().size() == 1, "one station");
        const int id = t.all().empty() ? -1 : t.all()[0].id;
        t.drop(id);
        CHECK(t.all().empty(), "dropped");
        const auto rem = t.takeRemoved();
        CHECK(rem.size() == 1 && rem[0] == id, "removed id reported");
    }
    {   // channelizer: a carrier at +50 kHz, then the offset is re-aimed while the carrier moves to +20 kHz without a phase jump: the output stays steady
        const double rate = 960e3, pi = 3.14159265358979323846;
        Channelizer c(rate, 4, 50e3);
        std::vector<dect2::cf32> x(48000), y;
        double ph = 0;
        for (size_t i = 0; i < x.size(); i++) {
            ph += 2 * pi * (i < 24000 ? 50e3 : 20e3) / rate;
            x[i] = dect2::cf32((float)std::cos(ph), (float)std::sin(ph));
        }
        c.process(x.data(), 24000, y);
        c.setOffset(20e3);
        c.process(x.data() + 24000, 24000, y);
        double maxDev = 0;
        for (size_t i = 400; i < y.size(); i++) maxDev = std::max(maxDev, (double)std::abs(std::arg(y[i] * std::conj(y[400]))));
        CHECK(c.offsetHz() == 20e3, "offset set");
        CHECK(maxDev < 0.5, "output stays a steady tone across setOffset (dev %.2f rad)", maxDev);
    }
    {   // decoder: retuned() moves the centre, then setCentreHz() with the new value changes nothing
        MultiKaalDecoder m;
        m.configure(960e3);
        m.setCentreHz(144.8e6);
        m.retuned(100e3);
        CHECK(std::fabs(m.centreHz() - 144.9e6) < 1.0, "centre moved by retuned (%.0f)", m.centreHz());
        m.setCentreHz(144.9e6);
        CHECK(std::fabs(m.centreHz() - 144.9e6) < 1.0, "same centre kept");
    }
    {   // mixer: the selected station is heard, a switch crossfades within 20 ms, the new station's ring is trimmed to its newest burst
        StationMixer mx;
        std::vector<int16_t> tone(1600, 10000);
        for (int id = 1; id <= 3; id++) for (int i = 0; i < 25; i++) mx.push(id, tone.data(), tone.size(), 16000);   // 2.5 s each, 100 ms bursts
        std::vector<float> o(2 * 480);
        mx.select(1);
        CHECK(mx.buffered(1) <= (size_t)(0.3 * 16000) + 1600, "voice ring trimmed to the newest burst (%zu)", mx.buffered(1));
        mx.pull(o.data(), 480);
        CHECK(std::fabs(o[2 * 479]) > 0.1f, "station 1 heard");
        mx.select(2);
        mx.pull(o.data(), 480);   // 10 ms: mid crossfade
        mx.pull(o.data(), 480);   // 20 ms later: 1 is gone, 2 is full
        CHECK(std::fabs(o[2 * 479] - 0.8f * 10000.f / 32768.f) < 0.02f, "station 2 full after the fade (%.3f)", (double)o[2 * 479]);
        std::vector<int16_t> burst(2 * 48000, 5000);
        mx.push(3, burst.data(), burst.size(), 48000);   // a music superframe: kept whole
        mx.select(3);
        CHECK(mx.buffered(3) >= burst.size(), "music burst kept whole (%zu)", mx.buffered(3));
        mx.remove(3);
        CHECK(!mx.has(3) && mx.selected() == -1, "removed station frees the selection");
    }
    {   // three warm stations in one wide stream: selecting one is heard at once, nothing is retuned or restarted
        MultiKaalDecoder m;
        m.setDecoderFactory([] { return std::make_unique<ToneDecoder>(); });
        MultiOptions o; o.sync = true; m.setOptions(o);
        const double rate = 960e3, pi = 3.14159265358979323846;
        m.configure(rate);
        m.setCentreHz(144.8e6);
        std::vector<double> centres = {-250e3, 0, 250e3};
        unsigned lcg = 12345;
        auto rnd = [&] { lcg = lcg * 1664525u + 1013904223u; return (double)(lcg >> 8) / 16777216.0 - 0.5; };
        std::vector<double> ph0(44 * 3);
        for (auto& p : ph0) p = rnd() * 2 * pi;
        std::vector<dect2::cf32> blk(4096);
        uint64_t t = 0;
        int warm = 0;
        for (int it = 0; it < 3000 && warm < 3; it++) {
            for (auto& x : blk) {
                double re = 0.001 * rnd(), im = 0.001 * rnd();
                for (int c = 0; c < 3; c++) for (int k = 0; k < 44; k++) {
                    const double f = centres[(size_t)c] + (k - 21.5) * 250.0, a = 2 * pi * f * (double)t / rate + ph0[(size_t)(c * 44 + k)];
                    re += 0.01 * std::cos(a); im += 0.01 * std::sin(a);
                }
                x = dect2::cf32((float)re, (float)im);
                t++;
            }
            m.feed(blk.data(), blk.size());
            warm = 0;
            for (const auto& s : m.stations()) if (s.warm) warm++;
        }
        const auto st = m.stations();
        CHECK(st.size() == 3 && warm == 3, "three warm stations (%zu shown, %d warm)", st.size(), warm);
        if (st.size() == 3) {
            int target = -1;
            for (const auto& s : st) if (!s.selected) target = s.id;
            const int channels = m.activeDecoders();
            const double centre = m.centreHz();
            auto mx = m.mixer();
            std::vector<float> out(2 * 480);
            m.selectStation(target);
            double ms = -1;
            for (int i = 0; i < 100 && ms < 0; i++) { mx->pull(out.data(), 480); ms = mx->lastSwitchMs(); }
            printf("warm switch: %.3f ms from selectStation to the first output sample of the new station (3 stations)\n", ms);
            CHECK(ms >= 0 && ms < 20.0, "switch heard at once (%.3f ms)", ms);
            CHECK(m.selectedId() == target, "selected id follows");
            CHECK(m.activeDecoders() == channels && std::fabs(m.centreHz() - centre) < 1.0, "no decoder restart or retune");
            double hz = 0;
            for (const auto& s : st) if (s.id == target) hz = s.freqHz;
            CHECK(m.stationAt(hz + 2e3) == target && m.stationAt(hz + 50e3) == -1, "stationAt finds the passband");
        }
    }
    if (g_fail) { printf("%d failed\n", g_fail); return 1; }
    printf("ok\n");
    return 0;
}
