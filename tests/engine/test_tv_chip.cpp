// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T decoded by the RTL-SDR's own chip (source_rtltv.cpp), with a pretend stick: it sends transport packets and no samples. The engine must
// use it for DVB-T only, show its report, hand the packets on, notice an unplugged stick, and change to and from the ordinary radio.
#include "dect2/engine/engine.h"
#include "dect2/source/source.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
using namespace dect2;
#include "../common/test_util.h"

namespace {
std::atomic<int> gRadioStarts{0}, gChipStarts{0}, gChipRetunes{0};
std::atomic<bool> gPresent{true}, gBusy{false}, gOtherTuner{false};
std::atomic<double> gChipHz{0};

class FakeRadio : public IqSource {   // the stick as an ordinary radio
public:
    bool start(const TuneSettings& s, IqRing&, std::string&) override { gRadioStarts++; rate_ = s.sampleRate; return true; }
    void stop() override {}
    bool retune(const TuneSettings& s, std::string&) override { rate_ = s.sampleRate; return true; }
    double sampleRate() const override { return rate_; }
    bool realtimeHardware() const override { return true; }
private:
    double rate_ = 0;
};

uint32_t crc32(const uint8_t* d, size_t n) {
    uint32_t c = 0xffffffffu;
    for (size_t i = 0; i < n; i++) { c ^= (uint32_t)d[i] << 24; for (int b = 0; b < 8; b++) c = c & 0x80000000u ? (c << 1) ^ 0x04c11db7u : c << 1; }
    return c;
}

class FakeChip : public IqSource {   // the stick as a TV receiver: a PAT with one programme, over and over
public:
    ~FakeChip() override { stop(); }
    bool start(const TuneSettings& s, IqRing&, std::string& err) override {
        gChipStarts++;
        if (gBusy) { err = "another program may be using the radio"; return false; }
        if (gOtherTuner) { unsupported_ = true; err = "another tuner"; return false; }
        gChipHz = s.centerHz;
        rate_ = s.sampleRate; run_ = true;
        th_ = std::thread([this] {
            uint8_t p[188];
            memset(p, 0xff, sizeof p);
            const uint8_t head[] = {0x47, 0x40, 0x00, 0x10, 0x00, 0x00, 0xb0, 0x0d, 0x00, 0x01, 0xc1, 0x00, 0x00, 0x04, 0xd2, 0xe1, 0x00};
            memcpy(p, head, sizeof head);
            const uint32_t c = crc32(p + 5, 12);
            for (int k = 0; k < 4; k++) p[17 + k] = (uint8_t)(c >> (24 - 8 * k));
            while (run_) {
                if (gPresent) { p[3] = (uint8_t)(0x10 | (n_ & 15)); sink_(p, 1, 0.002); n_++; }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        });
        return true;
    }
    void stop() override { run_ = false; if (th_.joinable()) th_.join(); }
    bool retune(const TuneSettings& s, std::string&) override { gChipRetunes++; gChipHz = s.centerHz; return true; }
    double sampleRate() const override { return rate_; }
    bool realtimeHardware() const override { return true; }
    bool sendsPackets() const override { return true; }
    void setPacketSink(std::function<void(const uint8_t*, size_t, double)> f) override { sink_ = std::move(f); }
    bool tvChip(TvChipStatus& s) const override {
        s = TvChipStatus();
        s.unsupported = unsupported_; s.present = gPresent; s.locked = gPresent; s.stage = 11;
        s.constellation = 2; s.codeRate = 1; s.guard = 3; s.fft = 1; s.bitRate = 19.9e6; s.packets = n_;
        return true;
    }
private:
    std::function<void(const uint8_t*, size_t, double)> sink_;
    std::thread th_;
    std::atomic<bool> run_{false};
    std::atomic<uint64_t> n_{0};
    bool unsupported_ = false;
    double rate_ = 0;
};

bool within(double secs, const std::function<bool()>& f) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(secs);
    while (std::chrono::steady_clock::now() < end) { if (f()) return true; std::this_thread::sleep_for(std::chrono::milliseconds(20)); }
    return f();
}
}

int main() {
    setTestSourceFactory([](const DeviceInfo&) { return std::unique_ptr<IqSource>(new FakeRadio); });
    setTestTvChipFactory([](const DeviceInfo&) { return std::unique_ptr<IqSource>(new FakeChip); });
    DeviceInfo stick; stick.kind = DeviceInfo::Native; stick.board = "rtlsdr"; stick.name = "Blog V4 (fake)";
    TuneSettings t; t.centerHz = 554e6; t.bandwidthMhz = 8; t.channelBwMhz = 8; t.sampleRate = 3.2e6;
    {
        Engine e;
        e.setStandard(2);
        CHECK(e.start(stick, t, {}), "start: %s", e.startError().c_str());
        CHECK(e.tvChipActive() && gChipStarts == 1 && gRadioStarts == 0 && gChipHz == 554e6, "DVB-T uses the chip: %d, chip starts %d, radio starts %d, %.0f Hz", e.tvChipActive(), gChipStarts.load(), gRadioStarts.load(), gChipHz.load());
        RxTelemetry rx; uint64_t seq = 0;
        const bool seen = within(5, [&] { if (e.latestRx(rx, seq)) seq = rx.seq; return rx.standard == 1 && rx.dvbt.tpsOk && rx.dvbt.packets > 10; });
        CHECK(seen && rx.state == 2 && rx.dvbt.mod == 2 && rx.dvbt.crHp == 1 && rx.giIdx == 3 && rx.fftN == 8192 && rx.dvbt.rsFailed == 0,
              "the chip's report: seen %d state %d mod %d rate %d guard %d fft %d", seen, rx.state, rx.dvbt.mod, rx.dvbt.crHp, rx.giIdx, rx.fftN);
        CHECK(within(5, [&] { return e.tsSnapshot().services.size() == 1; }), "the packets reach the programme list: %zu services", e.tsSnapshot().services.size());
        std::string err;
        CHECK(!e.startRecording("/nonexistent/never.cs8", FileFormat::CS8, err) && err.find("no samples") != std::string::npos, "recording is refused with the reason: %s", err.c_str());

        t.centerHz = 562e6;
        CHECK(e.retune(t) && gChipHz == 562e6 && gChipStarts == 1, "a new channel only retunes the chip: %.0f Hz, %d starts", gChipHz.load(), gChipStarts.load());
        std::this_thread::sleep_for(std::chrono::milliseconds(2500));
        CHECK(!e.radioLost(), "no samples is not a lost radio in this mode");
        gPresent = false;
        CHECK(within(5, [&] { return e.radioLost(); }), "an unplugged stick is noticed");
        gPresent = true;
        CHECK(within(5, [&] { return !e.radioLost(); }), "and its return too");

        e.setStandard(1);   // DVB-T2: the chip cannot do it
        e.retune(t);
        CHECK(e.running() && !e.tvChipActive() && gRadioStarts == 1, "another standard goes back to the ordinary radio: chip %d, radio starts %d", e.tvChipActive(), gRadioStarts.load());
        e.setStandard(2);
        e.retune(t);
        CHECK(e.running() && e.tvChipActive(), "and DVB-T to the chip again");
        t.radio["tvchip"] = "0";
        e.retune(t);
        CHECK(e.running() && !e.tvChipActive(), "the radio setting switches it off");
        t.radio.erase("tvchip");
        e.stop();
    }
    {   // the automatic search and a channel width the chip does not have use the ordinary radio
        Engine e;
        e.setStandard(0);
        CHECK(e.start(stick, t, {}) && !e.tvChipActive(), "automatic DVB-T / T2 needs samples");
        e.stop();
        e.setStandard(2);
        TuneSettings n = t; n.bandwidthMhz = n.channelBwMhz = 1.7;
        CHECK(e.start(stick, n, {}) && !e.tvChipActive(), "a 1.7 MHz channel");
        e.stop();
    }
    {   // a stick that was busy once is tried again; one with another tuner is not
        Engine e;
        e.setStandard(2);
        gBusy = true;
        CHECK(e.start(stick, t, {}) && !e.tvChipActive(), "a busy stick");
        e.stop();
        gBusy = false;
        CHECK(e.start(stick, t, {}) && e.tvChipActive(), "is tried again at the next start");
        e.stop();
        gOtherTuner = true;
        CHECK(e.start(stick, t, {}) && !e.tvChipActive(), "another tuner: the ordinary radio");
        e.stop();
        const int before = gChipStarts;
        CHECK(e.start(stick, t, {}) && gChipStarts == before, "and it is not asked again");
        e.stop();
    }
    return testSummary("DVB-T by the stick itself");
}
