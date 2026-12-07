// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "dect2/skywave/skywave_source.h"
#include "../source/native_common.h"
#include <algorithm>
#include <cmath>

namespace dect2::skywave {
namespace {

std::mutex gSetupMu;
Setup gSetup;

class SkywaveSource : public native::NativeSource {
public:
    ~SkywaveSource() override { stop(); }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        Client& c = Client::instance();
        c.tune(s.centerHz, kSourceRateHz);   // before start: the engine hears it first thing
        if (!c.running() && !c.start(storedSetup(), err)) return false;
        return configure(s, err, false);
    }
    bool configure(const TuneSettings& s, std::string&, bool) override {
        rate_ = kSourceRateHz;
        requested_ = s.sampleRate;
        gain_ = (float)std::pow(10.0, std::min(std::max(s.gainDb, 0.0), 40.0) / 20.0);
        Client::instance().tune(s.centerHz, kSourceRateHz);
        return true;
    }
    void closeDevice() override {}   // the engine stays: the Skywave tab shows its stations and chat
    bool restartForRate() const override { return false; }
    void streamLoop() override {
        Client& c = Client::instance();
        std::vector<cf32> iq;
        while (run_ && c.running()) {
            iq.clear();
            double centre = 0, rate = 0;
            if (!c.readIq(iq, centre, rate, 100) || std::fabs(rate - kSourceRateHz) > 1) continue;
            const float g = gain_.load();
            for (cf32& v : iq) v *= g;
            push(iq.data(), iq.size());
        }
    }

private:
    std::atomic<float> gain_{1.f};
};

}  // namespace

void setStoredSetup(const Setup& s) { std::lock_guard<std::mutex> lk(gSetupMu); gSetup = s; }
Setup storedSetup() { std::lock_guard<std::mutex> lk(gSetupMu); return gSetup; }

DeviceInfo sourceDevice() {
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.name = "Skywave (simulated radio)";
    d.board = "skywave";
    d.serial = "skywave";
    d.minRateHz = d.maxRateHz = kSourceRateHz;
    d.gainMinDb = 0;
    d.gainMaxDb = 40;
    return d;
}

std::unique_ptr<IqSource> makeSkywaveSource() { return std::make_unique<SkywaveSource>(); }

}  // namespace dect2::skywave
