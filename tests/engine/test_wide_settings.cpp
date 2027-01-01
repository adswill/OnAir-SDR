// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Whole span: a mode's listening settings (the DMR time slot, the M17 CAN, the P25 demodulator, the MPT1327 framing, the EDACS layout) reach every
// carrier's receiver: the ones there are, the ones that come later, and through the engine from the single receiver the screens set.
// The signal is a plain FM carrier: a carrier gets its receiver when it is found, before anything is decoded.
#include "dect2/engine/engine.h"
#include "dect2/engine/engine_testkit.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/engine/wide_modes.h"
#include "dect2/t2/t2rx.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static const double kRate = 2.4e6;

struct Carriers {
    std::vector<double> hz;
    uint64_t at = 0;
    std::mt19937 rng{5};
    std::vector<cf32> next(size_t n) {
        std::normal_distribution<float> g(0, 0.002f);
        std::vector<cf32> x(n);
        for (size_t i = 0; i < n; i++) {
            const double t = (double)(at + i) / kRate;
            for (double f : hz) x[i] += std::polar(0.05f, (float)(2 * M_PI * std::fmod(f * t, 1.0) + 1.25 * std::sin(2 * M_PI * 1200 * t)));
            x[i] += cf32(g(rng), g(rng));
        }
        at += n;
        return x;
    }
};

// every carrier of the bank has the setting, and there are `want` of them
static void expect(WideModes& w, int std, size_t want, const char* text, const char* when) {
    RxTelemetry t; uint64_t seq = 0;
    w.telemetry(std, t, seq);
    CHECK(t.wide.size() == want, "mode %d, %s: %zu carriers, want %zu", std, when, t.wide.size(), want);
    for (const auto& c : t.wide) {
        const std::string s = w.carrierSettings(std, c.id);
        CHECK(s == text, "mode %d, %s: the carrier at %+.0f Hz has '%s', want '%s'", std, when, c.hz, s.c_str(), text);
    }
}

static void bank(int std, const std::function<void(WideModes&)>& first, const char* a, const std::function<void(WideModes&)>& second, const char* b) {
    WideModes w;
    w.configure(std, kRate, 0);
    first(w);
    Carriers c; c.hz = {-100000};
    const auto play = [&] { for (int i = 0; i < 20; i++) { const auto x = c.next((size_t)(kRate * 0.1)); w.feed(std, x.data(), x.size()); } };
    play();
    expect(w, std, 1, a, "set before the carrier came");
    second(w);
    expect(w, std, 1, b, "changed while it is decoded");
    c.hz.push_back(200000);
    play();
    expect(w, std, 2, b, "a carrier that came later");
}

static void engine() {
    const std::string path = (std::filesystem::temp_directory_path() / ("onair_wide_settings_" + std::to_string(std::random_device{}()) + ".cf32")).string();
    {
        Carriers c; c.hz = {-100000};
        const auto x = c.next((size_t)(kRate * 3));
        FILE* f = fopen(path.c_str(), "wb");
        CHECK(f != nullptr, "no temporary file");
        if (!f) return;
        fwrite(x.data(), sizeof(cf32), x.size(), f); fclose(f);
    }
    {
        Engine e;
        DeviceInfo dev; dev.kind = DeviceInfo::File; dev.name = "wide settings test";
        TuneSettings t; t.sampleRate = kRate; t.centerHz = 446e6;
        if (const ModeTuning* m = modeTuning(11)) t.bandwidthMhz = m->bandwidthMhz;
        FileOptions fo; fo.path = path; fo.format = FileFormat::CF32; fo.sampleRate = kRate; fo.centreHz = 446e6; fo.loop = true;
        e.setStandard(11);   // DMR
        e.setWideVoice(true);
        e.dmr().setListenSlot(2);
        CHECK(e.start(dev, t, fo), "the engine did not start");
        RxTelemetry r; uint64_t seq = 0;
        const auto has = [&](const char* want) {
            return enginetest::waitFor(60, [&] {
                if (e.latestRx(r, seq)) seq = r.seq;
                for (const auto& c : r.wide) if (e.wideCarrierSettings(c.id) == want) return true;
                return false;
            });
        };
        CHECK(has("slot 2"), "the slot chosen on the DMR screen does not reach the carrier (%zu carriers)", r.wide.size());
        e.dmr().setListenSlot(1);
        CHECK(has("slot 1"), "a changed slot does not reach the carrier");
        e.stop();
    }
    std::error_code ec; std::filesystem::remove(path, ec);
}

int main() {
    bank(10, [](WideModes& w) { w.setDmrListenSlot(2); }, "slot 2", [](WideModes& w) { w.setDmrListenSlot(1); }, "slot 1");
    bank(32, [](WideModes& w) { w.setM17CanFilter(5); }, "CAN 5", [](WideModes& w) { w.setM17CanFilter(-1); }, "CAN -1");
    bank(51, [](WideModes& w) { w.setP25Demodulator(2); }, "demodulator 2", [](WideModes& w) { w.setP25Demodulator(1); }, "demodulator 1");
    bank(128, [](WideModes& w) { w.setMptSyncMode(1); }, "framing 1", [](WideModes& w) { w.setMptSyncMode(0); }, "framing 0");
    bank(131, [](WideModes& w) { w.setEdacsLayout(true, 0xA0); }, "extended 1, mask 160", [](WideModes& w) { w.setEdacsLayout(false, 0); }, "extended 0, mask 0");
    engine();
    return testSummary("wide_settings");
}
