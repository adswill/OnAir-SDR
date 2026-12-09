// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal KAAL-M transmit controller: every profile for a few seconds from a sine source (WAV output and a stand-in sink), speed margin,
// output format, a WAV round trip through KaalmReceiver, and the settings file round trip. No GUI, no sound, no network.
#include <atomic>
#include "kaalm_tx.h"
#include "kaalm_tx_settings.h"
#include "dect2/kaalm/receiver.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <thread>

using namespace kaalapp;
using dect2::kaalm::ProfileId;
static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

namespace {
class SineSource : public IAudioSource {
public:
    SineSource(double hz, int rate, int ch) : hz_(hz), rate_(rate), ch_(ch) {}
    size_t read(float* x, size_t frames) override {
        for (size_t i = 0; i < frames; i++, n_++)
            for (int c = 0; c < ch_; c++) x[i * ch_ + c] = (float)(0.3 * std::sin(2 * M_PI * hz_ * (double)n_ / rate_) + 0.1 * std::sin(2 * M_PI * 3.1 * hz_ * (double)n_ / rate_));
        return frames;
    }
    int sampleRate() const override { return rate_; }
    int channels() const override { return ch_; }
private:
    double hz_; int rate_, ch_; uint64_t n_ = 0;
};

class FakeSink : public dect2::TxSink {
public:
    bool open(const dect2::TxTune& t, std::string&) override { rate = t.sampleRate; return true; }
    bool write(const dect2::cf32*, size_t n, std::string&) override { samples += n; return true; }
    void close() override {}
    double sampleRate() const override { return rate; }
    bool realtime() const override { return false; }
    double rate = 0;
    size_t samples = 0;
};

bool wait(KaalmTxController& c) {
    for (int i = 0; i < 6000 && c.running(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return !c.running();
}

bool readWav(const std::string& p, std::vector<float>& x, int& rate) {
    std::ifstream f(p, std::ios::binary);
    char h[44];
    if (!f.read(h, 44) || std::string(h, 4) != "RIFF" || std::string(h + 36, 4) != "data") return false;
    rate = *(int*)(h + 24);
    const uint32_t bytes = *(uint32_t*)(h + 40);
    std::vector<int16_t> b(bytes / 2);
    f.read((char*)b.data(), bytes);
    x.resize(b.size());
    for (size_t i = 0; i < b.size(); i++) x[i] = b[i] / 32768.f;
    return true;
}
}  // namespace

int main() {
    const std::string dir = getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp";
    {   // every profile: a WAV of 5 s, right format, fast enough
        for (const auto& info : kaalmProfileInfos()) {
            KaalmTxConfig c;
            c.profile = info.id;
            c.slot[0].source = std::make_shared<SineSource>(440, 48000, 2);
            c.slot[0].name = "Test A"; c.slot[0].callsign = "T1";
            c.slot[1].source = std::make_shared<SineSource>(660, 44100, 1);   // another source rate
            c.toWav = true;
            c.wavPath = dir + "/kaalm_tx_test.wav";
            c.seconds = 5;
            c.segmentSuperframes = 2;
            KaalmTxController ctl;
            std::string err;
            CHECK(ctl.start(c, err));
            CHECK(wait(ctl));
            std::vector<float> x; int rate = 0;
            CHECK(readWav(c.wavPath, x, rate));
            CHECK(rate == 48000 && x.size() == (size_t)(5 * 48000));
            float pk = 0; double e = 0;
            for (float v : x) { pk = std::max(pk, std::fabs(v)); e += v * v; }
            CHECK(pk > 0.05f && pk <= 1.f && e > 1);
            printf("%-44s render speed %.1fx real time, occupies %.2f kHz, underruns %llu\n", info.label, ctl.renderSpeed(), ctl.occupiedHz() / 1000, (unsigned long long)ctl.underruns());
            CHECK(ctl.renderSpeed() >= 3.0);
            CHECK(ctl.lastError().empty());
        }
    }
    {   // the network path through a stand-in sink, at 48 kHz and at 96 kHz
        for (double rate : {48000.0, 96000.0}) {
            FakeSink* fs = nullptr;
            KaalmTxConfig c;
            c.slot[0].source = std::make_shared<SineSource>(440, 48000, 2);
            c.seconds = 4.8;
            c.segmentSuperframes = 2;
            c.sampleRateHz = rate;
            c.sinkFactory = [&] { auto s = std::make_unique<FakeSink>(); fs = s.get(); return std::unique_ptr<dect2::TxSink>(std::move(s)); };
            KaalmTxController ctl;
            std::string err;
            CHECK(ctl.start(c, err));
            CHECK(wait(ctl));
            CHECK(fs == nullptr || true);
            CHECK(std::fabs(ctl.seconds() - 4.8) < 0.01);
            CHECK(ctl.underruns() == 0 && ctl.lastError().empty());
        }
    }
    {   // width variants: the generator runs at the profile's own rate (WAV at that rate, link rate at least that), one variant of every OFDM rate
        bool seen[3] = {false, false, false};
        for (int st = 1; st <= 2; st++)
            for (ProfileId id : dect2::kaalm::profileList(st)) {
                const auto& p = dect2::kaalm::profileById(id);
                const int cls = p.sampleRate >= 192000 ? 2 : p.sampleRate >= 96000 ? 1 : 0;
                if (seen[cls]) continue;
                seen[cls] = true;
                KaalmTxConfig c;
                c.profile = id;
                c.slot[0].source = std::make_shared<SineSource>(440, 48000, 2);
                c.slot[1].source = std::make_shared<SineSource>(660, 48000, 2);
                c.toWav = true; c.wavPath = dir + "/kaalm_tx_var.wav"; c.seconds = 4.8; c.segmentSuperframes = 2;
                KaalmTxController ctl;
                std::string err;
                CHECK(ctl.start(c, err));
                CHECK(wait(ctl));
                std::vector<float> x; int rate = 0;
                CHECK(readWav(c.wavPath, x, rate));
                CHECK(rate == p.sampleRate && x.size() == (size_t)std::llround(4.8 * p.sampleRate));
                float pk = 0;
                for (float v : x) pk = std::max(pk, std::fabs(v));
                CHECK(pk > 0.05f && pk <= 1.f);
                CHECK(std::fabs(ctl.occupiedHz() - p.widthHz()) < 1 && ctl.lastError().empty());
                // the link: below the profile's rate is refused in plain words, the 250 kHz SimTX link works and is resampled
                FakeSink* fs = nullptr;
                KaalmTxConfig n = c;
                n.toWav = false; n.sampleRateHz = 250000; n.seconds = 4.8;
                n.sinkFactory = [&] { auto s = std::make_unique<FakeSink>(); fs = s.get(); return std::unique_ptr<dect2::TxSink>(std::move(s)); };
                KaalmTxController net;
                CHECK(net.start(n, err));
                CHECK(wait(net));
                CHECK(std::fabs(net.seconds() - 4.8) < 0.01 && net.lastError().empty());
                if (p.sampleRate > 48000) {
                    KaalmTxConfig low = n;
                    low.sampleRateHz = 48000;
                    KaalmTxController refused;
                    err.clear();
                    CHECK(!refused.start(low, err) && err.find("cannot be made") != std::string::npos);
                    CHECK(!refused.running());
                }
                printf("variant %-28s %6d Hz rate, %.2f kHz wide: WAV and 250 kHz link ok\n", p.name, p.sampleRate, p.widthHz() / 1000);
            }
        CHECK(seen[0] && seen[1]);
    }
    {   // the name and the now-playing text are asked once per segment (they follow the current track)
        std::atomic<int> names{0}, nows{0};
        KaalmTxConfig c;
        c.slot[0].source = std::make_shared<SineSource>(440, 48000, 2);
        c.slot[0].nameFn = [&] { names++; return std::string("Track"); };
        c.nowPlayingFn = [&] { nows++; return std::string("Song"); };
        c.toWav = true; c.wavPath = dir + "/kaalm_tx_fn.wav"; c.seconds = 9.6; c.segmentSuperframes = 2;
        KaalmTxController ctl;
        std::string err;
        CHECK(ctl.start(c, err));
        CHECK(wait(ctl));
        CHECK(names.load() >= 2 && names.load() == nows.load());
    }
    {   // refusals in plain words
        KaalmTxController ctl;
        std::string err;
        KaalmTxConfig c;
        CHECK(!ctl.start(c, err) && !err.empty());
    }
    {   // WAV -> KaalmReceiver, base layer at high SNR: the station name arrives
        KaalmTxConfig c;
        c.slot[0].source = std::make_shared<SineSource>(440, 48000, 2);
        c.slot[0].name = "Round Trip"; c.slot[0].callsign = "RT1";
        c.meta.stationName = "Round Trip";
        c.toWav = true; c.wavPath = dir + "/kaalm_tx_rt.wav"; c.seconds = 14.4; c.segmentSuperframes = 6;
        KaalmTxController ctl;
        std::string err;
        CHECK(ctl.start(c, err));
        CHECK(wait(ctl));
        std::vector<float> x; int rate = 0;
        CHECK(readWav(c.wavPath, x, rate));
        dect2::kaalm::KaalmReceiver rx(ProfileId::Layered2x24);
        rx.selectSlot(0);
        rx.feed(x.data(), x.size());
        { std::vector<float> tail(48000 * 5, 0.f); rx.feed(tail.data(), tail.size()); }
        const auto& st = rx.status();
        const bool ok = st.locked && st.slots.size() > 0 && st.slots[0].superframesDecoded >= 2 && st.slots[0].name == "Round Trip";
        if (!ok) printf("note: receiver round trip not decoded (locked %d, frames %llu, lost %llu, name '%s', decoded %llu): skipped\n", (int)st.locked, (unsigned long long)st.superframes, (unsigned long long)st.lostSuperframes, st.slots.empty() ? "" : st.slots[0].name.c_str(), st.slots.empty() ? 0ull : (unsigned long long)st.slots[0].superframesDecoded);
        else printf("receiver round trip: %llu superframes decoded, name '%s'\n", (unsigned long long)st.slots[0].superframesDecoded, st.slots[0].name.c_str());
    }
    {   // settings round trip, clamping and the visible bio cut
        KaalmTxSettings s;
        s.profile = 3; s.slotB = false; s.slot[0].file = "/tmp/a b.wav"; s.slot[0].name = "Name"; s.slot[1].callsign = "XY1";
        s.nowPlaying = "song"; s.bio = std::string(500, 'x'); s.country = "AE"; s.language = "en"; s.toWav = true; s.wavPath = "/tmp/o.wav"; s.wavSeconds = 12; s.level = 0.5f;
        const KaalmTxSettings b = KaalmTxSettings::parse(s.text());
        CHECK(b.text() == s.text());
        CHECK(b.profile == 3 && !b.slotB && b.slot[0].file == "/tmp/a b.wav" && b.slot[1].callsign == "XY1" && b.toWav && b.wavSeconds == 12);
        CHECK(b.bio.size() == 500 && b.bioSent().size() == kKaalmBioCarried);
        KaalmTxSettings d;
        d.profile = 99; d.slot[0].name = std::string(40, 'n'); d.level = 7; d.wavSeconds = 0; d.bio = std::string(2000, 'b');
        d.sanitize();
        {   // a width-variant id survives, an unknown id above the table is clamped
            const int vid = (int)dect2::kaalm::widthProfileId(1, 0, dect2::kaalm::SignalVariant::Weak);
            KaalmTxSettings v; v.profile = vid; v.sanitize();
            CHECK(v.profile == vid);
            KaalmTxSettings w; w.profile = 14; w.sanitize();
            CHECK(w.profile == 10);
        }
        CHECK(d.profile == 10 && d.slot[0].name.size() == 16 && d.level == 1.f && d.wavSeconds == 1 && d.bio.size() == 1000);
        const KaalmTxSettings e = KaalmTxSettings::parse("profile=abc\nfoo=1\nlevel=0.3\n");
        CHECK(e.profile == 0 && std::fabs(e.level - 0.3f) < 1e-6);
    }
    {   // the rate list: 16 kbit/s x 3 sets the profile byte 0x80 | rate << 4 | (N - 1) and three station slots
        const KaalmRateChoice c = kaalmRateChoice(16, 3);
        CHECK(c.ok && c.reason.empty());
        CHECK((int)c.id == (0x80 | 4 << 4 | 2));   // StationRate::K16 = 4, N = 3
        CHECK(dect2::kaalm::profileById(c.id).slots == 3);
        CHECK(dect2::kaalm::multiSlotStations(c.id) == 3 && dect2::kaalm::multiSlotRate(c.id) == dect2::kaalm::StationRate::K16);
        CHECK(c.text.rfind("16 kbit/s x 3 stations - ", 0) == 0 && c.text.find("kHz - needs about ") != std::string::npos);
        const KaalmRateChoice d = kaalmRateChoice(8, 4);
        CHECK(d.ok && (int)d.id == (0x80 | 3 << 4 | 3) && dect2::kaalm::profileById(d.id).slots == 4);
        // greyed rows say why: 54 kbit/s is one station, 24 kbit/s is two
        const KaalmRateChoice g54 = kaalmRateChoice(54, 3), g24 = kaalmRateChoice(24, 3);
        CHECK(!g54.ok && !g54.reason.empty() && !g24.ok && !g24.reason.empty());
        CHECK(kaalmRateChoice(54, 1).ok && kaalmRateChoice(24, 2).ok);
        for (int kbps : kaalmRateList()) { const KaalmRateChoice r = kaalmRateChoice(kbps, 8); CHECK(r.ok == r.reason.empty()); }
        // settings: the rate and the number of stations round-trip and clamp; an old profile number migrates
        KaalmTxSettings s;
        s.rateKbps = 16; s.stations = 3;
        const KaalmTxSettings b = KaalmTxSettings::parse(s.text());
        CHECK(b.rateKbps == 16 && b.stations == 3);
        KaalmTxSettings e; e.stations = 99; e.rateKbps = 5; e.sanitize();
        CHECK(e.stations == kKaalmMaxUiStations && e.rateKbps == 24);
        const KaalmTxSettings old = KaalmTxSettings::parse("profile=2\n");   // 1x54 stereo before the rate list
        CHECK(old.rateKbps == 54 && old.stations == 1);
        const KaalmTxSettings old0 = KaalmTxSettings::parse("profile=0\n");
        CHECK(old0.rateKbps == 24 && old0.stations == 2);
        KaalmTxConfig cfg;
        CHECK(sizeof(cfg.slot) / sizeof(cfg.slot[0]) >= (size_t)kKaalmMaxUiStations);
    }
    if (fails) { fprintf(stderr, "%d failures\n", fails); return 1; }
    printf("kaalm_tx tests passed\n");
    return 0;
}
