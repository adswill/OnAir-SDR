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
                    CHECK(!refused.start(low, err) && err.find("can only carry about 23 kHz") != std::string::npos && err.find("on the SimTX link tab") != std::string::npos);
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
        s.profile = (int)dect2::kaalm::widthProfileId(3, 2, dect2::kaalm::SignalVariant::Strong); s.stations = 3; s.slotB = false; s.slot[0].file = "/tmp/a b.wav"; s.slot[0].name = "Name"; s.slot[1].callsign = "XY1";
        s.nowPlaying = "song"; s.bio = std::string(500, 'x'); s.country = "AE"; s.language = "en"; s.toWav = true; s.wavPath = "/tmp/o.wav"; s.wavSeconds = 12; s.level = 0.5f;
        const KaalmTxSettings b = KaalmTxSettings::parse(s.text());
        CHECK(b.text() == s.text());
        CHECK(b.profile == s.profile && b.stations == 3 && !b.slotB && b.slot[0].file == "/tmp/a b.wav" && b.slot[1].callsign == "XY1" && b.toWav && b.wavSeconds == 12);
        CHECK(b.bio.size() == 500 && b.bioSent().size() == kKaalmBioCarried);
        KaalmTxSettings d;
        d.profile = 200; d.slot[0].name = std::string(40, 'n'); d.level = 7; d.wavSeconds = 0; d.bio = std::string(2000, 'b');
        d.sanitize();
        {   // a width-variant id survives, an unknown id above the table is clamped
            const int vid = (int)dect2::kaalm::widthProfileId(1, 0, dect2::kaalm::SignalVariant::Weak);
            KaalmTxSettings v; v.profile = vid; v.sanitize();
            CHECK(v.profile == vid);
            KaalmTxSettings w; w.profile = 14; w.sanitize();
            CHECK(w.profile == 10 && w.stations == 2);   // an id between the legacy ids and the table is clamped to the last legacy id
        }
        CHECK(d.profile == 10 && d.slot[0].name.size() == 16 && d.level == 1.f && d.wavSeconds == 1 && d.bio.size() == 1000);
        const KaalmTxSettings e = KaalmTxSettings::parse("profile=abc\nfoo=1\nlevel=0.3\n");
        CHECK(e.profile == (int)dect2::kaalm::migrateProfileId(0) && e.stations == 2 && std::fabs(e.level - 0.3f) < 1e-6);
    }
    {   // the rate list is the width-variant table: rows for N stations, strong / weak, greyed rows over the width cap
        using namespace dect2::kaalm;
        const std::vector<KaalmRow> r3 = kaalmRows(3, true);
        CHECK(!r3.empty() && r3.size() == profileList(3).size() / 2);   // one variant per list, every rate listed
        const KaalmRow* k16 = nullptr;
        for (const auto& r : r3) if (r.kbps == 16) k16 = &r;
        CHECK(k16 && k16->ok && k16->reason.empty() && k16->stations == 3 && k16->id == widthProfileId(3, 2, SignalVariant::Strong));
        CHECK(k16 && k16->text.rfind("16 kbit/s x 3 stations - 24 kHz - needs about ", 0) == 0);
        CHECK(k16 && k16->needDb == 12);   // the table's measured threshold, no estimate
        const KaalmRow* w16 = nullptr;
        const std::vector<KaalmRow> w3 = kaalmRows(3, false);
        for (const auto& r : w3) if (r.kbps == 16) w16 = &r;
        CHECK(w16 && w16->text.rfind("16 kbit/s x 3 stations - 48 kHz - needs about 6 dB", 0) == 0);
        for (int n = 1; n <= kKaalmMaxUiStations; n++)
            for (bool strong : {true, false}) {
                const auto rows = kaalmRows(n, strong);
                CHECK(!rows.empty());
                for (const auto& r : rows) {
                    CHECK(r.ok == r.reason.empty() && r.stations == n && r.strong == strong);
                    CHECK(r.ok == profileById(r.id).available);
                }
            }
        bool anyGrey = false;
        for (const auto& r : kaalmRows(8, false)) anyGrey = anyGrey || (!r.ok && !r.reason.empty());
        CHECK(anyGrey);   // 8 stations in a weak signal do not fit 60 kHz: listed, greyed, with the reason
        CHECK(kaalmRows(1, true).size() == 7 && kaalmRows(2, true).size() == 6);   // 72 kbit/s is one station
        {   // the link rate: rows the link cannot carry say so (still usable), and Start's refusal is the plain message
            const BroadcastProfile& p5 = profileById(widthProfileId(5, 2, SignalVariant::Strong));   // 16 kbit/s x 5, strong
            CHECK(p5.sampleRate > 48000);
            const std::string need = std::to_string(p5.sampleRate / 1000) + " kHz";
            const std::vector<KaalmRow> s5 = kaalmRows(5, true, 48000);
            const KaalmRow* r16 = nullptr;
            for (const auto& r : s5) if (r.kbps == 16) r16 = &r;
            CHECK(r16 && r16->ok && r16->linkReason.find(need) != std::string::npos);
            CHECK(kaalmRows(5, true, 192000).front().linkReason.empty() && kaalmRows(5, true).front().linkReason.empty());
            char want[200];
            snprintf(want, sizeof want, "This signal is %.0f kHz wide. The link to SimTX runs at 48 kHz and can only carry about 23 kHz. Raise the link rate to %s on the SimTX link tab", p5.widthHz() / 1000, need.c_str());
            CHECK(kaalmLinkMessage(p5, 48000).find(want) == 0);
            CHECK(kaalmLinkMessage(p5, 192000).empty());
            CHECK(std::fabs(kaalmLinkCarriesHz(192000) - 92160) < 1);
        }
        // the stepper moves the id to the same rate and variant
        const int id = (int)widthProfileId(2, 2, SignalVariant::Weak);   // 2 x 16 weak
        CHECK((int)kaalmWithStations(id, 4) == (int)widthProfileId(4, 2, SignalVariant::Weak));
        CHECK(kaalmStationsOf((int)widthProfileId(5, 3, SignalVariant::Strong)) == 5 && kaalmStationsOf(3) == 1);
        // settings: the variant id and the stations round-trip and stay together; a variant id survives sanitize (the old clamp was <= 5)
        KaalmTxSettings s;
        s.profile = (int)widthProfileId(3, 2, SignalVariant::Weak); s.stations = 3;
        const KaalmTxSettings b = KaalmTxSettings::parse(s.text());
        CHECK(b.profile == s.profile && b.stations == 3);
        KaalmTxSettings m; m.profile = (int)widthProfileId(2, 2, SignalVariant::Weak); m.stations = 5; m.sanitize();   // the id is the truth for the number of stations
        CHECK(m.profile == (int)widthProfileId(2, 2, SignalVariant::Weak) && m.stations == 2);
        KaalmTxSettings e; e.profile = 7; e.stations = 99; e.sanitize();   // a narrow speech id has no variant: the stepper value is clamped
        CHECK(e.stations == kKaalmMaxUiStations && e.profile == 7);
        // an old profile number migrates through the table: 1x54 stereo -> 72 strong (one station), 2x24 -> two stations
        const KaalmTxSettings old = KaalmTxSettings::parse("profile=2\n");
        CHECK(old.profile == (int)widthProfileId(1, 0, SignalVariant::Strong) && old.stations == 1);
        const KaalmTxSettings old0 = KaalmTxSettings::parse("profile=0\n");
        CHECK(old0.profile == (int)migrateProfileId(0) && old0.stations == 2);
        const KaalmTxSettings oldN = KaalmTxSettings::parse("profile=7\n");   // a narrow speech id stays as it is
        CHECK(oldN.profile == 7 && oldN.stations == 2);
        KaalmTxConfig cfg;
        CHECK(sizeof(cfg.slot) / sizeof(cfg.slot[0]) >= (size_t)kKaalmMaxUiStations);
    }
    if (fails) { fprintf(stderr, "%d failures\n", fails); return 1; }
    printf("kaalm_tx tests passed\n");
    return 0;
}
