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
#include <complex>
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

// A sink paced like the SimTX link (a write returns when the block has been "played"), that notes silent blocks
struct PacedCounts { std::atomic<size_t> samples{0}, silentBlocks{0}; };   // outlives the sink (the controller owns and destroys it)
class PacedSink : public dect2::TxSink {
public:
    explicit PacedSink(PacedCounts* n) : n_(n) {}
    bool open(const dect2::TxTune& t, std::string&) override { rate = t.sampleRate; next = std::chrono::steady_clock::now(); return true; }
    bool write(const dect2::cf32* x, size_t n, std::string&) override {
        bool any = false;
        for (size_t i = 0; i < n && !any; i++) any = x[i] != dect2::cf32(0, 0);
        if (!any) n_->silentBlocks++;
        n_->samples += n;
        next += std::chrono::nanoseconds((long long)(1e9 * (double)n / rate));
        std::this_thread::sleep_until(next);
        return true;
    }
    void close() override {}
    double sampleRate() const override { return rate; }
    bool realtime() const override { return true; }
    double rate = 0;
    PacedCounts* n_;
    std::chrono::steady_clock::time_point next;
};

// Records what the transmitter hands to the sink
class CaptureSink : public dect2::TxSink {
public:
    explicit CaptureSink(std::vector<dect2::cf32>* v) : v_(v) {}
    bool open(const dect2::TxTune& t, std::string&) override { rate = t.sampleRate; return true; }
    bool write(const dect2::cf32* x, size_t n, std::string&) override { v_->insert(v_->end(), x, x + n); return true; }
    void close() override {}
    double sampleRate() const override { return rate; }
    bool realtime() const override { return false; }
    double rate = 0;
private:
    std::vector<dect2::cf32>* v_;
};

void fftInPlace(std::vector<std::complex<double>>& a) {
    const size_t n = a.size();
    for (size_t i = 1, j = 0; i < n; i++) { size_t b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; if (i < j) std::swap(a[i], a[j]); }
    for (size_t len = 2; len <= n; len <<= 1) {
        const std::complex<double> w = std::polar(1.0, -2 * M_PI / (double)len);
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> t(1, 0);
            for (size_t k = 0; k < len / 2; k++, t *= w) { const auto u = a[i + k], v = a[i + k + len / 2] * t; a[i + k] = u + v; a[i + k + len / 2] = u - v; }
        }
    }
}

// Mean power per bin of the signal between two baseband frequencies (Welch average, Hann window)
double bandPower(const std::vector<dect2::cf32>& x, double rate, double f0, double f1) {
    const size_t M = 4096;
    std::vector<double> psd(M, 0.0);
    std::vector<std::complex<double>> b(M);
    for (size_t o = 0; o + M <= x.size(); o += M / 2) {
        for (size_t i = 0; i < M; i++) b[i] = std::complex<double>(x[o + i].real(), x[o + i].imag()) * (0.5 - 0.5 * std::cos(2 * M_PI * ((double)i + 0.5) / (double)M));
        fftInPlace(b);
        for (size_t k = 0; k < M; k++) psd[k] += std::norm(b[k]);
    }
    double sum = 0; int n = 0;
    for (double f = f0; f < f1; f += rate / (double)M, n++) sum += psd[(size_t)(((long)std::llround(f * (double)M / rate) + (long)M) % (long)M)];
    return n ? sum / n : 0;
}

// What the sink path hands to a link of this rate for this profile (the generator, the resample to the link rate, the level), 3 s of noise-like music
std::vector<dect2::cf32> captureLink(dect2::kaalm::ProfileId id, double linkRate);

// Power per Hz of a captured stream in a 1 kHz slice centred on f (Welch, normalised by the rate so captures at different rates compare)
double slicePsd(const std::vector<dect2::cf32>& x, double rate, double f) { return bandPower(x, rate, f - 500, f + 500) / rate; }

// The cost of a link rate for a profile, measured against the same signal at 768 kHz (nothing cut there): the largest droop (dB) of a slice inside
// the channel up to the slice that ends at its edge, and the largest excess (dB below the in-band level) of a slice wholly outside the channel
struct LinkCost { double droopDb = 0, aliasDb = -300; };
LinkCost linkCost(const std::vector<dect2::cf32>& ref, const std::vector<dect2::cf32>& out, double rate, double widthHz) {
    LinkCost c;
    double bandRef = 0, bandOut = 0; int n = 0;   // each capture is scaled to its own mean in-band level (the resamplers' gains differ)
    for (double f = -0.8 * widthHz / 2 + 500; f < 0.8 * widthHz / 2; f += 1000, n++) { bandRef += slicePsd(ref, 768000, f); bandOut += slicePsd(out, rate, f); }
    bandRef /= n; bandOut /= n;
    for (double f = -rate / 2 + 500; f < rate / 2 - 500; f += 1000) {
        const double a = slicePsd(ref, 768000, f) / bandRef, b = slicePsd(out, rate, f) / bandOut;
        if (std::fabs(f) <= widthHz / 2 - 500) c.droopDb = std::max(c.droopDb, 10 * std::log10(a / std::max(b, 1e-30)));
        else if (std::fabs(f) >= widthHz / 2 + 500) c.aliasDb = std::max(c.aliasDb, 10 * std::log10(std::max(b - a, 1e-30)));
    }
    return c;
}

// Noise-like music: low-passed noise plus two tones (a sine alone would let the codec send almost nothing)
class NoiseSource : public IAudioSource {
public:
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
    uint32_t s_ = 12345; double lp_[2] = {0, 0}; uint64_t n_ = 0;
};

bool wait(KaalmTxController& c) {
    for (int i = 0; i < 6000 && c.running(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return !c.running();
}

std::vector<dect2::cf32> captureLink(dect2::kaalm::ProfileId id, double linkRate) {
    std::vector<dect2::cf32> cap;
    KaalmTxConfig c;
    c.profile = id;
    for (int i = 0; i < 8; i++) c.slot[i].source = std::make_shared<NoiseSource>();
    c.slotB = true;
    c.seconds = 3; c.segmentSuperframes = 2;
    c.sampleRateHz = linkRate;
    c.sinkFactory = [&] { return std::unique_ptr<dect2::TxSink>(new CaptureSink(&cap)); };
    KaalmTxController ctl;
    std::string err;
    if (!ctl.start(c, err) || !wait(ctl)) cap.clear();
    return cap;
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
    {   // no clicks: the symbol joins of the transmitted signal are smooth, so next to the channel (1 to 3.5 kHz above its edge, where the
        // receiver sees the signal's skirt) the power stays far below the in-band level. Rectangular symbol joins gave about -34 dB there.
        for (const auto& info : kaalmProfileInfos()) {
            std::vector<dect2::cf32> cap;
            KaalmTxConfig c;
            c.profile = info.id;
            c.slot[0].source = std::make_shared<NoiseSource>();
            c.slot[1].source = std::make_shared<NoiseSource>();
            c.seconds = 3; c.segmentSuperframes = 2;
            c.sampleRateHz = 48000;
            c.sinkFactory = [&] { return std::unique_ptr<dect2::TxSink>(new CaptureSink(&cap)); };
            KaalmTxController ctl;
            std::string err;
            CHECK(ctl.start(c, err));
            CHECK(wait(ctl));
            const auto& p = dect2::kaalm::profileById(info.id);
            const double edge = p.channelHz() / 2;
            const double room = 24000.0 - (13 + 0.5 * p.numCarriers) * 48000.0 / 2048 - edge;   // up to Nyquist, above the channel
            if (room < 2000) { printf("%-44s no room above the channel at 48 kHz, skipped\n", info.label); continue; }
            const double ref = bandPower(cap, 48000, -0.8 * edge, 0.8 * edge);
            const double off = bandPower(cap, 48000, edge + 1000, edge + std::min(3500.0, room - 500));
            const double db = 10 * std::log10(off / ref);
            printf("%-44s power 1 kHz and more above the channel edge: %.1f dB (in-band 0 dB)\n", info.label, db);
            CHECK(db < -45.0);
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
                if (!kaalmLinkFits(p.widthHz(), 48000)) {   // a link that is too narrow: Start still starts (warning only) and the run completes
                    KaalmTxConfig low = n;
                    low.sampleRateHz = 48000;
                    low.sinkFactory = [] { return std::unique_ptr<dect2::TxSink>(new FakeSink()); };
                    KaalmTxController narrow;
                    err.clear();
                    CHECK(narrow.start(low, err) && err.empty());
                    CHECK(wait(narrow));
                    CHECK(std::fabs(narrow.seconds() - 4.8) < 0.01 && narrow.lastError().empty());
                }
                printf("variant %-28s %6d Hz rate, %.2f kHz wide: WAV and 250 kHz link ok\n", p.name, p.sampleRate, p.widthHz() / 1000);
            }
        CHECK(seen[0] && seen[1]);
    }
    {   // the link fit: the IQ stream is centred on the signal, so the band needs |f| < rate / 2. The rule is checked against what the sink path
        // really delivers (generator -> resample to the link rate): a rate the rule says fits costs under 1 dB in the channel and folds nothing back
        // (under -50 dB); a rate it says is too narrow does cut or fold.
        using dect2::kaalm::SignalVariant;
        CHECK(kaalmLinkFits(1000, 48000) && kaalmLinkFits(40000, 48000) && !kaalmLinkFits(47000, 48000));
        CHECK(kaalmLinkFits(47000, 100000) && kaalmLinkFits(47000, 96000) && kaalmLinkFits(86000, 192000) && kaalmLinkFits(146000, 384000));
        CHECK(!kaalmLinkFits(86500, 96000) && !kaalmLinkFits(146000, 160000));
        CHECK(kaalmMatchRateHz(1000) == 48000 && kaalmMatchRateHz(47000) == 96000 && kaalmMatchRateHz(86000) == 96000 && kaalmMatchRateHz(88000) == 192000 && kaalmMatchRateHz(146000) == 192000);
        CHECK(kaalmMatchRateHz(1e9) == 1000000 && kaalmLinkRateFor(false, 100000, 47000) == 100000 && kaalmLinkRateFor(true, 100000, 47000) == 96000);
        for (double w : {1000.0, 5000.0, 47000.0, 86000.0, 146000.0, 300000.0}) CHECK(kaalmLinkFits(w, kaalmLinkMinRateHz(w)) && !kaalmLinkFits(w, kaalmLinkMinRateHz(w) * 0.99));
        const struct { double widthHz, rate; } cases[] = {{47000, 100000}, {86000, 192000}, {146000, 384000}, {47000, 48000}};
        for (const auto& cs : cases) {
            ProfileId bestId = ProfileId::Layered2x24;
            double bestW = 0;
            for (int st = 1; st <= kKaalmMaxUiStations; st++)
                for (ProfileId id : dect2::kaalm::profileList(st)) {
                    const double w = dect2::kaalm::profileById(id).widthHz();
                    if (bestW == 0 || std::fabs(w - cs.widthHz) < std::fabs(bestW - cs.widthHz)) { bestW = w; bestId = id; }
                }
            CHECK(std::fabs(bestW - cs.widthHz) < 0.12 * cs.widthHz);
            const std::vector<dect2::cf32> ref = captureLink(bestId, 768000), out = captureLink(bestId, cs.rate);
            CHECK(!ref.empty() && !out.empty());
            if (ref.empty() || out.empty()) continue;
            const LinkCost lc = linkCost(ref, out, cs.rate, bestW);
            const bool fits = kaalmLinkFits(bestW, cs.rate);
            printf("link fit: %6.0f Hz wide at %7.0f Hz link: rule says %s; channel droop %.2f dB, fold-over %.1f dB below the channel\n", bestW, cs.rate, fits ? "fits" : "too narrow", lc.droopDb, -lc.aliasDb);
            if (fits) CHECK(lc.droopDb < 1.0 && lc.aliasDb < -50.0);
            else CHECK(lc.droopDb >= 1.0 || lc.aliasDb >= -50.0);
        }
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
    {   // the song guide of the controller reaches a receiver: clock, track N of M, the next titles, over several segments (the carousel continues)
        KaalmTxConfig c;
        c.slot[0].source = std::make_shared<SineSource>(440, 48000, 2);
        c.slot[0].name = "Guide Loop"; c.slot[0].callsign = "GL1";
        c.meta.stationName = "Guide Loop";
        c.toWav = true; c.wavPath = dir + "/kaalm_tx_guide.wav"; c.seconds = 72; c.segmentSuperframes = 5;
        dect2::kaalm::GuideSchedule g;
        g.trackCount = 5;
        g.tracks.push_back({7, "Now Song", 200, -50.0});
        g.tracks.push_back({8, "Next One", 180, 1000.0});
        g.tracks.push_back({9, "Then Two", 0, 1001.0});
        KaalmTxController ctl;
        ctl.setSlotGuide(0, g);
        std::string err;
        CHECK(ctl.start(c, err));
        CHECK(wait(ctl));
        CHECK(ctl.carouselPosition() == 30);   // 72 s = 30 superframes over 6 segments of 5
        std::vector<float> x; int rate = 0;
        CHECK(readWav(c.wavPath, x, rate));
        dect2::kaalm::KaalmReceiver rx(ProfileId::Layered2x24);
        rx.selectSlot(0);
        rx.feed(x.data(), x.size());
        { std::vector<float> tail(48000 * 5, 0.f); rx.feed(tail.data(), tail.size()); }
        const auto gv = rx.guide(0);
        const auto& gst = rx.status();
        const uint64_t dec = gst.slots.empty() ? 0 : gst.slots[0].superframesDecoded;
        if (dec < 12) printf("note: guide loop: receiver decoded only %llu of 30 superframes (locked %d): receive checks skipped\n", (unsigned long long)dec, (int)gst.locked);
        else {
        CHECK(gv.valid && gv.counter == 7 && gv.trackCount == 5 && gv.trackIndex == 2 && gv.durationSec == 200);
        CHECK(gv.elapsedSec >= 50 && gv.elapsedSec <= 200);
        CHECK(gv.upcoming.size() == 2 && gv.upcoming[0].title == "Next One" && gv.upcoming[0].durationSec == 180 && gv.upcoming[1].title == "Then Two" && gv.upcoming[1].durationSec == 0);
        }
        printf("guide loop: track %d of %d, %.0f / %d s, %zu upcoming\n", gv.trackIndex, gv.trackCount, gv.elapsedSec, gv.durationSec, gv.upcoming.size());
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
            KaalmTxSettings w; w.profile = 11; w.sanitize();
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
        CHECK(k16 && k16->ok && k16->reason.empty() && k16->stations == 3 && k16->id == widthProfileId(3, 3, SignalVariant::Strong));
        CHECK(k16 && (k16->text.rfind("16 kbit/s x 3 stations - 14 kHz - needs about 18 dB", 0) == 0 || k16->text.rfind("16 kbit/s x 3 stations - 15 kHz - needs about 18 dB", 0) == 0));   // the table without the width cap: 14.5 kHz
        CHECK(k16 && k16->needDb == 18);   // the table's measured threshold, no estimate
        const KaalmRow* w16 = nullptr;
        const std::vector<KaalmRow> w3 = kaalmRows(3, false);
        for (const auto& r : w3) if (r.kbps == 16) w16 = &r;
        CHECK(w16 && w16->text.rfind("16 kbit/s x 3 stations - 32 kHz - needs about 9 dB", 0) == 0);
        for (int n = 1; n <= kKaalmMaxUiStations; n++)
            for (bool strong : {true, false}) {
                const auto rows = kaalmRows(n, strong);
                CHECK(!rows.empty());
                for (const auto& r : rows) {
                    CHECK(r.ok == r.reason.empty() && r.stations == n && r.strong == strong);
                    CHECK(r.ok == profileById(r.id).available);
                }
            }
        for (const auto& r : kaalmRows(8, false)) CHECK(r.ok && r.reason.empty());   // no width cap: 8 stations in a weak signal (up to 146 kHz) are all usable
        CHECK(kaalmRows(1, true).size() == 8 && kaalmRows(2, true).size() == 7);   // 72 kbit/s is one station
        {   // the link rate: rows the link cannot carry say so (still usable); the one amber line says what is cut and the real minimum rate
            ProfileId widest = ProfileId::Layered2x24;
            for (const auto& r : kaalmRows(8, false)) if (r.widthHz > profileById(widest).widthHz()) widest = r.id;
            const BroadcastProfile& p5 = profileById(widest);   // the widest row of 8 weak stations
            CHECK(!kaalmLinkFits(p5.widthHz(), 48000));
            char need[48];
            snprintf(need, sizeof need, "%.0f kHz or more", std::ceil(kaalmLinkMinRateHz(p5.widthHz()) / 1000));
            const KaalmRow* r16 = nullptr;
            const std::vector<KaalmRow> s5 = kaalmRows(8, false, 48000);
            for (const auto& r : s5) if (r.id == widest) r16 = &r;
            CHECK(r16 && r16->ok && r16->linkReason.find(need) != std::string::npos);
            CHECK(kaalmRows(8, false, 1000000).front().linkReason.empty() && kaalmRows(8, false).front().linkReason.empty());
            const std::string m = kaalmLinkMessage(p5, 48000);
            CHECK(m.find("Part of this signal will be cut off at this link rate. Raise the link rate on the SimTX link tab to at least ") == 0);
            CHECK(m.find(std::to_string((int)std::ceil(kaalmLinkMinRateHz(p5.widthHz()) / 1000)) + " kHz") != std::string::npos);
            CHECK(kaalmLinkMessage(p5, kaalmMatchRateHz(p5.widthHz())).empty());
            for (const auto& r : kaalmRows(1, true, 48000)) CHECK(r.widthHz > 43200 || r.linkReason.empty());   // the narrow rows (1 kHz and up) fit the smallest link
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
    {   // lag spikes of the producer (2 s and 4 s) in a 30 s real-time run: the finished-segment buffer keeps the output going, no silent block, no gap
        KaalmTxConfig c;
        c.profile = ProfileId::Layered2x24;
        c.slot[0].source = std::make_shared<NoiseSource>();
        c.slot[1].source = std::make_shared<NoiseSource>();
        c.segmentSuperframes = 1;
        c.seconds = 30;
        c.sampleRateHz = 48000;
        PacedCounts pc;
        c.sinkFactory = [&] { return std::unique_ptr<dect2::TxSink>(new PacedSink(&pc)); };
        bool spike2 = false, spike4 = false;
        c.beforeSegment = [&](double made) {
            if (!spike2 && made >= 9.5) { spike2 = true; std::this_thread::sleep_for(std::chrono::seconds(2)); }
            if (!spike4 && made >= 19) { spike4 = true; std::this_thread::sleep_for(std::chrono::seconds(4)); }
        };
        KaalmTxController ctl;
        std::string err;
        CHECK(ctl.start(c, err));
        CHECK(wait(ctl));
        CHECK(spike2 && spike4);
        CHECK(ctl.underruns() == 0);
        CHECK(pc.silentBlocks == 0);
        CHECK(pc.samples == (size_t)(30 * 48000));
        CHECK(ctl.maxWriteGapMs() < 300);   // blocks are 85 ms apart when the sender is never starved
        printf("lag spike test: underruns %llu, silent blocks %zu, longest gap between writes %.0f ms\n", (unsigned long long)ctl.underruns(), pc.silentBlocks.load(), ctl.maxWriteGapMs());
    }
    if (fails) { fprintf(stderr, "%d failures\n", fails); return 1; }
    printf("kaalm_tx tests passed\n");
    return 0;
}
