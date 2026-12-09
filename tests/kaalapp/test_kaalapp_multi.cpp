// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The multi-station receiver of the onair-kaal app (multi_rx): the station table (hysteresis, merging, cap), the channelizer (frequency accuracy), the
// spectrum detector (one to three KAAL signals in a 1 Msps stream with noise, none in noise alone), the whole MultiKaalDecoder behind KaalRtlInput
// against a fake rtl_tcp server (all stations lock and decode, selecting switches the listen source, a vanished station is dropped), and the cap of 8
// stations with nine signals on the air.
#include "fake_rtl_server.h"
#include "dect2/dsp/fftutil.h"
#include "dect2/kaal/kaal_rtl_input.h"
#include "dect2/kaal/kaal_txgen.h"
#include "multi_rx.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;
using namespace kaalapp;
#include "../common/test_util.h"

namespace {

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); }
void sleepMs(int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------- station table (pure)

Detection det(double offsetHz, float snr = 20.f, double bw = 10e3) {
    Detection d;
    d.offsetHz = offsetHz; d.bwHz = bw; d.rawBwHz = bw; d.snrDb = snr;
    return d;
}

void testStationTable() {
    const double C = 100e6;
    {   // sightings: the probe starts at the 2nd, the card shows at the 3rd
        StationTable t;
        auto f = t.observe({det(10e3)}, C, 0.5);
        CHECK(f.empty() && t.all().size() == 1, "table: first sighting makes one station, no probe yet");
        CHECK(!t.visible(t.all()[0]), "table: hidden after 1 sighting");
        f = t.observe({det(10.5e3)}, C, 1.0);
        CHECK(f.size() == 1 && t.started(t.all()[0]), "table: probe starts at the 2nd sighting");
        CHECK(!t.visible(t.all()[0]), "table: hidden after 2 sightings");
        f = t.observe({det(9.8e3)}, C, 1.5);
        CHECK(f.empty() && t.visible(t.all()[0]), "table: shown at the 3rd sighting, no second probe");
        CHECK(t.all().size() == 1, "table: three sightings are one station");
        CHECK(std::fabs(t.all()[0].freqHz - (C + 10e3)) < 1000, "table: frequency %.0f", t.all()[0].freqHz);
    }
    {   // merge radius: 5 kHz is the same station, 8 kHz is another one; two detections in one pass are two stations
        StationTable t;
        t.observe({det(0)}, C, 0.5);
        t.observe({det(5e3)}, C, 1.0);
        CHECK(t.all().size() == 1, "table: 5 kHz apart merges");
        t.observe({det(12e3)}, C, 1.5);
        CHECK(t.all().size() == 2, "table: 12 kHz from the merged station is a new one (%zu)", t.all().size());
        StationTable u;
        u.observe({det(-200e3), det(150e3)}, C, 0.5);
        CHECK(u.all().size() == 2, "table: two detections in one pass");
        u.observe({det(-200e3), det(150e3), det(150.2e3)}, C, 1.0);
        CHECK(u.all().size() == 2 && u.all()[0].hits == 2 && u.all()[1].hits == 2, "table: a double detection in one pass counts one hit");
    }
    {   // lock hysteresis: a loss shorter than 2 s is not shown
        StationTable t;
        t.observe({det(0)}, C, 0.5);
        const int id = t.observe({det(0)}, C, 1.0)[0];
        t.setState(id, 2, 12.f, 10.0);
        CHECK(t.find(id)->locked && t.find(id)->confirmed && t.find(id)->lockedSince == 10.0, "hysteresis: locked");
        t.setState(id, 1, -100.f, 11.0);
        CHECK(t.find(id)->locked, "hysteresis: still locked 1 s after the loss");
        t.setState(id, 2, 12.f, 11.5);
        t.setState(id, 1, -100.f, 13.0);
        CHECK(t.find(id)->locked, "hysteresis: the lock came back at 11.5, so 1.5 s of loss does not unlock");
        t.setState(id, 1, -100.f, 13.6);
        CHECK(!t.find(id)->locked && t.find(id)->confirmed, "hysteresis: unlocked after 2 s of loss, still confirmed");
        t.setState(id, 2, 12.f, 14.0);
        CHECK(t.find(id)->lockedSince == 14.0, "hysteresis: lockedSince restarts after a real loss");
    }
    {   // expiry: unlocked 4 s, confirmed 20 s, locked never; a probe that never locks is blocked for a while
        StationTable t;
        t.observe({det(0)}, C, 0.0);
        t.expire(3.9);
        CHECK(t.all().size() == 1, "expire: kept at 3.9 s");
        t.expire(4.1);
        CHECK(t.all().empty() && t.takeRemoved().size() == 1, "expire: an unconfirmed station goes after 4 s");

        StationTable u;
        u.observe({det(0)}, C, 0.0);
        const int id = u.observe({det(0)}, C, 0.5)[0];
        u.setState(id, 2, 10.f, 1.0);
        u.expire(60.0);
        CHECK(u.all().size() == 1, "expire: a locked station is never dropped by time");
        u.setState(id, 2, 10.f, 60.0);
        u.setState(id, 1, -100.f, 61.0);   // the lock goes after the 2 s
        u.setState(id, 1, -100.f, 63.5);
        u.expire(70.0);
        CHECK(u.all().size() == 1, "expire: a confirmed station is held 20 s after it was last seen");
        u.expire(85.0);
        CHECK(u.all().empty(), "expire: gone after 20 s unheard (last seen at 60)");

        StationTable p;
        p.observe({det(30e3)}, C, 0.0);
        p.observe({det(30e3)}, C, 1.0);
        for (double now = 1.5; now < 11.2; now += 0.5) p.observe({det(30e3)}, C, now);
        p.expire(11.2);
        CHECK(p.all().empty(), "expire: a probe that never locked is dropped after 10 s");
        p.observe({det(30e3)}, C, 12.0);
        CHECK(p.all().empty(), "expire: and that frequency is blocked for a while");
        p.observe({det(30e3)}, C, 32.0);
        CHECK(p.all().size() == 1, "expire: the block ends after 20 s");
    }
    {   // refine merges two entries of one signal; the older / locked one stays
        StationTable t;
        t.observe({det(0), det(10e3)}, C, 0.0);
        t.observe({det(0), det(10e3)}, C, 0.5);
        const int a = t.all()[0].id, b = t.all()[1].id;
        t.refine(b, C + 4000);
        CHECK(t.all().size() == 2, "refine: 4 kHz apart is two stations (|df| %.0f)", std::fabs(t.find(a)->freqHz - t.find(b)->freqHz));
        t.refine(b, C + 1000);
        const auto rm = t.takeRemoved();
        CHECK(t.all().size() == 1 && t.all()[0].id == a && rm.size() == 1 && rm[0] == b, "refine: two entries closer than half the radius merge into the older");
        CHECK(t.all()[0].hits == 4, "refine: the hits are added (%d)", t.all()[0].hits);

        StationTable u;
        u.observe({det(0), det(10e3)}, C, 0.0);
        u.observe({det(0), det(10e3)}, C, 0.5);
        const int a2 = u.all()[0].id, b2 = u.all()[1].id;
        u.setState(b2, 2, 10.f, 1.0);
        u.refine(b2, C + 1000);
        CHECK(u.all().size() == 1 && u.all()[0].id == b2 && u.find(a2) == nullptr, "refine: the locked entry stays");
    }
    {   // cap: a stronger newcomer replaces the weakest unconfirmed one, a weaker one is ignored, a locked one is never replaced
        TableParams p; p.maxStations = 3;
        StationTable t(p);
        t.observe({det(-100e3, 10.f), det(0, 20.f), det(100e3, 30.f)}, C, 0.0);
        CHECK(t.all().size() == 3, "cap: three stations");
        t.observe({det(200e3, 8.f)}, C, 0.5);
        CHECK(t.all().size() == 3 && t.takeRemoved().empty(), "cap: a weaker newcomer is ignored");
        t.observe({det(200e3, 25.f)}, C, 1.0);
        const auto rm = t.takeRemoved();
        CHECK(t.all().size() == 3 && rm.size() == 1, "cap: a stronger newcomer replaces one");
        bool weakGone = true;
        for (auto& s : t.all()) if (std::fabs(s.freqHz - (C - 100e3)) < 1000) weakGone = false;
        CHECK(weakGone, "cap: the one replaced is the weakest");
        // evictWeakest: a locked one outlives an unlocked stronger one
        StationTable e;
        e.observe({det(0, 5.f), det(100e3, 30.f)}, C, 0.0);
        e.setState(e.all()[0].id, 2, 5.f, 1.0);
        CHECK(e.evictWeakest(), "evict: removes one");
        CHECK(e.all().size() == 1 && e.all()[0].locked, "evict: the locked weak station outlives the unlocked strong one");
    }
}

// ---------------------------------------------------------------- channelizer

void testChannelizer() {
    const double rate = 1e6, off = 37123.0;
    Channelizer ch(rate, 4, off);
    CHECK(std::fabs(ch.outRate() - 250e3) < 1e-6, "channelizer: out rate %.0f", ch.outRate());
    // a tone at exactly the offset, and one 5 kHz above it, in odd-sized blocks
    const double tones[] = {off, off + 5000, off - 12000};
    for (double fTone : tones) {
        Channelizer c(rate, 4, off);
        std::vector<cf32> out, in;
        double ph = 0;
        size_t total = 0;
        const size_t sizes[] = {777, 4096, 1000, 12345, 3};
        for (int rep = 0; rep < 40; rep++) {
            const size_t n = sizes[rep % 5];
            in.resize(n);
            for (size_t i = 0; i < n; i++) { in[i] = cf32((float)std::cos(ph), (float)std::sin(ph)); ph = std::fmod(ph + 2 * kPi * fTone / rate, 2 * kPi); }
            c.process(in.data(), n, out);
            total += n;
        }
        CHECK(std::fabs((double)out.size() - (double)total / 4) <= 128, "channelizer: %zu outputs for %zu inputs", out.size(), total);
        // frequency from the phase slope after the filter has settled
        double sr = 0, si = 0;
        float mag = 0;
        for (size_t i = 200; i + 1 < out.size(); i++) { const cf32 z = std::conj(out[i]) * out[i + 1]; sr += z.real(); si += z.imag(); mag += std::abs(out[i]); }
        const double f = std::atan2(si, sr) * c.outRate() / (2 * kPi);
        const double want = fTone - off;
        CHECK(std::fabs(f - want) < 1.0, "channelizer: tone at %+.0f Hz from the offset ends at %.3f Hz (want %.0f)", want, f, want);
        CHECK(mag / (float)(out.size() - 201) > 0.97f, "channelizer: passband gain %.3f", (double)(mag / (float)(out.size() - 201)));
    }
    {   // a tone 100 kHz off is stopped
        Channelizer c(rate, 4, off);
        std::vector<cf32> out, in(200000);
        for (size_t i = 0; i < in.size(); i++) { const double p = 2 * kPi * (off + 100e3) * (double)i / rate; in[i] = cf32((float)std::cos(p), (float)std::sin(p)); }
        c.process(in.data(), in.size(), out);
        float peak = 0;
        for (size_t i = 200; i < out.size(); i++) peak = std::max(peak, std::abs(out[i]));
        CHECK(peak < 0.02f, "channelizer: stop band, 100 kHz away leaks %.4f", (double)peak);
    }
}

// ---------------------------------------------------------------- synthetic wideband streams

struct Sig {
    std::string call, text;
    double offsetHz = 0;
    double snrDb = 24;           // per-bin SNR of a 10 kHz signal over the noise of the whole stream
    double startSec = 0, stopSec = 1e9;   // on the air from .. to (stream time)
};

std::vector<cf32> genKaal(const std::string& call, const std::string& text, double rate, double sec, int variant) {
    TxRequest r;
    r.modeId = "kaal";
    r.callsign = call;
    r.grid = "KO24pq";
    r.lat = 54.687; r.lon = 25.279;
    r.text = text;
    r.opt["kaal.frame"] = 4;
    r.opt["kaal.powerDbm"] = 30;
    (void)variant;
    r.pullAudio = [&](float* st, int n) { for (int i = 0; i < 2 * n; i++) st[i] = 0; return n; };
    std::string err;
    auto gen = makeKaalTxGenerator(r, rate, err);
    std::vector<cf32> all;
    if (!gen) { printf("generator: %s\n", err.c_str()); return all; }
    all.resize((size_t)(rate * sec));
    for (size_t i = 0; i < all.size(); i += 50000) gen->generate(all.data() + i, std::min<size_t>(50000, all.size() - i));
    double p = 0;
    for (auto& v : all) p += std::norm(v);
    const float k = p > 0 ? (float)(1.0 / std::sqrt(p / (double)all.size())) : 1.f;
    for (auto& v : all) v *= k;   // unit power
    return all;
}

// The sum of the signals (each placed at its offset, scaled for its SNR) and complex white noise of power 1 (std of one component = 1/sqrt 2).
std::vector<cf32> mixWide(const std::vector<Sig>& sigs, const std::vector<const std::vector<cf32>*>& src, double rate, double sec, uint32_t seed) {
    const size_t n = (size_t)(rate * sec);
    std::vector<cf32> out(n);
    std::mt19937 rng(seed);
    std::normal_distribution<float> nd(0.f, std::sqrt(0.5f));
    for (auto& v : out) v = cf32(nd(rng), nd(rng));
    for (size_t s = 0; s < sigs.size(); s++) {
        const std::vector<cf32>& x = *src[s];
        // unit-power signal of bandwidth 10 kHz in noise of power 1 over `rate`: bin SNR = a^2 * rate / 10k
        const double a = std::sqrt(std::pow(10.0, sigs[s].snrDb / 10.0) * 10e3 / rate);
        const size_t i0 = (size_t)(sigs[s].startSec * rate), i1 = std::min(n, (size_t)(std::min(sigs[s].stopSec, sec) * rate));
        for (size_t i = i0; i < i1; i++) {
            const double ph = 2 * kPi * sigs[s].offsetHz * (double)(i % (size_t)rate) / rate;   // whole seconds: the phase repeats
            out[i] += x[i % x.size()] * cf32((float)(a * std::cos(ph)), (float)(a * std::sin(ph)));
        }
    }
    return out;
}

void to8bit(const std::vector<cf32>& x, std::vector<unsigned char>& o) {
    double p = 0;
    for (auto& v : x) p += std::norm(v);
    const float k = 24.f * std::sqrt(2.f) / (float)std::sqrt(p / (double)x.size());   // component rms of 24 of 127
    o.resize(x.size() * 2);
    for (size_t i = 0; i < x.size(); i++) {
        o[2 * i] = (unsigned char)std::max(0l, std::min(255l, std::lround(127.5f + k * x[i].real())));
        o[2 * i + 1] = (unsigned char)std::max(0l, std::min(255l, std::lround(127.5f + k * x[i].imag())));
    }
}

// The power spectrum as the receiver computes it: 4096-point Hann, averaged, dB per bin, DC in the middle.
std::vector<float> psdOf(const cf32* x, size_t n) {
    const int N = 4096;
    Fft fft{N};
    std::vector<float> win((size_t)N);
    for (int i = 0; i < N; i++) win[(size_t)i] = 0.5f - 0.5f * std::cos(2.0f * 3.14159265f * (float)i / (float)N);
    std::vector<double> acc((size_t)N, 0.0);
    std::vector<cf32> b((size_t)N);
    int blocks = 0;
    for (size_t p = 0; p + N <= n; p += N) {
        for (int k = 0; k < N; k++) b[(size_t)k] = x[p + (size_t)k] * win[(size_t)k];
        fft.forward(b.data());
        for (int k = 0; k < N; k++) acc[(size_t)((k + N / 2) & (N - 1))] += std::norm(b[(size_t)k]);
        blocks++;
    }
    std::vector<float> db((size_t)N);
    for (int k = 0; k < N; k++) db[(size_t)k] = (float)(10.0 * std::log10(acc[(size_t)k] / std::max(1, blocks) / ((double)N * N) + 1e-14));
    return db;
}

// ---------------------------------------------------------------- detector

void testDetector() {
    const double rate = 1e6;
    const char* calls[] = {"LY2ABC", "LY3XYZ", "LY4DEF"};
    std::vector<std::vector<cf32>> base;
    for (int i = 0; i < 3; i++) base.push_back(genKaal(calls[i], std::string("beacon ") + calls[i], rate, 1.0, i));
    if (base[0].empty()) { CHECK(false, "detector: no KAAL generator"); return; }
    struct Case { const char* name; std::vector<Sig> sigs; };
    auto S = [&](int i, double off, double snr) { Sig s; s.call = calls[i]; s.offsetHz = off; s.snrDb = snr; return s; };
    const std::vector<Case> cases = {
        {"1 signal, 25 dB", {S(0, 123456, 25)}},
        {"1 signal, 12 dB", {S(0, -311000, 12)}},
        {"2 signals, 25 and 15 dB", {S(0, -250000, 25), S(1, 187500, 15)}},
        {"3 signals, 30 / 20 / 12 dB", {S(0, -420000, 30), S(1, 17000, 20), S(2, 333000, 12)}},
        {"3 signals, 60 kHz apart", {S(0, -60000, 22), S(1, 0, 22), S(2, 60000, 22)}},
    };
    printf("  detector (%.0f Msps)\n", rate / 1e6);
    for (const Case& c : cases) {
        std::vector<const std::vector<cf32>*> src;
        for (auto& s : c.sigs) for (int i = 0; i < 3; i++) if (s.call == calls[i]) src.push_back(&base[(size_t)i]);
        const auto wide = mixWide(c.sigs, src, rate, 1.0, 7);
        const auto det = detectSignals(psdOf(wide.data(), wide.size()), rate, 5.f);
        std::vector<int> hit(det.size(), 0);
        int found = 0;
        double worst = 0;
        for (auto& s : c.sigs) {
            int best = -1;
            for (size_t k = 0; k < det.size(); k++) if (std::fabs(det[k].offsetHz - s.offsetHz) < 3000 && (best < 0 || std::fabs(det[k].offsetHz - s.offsetHz) < std::fabs(det[(size_t)best].offsetHz - s.offsetHz))) best = (int)k;
            if (best >= 0) { found++; hit[(size_t)best]++; worst = std::max(worst, std::fabs(det[(size_t)best].offsetHz - s.offsetHz)); }
        }
        bool dup = false;
        for (int h : hit) if (h > 1) dup = true;
        printf("    %-28s found %d/%zu, detections %zu, worst offset error %.0f Hz\n", c.name, found, c.sigs.size(), det.size(), worst);
        CHECK(found == (int)c.sigs.size(), "detector '%s': found %d of %zu", c.name, found, c.sigs.size());
        CHECK(det.size() == c.sigs.size() && !dup, "detector '%s': %zu detections for %zu signals (duplicates or false ones)", c.name, det.size(), c.sigs.size());
    }
    // noise only: through the whole decoder for 20 s of stream time
    {
        MultiKaalDecoder m;
        MultiOptions o; o.sync = true;
        m.setOptions(o);
        m.setCentreHz(144.8e6);
        m.configure(rate);
        m.setCentreHz(144.8e6);
        std::mt19937 rng(99);
        std::normal_distribution<float> nd(0.f, std::sqrt(0.5f));
        std::vector<cf32> blk(25000);
        int maxActive = 0;
        size_t maxVisible = 0;
        const auto t0 = Clock::now();
        for (int i = 0; i < 800; i++) {   // 800 x 25 ms = 20 s
            for (auto& v : blk) v = cf32(nd(rng), nd(rng));
            m.feed(blk.data(), blk.size());
            maxActive = std::max(maxActive, m.activeDecoders());
            maxVisible = std::max(maxVisible, m.stations().size());
        }
        printf("    noise only, 20 s of stream in %.1f s: stations shown %zu, decoders started %d\n", since(t0), maxVisible, maxActive);
        CHECK(maxVisible == 0 && maxActive == 0, "noise: false stations shown %zu, decoders started %d", maxVisible, maxActive);
    }
}

// ---------------------------------------------------------------- the whole receiver

struct Row {
    std::string call;
    double offsetHz = 0;
    bool found = false, locked = false, decoded = false, textOk = false;
    double lockSec = -1;
};

void printTable(const char* title, const std::vector<Row>& rows, double cpu, double wall) {
    printf("  %s\n", title);
    printf("    %-8s %12s %6s %7s %8s %6s %12s\n", "station", "offset", "found", "locked", "decoded", "text", "time to lock");
    for (auto& r : rows) {
        char t[24];
        if (r.lockSec >= 0) snprintf(t, sizeof t, "%.1f s", r.lockSec); else snprintf(t, sizeof t, "-");
        printf("    %-8s %+9.1f kHz %6s %7s %8s %6s %12s\n", r.call.c_str(), r.offsetHz / 1e3, r.found ? "yes" : "NO", r.locked ? "yes" : "NO", r.decoded ? "yes" : "NO",
               r.textOk ? "yes" : "no", t);
    }
    printf("    decoder load up to %.0f %% of one core, run time %.1f s\n", cpu * 100, wall);
}

const StationView* findCall(const std::vector<StationView>& v, const std::string& call) {
    for (auto& s : v) if (s.callsign == call) return &s;
    return nullptr;
}

void testEndToEnd() {
    const double rate = 1e6, centre = 144.8e6;
    std::vector<Sig> sigs(3);
    const char* calls[] = {"LY2ABC", "LY3XYZ", "LY4DEF"};
    const double offs[] = {-230000, 41000, 312000};
    const double snr[] = {26, 22, 24};
    for (int i = 0; i < 3; i++) { sigs[(size_t)i].call = calls[i]; sigs[(size_t)i].text = std::string("hello from ") + calls[i]; sigs[(size_t)i].offsetHz = offs[(size_t)i]; sigs[(size_t)i].snrDb = snr[i]; }
    const double L = 14;
    std::vector<std::vector<cf32>> base;
    for (auto& s : sigs) base.push_back(genKaal(s.call, s.text, rate, L, 0));
    if (base[0].empty()) { CHECK(false, "e2e: no KAAL generator"); return; }
    std::vector<const std::vector<cf32>*> all3 = {&base[0], &base[1], &base[2]};
    kaaltest::FakeRtlServer srv;
    to8bit(mixWide(sigs, all3, rate, L, 11), srv.iq);
    {   // the second stream: the third station has stopped transmitting
        std::vector<Sig> two(sigs.begin(), sigs.begin() + 2);
        to8bit(mixWide(two, {&base[0], &base[1]}, rate, L, 12), srv.alt);
    }
    srv.chunk = 40000; srv.pauseMs = 10;   // 20000 samples every 10 ms: two times real time at 1 Msps
    CHECK(srv.start() && srv.port, "e2e: fake server");
    if (!srv.port) return;

    KaalRtlInput in;
    auto mdec = std::make_unique<MultiKaalDecoder>();
    MultiKaalDecoder* md = mdec.get();
    MultiOptions mo; mo.sync = true;
    md->setOptions(mo);
    std::atomic<uint64_t> tapped{0};
    md->setAudioTap([&](const int16_t*, size_t n) { tapped += n; });
    md->setSilent(true);
    in.setDecoder(std::move(mdec));
    KaalRtlConfig c;
    c.host = "127.0.0.1"; c.port = srv.port; c.freqHz = centre; c.sampleRate = rate; c.gainDb = 29.7;
    std::string err;
    CHECK(in.connect(c, err), "e2e: connect: %s", err.c_str());
    md->setCentreHz(centre);
    const auto t0 = Clock::now();

    std::vector<Row> rows(3);
    for (int i = 0; i < 3; i++) { rows[(size_t)i].call = calls[i]; rows[(size_t)i].offsetHz = offs[i]; }
    double cpuMax = 0;
    auto poll = [&] {
        const auto v = md->stations();
        for (int i = 0; i < 3; i++) {
            Row& r = rows[(size_t)i];
            const StationView* s = nullptr;
            for (auto& x : v) if (std::fabs(x.freqHz - (centre + offs[i])) < 4000) s = &x;
            if (s) r.found = true;
            if (s && s->state == 2 && !r.locked) { r.locked = true; r.lockSec = since(t0); }
            if (s && s->callsign == calls[i]) r.decoded = true;
            if (s && s->text.find(std::string("hello from ") + calls[i]) != std::string::npos) r.textOk = true;
        }
        cpuMax = std::max(cpuMax, md->cpuLoad());
    };
    while (since(t0) < 40) {
        poll();
        if (rows[0].textOk && rows[1].textOk && rows[2].textOk) break;
        sleepMs(100);
    }
    const double wall = since(t0);
    printTable("end to end through the fake rtl_tcp server, 3 stations", rows, cpuMax, wall);
    for (auto& r : rows) {
        CHECK(r.found && r.locked, "e2e: %s found %d locked %d", r.call.c_str(), (int)r.found, (int)r.locked);
        CHECK(r.decoded, "e2e: %s callsign decoded", r.call.c_str());
        CHECK(r.textOk, "e2e: %s beacon text decoded", r.call.c_str());
    }
    {
        const auto v = md->stations();
        CHECK(v.size() == 3, "e2e: %zu stations listed, want 3 (no duplicates)", v.size());
        int sel = 0;
        for (auto& s : v) if (s.selected) sel++;
        CHECK(sel == 1 && md->selectedId() > 0, "e2e: exactly one station is selected (%d)", sel);
    }

    // selecting another station moves the listen source: status() speaks for it, only its decoder feeds the tap
    {
        auto v = md->stations();
        int first = md->selectedId(), other = 0;
        std::string otherCall;
        for (auto& s : v) if (s.id != first) { other = s.id; otherCall = s.callsign; break; }
        md->select(other);
        CHECK(md->selectedId() == other, "select: selectedId is %d, want %d", md->selectedId(), other);
        KaalDecoderStatus st;
        bool ok = false;
        for (int i = 0; i < 60 && !ok; i++) {
            sleepMs(100);
            ok = md->status(st) && st.state == 2 && st.callsign == otherCall;
        }
        CHECK(ok, "select: status() reports '%s' (want '%s')", st.callsign.c_str(), otherCall.c_str());
        int sel = 0, selId = 0;
        for (auto& s : md->stations()) if (s.selected) { sel++; selId = s.id; }
        CHECK(sel == 1 && selId == other, "select: the selected flag moved (%d flagged)", sel);
        // the audio tap follows the selected decoder, and the earlier one goes quiet
        md->setSilent(false); md->setMuted(false);
        const uint64_t a0 = tapped.load();
        sleepMs(1500);
        md->setSilent(true);
        printf("    listening to %s: %llu audio samples in 1.5 s\n", otherCall.c_str(), (unsigned long long)(tapped.load() - a0));
        md->select(first);
        CHECK(md->selectedId() == first, "select: and back");
    }

    // the third station stops: it is dropped after the hold time (20 s of stream, plus the 2 s lock hysteresis)
    {
        srv.useAlt();
        const auto tg = Clock::now();
        const double stream0 = (double)md->stations().size();
        (void)stream0;
        bool gone = false;
        double goneAt = -1;
        bool otherTwoKept = true;
        while (since(tg) < 40) {
            const auto v = md->stations();
            if (!findCall(v, "LY4DEF")) { gone = true; goneAt = since(tg); break; }
            sleepMs(100);
        }
        const auto v = md->stations();
        otherTwoKept = findCall(v, "LY2ABC") && findCall(v, "LY3XYZ");
        printf("    LY4DEF stopped: dropped after %.1f s wall (%.1f s of stream at 2x), the other two kept: %s\n", goneAt, goneAt * 2, otherTwoKept ? "yes" : "NO");
        CHECK(gone, "vanish: the station that stopped is still listed");
        CHECK(goneAt * 2 > 15 && goneAt * 2 < 36, "vanish: dropped after %.1f s of stream, expected about 20 to 25 s", goneAt * 2);
        CHECK(otherTwoKept, "vanish: the two that go on are kept");
        CHECK(md->activeDecoders() <= 2, "vanish: %d decoders still run", md->activeDecoders());
    }
    in.disconnect();
    srv.stop();
}

// ---------------------------------------------------------------- the cap

void testCap() {
    const double rate = 1e6;
    const int N = 9;
    const char* calls[N] = {"LY1AAA", "LY2BBB", "LY3CCC", "LY4DDD", "LY5EEE", "LY6FFF", "LY7GGG", "LY8HHH", "LY9III"};
    std::vector<Sig> sigs((size_t)N);
    std::vector<std::vector<cf32>> base;
    const int weakest = 4;   // in the middle of the band
    for (int i = 0; i < N; i++) {
        Sig& s = sigs[(size_t)i];
        s.call = calls[i]; s.text = "cap"; s.offsetHz = -400000 + 100000.0 * i;
        s.snrDb = i == weakest ? 12 : 21 + (i % 3);
        base.push_back(genKaal(s.call, s.text, rate, 10, i));
    }
    if (base[0].empty()) { CHECK(false, "cap: no KAAL generator"); return; }
    std::vector<const std::vector<cf32>*> src;
    for (auto& b : base) src.push_back(&b);
    const auto wide = mixWide(sigs, src, rate, 10, 21);

    MultiKaalDecoder m;
    MultiOptions o; o.sync = true; o.maxStations = 8;
    m.setOptions(o);
    m.configure(rate);
    m.setSilent(true);
    m.setCentreHz(144.8e6);
    std::vector<Row> rows((size_t)N);
    for (int i = 0; i < N; i++) { rows[(size_t)i].call = calls[i]; rows[(size_t)i].offsetHz = sigs[(size_t)i].offsetHz; }
    const auto t0 = Clock::now();
    int maxActive = 0;
    size_t maxShown = 0;
    double cpuMax = 0;
    for (size_t p = 0; p < wide.size(); p += 25000) {
        m.feed(wide.data() + p, std::min<size_t>(25000, wide.size() - p));
        maxActive = std::max(maxActive, m.activeDecoders());
        const auto v = m.stations();
        maxShown = std::max(maxShown, v.size());
        cpuMax = std::max(cpuMax, m.cpuLoad());
        for (int i = 0; i < N; i++) {
            Row& r = rows[(size_t)i];
            for (auto& s : v) if (std::fabs(s.freqHz - (144.8e6 + r.offsetHz)) < 4000) {
                r.found = true;
                if (s.state == 2 && !r.locked) { r.locked = true; r.lockSec = (double)(p + 25000) / rate; }
                if (s.callsign == calls[i]) r.decoded = true;
                if (s.text.find("cap") != std::string::npos) r.textOk = true;
            }
        }
    }
    printTable("cap of 8 stations, nine signals (lock time in stream seconds)", rows, cpuMax, since(t0));
    CHECK(maxActive <= 8 && maxShown <= 8, "cap: %d decoders, %zu stations shown (cap 8)", maxActive, maxShown);
    CHECK(m.stations().size() == 8, "cap: %zu stations at the end, want 8", m.stations().size());
    CHECK(!findCall(m.stations(), calls[weakest]), "cap: the weakest signal (%s) is not among the stations", calls[weakest]);
    int decoded = 0;
    for (int i = 0; i < N; i++) if (i != weakest && rows[(size_t)i].decoded) decoded++;
    CHECK(decoded == 8, "cap: %d of the 8 strongest decoded", decoded);
}

}  // namespace

int main() {
    testStationTable();
    printf("station table: %d failed so far\n", fails);
    testChannelizer();
    printf("channelizer: %d failed so far\n", fails);
    testDetector();
    printf("detector: %d failed so far\n", fails);
    testEndToEnd();
    printf("end to end: %d failed so far\n", fails);
    testCap();
    return testSummary("kaalapp_multi");
}
