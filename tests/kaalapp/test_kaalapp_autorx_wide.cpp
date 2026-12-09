// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The width variants through the AutoReceiver (the decoder of the Receive tab): a strong-signal and a weak-signal 72 kbit/s variant (96 kHz OFDM rate) are
// generated at their own rate, taken to the 250 kHz tuner rate with a 30 ppm clock error, shifted by 1.2 kHz, mixed with noise at threshold + 6.5 dB input SNR (the receiver reports about 3.5 dB less: threshold + 3 dB) and
// quantised to 8 bits. The detector must name the profile, the AutoReceiver must lock on it with audio, and never run the whole variant list.
// The detector's width/class matching is checked without a signal. A signal wider than the input rate must show the plain-words "wider than this radio can show" status.
// ARGS: "explore" prints the detector and lock state over SNR for the two variants; "full=1" runs every many-station case (the default runs two of them).
#include "auto_rx.h"
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/generator.h"
#include "kaalm_tx.h"
#include "width_detect.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <memory>
#include <mutex>
#include <random>
#include <thread>
#include <vector>

using namespace dect2;
using namespace dect2::kaalm;
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

struct Result {
    bool locked = false, music = false;
    float snr = 0, level = 0;
    std::string quality, station, profile;
    int variants = 0;
    std::vector<ProfileId> cand;
    bool candHasOwn = false;
};

static std::vector<cf32> makeIq(ProfileId id, double snrDb, double cfoHz, double ppm, int superframes, double rate) {
    Generator g;
    g.setProfile(id);
    const BroadcastProfile& p = g.profile();
    const double sec = superframes * 2.4;
    std::vector<float> a((size_t)(sec * 48000) * 2), b(a.size());
    for (size_t i = 0; i < a.size() / 2; i++) {
        const double t = (double)i / 48000.0;
        const float va = (float)(0.3 * std::sin(2 * M_PI * 440 * t) + 0.1 * std::sin(2 * M_PI * 1230 * t) * std::sin(2 * M_PI * 1.7 * t));
        const float vb = (float)(0.3 * std::sin(2 * M_PI * 880 * t));
        a[2 * i] = va; a[2 * i + 1] = va * 0.9f; b[2 * i] = vb; b[2 * i + 1] = vb;
    }
    SlotInput sa; sa.pcm = a; sa.channels = 2; sa.name = "Alpha FM"; sa.callsign = "ALPHA";
    SlotInput sb; sb.pcm = b; sb.channels = 2; sb.name = "Beta Radio"; sb.callsign = "BETA";
    g.setSlot(0, sa);
    if (p.slots > 1) g.setSlot(1, sb);
    StationMetadata md; md.stationName = "Alpha FM"; md.callsign = "ALPHA"; md.nowPlaying = "Test tone";
    g.setMetadata(md);
    const std::vector<cf32> bb = g.renderBaseband();   // at the profile's own rate
    RationalResampler rs;
    rs.configure((double)p.sampleRate, rate * (1.0 + ppm * 1e-6));   // a tuner clock error stretches the signal
    std::vector<cf32> iq;
    rs.process(bb.data(), bb.size(), iq);
    double pw = 0;
    for (auto& v : iq) pw += std::norm(v);
    pw /= (double)iq.size();
    // noise power over the whole tuner span so that it is snrDb inside the signal's own width
    const double nPow = pw / std::pow(10.0, snrDb / 10.0) * (rate / p.widthHz());
    const double sigma = std::sqrt(nPow / 2);
    std::mt19937 rng(11);
    std::normal_distribution<double> nd(0, 1);
    const double gain = 0.25 / std::sqrt(pw);   // the signal's rms uses a quarter of the 8-bit range
    double ph = 0;
    std::vector<cf32> q(iq.size());
    auto quant = [&](double v) { const double x = std::max(-1.0, std::min(1.0, v)); return (float)((std::lround(127.5 + 127.5 * x) - 127.5) / 127.5); };
    for (size_t i = 0; i < iq.size(); i++) {
        const cf32 s = iq[i] * cf32((float)std::cos(ph), (float)std::sin(ph));
        ph += 2 * M_PI * cfoHz / rate;
        q[i] = cf32(quant(gain * (s.real() + sigma * nd(rng))), quant(gain * (s.imag() + sigma * nd(rng))));
    }
    return q;
}

static Result run(ProfileId id, double snrDb) {
    const double rate = 250000;
    const std::vector<cf32> q = makeIq(id, snrDb, 1200, 30, 20, rate);
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(rate);
    for (size_t o = 0; o < q.size(); o += 16384) rx.feed(q.data() + o, std::min<size_t>(16384, q.size() - o));
    const kaalapp::AutoView v = rx.view();
    Result r;
    r.music = v.kind == kaalapp::AutoKind::Music; r.locked = r.music; r.snr = v.snrDb; r.quality = v.quality; r.station = v.stationName; r.profile = v.profileText; r.level = v.level;
    r.variants = rx.variantReceivers();
    r.cand = rx.detectorCandidates();
    for (ProfileId c : r.cand) r.candHasOwn = r.candHasOwn || c == id;
    return r;
}


// The real transmit path: KaalmTxController (generator at the profile rate, resampled to the 250 kHz link) into a capturing sink, then the AutoReceiver.
namespace {
class SineSrc : public kaalapp::IAudioSource {
public:
    SineSrc(double hz, int ch) : hz_(hz), ch_(ch) {}
    size_t read(float* x, size_t frames) override {
        for (size_t i = 0; i < frames; i++, n_++)
            for (int c = 0; c < ch_; c++) x[i * ch_ + c] = (float)(0.3 * std::sin(2 * M_PI * hz_ * (double)n_ / 48000) + 0.1 * std::sin(2 * M_PI * 3.1 * hz_ * (double)n_ / 48000));
        return frames;
    }
    int sampleRate() const override { return 48000; }
    int channels() const override { return ch_; }
private:
    double hz_; int ch_; uint64_t n_ = 0;
};
struct Capture { double rate = 0; std::vector<cf32> iq; };   // outlives the sink, which the controller destroys when it finishes
class CaptureSink : public TxSink {
public:
    explicit CaptureSink(std::shared_ptr<Capture> c) : c_(std::move(c)) {}
    bool open(const TxTune& t, std::string&) override { c_->rate = t.sampleRate; return true; }
    bool write(const cf32* x, size_t n, std::string&) override { c_->iq.insert(c_->iq.end(), x, x + n); return true; }
    void close() override {}
    double sampleRate() const override { return c_->rate; }
    bool realtime() const override { return false; }
private:
    std::shared_ptr<Capture> c_;
};
}  // namespace

static void txPath(ProfileId id, const char* n) {
    auto cs = std::make_shared<Capture>();
    kaalapp::KaalmTxConfig c;
    c.profile = id;
    c.slot[0].source = std::make_shared<SineSrc>(440, 2);
    c.slot[0].name = "Alpha FM"; c.slot[0].callsign = "ALPHA";
    c.meta.stationName = "Alpha FM"; c.meta.callsign = "ALPHA"; c.meta.nowPlaying = "Test tone";
    c.seconds = 38.4; c.segmentSuperframes = 4; c.sampleRateHz = 250000;   // four whole segments
    c.sinkFactory = [cs] { return std::unique_ptr<TxSink>(new CaptureSink(cs)); };
    kaalapp::KaalmTxController ctl;
    std::string err;
    CHECK(ctl.start(c, err), "%s: %s", n, err.c_str());
    for (int i = 0; i < 6000 && ctl.running(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    CHECK(!ctl.running() && !cs->iq.empty() && ctl.lastError().empty(), "%s: transmit did not finish (%s)", n, ctl.lastError().c_str());
    if (cs->iq.empty()) return;
    double pw = 0, pk = 0;
    for (auto& v : cs->iq) { pw += std::norm(v); pk = std::max(pk, (double)std::abs(v)); }
    printf("tx path %s: rms %.4f peak %.3f\n", n, std::sqrt(pw / (double)cs->iq.size()), pk);
    std::mt19937 rng(3);
    std::normal_distribution<float> nd(0, 0.002f);
    double ph = 0;   // the tuner is a little off the carrier: 1.2 kHz
    for (auto& v : cs->iq) { v = v * cf32((float)std::cos(ph), (float)std::sin(ph)) + cf32(nd(rng), nd(rng)); ph += 2 * M_PI * 1200.0 / cs->rate; }   // a clean link (about 40 dB)
    kaalapp::AutoReceiver rx;
    rx.setSilent(true);
    rx.configure(cs->rate);
    double firstLock = -1, lastLock = -1;
    for (size_t o = 0; o < cs->iq.size(); o += 16384) {
        rx.feed(cs->iq.data() + o, std::min<size_t>(16384, cs->iq.size() - o));
        if (rx.view().kind == kaalapp::AutoKind::Music) { const double t = (double)o / cs->rate; if (firstLock < 0) firstLock = t; lastLock = t; }
    }
    printf("tx path %s: music from %.1f s to %.1f s\n", n, firstLock, lastLock);
    const kaalapp::AutoView v = rx.view();
    printf("tx path %s: %zu samples at %.0f Hz, kind %d, snr %.1f, quality '%s', level %.3f, profile '%s'\n", n, cs->iq.size(), cs->rate, (int)v.kind, (double)v.snrDb, v.quality.c_str(), (double)v.level, v.profileText.c_str());
    CHECK(v.kind == kaalapp::AutoKind::Music && v.level > 0.001f && v.quality == "Full quality", "%s: tx path: kind %d quality '%s' level %.4f", n, (int)v.kind, v.quality.c_str(), (double)v.level);
}

static double needFor(ProfileId id) { return kaalapp::kaalmNeedDb(profileById(id)); }

int main(int argc, char** argv) {
    bool explore = false, full = false;
    for (int i = 1; i < argc; i++) { explore = explore || !std::strcmp(argv[i], "explore"); full = full || !std::strcmp(argv[i], "full=1"); }
    const ProfileId strong = widthProfileId(1, 0, SignalVariant::Strong), weak = widthProfileId(1, 0, SignalVariant::Weak);
    const BroadcastProfile &ps = profileById(strong), &pw = profileById(weak);
    printf("72 strong: %.2f kHz wide, %d Hz rate, need %.0f dB;  72 weak: %.2f kHz wide, %d Hz rate, need %.0f dB\n", ps.widthHz() / 1e3, ps.sampleRate, needFor(strong), pw.widthHz() / 1e3, pw.sampleRate, needFor(weak));
    // the class follows the width: the strong variant (21 kHz) is in the 96 kHz class, the weak one (60 kHz) in the 192 kHz class
    CHECK(ps.sampleRate == 96000, "72 strong: %d Hz rate", ps.sampleRate);
    CHECK(pw.sampleRate == 192000, "72 weak: %d Hz rate", pw.sampleRate);

    // the pure matching: width and class
    {
        const bool all[6] = {true, true, true, true, true, true}, only48[6] = {true, false, false, false, false, false}, none[6] = {};
        CHECK(kaalapp::WidthDetector::classOf(48000) == 0 && kaalapp::WidthDetector::classOf(96000) == 1 && kaalapp::WidthDetector::classOf(192000) == 2 &&
              kaalapp::WidthDetector::classOf(384000) == 3 && kaalapp::WidthDetector::classOf(768000) == 4 && kaalapp::WidthDetector::classOf(1536000) == 5, "the six sample-rate classes");
        const auto m = kaalapp::WidthDetector::match(ps.widthHz(), all);
        CHECK(!m.empty() && m.front() == strong, "match by the exact width finds the strong variant first");
        CHECK(kaalapp::WidthDetector::match(ps.widthHz(), none).empty(), "no class found, no candidate");
        for (ProfileId c : kaalapp::WidthDetector::match(ps.widthHz(), only48)) CHECK(profileById(c).sampleRate == 48000, "class filter");
        CHECK(kaalapp::WidthDetector::match(0, all).empty(), "no width, no candidate");
        CHECK(kaalapp::WidthDetector::match(300000, all).empty(), "an absurd width matches nothing");
    }
    // noise only: no candidate, no variant receiver
    {
        std::mt19937 rng(5);
        std::normal_distribution<float> nd(0, 0.2f);
        std::vector<cf32> n(250000 * 3);
        for (auto& v : n) v = cf32(nd(rng), nd(rng));
        kaalapp::AutoReceiver rx;
        rx.setSilent(true);
        rx.configure(250000);
        for (size_t o = 0; o < n.size(); o += 16384) rx.feed(n.data() + o, std::min<size_t>(16384, n.size() - o));
        CHECK(rx.variantReceivers() == 0 && rx.detectorCandidates().empty(), "noise: %d variant receivers, %zu candidates", rx.variantReceivers(), rx.detectorCandidates().size());
        CHECK(rx.view().kind == kaalapp::AutoKind::Searching, "noise: still searching");
    }
    for (ProfileId id : {strong, weak}) {
        const char* n = id == strong ? "72 strong" : "72 weak";
        if (!profileById(id).available) { printf("%s: not available (%s), skipped\n", n, profileById(id).unavailableReason); continue; }
        if (explore) {
            for (double d : {6.5, 5.5, 4.5, 3.5}) {
                const Result r = run(id, needFor(id) + d);
                printf("%s at need%+.1f dB: locked %d snr %.1f cand %zu own %d variants %d level %.3f quality '%s'\n", n, d, (int)r.locked, (double)r.snr, r.cand.size(), (int)r.candHasOwn, r.variants, (double)r.level, r.quality.c_str());
                fflush(stdout);
            }
            continue;
        }
        const double snr = needFor(id) + 3.5 + 3;   // the thresholds are receiver-reported SNR, about 3.5 dB below the input SNR
        const Result r = run(id, snr);
        printf("%s at %.0f dB (cfo 1200 Hz, 30 ppm, 8 bit): locked %d, snr %.1f, quality '%s', station '%s', level %.3f, variant receivers %d, candidates %zu, profile '%s'\n",
               n, snr, (int)r.locked, (double)r.snr, r.quality.c_str(), r.station.c_str(), (double)r.level, r.variants, r.cand.size(), r.profile.c_str());
        CHECK(r.candHasOwn, "%s: the detector did not name the profile", n);
        CHECK(r.locked, "%s: no lock at %.0f dB", n, snr);
        CHECK(r.station == "Alpha FM", "%s: station '%s'", n, r.station.c_str());
        CHECK(r.quality != "No audio" && r.quality.find("Needs about") == std::string::npos && r.level > 0.001f, "%s: no audio (quality '%s', level %.4f)", n, r.quality.c_str(), (double)r.level);
        CHECK(r.variants >= 1 && r.variants <= 5, "%s: %d variant receivers running (the whole list must not run)", n, r.variants);
        char rt[32];
        std::snprintf(rt, sizeof rt, "%d kHz rate", profileById(id).sampleRate / 1000);
        CHECK(r.profile.find(rt) != std::string::npos && r.profile.find("kHz wide") != std::string::npos, "%s: profile text '%s'", n, r.profile.c_str());
    }
    if (!explore) { txPath(strong, "72 strong"); if (pw.available) txPath(weak, "72 weak"); }
    // a signal wider than the input rate: the 72 kbit/s weak signal (63 kHz) seen by a radio that shows only 48 kHz fills the span, no candidate fits, the status says so in plain words
    if (!explore) {
        const double narrow = 48000;
        const std::vector<cf32> q = makeIq(weak, needFor(weak) + 10, 0, 0, 12, narrow);
        kaalapp::AutoReceiver rx;
        rx.setSilent(true);
        rx.configure(narrow);
        bool said = false;
        for (size_t o = 0; o < q.size(); o += 8192) {
            rx.feed(q.data() + o, std::min<size_t>(8192, q.size() - o));
            said = said || rx.view().status.find("wider than this radio can show") != std::string::npos;
        }
        const kaalapp::AutoView v = rx.view();
        printf("wide signal at %.0f Hz input: status '%s', kind %d, detected width %.0f Hz, candidates %zu\n", narrow, v.status.c_str(), (int)v.kind, v.detectedWidthHz, rx.detectorCandidates().size());
        CHECK(said, "a signal wider than the input rate: status '%s'", v.status.c_str());
        CHECK(v.status.find("48 kHz") != std::string::npos && v.kind == kaalapp::AutoKind::Searching, "the status names the radio span and nothing is locked: '%s'", v.status.c_str());
    }
    // the Transmit page's many-station rows at their measured threshold + 6.5 dB input SNR: 16 kbit/s strong x 2..5, 16 kbit/s weak x 3, 24 kbit/s x 2, 32 kbit/s x 2 and x 4 (full=1; two by default)
    struct Case { int kbps, n; SignalVariant v; };
    const Case cases[] = {{16, 2, SignalVariant::Strong}, {16, 3, SignalVariant::Strong}, {16, 4, SignalVariant::Strong}, {16, 5, SignalVariant::Strong}, {16, 3, SignalVariant::Weak},
                          {24, 2, SignalVariant::Strong}, {32, 2, SignalVariant::Strong}, {32, 4, SignalVariant::Strong}};
    if (!explore) for (const Case& cs : cases) {
        if (!full && &cs != &cases[1] && &cs != &cases[7]) continue;
        int ri = 0;
        while (ri < kNumWidthRates && kWidthRates[ri] != cs.kbps) ri++;
        const ProfileId id = widthProfileId(cs.n, ri, cs.v);
        const char* vn = cs.v == SignalVariant::Strong ? "strong" : "weak";
        if (!profileById(id).available) { printf("%d kbit/s x %d %s: not available, skipped\n", cs.kbps, cs.n, vn); continue; }
        const double snr = needFor(id) + 3.5 + 3;
        const Result r = run(id, snr);
        printf("%d kbit/s x %d %s at %.1f dB (cfo 1200 Hz, 30 ppm, 8 bit): locked %d, snr %.1f, quality '%s', station '%s', level %.3f, variant receivers %d, candidates %zu, profile '%s'\n",
               cs.kbps, cs.n, vn, snr, (int)r.locked, (double)r.snr, r.quality.c_str(), r.station.c_str(), (double)r.level, r.variants, r.cand.size(), r.profile.c_str());
        CHECK(r.candHasOwn, "%d x %d %s: the detector did not name the profile", cs.kbps, cs.n, vn);
        CHECK(r.locked, "%d x %d %s: no lock at %.1f dB", cs.kbps, cs.n, vn, snr);
        CHECK(r.station == "Alpha FM", "%d x %d %s: station '%s'", cs.kbps, cs.n, vn, r.station.c_str());
        CHECK(r.quality != "No audio" && r.quality.find("Needs about") == std::string::npos && r.level > 0.001f, "%d x %d %s: no audio (quality '%s', level %.4f)", cs.kbps, cs.n, vn, r.quality.c_str(), (double)r.level);
    }
    if (g_fail) { printf("kaalapp_autorx_wide: %d FAILED\n", g_fail); return 1; }
    printf("kaalapp_autorx_wide: ok\n");
    return 0;
}
