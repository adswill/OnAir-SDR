// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

// The whole receiver of wideband HF data (wbhf/wbhf_rx.h): messages from samples in every bandwidth, in noise, off frequency, with a wrong clock, an echo, in
// both sidebands, joined inside the preamble, one after the other, cut off; the same at any block size; nothing from noise, a carrier and AM; the cost.
// "<kHz> <WID> <interleaver 0-3> <margin dB>" on the command line: one message, with what the receiver says about it;
// "seeds <n>": the noisy tests n times with other noise.
#include "dect2/dsp/gen_util.h"
#include "dect2/wbhf/wbhf_gen.h"
#include "dect2/wbhf/wbhf_rx.h"
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>
using namespace dect2;
using namespace dect2::wbhf;
#include "../common/cpu_time.h"
#include "../common/jobs.h"

static std::atomic<int> fails{0};
#define CHECK(c, ...) do { if (!(c)) { testjobs::jprintf("FAIL line %d: ", __LINE__); testjobs::jprintf(__VA_ARGS__); testjobs::jprintf("\n"); fails++; } } while (0)

namespace {

using Place = WbhfReceiver::Place;
using Bytes = std::vector<uint8_t>;
uint32_t more = 0;   // other messages and other noise, from the command line

Bytes text(size_t n, uint32_t seed) {
    std::mt19937 rng(seed);
    Bytes b(n);
    for (auto& v : b) v = (uint8_t)(rng() >> 24);
    return b;
}
// bytes for a message of about so many seconds, at least one block
size_t bytesFor(const Mode& m, double seconds) { return std::max<size_t>(3, (size_t)(waveform(m.kHz, m.wid)->dataRate * seconds / 8)); }

struct Shot {
    Mode mode;
    double rate = 76800, hz = 0, margin = 100;   // margin: dB over the target of the standard; 100: no noise
    double ppm = 0, echoMs = 0, lead = 0.1, tail = 1.6;
    size_t bytes = 0;
    int superFrames = 2;
    uint32_t seed = 1;
};
std::vector<cf32> signal(const Shot& s, const Bytes& msg) {
    GenConfig g;
    g.mode = s.mode; g.superFrames = s.superFrames;
    // a sender with a fast clock: the samples of a slower rate taken as if they were of this one
    std::vector<cf32> x = samples(g, msg, s.rate / (1 + s.ppm * 1e-6), s.hz);
    if (s.echoMs > 0) {
        const size_t d = (size_t)std::lround(s.echoMs * 1e-3 * s.rate);
        x.resize(x.size() + d);
        for (size_t i = x.size(); i-- > 0;) x[i] = (x[i] + (i >= d ? x[i - d] * cf32(0, 1) : cf32())) * std::sqrt(0.5f);
    }
    x.insert(x.begin(), (size_t)(s.lead * s.rate), cf32());
    x.resize(x.size() + (size_t)(s.tail * s.rate));
    return x;
}
void noise(std::vector<cf32>& x, const Shot& s) {
    if (s.margin >= 100) return;
    const double db = snrTarget(s.mode.kHz, s.mode.wid).awgnDb + s.margin;
    genutil::NoiseSource(s.seed).add(x.data(), x.size(), (float)std::sqrt(std::pow(10, -db / 10) * s.rate / (1000.0 * s.mode.kHz) / 2));
}
void feed(WbhfReceiver& rx, const std::vector<cf32>& x, size_t block = 4096) {
    for (size_t i = 0; i < x.size(); i += block) rx.feed(&x[i], std::min(block, x.size() - i));
}
WbhfTelemetry state(WbhfReceiver& rx) { WbhfTelemetry t; rx.telemetry(t, 0); return t; }
std::string name(const Mode& m) { char b[80]; std::snprintf(b, sizeof b, "%d kHz WID %d interleaver %d K%d", m.kHz, m.wid, (int)m.len, m.k); return b; }
bool same(const WbhfMode& a, const Mode& b) {
    static const char* kIntl[] = {"ultra short", "short", "medium", "long"};
    return a.bandwidthKHz == b.kHz && a.wid == b.wid && a.constraintLength == b.k && a.interleaver == kIntl[(int)b.len] && a.bitRate == waveform(b.kHz, b.wid)->dataRate;
}
void expect(const char* what, const WbhfTelemetry& t, size_t place, const Mode& m, const Bytes& msg) {
    if (t.messages.size() <= place) { CHECK(false, "%s, %s: %zu messages, %llu preambles", what, name(m).c_str(), t.messages.size(), (unsigned long long)t.preambles); return; }
    const WbhfMessage& g = *t.messages[place];
    CHECK(same(g.mode, m), "%s, %s: seen as %s", what, name(m).c_str(), wbhfModeText(g.mode).c_str());
    CHECK(g.complete && g.bytes == msg && g.size == msg.size(), "%s, %s: %zu bytes of %zu, %s, %u of %u blocks doubtful", what, name(m).c_str(), g.bytes.size(), msg.size(),
          g.complete ? "complete" : "cut", g.blocksBad, g.blocks);
    CHECK(g.blocksBad == 0, "%s, %s: %u blocks doubtful", what, name(m).c_str(), g.blocksBad);
}

// one transmission alone
WbhfTelemetry one(const char* what, const Shot& s, Place place = Place::Centred, double offset = 0) {
    const Bytes msg = text(s.bytes ? s.bytes : bytesFor(s.mode, 1), s.seed);
    auto x = signal(s, msg);
    noise(x, s);
    if (place == Place::Lower) for (auto& v : x) v = std::conj(v);
    WbhfReceiver rx;
    rx.setPlacement(place); rx.setSignalOffset(offset);
    rx.configure(s.rate);
    CHECK(rx.ready(), "%s: not ready", what);
    feed(rx, x);
    const auto t = state(rx);
    CHECK(t.messages.size() == 1 && t.state == 0, "%s, %s: %zu messages, state %d", what, name(s.mode).c_str(), t.messages.size(), t.state);
    expect(what, t, 0, s.mode, msg);
    return t;
}

// Every bandwidth and waveform with changing interleavers, 2 dB over the target, up to 75 Hz off
void every(int kHz) {
    for (int wid = 0; wid <= 13; wid++) {
        Shot s;
        s.mode = {kHz, wid, (Intl)((wid + kHz / 3) % 3), wid % 2 ? 7 : 9};
        if (!waveform(kHz, wid) || !interleaver(kHz, wid, s.mode.len)) continue;
        s.margin = 2; s.seed = (uint32_t)(100 * kHz + wid) + more;
        s.hz = wid % 3 == 0 ? 75 : wid % 3 == 1 ? -75 : 20.3;
        const auto t = one("2 dB over the target", s);
        if (t.messages.empty()) continue;
        const double db = snrTarget(kHz, wid).awgnDb + 2;
        CHECK(std::fabs(t.messages[0]->snrDb - db) < 1.5, "%s: %.1f dB seen as %.1f", name(s.mode).c_str(), db, (double)t.messages[0]->snrDb);
        CHECK(std::fabs(t.messages[0]->cfoHz - s.hz) < 1, "%s: %.1f Hz seen as %.1f", name(s.mode).c_str(), s.hz, t.messages[0]->cfoHz);
    }
}

// The shortest messages: one block, or a few of the shortest
void brief() {
    for (int kHz : {3, 9, 24, 48}) for (int wid : {0, 1, 3, 6, 10, 12}) for (size_t n : {1, 5}) {
        Shot s;
        s.mode = {kHz, wid, wid ? Intl::UltraShort : Intl::Short, 7};   // WID 0 has no ultra short one
        s.margin = 3; s.bytes = n; s.superFrames = 1; s.seed = (uint32_t)(kHz + wid) + more;
        one("very short", s);
    }
    Shot s;
    s.mode = {3, 6, Intl::Long, 9};
    s.margin = 2;
    one("one long block", s);
}

void clockAndEcho() {
    for (int kHz : {3, 12, 48}) for (int wid : {0, 2, 7, 10}) {
        Shot s;
        s.mode = {kHz, wid, Intl::Short, 7};
        s.margin = 3; s.ppm = wid == 7 ? -20 : 20; s.hz = 30; s.bytes = bytesFor(s.mode, 5);
        one("20 ppm", s);
        s.ppm = 0; s.echoMs = 2; s.margin = 8; s.bytes = 0;
        one("two paths", s);
    }
}

void rates() {
    struct Case { double rate; Place place; double offset; int kHz, wid; };
    for (const Case& c : {Case{192000, Place::Upper, -24300, 48, 7}, {192000, Place::Lower, 24300, 24, 9}, {2400000, Place::Upper, 300000, 12, 6}, {2400000, Place::Lower, -500000, 48, 8},
                          {2400000, Place::Centred, 250000, 3, 10}, {76800, Place::Upper, -24300, 6, 3}}) {
        Shot s;
        s.mode = {c.kHz, c.wid, Intl::Short, 7};
        s.rate = c.rate; s.margin = 3; s.superFrames = 1; s.bytes = bytesFor(s.mode, c.rate > 1e6 ? 0.3 : 1); s.tail = 1.3;
        s.hz = (c.place == Place::Lower ? -c.offset : c.offset) + (c.place == Place::Centred ? 0 : bandwidth(c.kHz)->subCarrierHz) + 41;
        const auto t = one("rates and sidebands", s, c.place, c.offset);
        if (!t.messages.empty()) CHECK(std::fabs(t.messages[0]->cfoHz - (c.place == Place::Lower ? -41 : 41)) < 1, "offset %.1f Hz", t.messages[0]->cfoHz);
    }
}

// The input begins inside the preamble
void joined() {
    for (int kHz : {3, 18, 48}) {
        Shot s;
        s.mode = {kHz, 6, Intl::Short, 7};
        s.lead = 0; s.superFrames = 4; s.margin = 3;
        const Bytes msg = text(700, 5);
        auto x = signal(s, msg);
        noise(x, s);
        x.erase(x.begin(), x.begin() + (std::ptrdiff_t)(0.55 * s.rate));
        WbhfReceiver rx;
        rx.configure(s.rate);
        feed(rx, x);
        expect("joined in the preamble", state(rx), 0, s.mode, msg);
    }
}

// Transmissions with different settings after a pause and with none
void several() {
    for (double pause : {0.3, 0.0}) {
        const Mode modes[] = {{24, 7, Intl::Short, 7}, {3, 6, Intl::UltraShort, 9}, {48, 10, Intl::Medium, 7}, {48, 1, Intl::UltraShort, 7}, {12, 0, Intl::Short, 9}, {6, 11, Intl::Short, 9}, {6, 2, Intl::UltraShort, 7}};
        std::vector<cf32> x;
        std::vector<Bytes> sent;
        Shot s;
        s.margin = 2; s.lead = 0; s.seed += more;
        for (const Mode& m : modes) {
            s.mode = m; s.tail = pause; s.seed++;
            sent.push_back(text(bytesFor(m, 0.8), s.seed));
            auto y = signal(s, sent.back());
            x.insert(x.end(), y.begin(), y.end());
        }
        x.resize(x.size() + (size_t)(1.5 * s.rate));
        s.mode = {48, 10, Intl::Short, 7};
        noise(x, s);
        WbhfReceiver rx;
        rx.configure(s.rate);
        feed(rx, x);
        const auto t = state(rx);
        CHECK(t.messages.size() == std::size(modes), "pause %.1f s: %zu messages", pause, t.messages.size());
        for (size_t i = 0; i < std::size(modes) && i < t.messages.size(); i++) expect(pause > 0 ? "several" : "back to back", t, t.messages.size() - 1 - i, modes[i], sent[i]);
    }
}

// The signal stops in the middle: what was whole is there, marked as cut; the same when the next transmission cuts it off
void cut() {
    for (bool next : {false, true}) for (int wid : {0, 2, 6, 12}) {
        Shot s;
        s.mode = {12, wid, Intl::Short, 7};
        s.lead = 0; s.tail = 0; s.margin = 3;
        const Bytes msg = text(bytesFor(s.mode, 3), 9), second = text(150, 10);
        auto x = signal(s, msg);
        x.resize((size_t)(2.5 * s.rate));
        Shot n = s;
        n.mode = {24, 1, Intl::Short, 9};   // can do with the noise of the first
        if (wid == 0 && next) s.margin = 15;   // but not with that of WID 0
        if (next) { const auto y = signal(n, second); x.insert(x.end(), y.begin(), y.end()); }
        x.resize(x.size() + (size_t)(1.6 * s.rate));
        noise(x, s);
        WbhfReceiver rx;
        rx.configure(s.rate);
        feed(rx, x);
        const auto t = state(rx);
        CHECK(t.messages.size() == (next ? 2u : 1u), "cut, WID %d: %zu messages", wid, t.messages.size());
        if (next) expect("after a cut", t, 0, n.mode, second);
        if (t.messages.empty()) continue;
        const WbhfMessage& m = *t.messages.back();
        const size_t good = (m.blocks - m.blocksBad) * m.blockBytes, due = (size_t)((2.5 - 2 * 0.24 - 0.35) * waveform(12, wid)->dataRate / 8);
        CHECK(!m.complete && m.blocksBad <= 2 && good >= due - m.blockBytes, "cut, WID %d: %s, %zu good bytes of %zu, %u of %u doubtful", wid, m.complete ? "complete" : "cut", good, due, m.blocksBad, m.blocks);
        CHECK(good <= m.bytes.size() && good <= msg.size() && std::equal(m.bytes.begin(), m.bytes.begin() + (std::ptrdiff_t)std::min(good, std::min(msg.size(), m.bytes.size())), msg.begin()), "cut, WID %d: wrong bytes", wid);
    }
}

// Another preamble, weaker and inside the same band, does not end a message whose probes go on
void interfered() {
    Shot s;
    s.mode = {12, 2, Intl::Short, 7};
    s.margin = 12;
    const Bytes msg = text(bytesFor(s.mode, 4), 21);
    auto x = signal(s, msg);
    Shot w = s;
    w.mode = {3, 1, Intl::UltraShort, 7};
    w.lead = 1.5; w.tail = 0;
    const auto y = signal(w, text(20, 1));
    for (size_t i = 0; i < y.size(); i++) x[i] += y[i] * 0.5f;
    noise(x, s);
    WbhfReceiver rx;
    rx.setBandwidthKhz(0); rx.configure(s.rate);
    feed(rx, x);
    const auto t = state(rx);
    CHECK(t.messages.size() == 1, "interfered: %zu messages", t.messages.size());
    expect("interfered", t, 0, s.mode, msg);
}

// Any block size gives the same; the lists survive saving; any level
void blocks() {
    std::vector<cf32> x;
    Shot s;
    s.margin = 2;
    for (const Mode& m : {Mode{12, 8, Intl::Short, 7}, Mode{6, 0, Intl::Short, 7}, Mode{3, 3, Intl::UltraShort, 9}}) {
        s.mode = m;
        const auto y = signal(s, text(200, 3));
        x.insert(x.end(), y.begin(), y.end());
    }
    s.mode = {12, 8, Intl::Short, 7};
    noise(x, s);
    WbhfTelemetry first;
    for (size_t n : {65536, 1, 7, 1000, 30011}) for (float level : {1.f, 1e-3f, 300.f}) {
        if (level != 1 && n != 65536) continue;
        WbhfReceiver rx;
        int lines = 0;
        rx.setLogCallback([&](const std::string&) { lines++; });
        rx.configure(s.rate);
        auto z = x;
        for (auto& v : z) v *= level;
        feed(rx, z, n);
        const auto t = state(rx);
        CHECK(t.messages.size() == 3 && lines == 6, "blocks of %zu, level %g: %zu messages, %d lines", n, (double)level, t.messages.size(), lines);
        if (t.messages.size() != 3) continue;
        CHECK(t.messages[1]->mode.wid == 0 && t.messages[1]->bytes == text(200, 3) && t.messages[1]->complete, "WID 0");
        if (first.messages.empty()) {
            first = t;
            WbhfReceiver other;
            CHECK(other.loadResults(rx.saveResults()) && state(other).messages.size() == 3 && state(other).messages[0]->bytes == t.messages[0]->bytes, "saving");
            CHECK(!other.loadResults("damaged"), "a damaged file");
        }
        for (size_t i = 0; i < 3; i++) {
            const auto &a = *first.messages[i], &b = *t.messages[i];
            CHECK(a.bytes == b.bytes && a.complete == b.complete && a.blocks == b.blocks && (level != 1 || (a.snrDb == b.snrDb && a.timeSec == b.timeSec && a.channelErrors == b.channelErrors)),
                  "blocks of %zu, level %g: message %zu differs", n, (double)level, i);
        }
        rx.reset();
        CHECK(state(rx).messages.size() == 3, "reset takes the list");
        rx.clearResults();
        CHECK(state(rx).messages.empty() && rx.saveResults().empty(), "clear");
    }
}

// What the telemetry shows while data come in
void live() {
    Shot s;
    s.mode = {24, 8, Intl::Short, 7};
    s.margin = 6; s.hz = 12; s.superFrames = 4;
    const Bytes msg = text(bytesFor(s.mode, 3), 2);
    auto x = signal(s, msg);
    noise(x, s);
    WbhfReceiver rx;
    rx.configure(s.rate);
    rx.feed(x.data(), (size_t)(0.5 * s.rate));
    auto t = state(rx);
    CHECK(t.state == 1 && same(t.mode, s.mode) && std::fabs(t.timeSec + t.dataInSec - 0.1 - 4 * 0.24) < 0.01, "preamble: state %d, data in %.2f s", t.state, t.dataInSec);
    rx.feed(&x[(size_t)(0.5 * s.rate)], (size_t)(2 * s.rate));
    t = state(rx);
    CHECK(t.state == 2 && t.dataValid && t.messageBytes > 1000 && t.messageTail.size() > 1000 && std::equal(msg.begin(), msg.begin() + 100, t.messageTail.begin() + (std::ptrdiff_t)0) == (t.messageBytes <= 4096),
          "data: state %d, %llu bytes", t.state, (unsigned long long)t.messageBytes);
    CHECK(t.constellation.size() == kWbhfPoints && !t.delayProfile.empty() && std::fabs(t.cfoHz - 12) < 1 && std::fabs(t.snrDb - 22) < 1.5, "%.1f Hz, %.1f dB, %zu points", t.cfoHz, t.snrDb, t.constellation.size());
    rx.reset();   // the message under way is kept as cut
    t = state(rx);
    CHECK(t.messages.size() == 1 && !t.messages[0]->complete, "reset in a message: %zu", t.messages.size());
}

void nothing(int kind) {
    const double rate = 76800;
    WbhfReceiver rx;
    rx.configure(rate);
    genutil::NoiseSource ns((uint32_t)(50 + kind));
    std::vector<cf32> x((size_t)rate);
    double tone = 0;
    for (int sec = 0; sec < 20; sec++) {
        for (size_t i = 0; i < x.size(); i++) {
            const double at = sec + (double)i / rate;
            tone = 0.5 * std::sin(2 * math::kPi * 440 * at) + 0.4 * std::sin(2 * math::kPi * (700 + 300 * std::sin(2 * at)) * at);
            x[i] = kind == 0 ? cf32() : std::polar(kind == 1 ? 1.f : (float)(1 + tone), (float)std::remainder(2 * math::kPi * 1234.5 * at, 2 * math::kPi));
        }
        ns.add(x.data(), x.size(), kind ? 0.05f : 1.f);
        feed(rx, x);
    }
    const auto t = state(rx);
    CHECK(t.messages.empty() && !t.preambles && t.seq > 20, "%s: %zu messages, %llu preambles", kind == 0 ? "noise" : kind == 1 ? "carrier" : "AM", t.messages.size(), (unsigned long long)t.preambles);
}

// A preamble and then only noise
void onlyPreamble() {
    for (int wid : {0, 1, 6, 11}) {
        Shot s;
        s.mode = {9, wid, wid ? Intl::UltraShort : Intl::Short, 7};
        s.margin = 3;
        auto x = signal(s, text(50, 1));
        x.resize((size_t)((s.lead + 2 * 0.24) * s.rate));
        x.resize(x.size() + (size_t)(3 * s.rate));
        noise(x, s);
        WbhfReceiver rx;
        rx.configure(s.rate);
        feed(rx, x);
        const auto t = state(rx);
        CHECK(t.messages.empty() && t.preambles == 1 && t.state == 0, "only a preamble, WID %d: %zu messages, %llu preambles, state %d", wid, t.messages.size(), (unsigned long long)t.preambles, t.state);
    }
}

void cost() {
    for (int kHz : {3, 24, 48}) {
        Shot s;
        s.mode = {kHz, 10, Intl::Short, 7};
        s.margin = 3; s.bytes = bytesFor(s.mode, 6); s.lead = 0; s.tail = 0; s.superFrames = 1;
        auto x = signal(s, text(s.bytes, 1));
        noise(x, s);
        WbhfReceiver rx;
        rx.configure(s.rate);
        double t0 = threadCpuSecs();
        feed(rx, x);
        const double receiving = (threadCpuSecs() - t0) / ((double)x.size() / s.rate);
        std::fill(x.begin(), x.end(), cf32());
        noise(x, s);
        rx.reset();
        t0 = threadCpuSecs();
        feed(rx, x);
        const double searching = (threadCpuSecs() - t0) / ((double)x.size() / s.rate);
        testjobs::jprintf("%2d kHz WID 10: %.4f CPU seconds a second searching all bandwidths, %.4f receiving\n", kHz, searching, receiving);
        CHECK(receiving < 1, "%.2f CPU seconds a second", receiving);
    }
}

}   // namespace

int main(int argc, char** argv) {
    if (argc > 4) {
        Shot s;
        s.mode = {std::atoi(argv[1]), std::atoi(argv[2]), (Intl)std::atoi(argv[3]), 7};
        s.margin = std::atof(argv[4]);
        const auto t = one("by hand", s);
        printf("%s\n", wbhfSummary(t).c_str());
        return fails ? 1 : 0;
    }
    if (argc > 2 && std::string(argv[1]) == "seeds") {
        for (int i = 0; i < std::atoi(argv[2]); i++) {
            more = 100000u * (uint32_t)(i + 1);
            testjobs::Jobs jobs;
            for (const auto& b : bandwidths()) jobs.add([kHz = b.kHz] { every(kHz); });
            jobs.add(brief); jobs.add(several);
            jobs.run(4);
        }
        printf("%d failed\n", (int)fails);
        return fails ? 1 : 0;
    }
    cost();   // alone, so that the numbers mean something
    testjobs::Jobs jobs;
    for (const auto& b : bandwidths()) jobs.add([kHz = b.kHz] { every(kHz); });
    for (void (*f)() : {brief, clockAndEcho, rates, joined, several, cut, interfered, blocks, live, onlyPreamble}) jobs.add(f);
    for (int kind : {0, 1, 2}) jobs.add([kind] { nothing(kind); });
    jobs.run(4);
    printf(fails ? "wbhf_rx: %d FAILED\n" : "wbhf_rx: all passed\n", (int)fails);
    return fails ? 1 : 0;
}
