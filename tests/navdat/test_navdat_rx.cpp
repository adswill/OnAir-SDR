// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT receiver from samples to files: every mode, width, modulation and code rate; the lowest SNR; fading, echoes, frequency and clock errors; a
// late start filled in from the repeat; breaks and changes of the signal; the open points of the standard; input rates and block sizes; saved
// results; and nothing out of signals that are not NAVDAT.
#include "dect2/common/mathconst.h"
#include "dect2/common/stable_random.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/drm/drm_gen.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/navdat/navdat_gen.h"
#include "dect2/navdat/navdat_rx.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <mutex>
#include <random>
#include <thread>
using namespace dect2;
using namespace dect2::navdat;
#include "../common/cpu_time.h"
#include "../common/test_util.h"

using Iq = std::vector<cf32>;
using Bytes = std::vector<uint8_t>;
using State = NavdatTelemetry::State;
static std::mutex gate;
#define CHECKL(c, ...) do { std::lock_guard<std::mutex> lk(gate); CHECK(c, __VA_ARGS__); } while (0)
static const Tis kTis{9, 1234, 13, 37, 42};

struct Noise {
    std::mt19937 rng;
    dect2::normal_distribution<float> g;
    explicit Noise(uint32_t seed) : rng(seed) {}
    void add(Iq& x, double p) { const float s = (float)std::sqrt(p / 2); for (cf32& v : x) { const float a = g(rng), b = g(rng); v += cf32(a * s, b * s); } }
};
static void turn(Iq& x, double hz, double rate = kRate) { dsp::BlockMixer m; m.set(2 * math::kPi * hz / rate); m.mix(x.data(), x.size(), x.data()); }
static std::string name(const Mis& m) {
    char s[64];
    snprintf(s, sizeof s, "%c %d kHz %d-QAM %s", modeParams(m.mode).name, widthKhz(m.width), 1 << m.qam, m.rate34 ? "3/4" : "1/2");
    return s;
}
static Mis kind(int mode, int width, int qam, bool r34) { Mis m; m.mode = (Mode)mode; m.width = (Width)width; m.qam = qam; m.rate34 = r34; return m; }
static Bytes textOf(size_t n) { const std::string t = "NAVAREA NINE 123/27. STRAIT OF HORMUZ. BUOY UNLIT IN 26-30N 056-20E. "; Bytes b; while (b.size() < n) b.push_back((uint8_t)t[b.size() % t.size()]); for (size_t i = 0; i + 9 < n; i += 60) b[i] = (uint8_t)('A' + i / 60 % 26); return b; }
static Bytes binary(size_t n, uint32_t seed) { std::mt19937 r(seed); Bytes b(n); for (auto& x : b) x = (uint8_t)(r() >> 24); return b; }
static MessageHead headOf(int number, int type) { MessageHead h; h.number = number; h.type = type; h.subject = 1; h.priority = 1; return h; }

// A station: messages in turn, `idle` packets of filler before each
struct Station {
    struct Item { MessageHead head; Bytes file; bool toggle; int idle = 0; };
    GenConfig cfg;
    std::unique_ptr<NavdatGenerator> gen;
    std::vector<Bytes> queue;
    size_t next = 0;
    double framesNeeded = 0;
    explicit Station(const Mis& m, const Assumptions& a = {}, double rate = kRate) { cfg.mis = m; cfg.tis = kTis; cfg.assume = a; cfg.rate = rate; }
    void add(const Item& it) {
        const DataCoding d = dataCoding(cfg.mis);
        for (int i = 0; i < it.idle; i++) queue.emplace_back();
        const auto packets = splitMessage(it.head, it.file.data(), it.file.size(), d.packetBytes, cfg.assume.crcData, it.toggle);
        CHECKL(!packets.empty(), "no packets");
        for (const Bits& b : packets) {
            Bytes p((size_t)d.packetBytes);
            for (size_t i = 0; i < b.size(); i++) p[i / 8] = (uint8_t)(p[i / 8] << 1 | b[i]);
            queue.push_back(std::move(p));
        }
        framesNeeded = (double)queue.size() * d.packetBlocks / d.blocks;
    }
    Iq make(double frames) {
        if (!gen) gen = std::make_unique<NavdatGenerator>(cfg, [this] { return next < queue.size() ? queue[next++] : Bytes(); });
        Iq x((size_t)(frames * 0.4 * cfg.rate));
        gen->generate(x.data(), x.size());
        return x;
    }
    Iq all() { return make(framesNeeded + 6); }
    // noise per sample for a cell of power 1 at this Es/N0
    double noise(double snr) const { const double g = gen->cellGain(); return modeParams(cfg.mis.mode).nu * g * g / std::pow(10, snr / 10) * cfg.rate / kRate; }
};
static void feed(NavdatReceiver& r, const Iq& x, size_t block = 5000) { for (size_t i = 0; i < x.size(); i += block) r.feed(&x[i], std::min(block, x.size() - i)); }
static NavdatTelemetry look(const NavdatReceiver& r) { NavdatTelemetry t; r.telemetry(t, 0); return t; }
static const NavdatMessage* find(const NavdatTelemetry& t, int number) { for (const auto& m : t.messages) if (!m.fragment && m.head.number == number) return &m; return nullptr; }
static bool has(const NavdatReceiver& r, int number, const Bytes& file) {
    const NavdatTelemetry t = look(r);
    const NavdatMessage* m = find(t, number);
    return m && m->complete && r.messageData(m->id) == file;
}
static void quiet(Iq& x, double secs, double rate = kRate) { x.resize(x.size() + (size_t)(secs * rate)); }

static double cpuRx = 0, secRx = 0;
static void everyKind(int mo, int w) {
    for (int q = 2; q <= 6; q += 2) for (int r = 0; r < 2; r++) {
        Mis m = kind(mo, w, q, r);
        m.tis16 = q > 2 && r;
        const int bytes = dataCoding(m).packetBytes;
        Station s(m);
        const Bytes text = textOf((size_t)bytes * 3 / 2), file = binary((size_t)bytes * 2 + 17, 5);
        s.add({headOf(101, 0), text, false, 1});
        s.add({headOf(102, 2), file, true, 1});
        Iq x = s.all();
        Noise(77).add(x, s.noise(q == 2 ? 14 : q == 4 ? 20 : 27));
        NavdatReceiver rx;
        rx.configure(kRate);
        const double c = threadCpuSecs();
        feed(rx, x);
        const double used = threadCpuSecs() - c;
        const NavdatTelemetry t = look(rx);
        const std::string id = name(m);
        CHECKL(has(rx, 101, text) && has(rx, 102, file) && t.messages.size() == 2, "%s: %zu messages, packets %d/%d/%d, state %d", id.c_str(), t.messages.size(), (int)t.packetsGood, (int)t.packetsBad, (int)t.packetsFiller, (int)t.state);
        CHECKL(t.misValid && t.mis == m && t.tisValid && t.tis == kTis && t.state == State::Packets && !t.packetsBad && t.packetsFiller >= 2, "%s: telemetry, %d bad", id.c_str(), (int)t.packetsBad);
        CHECKL(t.constellation.size() > 20 && t.constellation.size() <= 512 && t.channelDb.size() > 10 && t.channelDb.size() <= 512 && !t.assumptionsFound, "%s: pictures", id.c_str());
        if (const auto* p = find(t, 101)) CHECKL(p->preview.substr(0, 12) == "AAVAREA NINE" && p->typeName == "text" && p->fileName == "navdat_101.txt" && p->received == p->total && p->firstSec > 0 && p->lastSec >= p->firstSec && p->lastSec < 90, "%s: '%.20s' %.1f %.1f", id.c_str(), p->preview.c_str(), p->firstSec, p->lastSec);
        std::lock_guard<std::mutex> lk(gate);
        cpuRx += used; secRx += (double)x.size() / kRate;
    }
}

// Es/N0 in dB at which the bits of a cell, each taken for itself, carry `rate` bit each in white noise. The mapping is DRM's, which is not a Gray code:
// with 16-QAM and 64-QAM at rate 1/2 that alone costs 2 - 3 dB.
static double limitOf(int qam, double rate) {
    const int lv = qam / 2, n = 1 << lv;
    double lo = -5, hi = 30;
    while (hi - lo > 0.02) {
        const double snr = (lo + hi) / 2, n0 = std::pow(10, -snr / 10), step = std::sqrt(n0) / 20;
        double info = lv;
        for (double y = -6; y < 6; y += step) {
            double p[3][2] = {};
            for (int v = 0; v < n; v++) {
                const double d = y - drm::qamNorm(lv) * drm::railValue(lv, v & 1, (v >> 1) & 1, (v >> 2) & 1), w = std::exp(-d * d / n0) / std::sqrt(math::kPi * n0) / n;
                for (int l = 0; l < lv; l++) p[l][(v >> l) & 1] += w;
            }
            for (int l = 0; l < lv; l++) for (double w : p[l]) if (w > 1e-30) info += step * w * std::log2(w / (p[l][0] + p[l][1]));
        }
        (info / lv < rate ? lo : hi) = snr;
    }
    return hi;
}
// Es/N0 needed for three of four packets, against that
static void sensitivity(int q, bool r) {
    const Mis m = kind(0, 3, q, r);
    Station s(m);
    const int n = 12;
    s.add({headOf(7, 1), binary((size_t)(dataCoding(m).packetBytes - 4) * n, 3), false, 0});
    const Iq clean = s.all();
    const double lim = limitOf(q, r ? 0.75 : 0.5);
    double found = 99;
    for (double snr = lim + 0.25; snr < lim + 5; snr += 0.25) {
        Iq x = clean;
        Noise(5).add(x, s.noise(snr));
        NavdatReceiver rx;
        rx.configure(kRate);
        feed(rx, x);
        if ((int)look(rx).packetsGood >= n * 3 / 4) { found = snr; break; }
    }
    CHECKL(found - lim <= 2, "%s needs %.1f dB", name(m).c_str(), found);
    std::lock_guard<std::mutex> lk(gate);
    printf("%s: works from Es/N0 %.1f dB, the limit is %.1f dB\n", name(m).c_str(), found, lim);
}

static void channels(int part) {
    const Mis m = part == 2 ? kind(2, 3, 2, false) : kind(1, 3, 4, false);
    const Bytes text = textOf(9000);
    Station s(m);
    for (int i = 0; i < (part ? 3 : 1); i++) s.add({headOf(5, 0), text, i % 2 == 1, 1});
    Iq x = s.all();
    if (part == 0) {                   // 100 Hz and 30 ppm off, both ways
        for (int sign : {-1, 1}) {
            Station o(m, {}, kRate * (1 + sign * 30e-6));
            for (int i = 0; i < 6; i++) o.add({headOf(5, 0), text, i % 2 == 1, 1});
            Iq y = o.all();
            turn(y, sign * 100.);
            Noise(9).add(y, o.noise(20));
            NavdatReceiver rx;
            rx.configure(kRate);
            feed(rx, y);
            const NavdatTelemetry t = look(rx);
            CHECKL(has(rx, 5, text) && !t.packetsBad && std::fabs(t.cfoHz - sign * 100) < 0.5 && std::fabs(std::fabs(t.clockPpm) - 30) < 8, "off: %.1f Hz, %.1f ppm, %d bad", t.cfoHz, t.clockPpm, (int)t.packetsBad);
        }
        return;
    }
    if (part == 1) {                   // two paths, 2 ms apart
        Iq y = x;
        for (size_t i = 24; i < x.size(); i++) y[i] += x[i - 24] * cf32(0.3f, 0.62f);
        x = y;
    } else {                           // two paths that fade with a spread of 1 Hz
        Noise g(21);
        cf32 a[2][16]; float f[2][16];
        for (int p = 0; p < 2; p++) for (int i = 0; i < 16; i++) { a[p][i] = cf32(g.g(g.rng), g.g(g.rng)) * 0.177f; f[p][i] = 0.5f * g.g(g.rng); }
        Iq y(x.size());
        cf32 h[2];
        for (size_t i = 24; i < x.size(); i++) {
            if (i % 24 == 0) for (int p = 0; p < 2; p++) { h[p] = 0; for (int j = 0; j < 16; j++) h[p] += a[p][j] * std::polar(1.f, (float)(2 * math::kPi * std::fmod(f[p][j] * (double)i / kRate, 1.0))); }
            y[i] = (x[i] * h[0] + x[i - 24] * h[1]) * 0.7f;
        }
        x = y;
    }
    Noise(9).add(x, s.noise(20));
    NavdatReceiver rx;
    rx.configure(kRate);
    feed(rx, x);
    const NavdatTelemetry t = look(rx);
    CHECKL(has(rx, 5, text), "%s: %d good %d bad", part == 1 ? "two paths" : "fading", (int)t.packetsGood, (int)t.packetsBad);
}

static void startsAndBreaks(int part) {
    const Mis m = kind(0, 3, 4, false);
    const Bytes file = binary(12000, 8), other = textOf(3000);
    if (part == 0) {                   // starts in the middle; the rest comes with the repeat
        Station s(m);
        s.add({headOf(33, 1), file, false, 0});
        MessageHead h = headOf(33, 1);
        h.count = 2;
        s.add({h, file, false, 0});
        const Iq x = s.all();
        const size_t cut = x.size() * 3 / 10;
        NavdatReceiver rx;
        rx.configure(kRate);
        rx.feed(&x[cut], x.size() / 2 - cut);
        const NavdatTelemetry t = look(rx);
        CHECKL(t.onAir || !t.messages.empty(), "nothing of the second half");
        rx.feed(&x[x.size() / 2], x.size() - x.size() / 2);
        CHECKL(has(rx, 33, file), "late start");
        // the first half only, kept over a restart of the program, then the second half of the repeat
        NavdatReceiver a, b;
        a.configure(kRate);
        a.feed(x.data(), x.size() * 35 / 100);
        CHECKL(look(a).onAir && look(a).current.head.number == 33 && look(a).current.received > 2 && !a.messageData(0).empty(), "on the air");
        const std::string blob = a.saveResults();
        CHECKL(b.loadResults(blob) && look(b).messages.size() == 1 && !look(b).messages[0].complete, "load");
        CHECKL(!b.loadResults(blob.substr(0, blob.size() / 2)) && look(b).messages.size() == 1, "damaged");
        b.configure(kRate);
        b.feed(x.data(), x.size());
        CHECKL(has(b, 33, file) && look(b).messages.size() == 1, "filled after loading: %zu", look(b).messages.size());
        NavdatReceiver c;
        CHECKL(c.loadResults(b.saveResults()) && has(c, 33, file) && look(c).messages[0].lastSec > 0, "saved");
        c.clearResults();
        CHECKL(look(c).messages.empty() && c.saveResults().empty(), "clear");
        // a text with a hole: marked where it is
        std::vector<uint8_t> words;
        for (int i = 0; words.size() < 15000; i++) for (char c : "word " + std::to_string(i) + " ") words.push_back((uint8_t)c);
        Station w(m);
        w.add({headOf(35, 0), words, false, 0});
        Iq y = w.all();
        quiet(y, 1);
        NavdatReceiver whole, holed;
        whole.configure(kRate);
        feed(whole, y);
        CHECKL(has(whole, 35, words) && whole.messageText(look(whole).messages[0].id) == std::string(words.begin(), words.end()), "the text");
        std::fill_n(y.begin() + (ptrdiff_t)(y.size() * 45 / 100), (size_t)kRate, cf32());
        holed.configure(kRate);
        feed(holed, y);
        const NavdatTelemetry g = look(holed);
        CHECKL(g.messages.size() == 1 && !g.messages[0].complete, "the text with a hole: %zu messages", g.messages.size());
        if (!g.messages.empty()) {
            const std::string s = holed.messageText(g.messages[0].id);
            CHECKL(s.starts_with("word 0 ") && s.find(" [...] ") != std::string::npos && s.size() > 5000 && s.size() < words.size(), "a hole is not marked: %zu characters", s.size());
        }
    } else if (part == 1) {            // gone for 3 s and for 15 s: the message is complete after the repeat
        for (double gap : {3., 15.}) {
            Station s(m);
            for (int i = 0; i < 2; i++) s.add({headOf(33, 1), file, false, 0});
            s.add({headOf(34, 0), other, true, 0});
            Iq x = s.all();
            const size_t at = x.size() / 5, n = (size_t)(gap * kRate);
            if (gap < 10) std::fill_n(x.begin() + (ptrdiff_t)at, n, cf32(0, 0));       // a fade: its time goes on
            else x.insert(x.begin() + (ptrdiff_t)at, n + 1777, cf32(0, 0));            // it starts again with another timing
            Noise(4).add(x, s.noise(20));
            NavdatReceiver rx;
            rx.configure(kRate);
            feed(rx, x);
            const NavdatTelemetry t = look(rx);
            CHECKL(has(rx, 33, file) && has(rx, 34, other), "gone for %.0f s: %zu messages, %d bad", gap, t.messages.size(), (int)t.packetsBad);
            CHECKL(gap > 10 || t.framesMissing >= 5, "missing %d", (int)t.framesMissing);
        }
    } else {                           // another modulation with the frames going on, then another mode
        Iq x;
        const Mis kinds[4] = {m, kind(0, 3, 6, true), kind(1, 2, 2, false), kind(2, 3, 2, true)};
        for (int i = 0; i < 4; i++) {
            Station s(kinds[i]);
            s.add({headOf(50 + i, 0), other, false, i ? 2 : 1});
            const Iq y = s.make(std::ceil((s.framesNeeded + 6) / 5) * 5);
            x.insert(x.end(), y.begin(), y.end());
            if (i == 2) quiet(x, 0.123);
        }
        quiet(x, 1);
        Noise(4).add(x, 1e-6);
        NavdatReceiver rx;
        rx.configure(kRate);
        feed(rx, x);
        for (int i = 0; i < 4; i++) CHECKL(has(rx, 50 + i, other), "change %d, %s", i, name(kinds[i]).c_str());
    }
}

static void openPoints(int part) {
    using A = Assumptions;
    std::vector<A> v(9);
    v[0].crcData = A::Crc::Zero; v[1].scrambleData = A::Scramble::PerFrame; v[2].scrambleData = A::Scramble::Off; v[2].crcData = A::Crc::Ones;
    v[3].crcSignal = A::Crc::Zero; v[4].scrambleSignal = false; v[4].tisFirst = true; v[5].cellsByCarrier = true; v[6].blocksAcrossBits = true;
    v[7].dataFillsStandardFrame = true; v[8].scrambleData = A::Scramble::PerPacket; v[8].tisHalvesMixed = true; v[8].cellsByCarrier = true;
    for (size_t i = (size_t)part; i < v.size(); i += 3) {
        Mis m = i == 8 ? kind(1, 2, 4, false) : kind(0, 3, 4, false);   // (at 10 kHz a packet is as long as a frame)
        m.tis16 = true;
        const Bytes text = textOf(6000);
        for (bool automatic : {true, false}) {
            Station s(m, v[i]);
            for (int j = 0; j < 4; j++) s.add({headOf(60, 0), text, false, 0});
            Iq x = s.all();
            Noise(3).add(x, s.noise(20));
            NavdatReceiver rx;
            rx.setAutoAssume(automatic);
            rx.configure(kRate);
            feed(rx, x);
            const NavdatTelemetry t = look(rx);
            const std::string id = v[i].describe();
            if (!automatic) { CHECKL(!has(rx, 60, text) || i == 8, "%s: makes no difference", id.c_str()); continue; }
            CHECKL(has(rx, 60, text) && rx.assumptions() == v[i] && t.assumptionsFound && t.assumptions == id && t.tisValid, "%s: found '%s', %d good", id.c_str(), t.assumptions.c_str(), (int)t.packetsGood);
        }
    }
    if (part) return;
    A a;                               // every frame with symbol 1, given by hand or not
    a.syncInEveryFrame = true;
    Station s(kind(1, 3, 2, false), a);
    const Bytes text = textOf(3000);
    s.add({headOf(61, 0), text, false, 0});
    const Iq x = s.all();
    NavdatReceiver rx;
    rx.configure(kRate);
    feed(rx, x);
    CHECKL(has(rx, 61, text), "symbol 1 in every frame");
}

static void ratesAndBlocks(int part) {
    const Bytes text = textOf(2500);
    if (part == 0) {
        for (double rate : {48000., 250000., 2400000.}) {
            Station s(kind(0, 3, 4, true), {}, rate);
            s.add({headOf(70, 0), text, false, 0});
            Iq x = s.make(s.framesNeeded + 5);
            const double off = rate > 1e5 ? 30e3 : -4000;
            turn(x, off, rate);
            x[1000] = cf32(std::numeric_limits<float>::quiet_NaN(), 0);
            NavdatReceiver rx;
            rx.configure(rate);
            rx.setSignalOffset(off);
            feed(rx, x, 65536);
            CHECKL(rx.ready() && has(rx, 70, text), "%.0f S/s", rate);
        }
        NavdatReceiver rx;
        rx.configure(8000);
        const Iq x(100);
        rx.feed(x.data(), x.size());
        CHECKL(!rx.ready(), "8 kS/s");
        return;
    }
    Station s(kind(1, 2, 4, false));
    s.add({headOf(71, 0), text, false, 1});
    Iq x = s.all();
    Noise(6).add(x, s.noise(12));
    NavdatTelemetry first;
    for (size_t block : {size_t(1), size_t(7), size_t(480), size_t(4096), size_t(65536)}) {
        NavdatReceiver rx;
        rx.configure(kRate);
        feed(rx, x, block);
        const NavdatTelemetry t = look(rx);
        CHECKL(has(rx, 71, text), "blocks of %zu", block);
        if (block == 1) { first = t; continue; }
        CHECKL(t.framesReceived == first.framesReceived && t.packetsGood == first.packetsGood && t.packetsFiller == first.packetsFiller && t.seq == first.seq && t.cfoHz == first.cfoHz && t.constellation == first.constellation, "blocks of %zu: differs", block);
    }
}

static void nothing(const char* what, const Iq& x, double rate = kRate) {
    NavdatReceiver rx;
    rx.configure(rate);
    const double c = threadCpuSecs();
    feed(rx, x);
    const double used = threadCpuSecs() - c;
    const NavdatTelemetry t = look(rx);
    CHECKL(t.messages.empty() && !t.onAir && !t.packetsGood && !t.packetsFiller && !t.misValid && !t.assumptionsFound, "%s: state %d, %d packets", what, (int)t.state, (int)t.packetsGood);
    std::lock_guard<std::mutex> lk(gate);
    printf("%s: %d frames followed, %.2f ms CPU per second\n", what, (int)t.framesReceived, used / ((double)x.size() / rate) * 1e3);
}
static void nothingThere(int part) {
    const size_t n = (size_t)(120 * kRate);
    Noise g(31);
    Iq noise(n);
    g.add(noise, 0.01);
    if (part == 0) {
        nothing("noise", noise);
        nothing("zeros", Iq(n));
        Iq c(n, cf32(1, 0));
        turn(c, 123.4);
        for (size_t i = 0; i < n; i++) c[i] += noise[i];
        nothing("carrier", c);
        Iq am = noise;
        float lp = 0;
        for (size_t i = 0; i < n; i++) { lp += 0.3f * (g.g(g.rng) - lp); am[i] += cf32(1 + 0.6f * lp * (i / 3000 % 3 ? 1.f : 0.1f), 0); }
        nothing("AM", am);
        return;
    }
    DrmTxConfig c;
    c.mode = part - 1; c.occupancy = 3;
    DrmTransmitter t(c, std::make_unique<DrmPatternSource>(1));
    Iq x;
    while (x.size() < 60 * 48000) t.superFrame(x);
    nothing(part == 1 ? "DRM mode A" : "DRM mode B", x, 48000);
}

int main() {
    std::vector<std::function<void()>> jobs;
    for (int mo = 0; mo < 3; mo++) for (int w = 0; w < 4; w++) jobs.push_back([=] { everyKind(mo, w); });
    for (int q = 2; q <= 6; q += 2) for (int r = 0; r < 2; r++) jobs.push_back([=] { sensitivity(q, r); });
    for (int i = 0; i < 3; i++) { jobs.push_back([=] { channels(i); }); jobs.push_back([=] { startsAndBreaks(i); }); jobs.push_back([=] { openPoints(i); }); jobs.push_back([=] { nothingThere(i); }); }
    for (int i = 0; i < 2; i++) jobs.push_back([=] { ratesAndBlocks(i); });
    std::atomic<size_t> next{0};
    std::vector<std::thread> pool;
    for (int i = 0; i < 4; i++) pool.emplace_back([&] { for (size_t j; (j = next++) < jobs.size();) jobs[j](); });
    for (auto& t : pool) t.join();
    printf("receiving: %.2f ms CPU per second of signal (all kinds)\n", cpuRx / secRx * 1e3);
    return testSummary("navdat rx");
}
