// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The CDR generator with the user's own station -> receiver: the text, the network name, country and id and every audio unit must come back
// bit for bit, in an all-digital and in a hybrid mode with the user's FM sound. Also the splitter for saved streams, and content that does not fit.
#include "dect2/cdr/cdr_gen.h"
#include "dect2/cdr/cdr_rx.h"
#include "dect2/cdr/cdr_units.h"
#include "cdr_dra_clip.h"
#include "cdr_dra_ext_units.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

using Bytes = std::vector<uint8_t>;
constexpr double kRate = 2e6;

static std::vector<Bytes> clipUnits() { return cdr::splitDraUnits(Bytes(std::begin(kDraClip), std::end(kDraClip))); }

static std::function<bool(Bytes&)> loopOf(const std::vector<Bytes>& units) {
    return [units, i = size_t(0)](Bytes& u) mutable { u = units[i++ % units.size()]; return true; };
}

static void feed(ModeSynth& tx, CdrReceiver& rx, double seconds) {
    std::vector<cf32> x(50000);
    for (double t = 0; t < seconds; t += (double)x.size() / kRate) {
        tx.generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
    }
}

static void splitter() {
    const Bytes clip(std::begin(kDraClip), std::end(kDraClip));
    const auto a = cdr::splitDraUnits(clip);
    bool same = a.size() == 70;
    for (size_t i = 0; i < a.size() && same; i++) same = a[i] == Bytes(clip.begin() + (long)(i * 340), clip.begin() + (long)((i + 1) * 340));
    CHECK(same, "splitter: clip, %zu units", a.size());

    Bytes ext;
    for (const auto& u : kDraExtUnits) ext.insert(ext.end(), std::begin(u), std::end(u));
    const auto b = cdr::splitDraUnits(ext);
    same = b.size() == 48;
    for (size_t i = 0; i < b.size() && same; i++) same = b[i] == Bytes(std::begin(kDraExtUnits[i]), std::end(kDraExtUnits[i]));
    CHECK(same, "splitter: units with extension bytes, %zu units", b.size());

    // units of different lengths (2, 5, 8 or 11 extension bytes fewer), which only the chain of headers can separate, then a cut one
    std::vector<Bytes> want;
    Bytes var;
    for (size_t i = 0; i < 48; i++) {
        const uint8_t* p = kDraExtUnits[i];
        size_t len = 160 - 2 - 3 * (i * i % 7 % 4);
        len = std::max(len, cdr::draFrameBytes(p, 160));
        want.emplace_back(p, p + len);
        var.insert(var.end(), p, p + len);
    }
    var.insert(var.end(), kDraExtUnits[0], kDraExtUnits[0] + 100);
    CHECK(cdr::splitDraUnits(var) == want, "splitter: units of different lengths");
    CHECK(cdr::splitDraUnits({}).empty() && cdr::splitDraUnits(Bytes(5000, 0x7F)).empty(), "splitter: no frames");
}

static CdrTxConfig station(int tm, int sm, int mod, int rate) {
    CdrTxConfig c;
    c.tm = tm; c.sm = sm; c.msdMod = mod; c.rate = rate;
    c.ownContent = true;
    c.network = "Radio Ruta 7";
    c.country = "LTU";
    c.networkId = 0x2ABCDEF01ull;
    c.text = "你好，世界。這是我的電台 / My own station";
    return c;
}

static void loop(const char* name, CdrTxConfig c, bool fm) {
    const auto units = clipUnits();
    c.audioUnits = loopOf(units);
    c.audioRate = 24000;
    c.audioChannels = 2;
    if (fm) c.fmAudio = [ph = 0.0](float* s, int n) mutable {
        for (int i = 0; i < n; i++) { s[2 * i] = s[2 * i + 1] = 0.5f * (float)std::sin(ph); ph += 2 * M_PI * 5000 / 48000; }
    };
    SynthConfig sc;
    sc.snrDb = 32;
    sc.cfoHz = 700;
    auto tx = makeCdrStation(c, sc, kRate);
    CHECK(tx != nullptr, "%s: no station", name);
    if (!tx) return;
    CHECK(tx->note().empty(), "%s: note \"%s\"", name, tx->note().c_str());
    CdrReceiver rx;
    rx.configure(kRate);
    const auto path = std::filesystem::temp_directory_path() / (std::string("onair_cdr_transmit_") + (fm ? "hybrid" : "digital") + ".dra");
    CHECK(rx.saveAudioStream(c.serviceA, path.string()), "%s: cannot save", name);
    feed(*tx, rx, 7.5);
    rx.stopSaveAudioStream();
    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    CHECK(tl.state == 3 && tl.blocksBad == 0 && tl.sdcBad == 0 && tl.tablesBad == 0 && tl.muxBad == 0, "%s: state %d, %llu bad blocks", name, tl.state, (unsigned long long)tl.blocksBad);
    const int before = fails;
    CHECK(tl.network == c.network && tl.country == c.country && tl.networkId == c.networkId, "%s: network \"%s\" %s %llx", name, tl.network.c_str(), tl.country.c_str(), (unsigned long long)tl.networkId);
    CHECK(tl.services.size() == 2, "%s: %zu services", name, tl.services.size());
    if (tl.services.size() == 2) {
        const auto &a = tl.services[0], &t = tl.services[1];
        CHECK(a.id == c.serviceA && a.audio && a.audioUnits == 15 && a.audioBytes == 15 * 340 && a.streams.size() == 1 && a.streams[0].sampleRate == 24000 &&
              a.streams[0].channelsCode == 2 && a.streams[0].algo == 0, "%s: sound service", name);
        CHECK(t.id == c.serviceText && t.data && t.text == c.text, "%s: text \"%s\"", name, t.text.c_str());
    }
    if (fails == before) printf("%s: text, name, country and id ok (capacity %d bytes)\n", name, tx->plan().capacityBytes);

    // The receiver joins at some logical frame: the saved bytes are the looped units from there on, without a gap
    std::ifstream f(path, std::ios::binary);
    const Bytes got((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    f.close();
    std::filesystem::remove(path);
    size_t first = 0;
    while (first < units.size() && !(got.size() >= 340 && std::equal(units[first].begin(), units[first].end(), got.begin()))) first++;
    bool exact = first < units.size() && got.size() % 340 == 0 && got.size() / 340 >= units.size();
    for (size_t i = 0; i < got.size() / 340 && exact; i++) {
        const Bytes& u = units[(first + i) % units.size()];
        exact = std::equal(u.begin(), u.end(), got.begin() + (long)(i * 340));
    }
    CHECK(exact, "%s: the sound units differ (%zu bytes, first unit %zu)", name, got.size(), first);
    if (exact) printf("%s: clip bit-exact, %zu units\n", name, got.size() / 340);
}

// The user's 5 kHz tone is in the FM programme of the hybrid mode, the test signal's 1 kHz tone is not
static void fmProgramme() {
    CdrTxConfig c = station(1, 10, cdr::kQpsk, 3);
    c.fmAudio = [ph = 0.0](float* s, int n) mutable {
        for (int i = 0; i < n; i++) { s[2 * i] = s[2 * i + 1] = 0.5f * (float)std::sin(ph); ph += 2 * M_PI * 5000 / 48000; }
    };
    SynthConfig sc;
    sc.snrDb = 200;
    auto tx = makeCdrStation(c, sc, kRate);
    std::vector<cf32> x(400000);
    tx->generate(x.data(), x.size());
    double re[2] = {}, im[2] = {};
    const double freq[2] = {5000, 1000};
    cf32 prev(0, 0);
    int k = 0;
    for (size_t i = 100000; i + 8 <= x.size(); i += 8, k++) {        // 8 samples averaged: 250 kHz, the digital blocks are weakened
        cf32 s(0, 0);
        for (size_t j = 0; j < 8; j++) s += x[i + j];
        const double d = std::arg(s * std::conj(prev));
        prev = s;
        for (int t = 0; t < 2; t++) { const double p = 2 * M_PI * freq[t] * k * 8 / kRate; re[t] += d * std::cos(p); im[t] += d * std::sin(p); }
    }
    const double own = std::hypot(re[0], im[0]), test = std::hypot(re[1], im[1]);
    CHECK(own > 10 * test, "FM programme: 5 kHz %.1f, 1 kHz %.1f", own, test);
}

static void limits() {
    // far too much text and name: cut, and the frames still decode
    CdrTxConfig c = station(1, 1, cdr::kQpsk, 0);
    c.network.assign(400, 'N');
    c.text.clear();
    for (int i = 0; i < 5000; i++) c.text += "廣播";
    SynthConfig sc;
    sc.snrDb = 30;
    auto tx = makeCdrStation(c, sc, kRate);
    CHECK(tx->note().find("text is cut") != std::string::npos && tx->note().find("name is cut") != std::string::npos, "oversized: note \"%s\"", tx->note().c_str());
    CdrReceiver rx;
    rx.configure(kRate);
    feed(*tx, rx, 4);
    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    const std::string& sent = tx->plan().text;
    CHECK(tl.state == 3 && tl.tablesBad == 0 && tl.sdcBad == 0 && tl.muxOk > 0 && tl.muxBad == 0, "oversized: state %d", tl.state);
    CHECK(!tl.network.empty() && c.network.compare(0, tl.network.size(), tl.network) == 0, "oversized: name of %zu", tl.network.size());
    CHECK(tl.services.size() == 1 && tl.services[0].text == sent && !sent.empty() && sent.size() % 3 == 0 && c.text.compare(0, sent.size(), sent) == 0,
          "oversized: text of %zu bytes", sent.size());
    printf("oversized: %s\n", tx->note().c_str());

    // sound that does not fit is left out whole, the text stays
    CdrTxConfig d = station(1, 1, cdr::kQpsk, 0);
    d.audioUnits = loopOf(clipUnits());
    CdrTransmitter t(d);
    CHECK(t.ok() && !t.plan().audio && t.note().find("sound is left out") != std::string::npos, "sound too big: note \"%s\"", t.note().c_str());
    CHECK(t.plan().smct.frames[0].services == std::vector<uint16_t>{d.serviceText} && t.plan().text == d.text, "sound too big: services");
    printf("sound too big: %s\n", t.note().c_str());

    // 44.1 kHz has no whole number of units per frame: the count over 20 s is that of the sample rate, 20.48 * 44100 / 1024 = 882
    CdrTxConfig e = station(1, 2, cdr::k64Qam, 3);
    int asked = 0;
    e.audioRate = 44100;
    e.audioUnits = [&asked](Bytes& u) { asked++; u.assign(64, 0x11); return true; };
    CdrTransmitter t2(e);
    std::vector<cf32> sf;
    for (int i = 0; i < 16 * 8; i++) t2.nextSubframe(sf);            // 8 super frames of 4 logical frames, 20.48 s
    CHECK(asked == 882 && t2.note().empty(), "44.1 kHz: %d units", asked);
}

int main() {
    splitter();
    loop("all digital 2/2 64QAM 3/4", station(2, 2, cdr::k64Qam, 3), false);
    loop("hybrid 1/10 16QAM 3/4", station(1, 10, cdr::k16Qam, 3), true);
    fmProgramme();
    limits();
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
