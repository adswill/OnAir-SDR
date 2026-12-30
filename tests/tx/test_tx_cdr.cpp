// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// CDR from the transmit settings to the receiver: what the rows of the table (tx_params.h) hold goes into a request, the request into the generator
// of the transmitter, and the CDR receiver reads the station back: name, text, country, numbers, a saved DRA+ stream bit for bit, the sound input
// on the FM programme and, with a stand-in for the user's encoder add-on, on the digital programme. Nothing is transmitted.
#include "dect2/cdr/cdr_dra_enc.h"
#include "dect2/cdr/cdr_rx.h"
#include "dect2/cdr/cdr_units.h"
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include "../cdr/cdr_dra_clip.h"
#include "../cdr/cdr_dra_ext_units.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

using Bytes = std::vector<uint8_t>;
constexpr double kRate = 2e6;

static void setEnv(const char* k, const std::string& v) {
#ifdef _WIN32
    _putenv_s(k, v.c_str());
#else
    setenv(k, v.c_str(), 1);
#endif
}

struct Settings { std::map<std::string, double> num; std::map<std::string, std::string> txt; };

// The request the panel makes from these settings
static TxRequest request(const Settings& v) {
    const TxModeSpec& m = *txModeById("cdr");
    const auto& rows = txParams(m, {});
    TxRequest r;
    r.modeId = "cdr";
    r.synth.snrDb = 200;
    r.tune.centerHz = 98.7e6;
    for (const auto& [k, x] : v.num) CHECK(txParamFind(rows, k), "no row %s", k.c_str());
    txParamsApplyNumbers(rows, v.num, r);
    for (const auto& [k, t] : v.txt) {
        const TxParamDef* d = txParamFind(rows, k);
        CHECK(d, "no row %s", k.c_str());
        if (d) txParamApply(*d, 0, t, r);
    }
    txParamsSanitize(m, {}, r);
    return r;
}

static std::unique_ptr<TxGenerator> generator(const TxRequest& r) {
    std::string err;
    auto g = makeTxGenerator(*txModeById("cdr"), r, kRate, err);
    CHECK(g, "no generator: %s", err.c_str());
    return g;
}

static CdrTelemetry receive(TxGenerator& g, CdrReceiver& rx, double seconds) {
    rx.configure(kRate);
    std::vector<cf32> x(50000);
    for (double t = 0; t < seconds; t += (double)x.size() / kRate) { g.generate(x.data(), x.size()); rx.feed(x.data(), x.size()); }
    CdrTelemetry tl;
    rx.telemetry(tl, 0);
    return tl;
}

static Bytes readFile(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    return Bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

static void format() {
    const cdr::DraFormat a = cdr::draFormat(kDraClip, sizeof kDraClip), b = cdr::draFormat(kDraExtUnits[0], sizeof kDraExtUnits[0]);
    CHECK(a.sampleRate == 24000 && a.channels == 2, "clip: %d Hz, %d channels", a.sampleRate, a.channels);
    CHECK(b.sampleRate == 24000 && b.channels == 1, "extension units: %d Hz, %d channels", b.sampleRate, b.channels);
    CHECK(cdr::draFormat(kDraClip + 1, 100).sampleRate == 0, "no frame, no format");
}

static void ownStation() {
    const auto dir = std::filesystem::temp_directory_path();
    const auto in = dir / "onair_tx_cdr_in.dra", out = dir / "onair_tx_cdr_out.dra";
    { std::ofstream f(in, std::ios::binary); f.write((const char*)kDraClip, sizeof kDraClip); }
    Settings v;
    v.txt = {{"cdr.name", "Radio Ruta 7"}, {"cdr.text", "你好，世界 / Labas rytas"}, {"cdr.country", "ltu"}, {"cdr.stream", in.string()}};
    v.num = {{"cdr.sm", 1}, {"cdr.msd", 1}, {"cdr.nid", 0xABCDE}, {"cdr.sid", 0x2345}};
    const TxRequest r = request(v);
    auto g = generator(r);
    if (!g) return;
    CHECK(r.fileNote.empty(), "own station: note \"%s\"", r.fileNote.c_str());
    CdrReceiver rx;
    CHECK(rx.saveAudioStream(0x2345, out.string()), "cannot save");
    const CdrTelemetry tl = receive(*g, rx, 7.5);
    rx.stopSaveAudioStream();
    CHECK(tl.state == 3 && tl.network == "Radio Ruta 7" && tl.country == "LTU" && tl.networkId == 0xABCDE, "own station: state %d, \"%s\" %s %llx", tl.state, tl.network.c_str(),
          tl.country.c_str(), (unsigned long long)tl.networkId);
    CHECK(tl.services.size() == 2 && tl.services[0].id == 0x2345 && tl.services[0].audio && tl.services[1].id == 0x2347 && tl.services[1].text == v.txt["cdr.text"],
          "own station: %zu services, text \"%s\"", tl.services.size(), tl.services.empty() ? "" : tl.services.back().text.c_str());
    const Bytes got = readFile(out);
    size_t first = 0;     // the receiver joins somewhere in the clip, which goes round
    const auto units = cdr::splitDraUnits(Bytes(std::begin(kDraClip), std::end(kDraClip)));
    while (first < units.size() && !(got.size() >= 340 && std::equal(units[first].begin(), units[first].end(), got.begin()))) first++;
    bool same = first < units.size() && got.size() >= sizeof kDraClip && got.size() % 340 == 0;
    for (size_t i = 0; same && i < got.size() / 340; i++) same = std::equal(units[(first + i) % units.size()].begin(), units[(first + i) % units.size()].end(), got.begin() + (std::ptrdiff_t)(i * 340));
    CHECK(same, "own station: the saved stream did not come back (%zu bytes)", got.size());
    printf("own station: \"%s\", \"%s\", %zu bytes of sound\n", tl.network.c_str(), tl.services.empty() ? "" : tl.services.back().text.c_str(), got.size());
    std::filesystem::remove(out);

    // what cannot be sent is said, and the rest goes out
    { std::ofstream f(in, std::ios::binary); f << "this is not sound"; }
    v.txt["cdr.country"] = "Lithuania";
    const TxRequest bad = request(v);
    CHECK(generator(bad) && bad.fileNote.find("three letters") != std::string::npos && bad.fileNote.find("no DRA+ sound in it") != std::string::npos, "bad input: note \"%s\"", bad.fileNote.c_str());
    std::filesystem::remove(in);
}

// How strong a tone is in the FM programme (the mean over 8 samples weakens the digital blocks)
static double fmTone(TxGenerator& g, double hz) {
    std::vector<cf32> x(400000);
    g.generate(x.data(), x.size());
    double re = 0, im = 0;
    cf32 prev(0, 0);
    int k = 0;
    for (size_t i = 100000; i + 8 <= x.size(); i += 8, k++) {
        cf32 s(0, 0);
        for (size_t j = 0; j < 8; j++) s += x[i + j];
        const double d = std::arg(s * std::conj(prev)), p = 2 * M_PI * hz * k * 8 / kRate;
        prev = s;
        re += d * std::cos(p); im += d * std::sin(p);
    }
    return std::hypot(re, im);
}

static TxRequest live(Settings v, uint64_t* pulled) {
    TxRequest r = request(v);
    r.audioSrc = 0;
    r.pullAudio = [pulled, ph = 0.0](float* st, int n) mutable {
        for (int i = 0; i < n; i++) { st[2 * i] = st[2 * i + 1] = 0.5f * (float)std::sin(ph); ph += 2 * M_PI * 5000 / 48000; }
        if (pulled) *pulled += (uint64_t)n;
        return n;
    };
    return r;
}

// Nothing set: a station with a default name and text and the test tone, never sound services filled with bytes no receiver can play
static void nothingSet() {
    setEnv("DECT2_DRAENC_PATH", (std::filesystem::temp_directory_path() / "onair_no_such_encoder").string());
    cdr::draEncRescan();
    const TxRequest r = request({});
    auto g = generator(r);
    if (!g) return;
    CHECK(r.fileNote.find("No DRA+ encoder is installed") != std::string::npos, "nothing set: note \"%s\"", r.fileNote.c_str());
    CdrReceiver rx;
    const CdrTelemetry tl = receive(*g, rx, 6);
    CHECK(tl.state == 3 && !tl.network.empty() && tl.services.size() == 1 && !tl.services[0].audio && !tl.services[0].text.empty(), "nothing set: state %d, \"%s\", %zu services", tl.state,
          tl.network.c_str(), tl.services.size());
    Settings hybrid;
    hybrid.num = {{"cdr.sm", 3}};
    const TxRequest h = request(hybrid);
    auto a = generator(h), b = generator(h);
    if (a && b) { const double tone = fmTone(*a, 1000), other = fmTone(*b, 5000); CHECK(tone > 10 * other, "nothing set, FM programme: 1 kHz %.1f, 5 kHz %.1f", tone, other); }
}

static void soundInput() {
    const TxModeSpec& m = *txModeById("cdr");
    TxRequest q;
    q.audioSrc = 0;
    CHECK(txModeNeedsAudio(m, q), "the microphone is not opened");
    q.audioSrc = 2;
    CHECK(!txModeNeedsAudio(m, q), "the test tone needs no input");

    // no encoder: the FM programme has the sound, the panel's note says what is missing
    setEnv("DECT2_DRAENC_PATH", (std::filesystem::temp_directory_path() / "onair_no_such_encoder").string());
    cdr::draEncRescan();
    Settings hybrid;
    hybrid.txt = {{"cdr.name", "Ruta"}};
    hybrid.num = {{"cdr.sm", 3}, {"cdr.msd", 1}};
    {
        const TxRequest r = live(hybrid, nullptr);
        auto g = generator(r);
        CHECK(r.fileNote.find("No DRA+ encoder is installed") != std::string::npos && r.fileNote.find("FM signal only") != std::string::npos, "no encoder: note \"%s\"", r.fileNote.c_str());
        auto g2 = generator(r);
        if (g && g2) { const double own = fmTone(*g, 5000), test = fmTone(*g2, 1000); CHECK(own > 10 * test, "FM programme: 5 kHz %.1f, 1 kHz %.1f", own, test); }
        Settings digital = hybrid;
        digital.num.erase("cdr.sm");
        const TxRequest d = live(digital, nullptr);
        CHECK(generator(d) && d.fileNote.find("no sound is sent") != std::string::npos, "digital only: note \"%s\"", d.fileNote.c_str());
    }

    // the stand-in encoder: its units carry the sample rate and the channels it was started with
    setEnv("DECT2_DRAENC_PATH", FAKE_DRAENC_GOOD);
    CHECK(cdr::draEncRescan(), "the stand-in encoder is not found");
    hybrid.num["cdr.arate"] = 2;     // 32 kHz
    hybrid.num["cdr.ach"] = 1;       // mono
    uint64_t pulled = 0;
    const TxRequest r = live(hybrid, &pulled);
    auto g = generator(r);
    if (!g) return;
    CHECK(r.fileNote.empty(), "encoder: note \"%s\"", r.fileNote.c_str());
    CdrReceiver rx;
    const auto out = std::filesystem::temp_directory_path() / "onair_tx_cdr_enc.dra";
    CHECK(rx.saveAudioStream(0x1001, out.string()), "cannot save");
    const CdrTelemetry tl = receive(*g, rx, 6);
    rx.stopSaveAudioStream();
    CHECK(tl.services.size() == 1 && tl.services[0].audio && tl.services[0].audioUnits == 20 && tl.services[0].streams.size() == 1 && tl.services[0].streams[0].sampleRate == 32000 &&
          tl.services[0].streams[0].channelsCode == 1, "encoder: %zu services", tl.services.size());
    const Bytes got = readFile(out);
    std::filesystem::remove(out);
    size_t good = 0;
    for (size_t i = 0; i + 40 <= got.size(); i += 40) good += got[i] == 0x7F && got[i + 1] == 0xFF && got[i + 6] == 32 && got[i + 7] == 1;
    CHECK(good >= 60 && good * 40 == got.size(), "encoder: %zu units in %zu bytes", good, got.size());
    // both takers get the same sound: 6 s of signal take about 6 s of it, not 12
    CHECK(pulled > 6 * 48000 && pulled < 8 * 48000, "encoder: %.2f s of sound taken for 6 s of signal", (double)pulled / 48000);
    const double taken = (double)pulled / 48000;   // the generators below take more
    auto g3 = generator(r);
    if (g3) { const double own = fmTone(*g3, 5000); auto g4 = generator(r); CHECK(g4 && own > 10 * fmTone(*g4, 1000), "FM programme beside the encoder"); }
    printf("encoder: %zu units, %.2f s of sound for 6 s\n", good, taken);
}

int main() {
    format();
    ownStation();
    nothingSet();
    soundInput();
    printf("%s\n", fails ? "FAILED" : "ok");
    return fails ? 1 : 0;
}
