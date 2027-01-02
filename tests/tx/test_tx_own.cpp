// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own content in the modes that could only send their built-in scene (core/src/tx/tx_own_*.cpp): what the user typed is made into samples by the transmitter
// and read back by the mode's own receiver. Everything is generated into memory; NOTHING is transmitted.
#include "dect2/tx/tx.h"
#include "dect2/fsq/fsq_rx.h"
#include "dect2/fsq/fsq_tel.h"
#include "dect2/ifkp/ifkp_rx.h"
#include "dect2/ifkp/ifkp_tel.h"
#include "dect2/mt63/mt63_rx.h"
#include "dect2/mt63/mt63_tel.h"
#include "dect2/ssdv/ssdv_proto.h"
#include "dect2/ssdv/ssdv_rx.h"
#include "dect2/ssdv/ssdv_tel.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <string>
#include <thread>
#include <vector>
using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fflush(stdout); fails++; } } while (0)

// The request's signal through receiver R for up to `secs` seconds, until done(telemetry)
template <class R, class T>
static T receive(const TxRequest& r, double rate, double tuneOffsetHz, double secs, const std::function<bool(const T&)>& done) {
    T res;
    std::string err;
    auto g = makeTxGenerator(*txModeById(r.modeId), r, rate, err);
    if (!g) { printf("%s: no generator: %s\n", r.modeId.c_str(), err.c_str()); return res; }
    R rx;
    rx.configure(rate);
    rx.setSignalOffset(-tuneOffsetHz);
    std::vector<cf32> x(65536);
    uint64_t seq = 0;
    size_t until = 0;
    for (size_t n = 0; n < (size_t)(secs * rate); n += x.size()) {
        g->generate(x.data(), x.size());
        rx.feed(x.data(), x.size());
        if (n < until) continue;
        until = n + (size_t)rate;   // look once a second of signal
        T t;
        if (rx.telemetry(t, seq)) { seq = t.seq; res = std::move(t); if (done(res)) break; }
    }
    return res;
}
static TxRequest request(const char* id) { TxRequest r; r.modeId = id; r.synth.snrDb = 99; return r; }

static void keyboard() {
    const double rate = 250e3;
    {
        TxRequest r = request("mt63");
        r.text = "HELLO FROM MY OWN STATION 73";
        r.opt["mt63.bw"] = 2000; r.opt["mt63.long"] = 0;
        const auto t = receive<Mt63Receiver, Mt63Telemetry>(r, rate, mt63Tuning().tuneOffsetHz, 40, [&](const Mt63Telemetry& t) { return t.text.find(r.text) != std::string::npos; });
        CHECK(t.text.find(r.text) != std::string::npos, "MT63 received '%s'", t.text.c_str());
        CHECK(t.text.find("LY2ABC") == std::string::npos, "MT63: the built-in text is still there");
    }
    {
        TxRequest r = request("fsq");
        r.callsign = "N0ABC"; r.text = "my own line 73"; r.opt["fsq.speed"] = 4;
        const auto t = receive<FsqReceiver, FsqTelemetry>(r, rate, fsqTuning().tuneOffsetHz, 40, [&](const FsqTelemetry& t) { return t.text.find(r.text) != std::string::npos; });
        CHECK(t.text.find(r.text) != std::string::npos && t.text.find("n0abc:") != std::string::npos, "FSQ received '%s'", t.text.c_str());
    }
    {
        TxRequest r = request("ifkp");
        r.text = "my own line 73"; r.opt["ifkp.speed"] = 2;
        const auto t = receive<IfkpReceiver, IfkpTelemetry>(r, rate, ifkpTuning().tuneOffsetHz, 40, [&](const IfkpTelemetry& t) { return t.text.find(r.text) != std::string::npos; });
        CHECK(t.text.find(r.text) != std::string::npos, "IFKP received '%s'", t.text.c_str());
    }
}

// A PPM of w x h: red on the left, blue on the right
static std::string picture(const std::filesystem::path& dir, int w, int h) {
    const auto p = dir / "onair_tx_own.ppm";
    std::ofstream f(p, std::ios::binary);
    f << "P6\n" << w << " " << h << "\n255\n";
    for (int i = 0; i < w * h; i++) { const bool left = i % w < w / 2; const char px[3] = {(char)(left ? 220 : 20), 30, (char)(left ? 20 : 220)}; f.write(px, 3); }
    return p.string();
}

static void pictures() {
    const auto dir = std::filesystem::temp_directory_path() / ("onair_tx_own_" + std::to_string(std::hash<std::thread::id>()(std::this_thread::get_id())));
    std::filesystem::create_directories(dir);
    TxRequest r = request("ssdv");
    r.callsign = "n0abc"; r.file = picture(dir, 400, 300);
    r.opt["ssdv.width"] = 160; r.opt["ssdv.baud"] = 9600; r.opt["ssdv.image"] = 42;
    const double rate = 1e6;   // the least its tuning asks for
    auto whole = [](const SsdvTelemetry& t) { for (const auto& im : t.images) if (im.complete) return true; return false; };
    const auto t = receive<SsdvReceiver, SsdvTelemetry>(r, rate, ssdvTuning().tuneOffsetHz, 30, whole);
    bool ok = false;
    for (const auto& im : t.images) {
        if (!im.complete || !im.jpeg) continue;
        ssdv::Rgb p;
        CHECK(ssdv::decodeJpeg(im.jpeg->data(), im.jpeg->size(), p) && p.w == 160 && p.h == 128, "SSDV picture %d x %d", p.w, p.h);
        CHECK(im.call == "N0ABC" && im.imageId == 42, "SSDV from '%s', picture %d", im.call.c_str(), im.imageId);
        if (p.rgb.empty()) continue;
        const uint8_t* l = &p.rgb[(size_t)(64 * 160 + 30) * 3]; const uint8_t* q = &p.rgb[(size_t)(64 * 160 + 130) * 3];
        ok = l[0] > 150 && l[2] < 90 && q[0] < 90 && q[2] > 150;
    }
    CHECK(ok, "SSDV: the user's picture came back (%zu pictures)", t.images.size());
    // a file that is no picture: a reason, never another picture on the air; the same for SSTV
    const auto bad = dir / "no_picture.txt";
    { std::ofstream f(bad); f << "text"; }
    for (const char* id : {"ssdv", "sstv"}) {
        TxRequest b = request(id);
        b.callsign = "N0ABC"; b.file = bad.string();
        std::string err;
        CHECK(!makeTxGenerator(*txModeById(id), b, 1e6, err) && !err.empty(), "%s: a file that is no picture was accepted", id);
    }
    TxRequest s = request("sstv");
    s.file = r.file;
    std::string err;
    CHECK(makeTxGenerator(*txModeById("sstv"), s, 1e6, err) != nullptr, "SSTV: %s", err.c_str());
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

int main() {
    keyboard();
    pictures();
    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails ? 1 : 0;
}
