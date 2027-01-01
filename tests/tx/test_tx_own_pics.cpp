// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own satellite pictures (Meteor-M LRPT, HRPT, GOES HRIT) and own ARDOP and PACTOR texts (core/src/tx/tx_own_*.cpp): made into samples by the transmitter
// and read back by the mode's own receiver. Everything is generated into memory; NOTHING is transmitted.
#include "dect2/tx/tx.h"
#include "dect2/ardop/ardop_rx.h"
#include "dect2/ardop/ardop_tel.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_tel.h"
#include "dect2/hrpt/hrpt_rx.h"
#include "dect2/hrpt/hrpt_tel.h"
#include "dect2/meteor/meteor_rx.h"
#include "dect2/meteor/meteor_tel.h"
#include "dect2/pactor/pactor_rx.h"
#include "dect2/pactor/pactor_tel.h"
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
        until = n + (size_t)(rate / 4);
        T t;
        if (rx.telemetry(t, seq)) { seq = t.seq; res = std::move(t); if (done(res)) break; }
    }
    return res;
}
static TxRequest request(const char* id) { TxRequest r; r.modeId = id; r.synth.snrDb = 99; return r; }

// A PPM of w x h: dark on the left, bright on the right
static std::string picture(const std::filesystem::path& dir, int w, int h) {
    const auto p = dir / ("onair_tx_pic_" + std::to_string(w) + "x" + std::to_string(h) + ".ppm");
    std::ofstream f(p, std::ios::binary);
    f << "P6\n" << w << " " << h << "\n255\n";
    for (int i = 0; i < w * h; i++) { const char v = (char)(i % w < w / 2 ? 40 : 210); const char px[3] = {v, v, v}; f.write(px, 3); }
    return p.string();
}

// mean of `n` pixels from p
static double mean(const uint8_t* p, int n) { double s = 0; for (int i = 0; i < n; i++) s += p[i]; return s / n; }
static bool darkBright(double l, double r) { return l > 20 && l < 70 && r > 180 && r < 235; }

static void meteorPicture(const std::filesystem::path& dir) {
    TxRequest r = request("meteor");
    r.file = picture(dir, 400, 20);   // 10 rows of 8 lines
    auto side = [](const MeteorTelemetry& t, double& l, double& q) {
        if (!t.image) return false;
        for (const auto& s : t.image->ch[0])
            if (s && s->got == 0x3FFF) { l = mean(&s->px[3 * kMeteorWidth + 100], 500); q = mean(&s->px[3 * kMeteorWidth + 900], 500); return true; }
        return false;
    };
    double l = 0, q = 0;
    const auto t = receive<MeteorReceiver, MeteorTelemetry>(r, 1e6, meteorTuning().tuneOffsetHz, 20, [&](const MeteorTelemetry& t) { return side(t, l, q); });
    CHECK(side(t, l, q) && darkBright(l, q), "Meteor: left %.0f, right %.0f, %llu frames", l, q, (unsigned long long)t.blocksOk);
}

static void hrptPicture(const std::filesystem::path& dir) {
    TxRequest r = request("hrpt");
    r.file = picture(dir, 1024, 8);   // 16 lines
    auto side = [](const HrptTelemetry& t, double& l, double& q) {
        if (!t.image) return false;
        for (const auto& line : t.image->line)
            if (line) { l = mean(&line->px[200], 500); q = mean(&line->px[1300], 500); return true; }
        return false;
    };
    double l = 0, q = 0;
    const auto t = receive<HrptReceiver, HrptTelemetry>(r, 6e6, hrptTuning().tuneOffsetHz, 8, [&](const HrptTelemetry& t) { return side(t, l, q); });
    CHECK(side(t, l, q) && darkBright(l, q), "HRPT: left %.0f, right %.0f, %llu frames", l, q, (unsigned long long)t.blocksOk);
    TxRequest fy = r;
    fy.synth.modeOpt[0] = 2;
    std::string err;
    CHECK(!makeTxGenerator(*txModeById("hrpt"), fy, 6e6, err) && !err.empty(), "HRPT: a picture on FY-3 was accepted");
}

static void goesPicture(const std::filesystem::path& dir) {
    TxRequest r = request("goes");
    r.file = picture(dir, 200, 100);
    auto side = [](const GoesTelemetry& t, double& l, double& q) {
        for (const auto& p : t.products) {
            std::lock_guard<std::mutex> lock(p->mu);
            if (!p->complete || p->w != 200 || p->h != 100) continue;
            l = mean(&p->pix[50 * 200 + 10], 80); q = mean(&p->pix[50 * 200 + 110], 80);
            return true;
        }
        return false;
    };
    double l = 0, q = 0;
    const auto t = receive<GoesReceiver, GoesTelemetry>(r, 2.5e6, 0, 12, [&](const GoesTelemetry& t) { return side(t, l, q); });
    CHECK(side(t, l, q) && darkBright(l, q), "GOES: left %.0f, right %.0f, %llu frames, %zu products", l, q, (unsigned long long)t.blocksOk, t.products.size());
}

static void texts() {
    const double rate = 250e3;
    {
        TxRequest r = request("ardop");
        r.callsign = "N0ABC"; r.grid = "KO24"; r.text = "MY OWN MESSAGE OVER ARDOP, LONG ENOUGH TO NEED A SECOND DATA FRAME 73";
        auto all = [](const ArdopTelemetry& t) { return t.text.find("FRAME 73") != std::string::npos; };
        const auto t = receive<ArdopReceiver, ArdopTelemetry>(r, rate, ardopTuning().tuneOffsetHz, 40, all);
        CHECK(t.text.find("MY OWN MESSAGE") != std::string::npos && all(t), "ARDOP received '%s'", t.text.c_str());
        bool station = false;
        for (const auto& s : t.stations) station = station || (s.call == "N0ABC" && s.locator.rfind("KO24", 0) == 0);
        CHECK(station, "ARDOP: no ID frame of N0ABC in KO24 (%zu stations)", t.stations.size());
    }
    for (const double baud : {100.0, 200.0}) {
        TxRequest r = request("pactor");
        r.text = "MY OWN LINE OVER PACTOR 73"; r.opt["pactor.baud"] = baud;
        auto all = [](const PactorTelemetry& t) { return t.text.find("PACTOR 73") != std::string::npos; };
        const auto t = receive<PactorReceiver, PactorTelemetry>(r, rate, pactorTuning().tuneOffsetHz, 40, all);
        CHECK(t.text.find("MY OWN LINE") != std::string::npos && all(t), "PACTOR %.0f received '%s'", baud, t.text.c_str());
    }
}

int main() {
    const auto dir = std::filesystem::temp_directory_path() / ("onair_tx_pics_" + std::to_string(std::hash<std::thread::id>()(std::this_thread::get_id())));
    std::filesystem::create_directories(dir);
    meteorPicture(dir);
    hrptPicture(dir);
    goesPicture(dir);
    // a file that is no picture: a reason, never another picture on the air
    const auto bad = dir / "no_picture.txt";
    { std::ofstream f(bad); f << "text"; }
    for (const char* id : {"meteor", "hrpt", "goes"}) {
        TxRequest b = request(id);
        b.file = bad.string();
        std::string err;
        CHECK(!makeTxGenerator(*txModeById(id), b, 6e6, err) && !err.empty(), "%s: a file that is no picture was accepted", id);
    }
    texts();
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails ? 1 : 0;
}
