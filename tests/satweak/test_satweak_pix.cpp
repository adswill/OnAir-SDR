// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Pictures from the downlinks with no error correction (FY-2 S-VISSR, GOES GVAR, GOES sensor data) at weak signals: how many scan lines arrive and
// how close they are to what was sent, through a receiver with a tuning error, drift, phase noise and a clock error.
// Without ONAIR_SATWEAK_BENCH it checks one weak level per downlink; with it, it prints the whole table (every Es/N0 and condition,
// and the receiver's share of real time) and checks nothing.
#include "satweak_scene.h"
#include "dect2/fygeo/fygeo_gen.h"
#include "dect2/fygeo/fygeo_proto.h"
#include "dect2/fygeo/fygeo_rx.h"
#include "dect2/fygeo/fygeo_tel.h"
#include "dect2/sd3/sd3_gen.h"
#include "dect2/sd3/sd3_goessd.h"
#include "dect2/sd3/sd3_proto.h"
#include "dect2/sd3/sd3_rx.h"
#include "dect2/wxsat/wxsat_tel.h"
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <string>

using namespace dect2;
using namespace dect2::sd3;
using namespace satweak_test;

struct Cond { const char* name; double cfoHz, driftHzPerS, linewidthHz, clockPpm; };
static const Cond kClean{"clean", 0, 0, 0, 0};
static const Cond kRough{"rough (11 kHz, 30 Hz/s, 20 Hz PN, 25 ppm)", 11000, 30, 20, 25};
static const Cond kOff{"off-centre (+170 kHz, -15 Hz/s, -25 ppm)", 170000, -15, 10, -25};

static int fails = 0;
static double rxBusy = 0, rxSignal = 0;   // seconds spent in the receiver, and seconds of signal it was given
struct Busy {
    std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    ~Busy() { rxBusy += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }
};
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

// ---------------------------------------------------------------- FY-2 S-VISSR
constexpr int kFirst = 1200;

static float fyValue(int ch, float x, float y) { return scene(x, y, fygeo::kSvissrIrWidth, ch); }

static void fyPicture(int line, uint8_t* a, uint8_t* b, uint8_t* c, uint8_t* d, uint8_t* vis) {
    uint8_t* ir[4] = {a, b, c, d};
    for (int k = 0; k < 4; k++)
        for (int x = 0; x < fygeo::kSvissrIrWidth; x++) ir[k][x] = (uint8_t)std::lround(fyValue(k, (float)x, (float)line) * 255);
    for (int r = 0; r < 4; r++)
        for (int x = 0; x < fygeo::kSvissrVisWidth; x++)
            vis[(size_t)r * fygeo::kSvissrVisWidth + x] = (uint8_t)std::lround(fyValue(0, x * 0.25f, line + r * 0.25f) * 255);
}

struct FyResult { Score ir, vis; uint64_t frames = 0; };

static FyResult runFy(double esn0, const Cond& c, int lines) {
    const double rate = 2.4e6;
    SvissrGenConfig g;
    g.rate = rate; g.snrDb = esn0; g.cfoHz = c.cfoHz; g.sroPpm = c.clockPpm;
    // the generator starts its lines over after g.lines: it gets more than are fed, so the frame the end of the test cuts off is not a scored one
    g.firstLine = kFirst; g.lines = lines + 4; g.picture = fyPicture;
    SvissrGenerator gen(g);
    FygeoReceiver rx;
    rx.setLink(kFy2Svissr);
    rx.setBlocking(true);
    rx.configure(rate);
    Impair imp;
    imp.rate = rate; imp.driftHzPerS = c.driftHzPerS; imp.linewidthHz = c.linewidthHz;
    // half a second to settle, then `lines` whole frames, and a little more so that the last one is out of the receiver
    const double frameSec = (fygeo::kSvissrPreamble + fygeo::kSvissrFrameBits) / 660e3;
    const size_t total = (size_t)(rate * (frameSec * lines + 0.15));
    std::vector<cf32> buf(65536);
    for (size_t at = 0; at < total;) {
        const size_t n = std::min(buf.size(), total - at);
        gen.generate(buf.data(), n);
        imp.apply(buf.data(), n);
        { Busy b; rx.feed(buf.data(), n); }
        at += n;
    }
    rxSignal += (double)total / rate;
    // silence until the receiver has reported again, so that the last line is in what it reports
    std::fill(buf.begin(), buf.end(), cf32(0, 0));
    for (int i = 0; i < 20; i++) rx.feed(buf.data(), buf.size());
    FygeoTelemetry t;
    rx.telemetry(t, 0);
    FyResult r;
    r.frames = t.blocksOk;
    r.ir.wanted = r.vis.wanted = lines;
    for (const auto& p : t.products) {
        std::lock_guard<std::mutex> lk(p->mu);
        const bool isIr = p->name.find("IR1") != std::string::npos, isVis = p->name.find("VIS") != std::string::npos;
        if (isIr)
            for (int y = kFirst; y < kFirst + lines && y < p->h; y++) {
                if (!p->rowDone[(size_t)y]) continue;
                std::vector<uint8_t> truth((size_t)fygeo::kSvissrIrWidth);
                for (int x = 0; x < fygeo::kSvissrIrWidth; x++) truth[(size_t)x] = (uint8_t)std::lround(fyValue(0, (float)x, (float)y) * 255);
                r.ir.add(p->pix.data() + (size_t)y * p->w, truth);
            }
        if (isVis)
            for (int y = 2 * kFirst; y < 2 * (kFirst + lines) && y < p->h; y++) {
                if (!p->rowDone[(size_t)y]) continue;
                std::vector<uint8_t> truth((size_t)p->w);
                const int line = y / 2, r0 = 2 * (y % 2);
                for (int x = 0; x < p->w; x++) {
                    double s = 0;
                    for (int dy = 0; dy < 2; dy++)
                        for (int dx = 0; dx < 2; dx++) s += std::lround(fyValue(0, (2 * x + dx) * 0.25f, line + (r0 + dy) * 0.25f) * 255);
                    truth[(size_t)x] = (uint8_t)std::lround(s / 4);
                }
                r.vis.add(p->pix.data() + (size_t)y * p->w, truth);
            }
    }
    return r;
}

// ---------------------------------------------------------------- GOES GVAR
constexpr int kGvarRow0 = 600;   // where in the disc the test scan lines lie

static uint16_t gvarPicture(int ch, int y, int x) {
    if (ch == 4) return (uint16_t)std::lround(scene(x * 0.25f, kGvarRow0 + y * 0.25f, kGvarIrWidth, 0) * 1023);
    return (uint16_t)std::lround(scene((float)x, kGvarRow0 + y * 0.5f, kGvarIrWidth, ch) * 1023);
}

struct GvarResult { Score ir, vis; uint64_t blocksOk = 0, blocksBad = 0; std::string log; };

static GvarResult runGvar(double esn0, const Cond& c, int scans) {
    const double rate = 6e6;
    Sd3GenConfig g;
    g.profile = kSd3Gvar; g.rate = rate; g.snrDb = esn0; g.cfoHz = c.cfoHz; g.driftHzPerS = c.driftHzPerS; g.clockPpm = c.clockPpm;
    g.gvarPicture = gvarPicture;
    Sd3Generator gen(g);
    Sd3Receiver rx(kSd3Gvar);
    rx.setBlocking(true);
    rx.configure(rate);
    Impair imp;
    imp.rate = rate; imp.linewidthHz = c.linewidthHz;
    const double blockSec = (kGvarPreambleBits - 64 + kGvarBytes * 8) / 2.11e6;
    const size_t total = (size_t)(rate * (blockSec * 12 * scans + 0.05));
    std::vector<cf32> buf(65536);
    for (size_t at = 0; at < total;) {
        const size_t n = std::min(buf.size(), total - at);
        gen.generate(buf.data(), n);
        imp.apply(buf.data(), n);
        { Busy b; rx.feed(buf.data(), n); }
        at += n;
    }
    rxSignal += (double)total / rate;
    rx.flush();
    Sd3Telemetry t;
    rx.telemetry(t, ~0ull);
    GvarResult r;
    r.blocksOk = t.blocksOk;
    r.blocksBad = t.blocksBad;
    r.ir.wanted = scans;
    r.vis.wanted = 2 * scans;
    if (t.image2)
        for (int s = 0; s < scans && s < (int)t.image2->line.size(); s++) {
            const auto& ln = t.image2->line[(size_t)s];
            if (!ln) continue;
            std::vector<uint8_t> truth((size_t)kGvarIrWidth / 2);
            for (int i = 0; i < kGvarIrWidth / 2; i++) {   // the reduced picture: 2 x 2 pixels averaged
                int sum = 0;
                for (int dy = 0; dy < 2; dy++)
                    for (int dx = 0; dx < 2; dx++) sum += gvarPicture(0, s * 2 + dy, i * 2 + dx);
                truth[(size_t)i] = (uint8_t)std::min(255, (sum + 8) / 16);
            }
            r.ir.add(ln->px.data(), truth);
            Score one;
            one.add(ln->px.data(), truth);
            r.log += " scan" + std::to_string(s) + "=" + std::to_string((int)std::lround(one.psnr()));
        }
    r.log += " | blocks (id, + header check passed):";
    for (const auto& f : t.frames)
        if (f.hex.size() >= 18) r.log += " " + f.hex.substr(16, 2) + (f.rsOk ? "+" : "-");
    if (t.image)
        for (int y = 0; y < 2 * scans && y < (int)t.image->line.size(); y++) {
            const auto& ln = t.image->line[(size_t)y];
            if (!ln) continue;
            std::vector<uint8_t> truth((size_t)kGvarIrWidth);
            const int scan = y / 2, l0 = 4 * (y % 2);
            for (int i = 0; i < kGvarIrWidth; i++) {
                double s = 0;
                for (int dy = 0; dy < 4; dy++)
                    for (int dx = 0; dx < 4; dx++) s += gvarPicture(4, scan * 8 + l0 + dy, i * 4 + dx);
                truth[(size_t)i] = (uint8_t)std::min(255.0, s / 16 / 4);
            }
            r.vis.add(ln->px.data(), truth);
        }
    return r;
}

// ---------------------------------------------------------------- GOES sensor data
static uint16_t sdPicture(int ch, int y, int x) {
    if (ch == 4) return (uint16_t)std::lround(scene(x * 0.25f, kGvarRow0 + y * 0.25f, kGvarIrWidth, 0) * 1023);
    return (uint16_t)std::lround(scene((float)x, kGvarRow0 + y * 0.5f, kGvarIrWidth, ch) * 1023);
}

// The receiver joins during the first scan, which it leaves out: `scans` whole scans follow, going west and east by turns.
static GvarResult runSd(double esn0, const Cond& c, int scans) {
    const double rate = 6e6;
    Sd3GenConfig g;
    g.profile = kSd3GoesSd; g.rate = rate; g.snrDb = esn0; g.cfoHz = c.cfoHz; g.driftHzPerS = c.driftHzPerS; g.clockPpm = c.clockPpm;
    g.gvarPicture = sdPicture;
    Sd3Generator gen(g);
    Sd3Receiver rx(kSd3GoesSd);
    rx.setBlocking(true);
    rx.configure(rate);
    Impair imp;
    imp.rate = rate; imp.linewidthHz = c.linewidthHz;
    const double scanSec = (sd3::kSdLastIr + 1 + 41) * (double)sd3::kSdFrameBits / 2.621e6;
    const size_t total = (size_t)(rate * (scanSec * (scans + 1) + 0.1));
    std::vector<cf32> buf(65536);
    for (size_t at = 0; at < total;) {
        const size_t n = std::min(buf.size(), total - at);
        gen.generate(buf.data(), n);
        imp.apply(buf.data(), n);
        { Busy b; rx.feed(buf.data(), n); }
        at += n;
    }
    rxSignal += (double)total / rate;
    rx.flush();
    Sd3Telemetry t;
    rx.telemetry(t, ~0ull);
    GvarResult r;
    r.blocksOk = t.blocksOk;
    r.ir.wanted = scans;
    r.vis.wanted = 2 * scans;
    const int ir = (sd3::kSdLastIr + 1) / 2;
    if (t.image2)
        for (int s = 0; s < scans && s < (int)t.image2->line.size(); s++) {
            const auto& ln = t.image2->line[(size_t)s];
            if (!ln) continue;
            std::vector<uint8_t> truth((size_t)ir);
            for (int i = 0; i < ir; i++) {
                int sum = 0;
                for (int dy = 0; dy < 2; dy++)
                    for (int dx = 0; dx < 2; dx++) sum += sdPicture(0, (s + 1) * 2 + dy, i * 2 + dx);
                truth[(size_t)i] = (uint8_t)std::min(255, (sum + 8) / 16);
            }
            r.ir.add(ln->px.data(), truth);
        }
    if (t.image)
        for (int y = 0; y < 2 * scans && y < (int)t.image->line.size(); y++) {
            const auto& ln = t.image->line[(size_t)y];
            if (!ln) continue;
            std::vector<uint8_t> truth((size_t)sd3::kSdLastIr + 1);
            const int scan = y / 2 + 1, l0 = 4 * (y % 2);
            for (int i = 0; i <= sd3::kSdLastIr; i++) {
                double s = 0;
                for (int dy = 0; dy < 4; dy++)
                    for (int dx = 0; dx < 4; dx++) s += sdPicture(4, scan * 8 + l0 + dy, i * 4 + dx);
                truth[(size_t)i] = (uint8_t)std::min(255.0, s / 16 / 4);
            }
            r.vis.add(ln->px.data(), truth);
        }
    return r;
}

static void busyRow(const char* name) {
    printf("%s: the receiver used %.0f %% of one core at real time\n", name, rxSignal > 0 ? 100 * rxBusy / rxSignal : 0.0);
    rxBusy = rxSignal = 0;
}
static void sdRow(double esn0, const Cond& c, const GvarResult& r) {
    printf("SD       Es/N0 %5.1f dB  %-44s IR rows %3d/%-3d PSNR %5.1f dB   VIS rows %3d PSNR %5.1f dB  (frames %llu)\n", esn0, c.name, r.ir.rows, r.ir.wanted, r.ir.psnr(),
           r.vis.rows, r.vis.psnr(), (unsigned long long)r.blocksOk);
    fflush(stdout);
}

static void fyRow(double esn0, const Cond& c, const FyResult& r) {
    printf("S-VISSR  Es/N0 %5.1f dB  %-44s IR rows %3d/%-3d PSNR %5.1f dB   VIS rows %3d PSNR %5.1f dB\n", esn0, c.name, r.ir.rows, r.ir.wanted, r.ir.psnr(), r.vis.rows, r.vis.psnr());
    fflush(stdout);
}
static void gvarRow(double esn0, const Cond& c, const GvarResult& r) {
    printf("GVAR     Es/N0 %5.1f dB  %-44s IR rows %3d/%-3d PSNR %5.1f dB   VIS rows %3d PSNR %5.1f dB  (blocks %llu ok %llu bad)\n", esn0, c.name, r.ir.rows, r.ir.wanted, r.ir.psnr(),
           r.vis.rows, r.vis.psnr(), (unsigned long long)r.blocksOk, (unsigned long long)r.blocksBad);
    fflush(stdout);
}

int main() {
    const bool bench = std::getenv("ONAIR_SATWEAK_BENCH") != nullptr;
    if (bench) {
        for (const Cond& c : {kClean, kRough, kOff})
            for (double e : {-6.0, -4.0, -2.0, 0.0, 2.0, 3.0, 5.0, 8.0, 12.0}) fyRow(e, c, runFy(e, c, 14));
        busyRow("S-VISSR");
        for (const Cond& c : {kClean, kRough, kOff})
            for (double e : {-4.0, -2.0, 0.0, 2.0, 3.0, 5.0, 8.0, 12.0}) gvarRow(e, c, runGvar(e, c, 5));
        busyRow("GVAR");
        for (const Cond& c : {kClean, kRough, kOff})
            for (double e : {-4.0, -2.0, 0.0, 2.0, 3.0, 5.0, 8.0}) sdRow(e, c, runSd(e, c, 2));
        busyRow("SD");
        return 0;
    }
    {
        const FyResult r = runFy(5.0, kRough, 10);
        fyRow(5.0, kRough, r);
        CHECK(r.ir.rows >= 7 && r.ir.psnr() >= 18, "S-VISSR: %d of %d rows, %.1f dB", r.ir.rows, r.ir.wanted, r.ir.psnr());
        busyRow("S-VISSR");
    }
    {
        const GvarResult r = runGvar(8.0, kRough, 4);
        gvarRow(8.0, kRough, r);
        CHECK(r.ir.rows >= 4 && r.ir.psnr() >= 30, "GVAR: %d of %d rows, %.1f dB", r.ir.rows, r.ir.wanted, r.ir.psnr());
        CHECK(r.blocksOk >= 40 && r.blocksOk <= 52, "GVAR: %llu blocks of 48 sent", (unsigned long long)r.blocksOk);
        CHECK(r.vis.rows >= 7 && r.vis.psnr() >= 28, "GVAR visible: %d rows, %.1f dB", r.vis.rows, r.vis.psnr());
        busyRow("GVAR");
    }
    {
        const GvarResult r = runGvar(5.0, kRough, 5);
        gvarRow(5.0, kRough, r);
        printf("GVAR 5 dB infrared PSNR by scan:%s\n", r.log.c_str());
    }
    {
        const GvarResult r = runSd(3.0, kRough, 2);
        sdRow(3.0, kRough, r);
        CHECK(r.ir.rows == 2 && r.ir.psnr() >= 25, "SD: %d of 2 rows, %.1f dB", r.ir.rows, r.ir.psnr());
        busyRow("SD");
    }
    return fails ? 1 : 0;
}
