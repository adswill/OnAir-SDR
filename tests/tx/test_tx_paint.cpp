// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting (tx_paint.h), in memory: the waterfall of the signal shows the picture, the signal stays in its band and under its peak,
// a bright column is one steady carrier, and a picture goes into a file without a radio.
#include "dect2/dsp/fftutil.h"
#include "dect2/tx/tx_paint.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

using namespace dect2;

static int fails = 0;
template <class... A> static void failed(const char* file, int line, const A&... a) {
    fails++;
    std::cout << "FAIL " << file << ":" << line << ":";
    ((std::cout << " " << a), ...);
    std::cout << std::endl;
}
#define CHECK(c, ...) do { if (!(c)) failed(__FILE__, __LINE__, __VA_ARGS__); } while (0)

// A picture with no symmetry: a bright block top left, a bar bottom right, a grey band in the middle.
static PaintImage card(int w, int h) {
    PaintImage p;
    p.w = w; p.h = h; p.px.assign((size_t)w * h, 0.f);
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
            float v = 0;
            if (y < h / 3 && x < w / 3) v = 1;
            else if (y >= 2 * h / 3 && x >= w / 2 && x < 9 * w / 10) v = 1;
            else if (y >= h / 3 && y < 2 * h / 3 && x >= w / 4 && x < 3 * w / 4) v = 0.5f;
            p.px[(size_t)y * w + x] = v;
        }
    return p;
}

static std::vector<cf32> make(const PaintImage& img, const PaintSettings& s, std::string* why = nullptr) {
    std::string err;
    auto g = makePaintGenerator(img, s, err);
    if (why) *why = err;
    std::vector<cf32> out;
    if (!g) return out;
    std::vector<cf32> b(4096);
    for (int guard = 0; !g->finished() && guard < 100000; guard++) {
        g->generate(b.data(), b.size());
        out.insert(out.end(), b.begin(), b.end());
    }
    return out;
}

// How alike two pictures are: 1 the same, 0 unrelated (correlation of the brightness).
static double alike(const PaintImage& a, const PaintImage& b) {
    if (a.w != b.w || a.h != b.h || a.px.empty()) return -2;
    double ma = 0, mb = 0;
    for (size_t i = 0; i < a.px.size(); i++) { ma += a.px[i]; mb += b.px[i]; }
    ma /= a.px.size(); mb /= b.px.size();
    double sab = 0, saa = 0, sbb = 0;
    for (size_t i = 0; i < a.px.size(); i++) { const double x = a.px[i] - ma, y = b.px[i] - mb; sab += x * y; saa += x * x; sbb += y * y; }
    return saa > 0 && sbb > 0 ? sab / std::sqrt(saa * sbb) : 0;
}

static PaintImage flipRows(const PaintImage& a) {
    PaintImage o = a;
    for (int y = 0; y < a.h; y++) std::copy(a.px.begin() + (size_t)y * a.w, a.px.begin() + (size_t)(y + 1) * a.w, o.px.begin() + (size_t)(a.h - 1 - y) * a.w);
    return o;
}
static PaintImage flipCols(const PaintImage& a) {
    PaintImage o = a;
    for (int y = 0; y < a.h; y++) std::reverse(o.px.begin() + (size_t)y * a.w, o.px.begin() + (size_t)(y + 1) * a.w);
    return o;
}

// The power of x from f0 to f1 (Hz; negative: below the centre), as a part of all its power.
static double share(const std::vector<cf32>& x, double rate, double f0, double f1) {
    int n = 1;
    while ((size_t)n * 2 <= x.size()) n *= 2;
    std::vector<cf32> b(x.begin(), x.begin() + n);
    for (int i = 0; i < n; i++) b[i] *= 0.5f - 0.5f * std::cos(2 * (float)M_PI * (i + 0.5f) / n);
    Fft f(n);
    f.forward(b.data());
    double in = 0, all = 0;
    for (int k = 0; k < n; k++) {
        const double hz = (k < n / 2 ? k : k - n) * rate / n, p = std::norm(b[k]);
        all += p;
        if (hz >= f0 && hz <= f1) in += p;
    }
    return all > 0 ? in / all : 0;
}

int main() {
    // ---- an SSB transmitter's audio: 2.2 kHz, 0.1 s a row ----
    {
        const PaintImage img = card(60, 24);
        PaintSettings s;   // the defaults are the SSB ones
        s.pauseSec = 0;
        PaintInfo info;
        std::string err;
        CHECK(paintPlan(img, s, info, err), "plan: %s", err.c_str());
        CHECK(info.rows == 24 && info.columns == 60, "plan: %d x %d", info.columns, info.rows);
        CHECK(std::fabs(info.rowSec - 0.1) < 1e-4 && std::fabs(info.seconds - (24 * 0.1 + 0.015)) < 1e-3, "plan: row %.4f s, all %.3f s", info.rowSec, info.seconds);
        CHECK(info.peakToMeanDb > 3 && info.peakToMeanDb < 20, "plan: peak to mean %.1f dB", info.peakToMeanDb);
        const auto x = make(img, s);
        CHECK(x.size() >= (size_t)(info.seconds * 48000), "audio: %zu samples", x.size());
        float top = 0, im = 0;
        for (const cf32& v : x) { top = std::max(top, std::fabs(v.real())); im = std::max(im, std::fabs(v.imag())); }
        CHECK(im == 0, "audio: an imaginary part of %g", im);
        CHECK(top <= 0.8f + 1e-4f && top > 0.5f, "audio: peak %g", top);
        // real, so the same below zero: all of it between 500 and 2700 Hz on both sides
        const double inBand = share(x, 48000, 450, 2750) + share(x, 48000, -2750, -450);
        CHECK(inBand > 0.9999, "audio: %.6f of the power in the band", inBand);
        // the waterfall: the bottom row was sent first
        const PaintImage wf = paintWaterfall(x.data(), x.size(), s, 60, 30);
        CHECK(wf.h >= 24, "audio: %d waterfall rows", wf.h);
        PaintImage got = wf;
        got.h = 24; got.px.resize((size_t)60 * 24);
        const double up = alike(flipRows(got), img), down = alike(got, img);
        CHECK(up > 0.9, "audio: the waterfall is %.3f like the picture", up);
        CHECK(down < 0.5, "audio: sent top first? %.3f", down);
        // top first, and mirrored
        PaintSettings t = s;
        t.bottomFirst = false;
        auto y = make(img, t);
        got = paintWaterfall(y.data(), y.size(), t, 60, 30);
        got.h = 24; got.px.resize((size_t)60 * 24);
        CHECK(alike(got, img) > 0.9, "top first: %.3f", alike(got, img));
        t.mirror = true;
        y = make(img, t);
        got = paintWaterfall(y.data(), y.size(), t, 60, 30);
        got.h = 24; got.px.resize((size_t)60 * 24);
        CHECK(alike(flipCols(got), img) > 0.9, "mirrored: %.3f", alike(flipCols(got), img));
        // black and white: the grey band (0.5) is gone, the rest stays
        t = s;
        t.blackWhite = true;
        y = make(img, t);
        got = paintWaterfall(y.data(), y.size(), t, 60, 30);
        CHECK(got.h >= 24 && got.at(30, 12) < 0.2f && got.at(5, 20) > 0.8f, "black and white: grey %.2f, white %.2f", got.h >= 24 ? got.at(30, 12) : -1.f, got.h >= 24 ? got.at(5, 20) : -1.f);
    }

    // ---- a generator: 100 kHz beside the tuned frequency, 20 ms a row ----
    {
        const PaintImage img = card(200, 30);
        PaintSettings s;
        s.kind = PaintKind::Iq;
        s.rateHz = 250000; s.lowHz = 10000; s.highHz = 110000; s.rowSec = 0.02; s.pauseSec = 0;
        PaintInfo info;
        std::string err;
        CHECK(paintPlan(img, s, info, err), "iq plan: %s", err.c_str());
        CHECK(info.columns == 200 && info.carriers >= 800, "iq plan: %d columns, %d carriers", info.columns, info.carriers);
        const auto x = make(img, s);
        float top = 0;
        for (const cf32& v : x) top = std::max(top, std::abs(v));
        CHECK(top <= 0.8f + 1e-4f && top > 0.5f, "iq: peak %g", top);
        CHECK(share(x, 250000, 9000, 111000) > 0.9999, "iq: %.6f of the power in the band", share(x, 250000, 9000, 111000));
        // nothing where the radio's own carrier lies, nor on the other side of it
        CHECK(share(x, 250000, -125000, 5000) < 1e-5, "iq: %.2e of the power at and below the tuned frequency", share(x, 250000, -125000, 5000));
        PaintImage got = paintWaterfall(x.data(), x.size(), s, 200, 30);
        CHECK(got.h >= 30, "iq: %d waterfall rows", got.h);
        got.h = 30; got.px.resize((size_t)200 * 30);
        CHECK(alike(flipRows(got), img) > 0.9, "iq: the waterfall is %.3f like the picture", alike(flipRows(got), img));
    }

    // ---- a bright column is one steady carrier: with a white picture the signal repeats with the FFT's length, across the rows ----
    {
        PaintImage img;
        img.w = 8; img.h = 6; img.px.assign(48, 1.f);
        PaintSettings s;
        s.kind = PaintKind::Iq;
        s.rateHz = 48000; s.lowHz = 2000; s.highHz = 6000; s.rowSec = 0.0123; s.pauseSec = 0;   // a row that is no whole number of FFTs
        PaintInfo info;
        std::string err;
        CHECK(paintPlan(img, s, info, err), "steady plan: %s", err.c_str());
        const int n = (int)std::lround(s.rateHz / info.spacingHz);
        const size_t row = (size_t)std::llround(s.rateHz * info.rowSec);
        CHECK(row % n != 0, "steady: the row (%zu) is a whole number of FFTs (%d), so this proves nothing", row, n);
        const auto x = make(img, s);
        float worst = 0;
        for (size_t i = row; i + n < row * 5; i++) worst = std::max(worst, std::abs(x[i + n] - x[i]));   // rows 2 to 5: past the fade in from silence
        CHECK(worst < 1e-3f, "steady: the signal jumps by %g at a row's edge", worst);
    }

    // ---- twice with a pause, then it ends ----
    {
        const PaintImage img = card(40, 10);
        PaintSettings s;
        s.repeats = 2; s.pauseSec = 0.5;
        PaintInfo info;
        std::string err;
        CHECK(paintPlan(img, s, info, err), "repeat plan: %s", err.c_str());
        const auto x = make(img, s);
        const size_t one = (size_t)std::llround(info.seconds * 48000), want = 2 * one + 24000;
        CHECK(x.size() >= want && x.size() < want + 4096, "repeat: %zu samples for %zu", x.size(), want);
        float inPause = 0, after = 0;
        for (size_t i = one; i < one + 24000; i++) inPause = std::max(inPause, std::abs(x[i]));
        for (size_t i = want; i < x.size(); i++) after = std::max(after, std::abs(x[i]));
        CHECK(inPause == 0 && after == 0, "repeat: %g in the pause, %g after the end", inPause, after);
        float second = 0;
        for (size_t i = one + 24000; i < want; i++) second = std::max(second, std::abs(x[i]));
        CHECK(second > 0.5f, "repeat: the second picture peaks at %g", second);
    }

    // ---- what does not fit is refused, with a reason ----
    {
        const PaintImage img = card(40, 10);
        PaintInfo info;
        std::string err;
        PaintSettings s;
        s.highHz = 30000;
        CHECK(!paintPlan(img, s, info, err) && !err.empty(), "beyond the rate was taken");
        s = PaintSettings(); s.rowSec = 0.002; s.lowHz = 1000; s.highHz = 1200;
        CHECK(!paintPlan(img, s, info, err) && !err.empty(), "200 Hz in 2 ms was taken");
        s = PaintSettings(); s.lowHz = 2000; s.highHz = 1000;
        CHECK(!paintPlan(img, s, info, err) && !err.empty(), "edges the wrong way round were taken");
        CHECK(!paintPlan(PaintImage(), PaintSettings(), info, err) && !err.empty(), "no picture was taken");
        CHECK(!makePaintGenerator(PaintImage(), PaintSettings(), err), "a generator of no picture");
    }

    // ---- the profiles ----
    {
        const PaintProfile* ssb = paintProfile("ssb");
        const PaintProfile* hackrf = paintProfile("hackrf");
        const PaintProfile* vsg = paintProfile("vsg");
        CHECK(ssb && hackrf && vsg && !paintProfile("nothing"), "the profiles");
        if (ssb && hackrf && vsg) {
            CHECK(ssb->kind == PaintKind::Audio && paintRateFor(*ssb, 2700) == 48000, "ssb: %.0f", paintRateFor(*ssb, 2700));
            CHECK(paintRateFor(*hackrf, 500e3) == 2e6 && paintRateFor(*hackrf, 3e6) == 8e6, "hackrf: %.0f, %.0f", paintRateFor(*hackrf, 500e3), paintRateFor(*hackrf, 3e6));
            CHECK(paintRateFor(*vsg, 21.6e6) == 54e6, "vsg: %.0f", paintRateFor(*vsg, 21.6e6));
        }
        for (const auto& p : paintProfiles()) {   // every profile's own band fits its own rate
            PaintSettings s;
            s.kind = p.kind; s.lowHz = p.lowHz; s.highHz = p.highHz; s.rateHz = paintRateFor(p, p.highHz);
            s.rowSec = p.kind == PaintKind::Audio ? 0.1 : 0.02;
            PaintInfo info;
            std::string err;
            CHECK(paintPlan(card(64, 4), s, info, err), "profile %s: %s", p.id, err.c_str());
            CHECK(p.highMaxHz <= 0.45 * p.maxRateHz && p.lowMinHz < p.lowHz, "profile %s: its limits", p.id);
        }
    }

    // ---- into a file, with no radio ----
    {
        namespace fs = std::filesystem;
        const fs::path dir = fs::temp_directory_path() / "onair_test_tx_paint";
        std::error_code ec;
        fs::remove_all(dir, ec);
        fs::create_directories(dir, ec);
        const PaintImage img = card(40, 10);
        PaintSettings s;
        PaintInfo info;
        std::string err;
        const std::string wav = (dir / "card.wav").string();
        CHECK(paintExport(img, s, wav, IqFileFormat::WavIq16, 0, info, err), "audio file: %s", err.c_str());
        const size_t samples = (size_t)std::llround(info.seconds * 48000);
        CHECK(fs::exists(wav) && fs::file_size(wav) == 44 + 2 * samples, "audio file: %llu bytes for %zu samples", fs::exists(wav) ? (unsigned long long)fs::file_size(wav) : 0ull, samples);
        s.kind = PaintKind::Iq; s.rateHz = 250000; s.lowHz = 10000; s.highHz = 110000; s.rowSec = 0.02;
        const std::string iq = (dir / "card.cf32").string();
        CHECK(paintExport(img, s, iq, IqFileFormat::RawCf32, 145e6, info, err), "iq file: %s", err.c_str());
        const size_t iqSamples = (size_t)std::llround(info.seconds * 250000);
        CHECK(fs::exists(iq) && fs::file_size(iq) == 8 * iqSamples, "iq file: %llu bytes for %zu samples", fs::exists(iq) ? (unsigned long long)fs::file_size(iq) : 0ull, iqSamples);
        // the file holds the picture
        if (fs::exists(iq) && fs::file_size(iq) == 8 * iqSamples) {
            std::vector<cf32> x(iqSamples);
            FILE* f = fopen(iq.c_str(), "rb");
            const size_t rd = f ? fread((void*)x.data(), 8, iqSamples, f) : 0;
            if (f) fclose(f);
            PaintImage got = paintWaterfall(x.data(), rd, s, 40, 30);
            CHECK(got.h >= 10, "iq file: %d waterfall rows", got.h);
            got.h = 10; got.px.resize(400);
            CHECK(alike(flipRows(got), img) > 0.9, "iq file: the waterfall is %.3f like the picture", alike(flipRows(got), img));
        }
        fs::remove_all(dir, ec);
    }

    // ---- a picture scaled down keeps its mean ----
    {
        const PaintImage img = card(120, 60);
        const PaintImage half = paintResize(img, 60, 30);
        double a = 0, b = 0;
        for (float v : img.px) a += v;
        for (float v : half.px) b += v;
        CHECK(half.w == 60 && half.h == 30 && std::fabs(a / img.px.size() - b / half.px.size()) < 1e-3, "resize: mean %.4f against %.4f", a / img.px.size(), b / half.px.size());
    }

    // ---- the preview is the picture, for a narrow band and for a very wide one, and takes few samples ----
    {
        const PaintImage img = card(100, 30);
        std::string err;
        PaintSettings s;
        s.pauseSec = 0;
        PaintImage got = paintPreview(img, s, 100, err);
        CHECK(got.w == 100 && got.h == 30, "preview: %d x %d (%s)", got.w, got.h, err.c_str());
        CHECK(alike(flipRows(got), img) > 0.9, "preview: %.3f like the picture", alike(flipRows(got), img));
        s.kind = PaintKind::Iq; s.rateHz = 61.44e6; s.lowHz = 20e3; s.highHz = 24.5e6; s.rowSec = 0.02;   // 1.2 million samples a row when made in full
        got = paintPreview(img, s, 100, err);
        CHECK(got.w == 100 && got.h == 30, "wide preview: %d x %d (%s)", got.w, got.h, err.c_str());
        CHECK(alike(flipRows(got), img) > 0.9, "wide preview: %.3f like the picture", alike(flipRows(got), img));
        s.highHz = 40e6;
        CHECK(paintPreview(img, s, 100, err).w == 0 && !err.empty(), "a preview of what does not fit");
    }

    // ---- the transmit mode: the request's options, the test card with no file, the rate it needs ----
    {
        TxRequest r;
        r.modeId = "paint";
        const TxModeSpec* m = txModeById("paint");
        CHECK(m != nullptr, "the mode is not in the table");
        CHECK(txPaintNeedRateHz(r) == 48e3, "default rate %.0f", txPaintNeedRateHz(r));
        r.opt["paint.highKhz"] = 220; r.opt["paint.lowKhz"] = 20; r.opt["paint.rowMs"] = 20; r.opt["paint.order"] = 1; r.opt["paint.repeats"] = 0;
        CHECK(txPaintNeedRateHz(r) == 550e3, "wide rate %.0f", txPaintNeedRateHz(r));
        const PaintSettings s = paintSettingsOf(r, 1e6);
        CHECK(s.kind == PaintKind::Iq && s.lowHz == 20e3 && s.highHz == 220e3 && std::fabs(s.rowSec - 0.02) < 1e-12 && !s.bottomFirst && s.repeats == 0, "the options");
        std::string err;
        auto g = makePaintTxGenerator(r, 1e6, err);
        CHECK(g != nullptr, "test card: %s", err.c_str());
        if (g) {
            std::vector<cf32> x((size_t)(1e6 * 0.02 * 64));
            g->generate(x.data(), x.size());
            PaintImage got = paintWaterfall(x.data(), x.size(), s, 96, 30);
            got.h = std::min(got.h, 64); got.px.resize((size_t)96 * got.h);
            CHECK(got.h == 64 && alike(got, paintTestCard()) > 0.85, "test card: %d rows, %.3f like it", got.h, got.h == 64 ? alike(got, paintTestCard()) : 0.0);
            CHECK(!g->finished(), "0 repeats ended");
        }
        {   // the phases of a sweep: the same picture, from a signal with lower peaks
            r.opt["paint.phases"] = 1;
            const PaintSettings w = paintSettingsOf(r, 1e6);
            CHECK(w.sweep && !s.sweep, "the phases option");
            auto gs = makePaintTxGenerator(r, 1e6, err);
            CHECK(gs != nullptr, "sweep: %s", err.c_str());
            if (gs) {
                std::vector<cf32> x((size_t)(1e6 * 0.02 * 64));
                gs->generate(x.data(), x.size());
                PaintImage got = paintWaterfall(x.data(), x.size(), w, 96, 30);
                got.h = std::min(got.h, 64); got.px.resize((size_t)96 * got.h);
                CHECK(got.h == 64 && alike(got, paintTestCard()) > 0.85, "sweep: %.3f like the test card", got.h == 64 ? alike(got, paintTestCard()) : 0.0);
            }
            PaintInfo a, b;
            PaintSettings rnd = w; rnd.sweep = false; rnd.repeats = 1;
            PaintSettings swp = rnd; swp.sweep = true;
            CHECK(paintPlan(paintTestCard(), rnd, a, err) && paintPlan(paintTestCard(), swp, b, err), "plan: %s", err.c_str());
            CHECK(b.peakToMeanDb < a.peakToMeanDb - 1.5, "sweep %.1f dB, random %.1f dB peak to mean", b.peakToMeanDb, a.peakToMeanDb);
            r.opt.erase("paint.phases");
        }
        CHECK(!makePaintTxGenerator(r, 250e3, err) && !err.empty(), "220 kHz at 250 kHz was taken");
        r.file = "no such picture file.png";
        CHECK(!makePaintTxGenerator(r, 1e6, err) && !err.empty(), "a missing picture was taken");
    }

    if (fails) printf("test_tx_paint: %d FAILED\n", fails);
    else printf("test_tx_paint: all passed\n");
    return fails ? 1 : 0;
}
