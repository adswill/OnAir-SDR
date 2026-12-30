// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DRA+ encoder add-on loader and feed (cdr_dra_enc.h), tested with fake libraries (tests/cdr/fake_onair_draenc.c): no codec.
//  1  no library, a library without the functions, one that makes no encoder: refused with a plain sentence; a DraFeed is not ok and does nothing
//  2  a good library: units per second at 24, 32 and 48 kHz, unit bytes (frame header, payload, extension bytes), the queue stays bounded
//  3  an add-on that starts failing in the middle: the feed is !ok, holds nothing, says why; a unit with a bad length header does the same
#include "dect2/cdr/cdr_dra_enc.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>
using namespace dect2;
#include "../common/test_util.h"

static void setEnv(const char* k, const std::string& v) {
#ifdef _WIN32
    _putenv_s(k, v.c_str());
#else
    setenv(k, v.c_str(), 1);
#endif
}

// `seconds` of a 440 Hz tone, 48 kHz stereo, pushed in blocks of 480 frames; every unit taken is appended to `units`
static void run(cdr::DraFeed& f, double seconds, std::vector<std::vector<uint8_t>>& units) {
    const size_t blk = 480, total = (size_t)(seconds * 48000);
    std::vector<float> b(blk * 2);
    size_t n = 0;
    for (size_t at = 0; at < total; at += blk) {
        for (size_t i = 0; i < blk; i++, n++) b[2 * i] = b[2 * i + 1] = 0.3f * (float)std::sin(2 * M_PI * 440.0 * (double)n / 48000.0);
        f.push(b.data(), blk);
        std::vector<uint8_t> u;
        while (f.take(u)) units.push_back(u);
    }
}

static int failingCase() {
    CHECK(cdr::draEncRescan(), "the failing library is refused at the canary");   // the canary codes no block; it fails only later
    cdr::DraFeed f(48000, 2, 64000);
    CHECK(f.ok(), "failing add-on does not start");
    std::vector<std::vector<uint8_t>> units;
    run(f, 1.0, units);
    CHECK(!units.empty() && units.size() < 5, "units before the failure: %zu", units.size());
    CHECK(!f.ok() && f.frameSamples() == 0, "the feed still claims to run after the add-on failed");
    CHECK(f.problem().find("failed while coding") != std::string::npos, "no sentence for the failure: '%s'", f.problem().c_str());
    std::vector<uint8_t> u;
    CHECK(!f.take(u), "units left over after the failure");
    float z[960] = {0};
    f.push(z, 480);                   // no crash, nothing comes
    CHECK(!f.take(u), "a unit after the failure");
    return testSummary("cdr_dra_enc failing");
}

static int badLenCase() {
    CHECK(cdr::draEncRescan(), "the bad-length library is refused at the canary");
    cdr::DraFeed f(48000, 2, 64000);
    std::vector<std::vector<uint8_t>> units;
    run(f, 1.0, units);
    CHECK(!f.ok() && units.empty(), "a unit with a bad length header was passed on (%zu)", units.size());
    CHECK(f.problem().find("not a DRA+ frame") != std::string::npos, "no sentence for the bad unit: '%s'", f.problem().c_str());
    return testSummary("cdr_dra_enc badlen");
}

int main(int argc, char** argv) {
    if (argc > 1) return std::string(argv[1]) == "failing" ? failingCase() : badLenCase();
    std::string path, prob;
    // ---------------------------------------------------------------- 1 the loader without a good library
    setEnv("DECT2_DRAENC_PATH", "/nonexistent/libonair_draenc_missing");
    CHECK(!cdr::draEncRescan(), "a missing file was accepted");
    CHECK(!cdr::draEncAvailable(&path, &prob), "available without a file");
    CHECK(prob.empty(), "no file found should leave the problem empty: '%s'", prob.c_str());
    {
        cdr::DraFeed f(48000, 2, 64000);
        CHECK(!f.ok() && f.frameSamples() == 0, "a feed without an add-on is running");
        CHECK(!f.problem().empty() && f.problem().find("not installed") != std::string::npos, "no sentence for the missing add-on: '%s'", f.problem().c_str());
        float z[8] = {0};
        f.push(z, 4);                       // must not crash
        std::vector<uint8_t> u;
        CHECK(!f.take(u), "a unit without an encoder");
    }
    setEnv("DECT2_DRAENC_PATH", FAKE_DRAENC_NOFUNC);
    CHECK(!cdr::draEncRescan(), "a library without the functions was accepted");
    cdr::draEncAvailable(&path, &prob);
    CHECK(prob.find("DRAEncEncode") != std::string::npos, "the missing functions are not named: '%s'", prob.c_str());
    CHECK(!path.empty(), "the path of the refused library is not reported");
    setEnv("DECT2_DRAENC_PATH", FAKE_DRAENC_NOCREATE);
    CHECK(!cdr::draEncRescan(), "a library with no encoder was accepted");
    cdr::draEncAvailable(&path, &prob);
    CHECK(prob.find("no encoder") != std::string::npos, "no sentence for a failing create: '%s'", prob.c_str());
    {
        cdr::DraFeed f(48000, 2, 64000);
        CHECK(!f.ok() && !f.problem().empty(), "a feed on a refused library is running");
    }
    const auto names = cdr::draEncFileNames();
    bool stem = !names.empty();
    for (const auto& n : names) if (n.find("onair_draenc") == std::string::npos) stem = false;
    CHECK(stem, "the file names do not carry the library stem");

    // ---------------------------------------------------------------- 2 a good library
    setEnv("DECT2_DRAENC_PATH", FAKE_DRAENC_GOOD);
    CHECK(cdr::draEncRescan(), "the good library was refused");
    CHECK(cdr::draEncAvailable(&path, &prob) && prob.empty(), "good library not available: '%s'", prob.c_str());
    for (int rate : {24000, 32000, 48000}) {
        cdr::DraFeed f(rate, 2, 64000);
        CHECK(f.ok() && f.frameSamples() == 1024, "rate %d: feed not ok", rate);
        std::vector<std::vector<uint8_t>> units;
        run(f, 4.0, units);
        const double want = 4.0 * rate / 1024.0;      // one unit per 1024 samples at the encoder's rate
        CHECK(std::fabs((double)units.size() - want) <= 3.0, "rate %d: %zu units in 4 s, expected about %.1f", rate, units.size(), want);
        CHECK(!units.empty() && units[0].size() == 40, "rate %d: unit is %zu bytes", rate, units.empty() ? 0 : units[0].size());
        if (!units.empty() && units[0].size() == 40) {
            const auto& u = units[units.size() / 2];
            CHECK(u[0] == 0x7F && u[1] == 0xFF && u[2] == 0x01 && u[3] == 0x00, "rate %d: frame header wrong", rate);   // 8 words
            CHECK(u[6] == rate / 1000 && u[7] == 2, "rate %d: the add-on was not told rate/channels (%d, %d)", rate, u[6], u[7]);
            CHECK(u[32] == 0xEE && u[39] == 0xEE, "rate %d: extension bytes lost", rate);
        }
    }
    {   // mono is asked of the add-on as one channel
        cdr::DraFeed f(48000, 1, 32000);
        std::vector<std::vector<uint8_t>> units;
        run(f, 1.0, units);
        CHECK(!units.empty() && units[0][7] == 1, "mono not passed on");
    }
    {   // nobody takes: the queue holds at most kMaxQueued and the rest is counted
        cdr::DraFeed f(48000, 2, 64000);
        std::vector<float> b(480 * 2, 0.2f);
        for (int i = 0; i < 400; i++) f.push(b.data(), 480);      // about 187 units made
        size_t got = 0;
        std::vector<uint8_t> u;
        while (f.take(u)) got++;
        CHECK(f.ok() && got == cdr::DraFeed::kMaxQueued && f.dropped() > 100, "queue not bounded: kept %zu, dropped %llu", got, (unsigned long long)f.dropped());
    }

    // ---------------------------------------------------------------- 3 an add-on that fails in the middle, and a bad unit
    // The loader keeps a usable library for the life of the program, so each of these runs in a fresh process: this program again, with a mode.
    const std::string self = std::string("\"") + argv[0] + "\" ";
    setEnv("DECT2_DRAENC_PATH", FAKE_DRAENC_FAILING);
    CHECK(system((self + "failing").c_str()) == 0, "the failing add-on case failed (see above)");
    setEnv("DECT2_DRAENC_PATH", FAKE_DRAENC_BADLEN);
    CHECK(system((self + "badlen").c_str()) == 0, "the bad unit case failed (see above)");
    return testSummary("cdr_dra_enc");
}
