// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tests of the plugin host (core/src/plugin): manifests, the bounded results store, the zip reader, the C ABI checks, in-process and
// helper-process runners, the watchdog, permissions, the manager (numbering, settings, events, safe mode, install) and the bundled examples.
// Usage: test_plugin <onair-plugin-host> <examples dir> <fake plugin lib> <fake lib with wrong ABI> [fake lib with a short vtable]
#include "../common/test_util.h"
#include "dect2/automation/engine.h"
#include "dect2/plugin/host.h"
#include "dect2/plugin/zip.h"
#include "onair_plugin.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
using namespace dect2::plugin;
namespace au = dect2::automation;

static_assert(sizeof(void*) != 8 || (sizeof(OnAirIqMeta) == 40 && sizeof(OnAirCell) == 32 && sizeof(OnAirField) == 32 && sizeof(OnAirEvent) == 56 &&
                                     sizeof(OnAirPluginVTable) == 80 && sizeof(OnAirHostApi) == 152),
              "the C ABI layout changed: bump ONAIR_PLUGIN_ABI_VERSION and the Rust bindings (sdk/rust/onair-plugin)");

namespace {

using Clock = std::chrono::steady_clock;
double since(Clock::time_point t0) { return std::chrono::duration<double>(Clock::now() - t0).count(); }

// polls every 10 ms until the condition holds or the time (ms) is up
bool waitFor(const std::function<bool()>& cond, int ms) {
    const auto t0 = Clock::now();
    while (since(t0) * 1000 < ms) {
        if (cond()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return cond();
}

std::string g_host, g_examples, g_fake, g_badAbi, g_shortVt;

// a temporary folder that is removed when the object goes away
struct Env {
    fs::path dir;
    explicit Env(const std::string& name) {
        dir = fs::temp_directory_path() / ("onair-plugin-test-" + name);
        std::error_code ec;
        fs::remove_all(dir, ec);
        fs::create_directories(dir, ec);
    }
    ~Env() { std::error_code ec; fs::remove_all(dir, ec); }
    std::string str() const { return dir.string(); }
};

std::string baseName(const std::string& p) { return fs::path(p).filename().string(); }

std::string quoted(const std::string& s) { return "\"" + s + "\""; }

// JSON manifest of the fake plugin. extra: raw JSON members added at the end (with a leading comma).
std::string manifestFor(const std::string& lib, const std::string& extra = {}, uint32_t perms = 0, const std::string& id = "fake",
                        const std::string& kind = "mode", const std::string& version = "1.2.3", int sliderMax = 10) {
    std::string pl;
    for (const auto& n : permissionNames(perms)) pl += (pl.empty() ? "" : ",") + quoted(n);
    std::string modes;
    const char* ids[] = {"ok", "loop", "refuse", "flood", "perm", "gain", "event", "crash", "hang-create"};
    const char* names[] = {"Ok", "Loop", "Refuse", "Flood", "Perm", "Gain", "Event", "Crash", "HC"};
    for (int i = 0; i < 9; i++)
        modes += std::string(i ? "," : "") + "{\"id\":" + quoted(ids[i]) + ",\"name\":" + quoted(names[i]) + "}";
    const std::string l = quoted(baseName(lib));
    return "{\"id\":" + quoted(id) + ",\"name\":\"Fake\",\"version\":" + quoted(version) + ",\"author\":\"t\",\"license\":\"MIT\",\"kind\":" + quoted(kind) +
           ",\"abi_version\":1,\"library\":{\"macos\":" + l + ",\"linux\":" + l + ",\"windows\":" + l + "},\"permissions\":[" + pl + "],\"modes\":[" + modes +
           "],\"settings\":[{\"key\":\"gain\",\"label\":\"Gain\",\"type\":\"slider\",\"min\":0,\"max\":" + std::to_string(sliderMax) + ",\"default\":2}]" + extra + "}";
}

void writeFile(const fs::path& p, const std::string& text) {
    std::error_code ec;
    fs::create_directories(p.parent_path(), ec);
    std::ofstream(p, std::ios::binary) << text;
}

// puts the fake library and its manifest into <pluginsDir>/<id>/
void installFake(const fs::path& pluginsDir, const std::string& id, uint32_t perms = 0, const std::string& kind = "mode", const std::string& extra = {}) {
    const fs::path d = pluginsDir / id;
    std::error_code ec;
    fs::create_directories(d, ec);
    fs::copy_file(g_fake, d / baseName(g_fake), fs::copy_options::overwrite_existing, ec);
    writeFile(d / "manifest.json", manifestFor(g_fake, extra, perms, id, kind));
}

std::vector<uint8_t> bytesOf(const std::string& s) { return std::vector<uint8_t>(s.begin(), s.end()); }

std::vector<uint8_t> readAll(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// interleaved I/Q of a complex tone
std::vector<float> tone(size_t n, double fs, double hz, double amp, size_t start = 0) {
    std::vector<float> v(2 * n);
    for (size_t i = 0; i < n; i++) {
        const double ph = 2.0 * 3.14159265358979323846 * hz * (double)(start + i) / fs;
        v[2 * i] = (float)(amp * std::cos(ph));
        v[2 * i + 1] = (float)(amp * std::sin(ph));
    }
    return v;
}

Manifest parseOk(const std::string& text, const std::string& host = {}) {
    Manifest m;
    std::string err;
    const bool ok = parseManifest(text, m, err, host);
    CHECK(ok, "manifest should parse: %s", err.c_str());
    return m;
}

bool refusedManifest(const std::string& text, const std::string& host = {}, std::string* why = nullptr) {
    Manifest m;
    std::string err;
    const bool ok = parseManifest(text, m, err, host);
    if (why) *why = err;
    return !ok && !err.empty();
}

// options for starting the fake plugin directly
struct Opt {
    Manifest m;
    StartOptions o;
    std::shared_ptr<Results> results = std::make_shared<Results>();
    std::atomic<int> audioCalls{0};
    Opt(const std::string& lib, const std::string& mode, uint32_t granted = 0, double watchdog = 2.0, const std::string& dataDir = {}) {
        m = parseOk(manifestFor(lib));
        o.libraryPath = lib;
        o.manifest = &m;
        o.modeId = mode;
        o.granted = granted;
        o.results = results;
        o.settings = std::make_shared<SettingValues>(m);
        o.watchdogSeconds = watchdog;
        o.hostExe = g_host;
        o.services.log = [](int, const std::string&) {};
        o.services.requestIq = [](double, double) { return 0; };
        o.services.emitEvent = [](const std::string&, const au::Event&) { return 0; };
        o.services.audioOut = [this](const float*, size_t, double) { audioCalls++; return 0; };
        o.services.dataDir = dataDir;
    }
};

std::string statusText(const std::shared_ptr<Results>& r, const std::string& key) {
    for (const auto& s : r->snapshot().status) if (s.key == key) return s.text;
    return {};
}

bool startsWith(const std::string& s, const std::string& p) { return s.compare(0, p.size(), p) == 0; }
bool contains(const std::string& s, const std::string& p) { return s.find(p) != std::string::npos; }

void feedZeros(Runner& r, int blocks, size_t n, double centre, double rate, uint64_t& first, double t0 = 0) {
    std::vector<float> z(2 * n, 0.0f);
    for (int i = 0; i < blocks; i++) {
        IqMeta m{centre, rate, t0, first};
        r.feedIq(z.data(), n, m);
        first += n;
    }
}

// ---------------------------------------------------------------- manifests
void testManifest() {
    const std::string lib = "fake.so";
    const Manifest m = parseOk(manifestFor(lib));
    CHECK(m.modes.size() == 9, "modes %zu", m.modes.size());
    CHECK(m.settings.size() == 1, "settings %zu", m.settings.size());

    CHECK(refusedManifest(""), "empty");
    CHECK(refusedManifest("{not json"), "malformed");
    CHECK(refusedManifest("[1,2]"), "array");
    CHECK(refusedManifest("{}"), "empty object");
    CHECK(refusedManifest(std::string(200, '[') + std::string(200, ']')), "deep nesting");
    CHECK(refusedManifest(manifestFor(lib, ",\"pad\":\"" + std::string(70000, 'x') + "\"")), "over 64 KiB");
    CHECK(refusedManifest(manifestFor(lib, {}, 0, std::string(10000, 'a'))), "very long id");

    for (const char* bad : {"../evil", "A", "a/b", "a b", "-x", ".hidden", "a..b", ""})
        CHECK(refusedManifest(manifestFor(lib, {}, 0, bad)), "id '%s' must be refused", bad);

    for (const char* bad : {"../x.so", "/etc/passwd", "a/b.so", "..\\\\x.dll", ".hidden", "c:x.dll"})
        CHECK(refusedManifest(manifestFor(bad)), "library '%s' must be refused", bad);

    CHECK(refusedManifest(manifestFor(lib, ",\"abi_version\":1")), "duplicate abi_version key");
    {
        std::string why;
        std::string t = manifestFor(lib);
        const size_t p = t.find("\"abi_version\":1");
        t.replace(p, 15, "\"abi_version\":7");
        CHECK(refusedManifest(t, {}, &why) && contains(why, "ABI"), "abi 7: '%s'", why.c_str());
    }
    CHECK(refusedManifest(manifestFor(lib, ",\"minimum_onair\":\"9.0.0\""), "0.2.7"), "minimum 9.0.0 against 0.2.7");
    {
        Manifest mm;
        std::string err;
        CHECK(parseManifest(manifestFor(lib, ",\"minimum_onair\":\"0.2.7\""), mm, err, "0.2.10"), "minimum 0.2.7 against 0.2.10: %s", err.c_str());
    }
    {
        std::string t = manifestFor(lib);
        const size_t p = t.find("\"permissions\":[]");
        t.replace(p, 16, "\"permissions\":[\"root\"]");
        CHECK(refusedManifest(t), "unknown permission");
    }
    {
        std::string t = manifestFor(lib);
        const size_t p = t.find("\"permissions\":[]");
        t.replace(p, 16, "\"permissions\":5");
        CHECK(refusedManifest(t), "permissions not a list");
    }
    CHECK(refusedManifest(manifestFor(lib, {}, 0, "fake", "banana")), "unknown kind");
    CHECK(refusedManifest(manifestFor(lib, ",\"homepage\":\"javascript:alert(1)\"")), "javascript homepage");
    {
        std::string t = manifestFor(lib);
        const size_t p = t.find("{\"id\":\"ok\"");
        t.replace(p, 10, "{\"id\":\"loop\"");   // two modes called loop
        CHECK(refusedManifest(t), "duplicate mode id");
    }

    CHECK(compareVersions("0.2.10", "0.2.9") > 0, "0.2.10 > 0.2.9");
    CHECK(compareVersions("1.0", "1.0.0") == 0, "1.0 == 1.0.0");
    CHECK(compareVersions("0.2.7-beta", "0.2.7") == 0, "suffix ignored");
    CHECK(compareVersions("0.1", "0.2") < 0, "0.1 < 0.2");
    CHECK(permissionNames(PermNetwork | PermSpawn).size() == 2, "two permission names");

    SettingValues sv(m);
    CHECK(sv.number("gain", -1) == 2, "default gain %g", sv.number("gain", -1));
    CHECK(sv.set("gain", "99"), "99 is accepted and clamped");
    CHECK(sv.number("gain", -1) == 10, "clamped to 10, got %g", sv.number("gain", -1));
    CHECK(!sv.set("nokey", "1"), "unknown key refused");
    CHECK(!sv.set("gain", "abc"), "non-number refused");
}

// ---------------------------------------------------------------- results store
void testResults() {
    {
        Results r;
        const std::vector<Col> cols = {{"text", 0}, {"n", 1}};
        CHECK(r.defineTable("t", "T", cols) == kOk, "define table");
        const std::string big(5000, 'z');
        for (int i = 0; i < 5000; i++) r.addRow("t", {Cell{0, 0, 0, big}, Cell{1, i, 0, {}}});
        const Snapshot s = r.snapshot();
        CHECK(s.tables.size() == 1, "one table");
        if (!s.tables.empty()) {
            const Table& t = s.tables[0];
            CHECK(t.rows.size() == kMaxRows, "rows %zu", t.rows.size());
            CHECK(t.rowsTotal == 5000, "rowsTotal %llu", (unsigned long long)t.rowsTotal);
            CHECK(!t.rows.empty() && t.rows[0][0].s.size() <= kMaxCellText, "cell text cut");
            CHECK(!t.rows.empty() && t.rows.back()[1].i == 4999, "newest row kept");
        }
        CHECK(r.addRow("nope", {Cell{}, Cell{}}) == kBadArg, "unknown table");
        CHECK(r.addRow("t", {Cell{}, Cell{}, Cell{}}) == kLimit, "too many cells");
    }
    {
        Results r;
        std::vector<float> huge(200000, 1.0f);
        CHECK(r.setPlot("p", "P", 1, huge.data(), huge.size(), 0, 1) == kOk, "huge plot accepted");
        const Snapshot s = r.snapshot();
        CHECK(s.plots.size() == 1 && s.plots[0].data.size() == kMaxPlotFloats, "plot capped to %zu", s.plots.empty() ? (size_t)0 : s.plots[0].data.size());
        const float bad[3] = {1.0f, NAN, INFINITY};
        r.setPlot("q", "Q", 0, bad, 3, NAN, NAN);
        const Snapshot s2 = r.snapshot();
        for (const auto& p : s2.plots) {
            if (p.id != "q") continue;
            CHECK(p.data.size() == 3 && p.data[1] == 0.0f && p.data[2] == 0.0f, "non-finite values cleaned");
            CHECK(p.dx == 1.0, "dx replaced by 1, got %g", p.dx);
        }
    }
    {
        Results r;
        const uint8_t px[5] = {1, 2, 3, 4, 5};
        CHECK(r.setImage("i", 0, 2, 2, px, 5) == kBadArg, "RGBA size mismatch");
        const uint8_t notPng[8] = {1, 2, 3, 4, 5, 6, 7, 8};
        CHECK(r.setImage("i", 1, 4, 4, notPng, 8) == kBadArg, "PNG signature checked");
        const uint8_t png[12] = {0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a, 0, 0, 0, 0};
        CHECK(r.setImage("i", 1, 4, 4, png, 12) == kOk, "PNG signature accepted");
    }
    {
        Results r;
        r.addLog(std::string(5000, 'l'));
        CHECK(r.snapshot().log.size() == 1 && r.snapshot().log[0].size() <= kMaxLogLine, "log line cut");
        for (int i = 0; i < 700; i++) r.addLog("line " + std::to_string(i));
        CHECK(r.snapshot().log.size() == kMaxLogLines, "log capped at %zu", r.snapshot().log.size());
        CHECK(r.setPoint("m", "x", 91.0, 0.0) == kBadArg, "latitude 91");
        CHECK(r.setPoint("m", "x", 25.2, 55.3) == kOk, "valid point");
    }
    {
        Results r;
        for (int i = 0; i < 100; i++) r.setStatus("k" + std::to_string(i), "v", 1);
        CHECK(r.snapshot().status.size() == kMaxStatus, "status capped at %zu", r.snapshot().status.size());
        CHECK(r.refused() >= 100 - kMaxStatus, "refusals counted: %llu", (unsigned long long)r.refused());
    }
    {   // wire protocol
        Results r;
        const uint8_t dummy = 0;
        CHECK(!wireApply(r, Wire::TableDefine, &dummy, 0), "empty message refused");
        const std::vector<Col> cols = {{"a", 0}, {"b", 1}};
        const auto def = wireTableDefine("t", "T", cols);
        CHECK(wireApply(r, Wire::TableDefine, def.data(), def.size()), "define applies");
        const auto row = wireTableRow("t", {Cell{0, 0, 0, "x"}, Cell{1, 7, 0, {}}});
        CHECK(wireApply(r, Wire::TableRow, row.data(), row.size()), "row applies");
        CHECK(r.snapshot().tables.size() == 1 && r.snapshot().tables[0].rows.size() == 1, "row stored");
        CHECK(!wireApply(r, Wire::TableRow, row.data(), row.size() - 3), "truncated row refused");
        WireWriter w;
        w.u32(0x7fffffffu);
        CHECK(!wireApply(r, Wire::TableDefine, w.b.data(), w.b.size()), "absurd length refused");
        const float d[4] = {1, 2, 3, 4};
        const auto pl = wirePlot("p", "P", 1, d, 4, 0, 1);
        CHECK(wireApply(r, Wire::Plot, pl.data(), pl.size()), "plot applies");
        CHECK(!wireApply(r, Wire::Plot, pl.data(), pl.size() / 2), "short plot refused");
    }
}

// ---------------------------------------------------------------- zip
void testZip() {
    const auto z = zipStore({{"x.bin", std::vector<uint8_t>(16, 'q')}, {"b/c.txt", bytesOf("abc")}});
    ZipReader zr;
    std::string err;
    CHECK(zr.open(z, err), "zip opens: %s", err.c_str());
    CHECK(zr.entries().size() == 2, "two entries");
    if (zr.entries().size() == 2) {
        std::vector<uint8_t> out;
        CHECK(zr.read(zr.entries()[1], out, err) && out.size() == 3, "reads 3 bytes");
    }
    {
        ZipReader z2;
        const auto evil = zipStore({{"../evil", bytesOf("x")}});
        CHECK(!z2.open(evil, err), "../evil refused");
    }
    CHECK(!safeZipName("/abs"), "absolute");
    CHECK(!safeZipName("a\\b"), "backslash");
    CHECK(!safeZipName("a/../b"), "dotdot");
    CHECK(!safeZipName("c:x"), "drive letter");
    CHECK(safeZipName("a/b/c.so"), "plain path accepted");
    {
        auto flipped = z;
        flipped[30 + 5 + 2] ^= 0x40;   // a byte inside the first entry's data
        ZipReader z3;
        bool caught = !z3.open(flipped, err);
        if (!caught) {
            std::vector<uint8_t> out;
            caught = !z3.read(z3.entries()[0], out, err);
        }
        CHECK(caught, "a flipped byte is caught by the CRC");
    }
    {
        ZipReader z4;
        CHECK(!z4.open(bytesOf("this is not a zip file at all"), err), "garbage refused");
    }
}

// ---------------------------------------------------------------- ABI checks
void testAbi() {
    const Manifest m = parseOk(manifestFor(g_fake));
    std::string err;
    CHECK(probeLibrary(g_fake, m, err), "fake loads: %s", err.c_str());
    {
        const Manifest other = parseOk(manifestFor(g_fake, {}, 0, "other"));
        CHECK(!probeLibrary(g_fake, other, err) && contains(err, "id"), "id mismatch: '%s'", err.c_str());
    }
    CHECK(!probeLibrary(g_badAbi, m, err) && contains(err, "ABI"), "wrong ABI: '%s'", err.c_str());
    if (!g_shortVt.empty())
        CHECK(!probeLibrary(g_shortVt, m, err) && contains(err, "process_iq"), "short vtable: '%s'", err.c_str());
    CHECK(!probeLibrary("/nonexistent/none.so", m, err) && !err.empty(), "missing library");
    CHECK(!probeLibrary(g_host, m, err) && !err.empty(), "executable without the entry");
    Opt o(g_fake, "refuse");
    auto r = startInProcess(o.o, err);
    CHECK(!r && contains(err, "refused"), "refuse mode: '%s'", err.c_str());
}

// ---------------------------------------------------------------- in-process
void testInProcess() {
    Opt o(g_fake, "ok");
    std::string err;
    auto r = startInProcess(o.o, err);
    CHECK(r != nullptr, "start: %s", err.c_str());
    if (!r) return;
    r->configure(100e6, 1e6);
    uint64_t first = 0;
    feedZeros(*r, 10, 4096, 100e6, 1e6, first);
    const std::string want = "40960 samples at 100000000 Hz / 1000000 sps";
    const bool got = waitFor([&] { return startsWith(statusText(o.results, "n"), want); }, 5000);
    CHECK(got, "status '%s'", statusText(o.results, "n").c_str());
    const auto lg = o.results->logTail(10);
    bool seen = false;
    for (const auto& l : lg) if (contains(l, "100000000 1000000")) seen = true;
    CHECK(seen, "configure reached the plugin");
    const auto t0 = Clock::now();
    r->stop();
    CHECK(since(t0) < 1.0, "stop took %.2f s", since(t0));
    CHECK(r->state() == RunState::Stopped, "state %s", runStateName(r->state()));
}

void testWatchdog() {
    {
        Opt o(g_fake, "loop", 0, 0.4);
        std::string err;
        auto r = startInProcess(o.o, err);
        CHECK(r != nullptr, "start loop: %s", err.c_str());
        if (!r) return;
        r->configure(100e6, 1e6);
        uint64_t first = 0;
        const auto t0 = Clock::now();
        feedZeros(*r, 1, 1024, 100e6, 1e6, first);
        CHECK(waitFor([&] { return r->state() == RunState::Hung; }, 15000), "becomes Hung");
        CHECK(since(t0) < 8.0, "Hung after %.2f s", since(t0));
        CHECK(contains(r->lastError(), "stopped answering"), "error '%s'", r->lastError().c_str());
        feedZeros(*r, 5, 1024, 100e6, 1e6, first);
        CHECK(waitFor([&] { return r->droppedBlocks() > 0; }, 2000), "blocks after the hang are counted as dropped");
        const auto t1 = Clock::now();
        r->stop();
        CHECK(since(t1) < 8.0, "stop of a stuck plugin took %.2f s", since(t1));
    }
    {
        Opt o(g_fake, "hang-create", 0, 0.4);
        std::string err;
        auto r = startInProcess(o.o, err);
        CHECK(!r && contains(err, "stopped answering"), "hang-create: '%s'", err.c_str());
    }
}

void testFloodAndPerms() {
    {
        Opt o(g_fake, "flood");
        std::string err;
        auto r = startInProcess(o.o, err);
        CHECK(r != nullptr, "flood start: %s", err.c_str());
        if (r) {
            waitFor([&] { return !statusText(o.results, "flood").empty(); }, 10000);
            CHECK(statusText(o.results, "flood") == "tables=8 plot=0 img=-2 badimg=-1 map=-1", "flood status '%s'", statusText(o.results, "flood").c_str());
            const Snapshot s = o.results->snapshot();
            CHECK(s.tables.size() == kMaxTables, "tables %zu", s.tables.size());
            bool rowsOk = false;
            for (const auto& t : s.tables) if (t.id == "t0") rowsOk = t.rows.size() == kMaxRows;
            CHECK(rowsOk, "t0 holds kMaxRows rows");
            CHECK(o.results->approxBytes() < (16u << 20), "memory %zu", o.results->approxBytes());
            r->stop();
        }
    }
    {
        Opt o(g_fake, "perm", 0, 2.0, "/tmp/x");
        std::string err;
        auto r = startInProcess(o.o, err);
        CHECK(r != nullptr, "perm start: %s", err.c_str());
        if (r) {
            waitFor([&] { return !statusText(o.results, "perm").empty(); }, 5000);
            CHECK(statusText(o.results, "perm") == "audio=-3 dir=-3 path=", "no permission: '%s'", statusText(o.results, "perm").c_str());
            r->stop();
        }
    }
    {
        Opt o(g_fake, "perm", PermAudioOut | PermFilesystem, 2.0, "/tmp/x");
        std::string err;
        auto r = startInProcess(o.o, err);
        CHECK(r != nullptr, "perm start 2: %s", err.c_str());
        if (r) {
            waitFor([&] { return !statusText(o.results, "perm").empty(); }, 5000);
            CHECK(statusText(o.results, "perm") == "audio=0 dir=0 path=/tmp/x", "with permissions: '%s'", statusText(o.results, "perm").c_str());
            r->stop();
        }
    }
}

// ---------------------------------------------------------------- helper process
void testProcess() {
#ifndef _WIN32
    std::string err;
    {
        Opt o(g_fake, "ok");
        auto r = startProcess(o.o, err);
        CHECK(r != nullptr, "helper start: %s", err.c_str());
        if (r) {
            r->configure(433e6, 2e6);
            std::vector<float> z(2 * 70000, 0.0f);
            IqMeta m{433e6, 2e6, 0, 0};
            r->feedIq(z.data(), 70000, m);
            const bool ok = waitFor([&] {
                const std::string t = statusText(o.results, "n");
                return startsWith(t, "70000 samples at") || startsWith(t, "4464 samples at");
            }, 10000);
            CHECK(ok, "helper status '%s'", statusText(o.results, "n").c_str());
            bool seen = false;
            waitFor([&] {
                for (const auto& l : o.results->logTail(20)) if (contains(l, "433000000 2000000")) seen = true;
                return seen;
            }, 5000);
            CHECK(seen, "configure reached the helper's plugin");
            r->stop();
        }
    }
    {
        Opt o(g_fake, "loop", 0, 0.4);
        auto r = startProcess(o.o, err);
        CHECK(r != nullptr, "helper loop start: %s", err.c_str());
        if (r) {
            r->configure(100e6, 1e6);
            uint64_t first = 0;
            const auto t0 = Clock::now();
            feedZeros(*r, 1, 1024, 100e6, 1e6, first);
            CHECK(waitFor([&] { return r->state() == RunState::Hung; }, 4000), "helper loop becomes Hung");
            CHECK(since(t0) < 3.0, "Hung after %.2f s", since(t0));
            r->stop();
        }
    }
    {
        Opt o(g_fake, "crash");
        auto r = startProcess(o.o, err);
        CHECK(r != nullptr, "helper crash start: %s", err.c_str());
        if (r) {
            r->configure(100e6, 1e6);
            uint64_t first = 0;
            feedZeros(*r, 1, 1024, 100e6, 1e6, first);
            CHECK(waitFor([&] { return r->state() == RunState::Failed; }, 5000), "crashing plugin: state %s", runStateName(r->state()));
            r->stop();
        }
    }
    {
        Opt o(g_fake, "refuse");
        auto r = startProcess(o.o, err);
        CHECK(!r && !err.empty(), "helper: refuse reported ('%s')", err.c_str());
    }
    {
        Opt o(g_fake, "ok");
        o.o.hostExe = "/nonexistent/onair-plugin-host";
        auto r = startProcess(o.o, err);
        CHECK(!r && !err.empty(), "missing helper program refused");
    }
    {
        Opt o(g_badAbi, "ok");
        auto r = startProcess(o.o, err);
        CHECK(!r && contains(err, "ABI"), "wrong ABI inside the helper: '%s'", err.c_str());
    }
#endif
}

// ---------------------------------------------------------------- manager
struct Rows {
    std::mutex mu;
    std::string id;
    size_t frames = 0;
    double rate = 0;
    int calls = 0;
};

void testManager() {
    Env env("manager");
    const fs::path pdir = env.dir / "plugins";
    installFake(pdir, "fake", PermAudioOut | PermFilesystem);
    ManagerConfig cfg;
    cfg.pluginsDir = pdir.string();
    cfg.hostVersion = "0.2.10";
    cfg.hostExe = g_host;
    auto mgr = std::make_unique<Manager>(cfg);
    mgr->scan();
    mgr->beginSession();
    Entry e;
    CHECK(mgr->find("fake", e), "fake discovered");
    CHECK(e.valid && !e.enabled, "default: valid %d enabled %d (%s)", (int)e.valid, (int)e.enabled, e.error.c_str());
    std::string err;
    CHECK(mgr->start("fake", "ok", err) == nullptr && contains(err, "disabled"), "disabled start refused: '%s'", err.c_str());

    {
        const auto rows = mgr->modeRows();
        CHECK(rows.size() == 9, "mode rows %zu", rows.size());
        CHECK(!rows.empty() && rows[0].number == kFirstModeNumber, "first number %d", rows.empty() ? 0 : rows[0].number);
        CHECK(!rows.empty() && !rows[0].available, "not available while off");
    }
    CHECK(mgr->setEnabled("fake", true, err), "enable: %s", err.c_str());
    CHECK(mgr->find("fake", e) && e.needsPrompt(), "needs the permission prompt");
    CHECK(mgr->start("fake", "ok", err) == nullptr && contains(err, "permissions"), "start before answering: '%s'", err.c_str());
    CHECK(mgr->setGranted("fake", PermFilesystem, err), "grant filesystem: %s", err.c_str());
    CHECK(mgr->find("fake", e) && e.granted == PermFilesystem && !e.needsPrompt(), "only filesystem granted (%u)", e.granted);
    for (const auto& r : mgr->modeRows()) CHECK(r.available, "row %d available", r.number);

    // the audio sink and the sound of a plugin
    Rows sink;
    mgr->setAudioSink([&](const std::string& id, const float*, size_t n, double rate) {
        std::lock_guard<std::mutex> lk(sink.mu);
        sink.id = id; sink.frames = n; sink.rate = rate; sink.calls++;
        return 0;
    });
    {
        Runner* r = mgr->start("fake", "perm", err);
        CHECK(r != nullptr, "start perm: %s", err.c_str());
        if (r) {
            waitFor([&] { return !mgr->results("fake", "perm")->snapshot().status.empty(); }, 5000);
            const std::string t = statusText(mgr->results("fake", "perm"), "perm");
            CHECK(startsWith(t, "audio=-3 dir=0 path="), "audio not granted: '%s'", t.c_str());
            CHECK(fs::exists(pdir / ".running"), "crash marker while code runs");
            mgr->stop("fake", "perm");
            CHECK(!fs::exists(pdir / ".running"), "marker removed when the last plugin stops");
        }
    }
    CHECK(mgr->setGranted("fake", PermFilesystem | PermAudioOut, err), "grant audio: %s", err.c_str());
    {
        Runner* r = mgr->start("fake", "perm", err);
        CHECK(r != nullptr, "start perm 2: %s", err.c_str());
        if (r) {
            CHECK(waitFor([&] { std::lock_guard<std::mutex> lk(sink.mu); return sink.calls > 0; }, 5000), "sink got audio");
            std::lock_guard<std::mutex> lk(sink.mu);
            CHECK(sink.id == "fake" && sink.frames == 8 && sink.rate == 48000, "sink: %s %zu %.0f", sink.id.c_str(), sink.frames, sink.rate);
        }
        mgr->stop("fake", "perm");
    }

    // settings
    {
        Runner* r = mgr->start("fake", "gain", err);
        CHECK(r != nullptr, "start gain: %s", err.c_str());
        if (r) {
            CHECK(mgr->setSetting("fake", "gain", "7.5"), "set gain");
            CHECK(!mgr->setSetting("fake", "nokey", "1"), "unknown key refused");
            uint64_t first = 0;
            r->configure(100e6, 1e6);
            const bool ok = waitFor([&] {
                feedZeros(*r, 1, 256, 100e6, 1e6, first);
                return statusText(mgr->results("fake", "gain"), "gain") == "gain=7.50";
            }, 5000);
            CHECK(ok, "gain reached the plugin: '%s'", statusText(mgr->results("fake", "gain"), "gain").c_str());
        }
        mgr->stop("fake", "gain");
    }

    // an event from a plugin reaches the automation engine
    {
        std::mutex mu;
        std::vector<au::Event> got;
        au::global().setTap([&](const au::Event& ev) { std::lock_guard<std::mutex> lk(mu); got.push_back(ev); }, au::familyBit(au::FPlugin));
        Runner* r = mgr->start("fake", "event", err);
        CHECK(r != nullptr, "start event: %s", err.c_str());
        if (r) {
            uint64_t first = 0;
            r->configure(100e6, 1e6);
            feedZeros(*r, 2, 256, 100e6, 1e6, first);
            const bool ok = waitFor([&] { au::global().drain(); std::lock_guard<std::mutex> lk(mu); return !got.empty(); }, 5000);
            CHECK(ok, "event arrived");
            std::lock_guard<std::mutex> lk(mu);
            if (!got.empty()) {
                const au::Event& ev = got[0];
                CHECK(ev.type == "plugin.hello_world", "type '%s'", ev.type.c_str());
                CHECK(ev.f.count("n") == 1, "field n");
                CHECK(ev.f.count("who") == 1 && ev.f.at("who").s == "fake", "field who");
                CHECK(ev.mode == "plugin:fake", "mode '%s'", ev.mode.c_str());
            }
        }
        mgr->stop("fake", "event");
        au::global().setTap(nullptr, 0);
    }

    // numbering survives a restart and is never reused
    {
        mgr.reset();
        mgr = std::make_unique<Manager>(cfg);
        mgr->scan();
        mgr->beginSession();
        CHECK(mgr->modeNumber("fake", "ok") == 1000, "fake/ok = %d", mgr->modeNumber("fake", "ok"));
        installFake(pdir, "fake2");
        mgr->scan();
        CHECK(mgr->modeNumber("fake2", "ok") == 1009, "fake2/ok = %d", mgr->modeNumber("fake2", "ok"));
        std::string pid, mid;
        CHECK(mgr->modeFromNumber(1009, pid, mid) && pid == "fake2" && mid == "ok", "1009 maps back to fake2/ok");
        CHECK(mgr->remove("fake2", err), "remove fake2: %s", err.c_str());
        CHECK(!fs::exists(pdir / "fake2"), "folder deleted");
        installFake(pdir, "fake2");
        mgr->scan();
        CHECK(mgr->modeNumber("fake2", "ok") == 1009, "reinstalled fake2/ok = %d", mgr->modeNumber("fake2", "ok"));
        mgr->remove("fake2", err);
        installFake(pdir, "fake3");
        mgr->scan();
        CHECK(mgr->modeNumber("fake3", "ok") > 1017, "fake3/ok = %d", mgr->modeNumber("fake3", "ok"));
    }
    mgr->endSession();
}

void testSafeMode() {
    Env env("safe");
    const fs::path pdir = env.dir / "plugins";
    installFake(pdir, "fake");
    ManagerConfig cfg;
    cfg.pluginsDir = pdir.string();
    cfg.hostVersion = "0.2.10";
    cfg.hostExe = g_host;
    std::string err;
    {
        Manager a(cfg);
        a.scan();
        a.beginSession();
        CHECK(!a.safeMode(), "fresh start is not safe mode");
        CHECK(a.setEnabled("fake", true, err), "enable: %s", err.c_str());
        a.endSession();
    }
    writeFile(pdir / ".running", "fake\n");   // a run that did not end cleanly
    {
        Manager b(cfg);
        b.scan();
        b.beginSession();
        CHECK(b.safeMode(), "a leftover marker turns safe mode on");
        CHECK(contains(b.safeModeReason(), "fake"), "reason '%s'", b.safeModeReason().c_str());
        CHECK(b.start("fake", "ok", err) == nullptr && contains(err, "safe mode"), "start in safe mode: '%s'", err.c_str());
        Entry e;
        CHECK(b.find("fake", e) && !e.enabled, "the plugin that was running is off");
        for (const auto& r : b.modeRows()) CHECK(!r.available, "row %d unavailable in safe mode", r.number);
    }
    {
        Manager c(cfg);
        c.scan();
        c.beginSession();
        CHECK(c.safeMode(), "safe mode persists");
        c.leaveSafeMode();
        CHECK(!c.safeMode(), "left safe mode");
    }
    {
        Manager d(cfg);
        d.scan();
        d.beginSession();
        CHECK(!d.safeMode(), "the start after leaving is normal");
        CHECK(d.setEnabled("fake", true, err), "enable again: %s", err.c_str());
        Runner* r = d.start("fake", "ok", err);
        CHECK(r != nullptr, "normal start: %s", err.c_str());
        d.stop("fake", "ok");
        d.forceSafeMode(true);
        CHECK(d.start("fake", "ok", err) == nullptr && contains(err, "safe mode"), "forced safe mode blocks starting: '%s'", err.c_str());
        d.forceSafeMode(false);
        d.endSession();
    }
#ifndef _WIN32
    {   // a crashing plugin in a helper process is switched off by tick()
        Manager h(cfg);
        h.scan();
        h.beginSession();
        h.leaveSafeMode();
        h.setEnabled("fake", true, err);
        h.setOutOfProcess("fake", true);
        Runner* r = h.start("fake", "crash", err);
        CHECK(r != nullptr, "helper start: %s", err.c_str());
        if (r) {
            uint64_t first = 0;
            r->configure(100e6, 1e6);
            feedZeros(*r, 1, 256, 100e6, 1e6, first);
            const bool off = waitFor([&] { h.tick(au::wallNow()); return h.running("fake", "crash") == nullptr; }, 8000);
            CHECK(off, "the failed helper plugin is no longer running");
            Entry e;
            CHECK(h.find("fake", e) && !e.enabled, "entry disabled after the failure");
            CHECK(!h.log("fake").empty(), "failure is in the plugin log");
            CHECK(!fs::exists(pdir / ".running"), "no crash marker for helper plugins");
        }
        // helper audio reaches the sink
        std::mutex mu;
        size_t frames = 0;
        double rate = 0;
        h.setAudioSink([&](const std::string&, const float*, size_t n, double rt) { std::lock_guard<std::mutex> lk(mu); frames = n; rate = rt; return 0; });
        h.setEnabled("fake", true, err);
        h.setGranted("fake", PermAudioOut, err);
        Runner* r2 = h.start("fake", "perm", err);
        CHECK(r2 != nullptr, "helper perm start: %s", err.c_str());
        if (r2) {
            CHECK(waitFor([&] { std::lock_guard<std::mutex> lk(mu); return frames != 0; }, 8000), "helper audio arrived");
            std::lock_guard<std::mutex> lk(mu);
            CHECK(frames == 8 && rate == 48000, "helper audio %zu frames at %.0f", frames, rate);
        }
        h.stopAll();
        h.endSession();
    }
#endif
}

// ---------------------------------------------------------------- install
std::vector<uint8_t> pluginZip(const std::string& manifest, const std::string& libPath, const std::string& prefix = {}, const std::string& libName = {}) {
    std::vector<std::pair<std::string, std::vector<uint8_t>>> files;
    files.push_back({prefix + "manifest.json", bytesOf(manifest)});
    if (!libPath.empty()) files.push_back({prefix + (libName.empty() ? baseName(libPath) : libName), readAll(libPath)});
    return zipStore(files);
}

void testInstall() {
    Env env("install");
    const fs::path pdir = env.dir / "plugins";
    ManagerConfig cfg;
    cfg.pluginsDir = pdir.string();
    cfg.hostVersion = "0.2.10";
    cfg.hostExe = g_host;
    Manager mgr(cfg);
    mgr.scan();
    std::string id, err;
    CHECK(mgr.installBytes(pluginZip(manifestFor(g_fake), g_fake), id, err) && id == "fake", "install: %s", err.c_str());
    Entry e;
    CHECK(mgr.find("fake", e) && e.valid, "installed plugin is valid (%s)", e.error.c_str());
    CHECK(mgr.installBytes(pluginZip(manifestFor(g_fake), g_fake, "fake/"), id, err), "a single top folder is accepted: %s", err.c_str());

    CHECK(!mgr.installBytes(pluginZip(manifestFor(g_fake), {}), id, err) && contains(err, "library"), "missing library: '%s'", err.c_str());
    CHECK(!mgr.installBytes(zipStore({{"readme.txt", bytesOf("x")}, {baseName(g_fake), readAll(g_fake)}}), id, err), "no manifest refused");
    CHECK(!mgr.installBytes(pluginZip("{\"id\":", g_fake), id, err), "bad manifest refused");
    {
        const auto evil = zipStore({{"manifest.json", bytesOf(manifestFor(g_fake))}, {baseName(g_fake), readAll(g_fake)}, {"../../evil.so", bytesOf("x")}});
        CHECK(!mgr.installBytes(evil, id, err), "../../evil.so refused");
        CHECK(!fs::exists(env.dir.parent_path() / "evil.so") && !fs::exists(env.dir / "evil.so"), "nothing written outside");
    }
    CHECK(!mgr.installBytes(bytesOf("garbage that is not a zip"), id, err), "garbage refused");
    CHECK(!mgr.installBytes(pluginZip(manifestFor(g_fake, ",\"minimum_onair\":\"9.9.9\""), g_fake), id, err) && contains(err, "newer"), "needs a newer OnAir: '%s'", err.c_str());

    // an update keeps data/, refreshes manifest and settings, loads the new library
    {
        const fs::path keep = pdir / "fake" / "data" / "keep.txt";
        writeFile(keep, "mine");
        CHECK(mgr.installBytes(pluginZip(manifestFor(g_fake, {}, 0, "fake", "mode", "1.3.0", 50), g_fake), id, err), "update: %s", err.c_str());
        CHECK(fs::exists(keep), "data folder kept");
        mgr.scan();
        CHECK(mgr.find("fake", e) && e.m.version == "1.3.0", "version %s", e.m.version.c_str());
        CHECK(mgr.setSetting("fake", "gain", "30"), "set 30");
        CHECK(mgr.settings("fake")->number("gain", -1) == 30, "range max is now 50");
        const bool installed = mgr.installBytes(pluginZip(manifestFor(g_fake, {}, 0, "fake", "mode", "1.4.0", 50), g_badAbi, "", baseName(g_fake)), id, err);
        if (installed) {
            mgr.scan();
            Entry u;
            std::string perr;
            CHECK(mgr.find("fake", u) && !probeLibrary(u.libraryPath, u.m, perr) && contains(perr, "ABI"), "the updated library is the new one: '%s'", perr.c_str());
        } else {
            CHECK(contains(err, "ABI"), "update with wrong ABI refused: '%s'", err.c_str());
        }
    }
#ifndef _WIN32
    {
        const fs::path big = env.dir / "big.onairplugin";
        {
            std::ofstream f(big, std::ios::binary);
            f.seekp(301ll * 1024 * 1024);
            f.put('x');
        }
        CHECK(!mgr.installFile(big.string(), id, err) && contains(err, "large"), "a file of 300 MiB or more is refused: '%s'", err.c_str());
    }
#endif
    CHECK(!mgr.remove("nothere", err), "remove of an unknown id fails");
    CHECK(mgr.remove("fake", err), "remove: %s", err.c_str());
    CHECK(!mgr.find("fake", e), "removed plugin is gone");
}

// ---------------------------------------------------------------- bundled examples
void testExamples() {
    Env env("examples");
    ManagerConfig cfg;
    cfg.pluginsDir = (env.dir / "plugins").string();
    cfg.bundledDir = g_examples;
    cfg.hostVersion = "0.2.10";
    Manager mgr(cfg);
    mgr.scan();
    mgr.beginSession();
    for (const char* id : {"tone-detector", "burst-counter", "log-to-file"}) {
        Entry e;
        CHECK(mgr.find(id, e) && e.valid && e.bundled, "example %s valid and bundled (%s)", id, e.error.c_str());
    }
    std::string err;
    {   // tone detector
        mgr.setEnabled("tone-detector", true, err);
        Runner* r = mgr.start("tone-detector", "tone", err);
        CHECK(r != nullptr, "tone-detector start: %s", err.c_str());
        if (r) {
            r->configure(100e6, 1e6);
            const auto iq = tone(64 * 4096, 1e6, 50e3, 0.5);
            for (int i = 0; i < 64; i++) {
                IqMeta m{100e6, 1e6, 0, (uint64_t)i * 4096};
                r->feedIq(iq.data() + (size_t)i * 4096 * 2, 4096, m);
            }
            auto res = mgr.results("tone-detector", "tone");
            const bool ok = waitFor([&] { return contains(statusText(res, "tone"), "Hz from centre"); }, 8000);
            CHECK(ok, "tone status '%s'", statusText(res, "tone").c_str());
            double hz = 0, db = 0;
            if (sscanf(statusText(res, "tone").c_str(), "%lf Hz from centre, %lf dBFS", &hz, &db) == 2) {
                CHECK(std::fabs(hz - 50000) < 300, "tone at %.1f Hz", hz);
                CHECK(db > -12 && db < 0, "level %.1f dBFS", db);
            } else {
                CHECK(false, "tone status not parseable");
            }
            const Snapshot s = res->snapshot();
            CHECK(s.plots.size() == 1 && s.plots[0].data.size() == 4096, "one spectrum of 4096 values");
        }
        mgr.stop("tone-detector", "tone");
    }
    {   // burst counter
        mgr.setEnabled("burst-counter", true, err);
        Runner* r = mgr.start("burst-counter", "bursts", err);
        CHECK(r != nullptr, "burst-counter start: %s", err.c_str());
        if (r) {
            r->configure(433.92e6, 1e6);
            const size_t total = 1000000;
            std::vector<float> iq(2 * total);
            uint32_t seed = 12345;
            auto rnd = [&] { seed = seed * 1664525u + 1013904223u; return (float)((seed >> 8) & 0xffff) / 65536.0f - 0.5f; };
            for (size_t i = 0; i < total; i++) {
                float a = 0.02f;
                for (size_t b : {100000u, 400000u, 700000u}) if (i >= b && i < b + 20000) a = 0.6f;
                iq[2 * i] = a * rnd();
                iq[2 * i + 1] = a * rnd();
            }
            for (size_t off = 0; off < total; off += 4096) {
                const size_t n = std::min<size_t>(4096, total - off);
                IqMeta m{433.92e6, 1e6, 100.0 + (double)off / 1e6, (uint64_t)off};
                r->feedIq(iq.data() + 2 * off, n, m);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            auto res = mgr.results("burst-counter", "bursts");
            const bool ok = waitFor([&] { return statusText(res, "count") == "3 bursts"; }, 8000);
            CHECK(ok, "burst status '%s'", statusText(res, "count").c_str());
            const Snapshot s = res->snapshot();
            if (!s.tables.empty() && !s.tables[0].rows.empty()) {
                const auto& row = s.tables[0].rows.front();
                CHECK(std::fabs(row[1].d - 100.1) < 0.02, "first burst at %.3f", row[1].d);
                CHECK(std::fabs(row[2].d - 20.0) < 5.0, "first burst %.1f ms long", row[2].d);
            } else {
                CHECK(false, "no burst rows");
            }
        }
        mgr.stop("burst-counter", "bursts");
    }
    {   // log to file
        CHECK(mgr.setEnabled("log-to-file", true, err), "enable log-to-file: %s", err.c_str());
        CHECK(mgr.start("log-to-file", "", err) == nullptr, "refuses to start before the filesystem permission is granted");
        CHECK(mgr.setGranted("log-to-file", PermFilesystem, err), "grant: %s", err.c_str());
        CHECK(mgr.setSetting("log-to-file", "prefix", "adsb."), "prefix set");
        Runner* r = mgr.start("log-to-file", "", err);
        CHECK(r != nullptr, "log-to-file start: %s", err.c_str());
        if (r) {
            au::Event a("adsb.aircraft");
            a.at(1000.0, "ADS-B", 1090e6).str("hex", "4CA2B1").num("alt_ft", 12000);
            au::Event p("pager.message");
            p.at(1001.0, "POCSAG", 152e6).str("text", "hello");
            mgr.dispatchEvent(a);
            mgr.dispatchEvent(p);
            const fs::path log = env.dir / "plugins" / "log-to-file" / "data" / "events.log";
            auto text = [&] { auto b = readAll(log.string()); return std::string(b.begin(), b.end()); };
            const bool ok = waitFor([&] { return contains(text(), "adsb.aircraft"); }, 5000);
            CHECK(ok, "events.log written");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            const std::string t = text();
            CHECK(contains(t, "hex=\"4CA2B1\"") && contains(t, "alt_ft=12000"), "fields in the log: %s", t.c_str());
            CHECK(!contains(t, "pager.message"), "filtered event not logged");
        }
        mgr.stop("log-to-file", "");
    }
    mgr.stopAll();
    mgr.endSession();
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 5) {
        printf("usage: test_plugin <onair-plugin-host> <examples dir> <fake plugin lib> <fake lib with wrong ABI> [fake lib with a short vtable]\n");
        return 2;
    }
    g_host = argv[1];
    g_examples = argv[2];
    g_fake = argv[3];
    g_badAbi = argv[4];
    if (argc > 5) g_shortVt = argv[5];
    testManifest();
    testResults();
    testZip();
    testAbi();
    testInProcess();
    testWatchdog();
    testFloodAndPerms();
    testProcess();
    testManager();
    testSafeMode();
    testInstall();
    testExamples();
    return testSummary("plugin");
}
