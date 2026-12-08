// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Incognito redirection in a scratch home: no file outside the throwaway folder may be created or changed.
#include "dect2/codec/codec_paths.h"
#include "dect2/common/incognito.h"
#include "dect2/engine/crash_report.h"
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <random>
#include <string>

namespace fs = std::filesystem;
namespace inc = dect2::incognito;

static int failed = 0;
static void check(bool ok, const std::string& what) { if (!ok) { failed++; printf("FAIL: %s\n", what.c_str()); } }

static void setEnv(const char* name, const std::string& v) {
#ifdef _WIN32
    _putenv_s(name, v.c_str());
#else
    setenv(name, v.c_str(), 1);
#endif
}
static std::string env(const char* name) { const char* v = getenv(name); return v ? v : ""; }
static void write(const fs::path& p, const std::string& text) { fs::create_directories(p.parent_path()); std::ofstream(p) << text; }

// every file and folder under dir except the throwaway folder: contents and write time
static std::map<std::string, std::string> snapshot(const fs::path& dir, const std::string& skip) {
    std::map<std::string, std::string> m;
    for (fs::recursive_directory_iterator it(dir), end; it != end; ++it) {
        const std::string p = it->path().string();
        if (!skip.empty() && p == skip) { it.disable_recursion_pending(); continue; }
        if (!it->is_regular_file()) { m[p] = "dir"; continue; }
        std::ifstream f(it->path(), std::ios::binary);
        m[p] = std::string(std::istreambuf_iterator<char>(f), {}) + "@" + std::to_string((long long)it->last_write_time().time_since_epoch().count());
    }
    return m;
}

int main() {
    std::random_device rd;
    const fs::path scratch = fs::temp_directory_path() / ("onair-test-incognito-" + std::to_string(rd()));
    const fs::path home = scratch / "home", tmp = scratch / "tmp";
    fs::create_directories(home);
    fs::create_directories(tmp);
    for (const char* n : {"HOME", "USERPROFILE"}) setEnv(n, home.string());
    for (const char* n : {"TMPDIR", "TMP", "TEMP"}) setEnv(n, tmp.string());
    setEnv("APPDATA", (home / "appdata").string());
    setEnv("LOCALAPPDATA", (home / "local").string());
    setEnv("XDG_CONFIG_HOME", (home / ".config").string());
    setEnv("XDG_DATA_HOME", (home / ".local/share").string());
    setEnv("XDG_CACHE_HOME", (home / ".cache").string());
    setEnv("DECT2_DATA_DIR", "");

#ifdef _WIN32
    const fs::path realData = home / "local" / "OnAir", realConfig = home / "appdata" / "OnAir";
#elif defined(__APPLE__)
    const fs::path realData = home / "Library/Application Support/OnAir", realConfig;
#else
    const fs::path realData = home / ".local/share/onair", realConfig = home / ".config/onair";
#endif
    write(realData / "memories.json", "[1]");
    write(realData / "last-session.txt", "history");
    if (!realConfig.empty()) write(realConfig / "settings.conf", "a=1\n");
    const std::string codecs = dect2::codec::userCodecDir();

    // a folder left by a run that crashed
    const fs::path stale = tmp / "onair-incognito-1";
    write(stale / "lock", "");
    write(stale / "data" / "x", "x");
    const auto before = snapshot(home, "");

    inc::removeStale();
    check(!fs::exists(stale), "the folder of a crashed run is removed");
    std::string err;
    if (!inc::begin(err)) { printf("FAIL: begin: %s\n", err.c_str()); return 1; }
    const std::string root = inc::root();
    inc::removeStale();
    check(fs::exists(root), "the folder in use is kept");
    check(dect2::codec::userCodecDir() == codecs, "codecs are still read from the real folder");

    const char* names[] = {"HOME", "TMPDIR", "XDG_CONFIG_HOME", "XDG_CACHE_HOME", "XDG_DATA_HOME", "DECT2_DATA_DIR"};
    const char* winNames[] = {"APPDATA", "LOCALAPPDATA", "USERPROFILE", "TEMP", "TMP", "DECT2_DATA_DIR"};
#ifdef _WIN32
    const auto& used = winNames;
    (void)names;
#else
    const auto& used = names;
    (void)winNames;
#endif
    for (const char* n : used) {
        check(env(n).rfind(root, 0) == 0, std::string(n) + " points into the throwaway folder");
        write(fs::path(env(n)) / "written.txt", n);   // what any code that follows this variable would do
    }
    check(fs::exists(fs::path(env("DECT2_DATA_DIR")) / "memories.json"), "saved lists are copied in");
    check(!fs::exists(fs::path(env("DECT2_DATA_DIR")) / "last-session.txt"), "histories are not copied");

    // the crash handler and the log, as the program starts them
    check(dect2::crash::logDir().rfind(root, 0) == 0, "logs and crash reports go to the throwaway folder");
    dect2::crash::install();
    dect2::crash::startLog();

    const auto after = snapshot(home, "");
    for (const auto& [p, v] : after) {
        const auto it = before.find(p);
        check(it != before.end(), "created outside: " + p);
        if (it != before.end()) check(it->second == v, "changed outside: " + p);
    }
    check(after.size() == before.size(), "nothing outside was removed");
    for (const auto& e : fs::directory_iterator(tmp)) check(e.path().string() == root, "left in the temporary folder: " + e.path().string());

    inc::end();
#ifndef _WIN32
    check(!fs::exists(root), "the throwaway folder is deleted on exit");
#endif
    std::error_code ec;
    fs::remove_all(scratch, ec);
    printf(failed ? "%d checks failed\n" : "incognito ok\n", failed);
    return failed ? 1 : 0;
}
