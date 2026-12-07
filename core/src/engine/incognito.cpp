// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/incognito.h"
#include "dect2/codec/codec_paths.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>
#ifdef _WIN32
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace fs = std::filesystem;

namespace dect2::incognito {
namespace {

constexpr const char* kPrefix = "onair-incognito-";
std::string gRoot;

std::string utf8(const fs::path& p) { const auto s = p.u8string(); return std::string(s.begin(), s.end()); }
fs::path toPath(const std::string& s) { return fs::path(reinterpret_cast<const char8_t*>(s.c_str())); }

#ifdef _WIN32
HANDLE gLock = INVALID_HANDLE_VALUE;
fs::path envPath(const char* name) {
    const std::wstring w(name, name + strlen(name));
    const wchar_t* v = _wgetenv(w.c_str());
    return v ? fs::path(v) : fs::path();
}
void setEnv(const char* name, const fs::path& v) {
    const std::wstring w(name, name + strlen(name));
    _wputenv_s(w.c_str(), v.c_str());
}
#else
int gLock = -1;
fs::path envPath(const char* name) { const char* v = getenv(name); return v && *v ? fs::path(v) : fs::path(); }
void setEnv(const char* name, const fs::path& v) { setenv(name, v.c_str(), 1); }
#endif

// copies one file or folder when it exists; never creates anything on the source side
void seed(const fs::path& from, const fs::path& to) {
    std::error_code ec;
    if (!fs::exists(from, ec)) return;
    fs::create_directories(to.parent_path(), ec);
    fs::copy(from, to, fs::copy_options::recursive | fs::copy_options::overwrite_existing, ec);
}

// the user's own folders, worked out like app/platform does, without making them
struct RealDirs { fs::path config, data; };
RealDirs realDirs() {
    RealDirs r;
#ifdef _WIN32
    r.config = envPath("APPDATA") / "OnAir";
    r.data = envPath("LOCALAPPDATA") / "OnAir";
#else
    const fs::path home = envPath("HOME");
#ifdef __APPLE__
    r.data = home / "Library/Application Support/OnAir";   // macOS settings are NSUserDefaults (platform_cocoa.mm), not a file
#else
    r.config = (envPath("XDG_CONFIG_HOME").empty() ? home / ".config" : envPath("XDG_CONFIG_HOME")) / "onair";
    r.data = (envPath("XDG_DATA_HOME").empty() ? home / ".local/share" : envPath("XDG_DATA_HOME")) / "onair";
#endif
#endif
    if (const fs::path o = envPath("DECT2_DATA_DIR"); !o.empty()) { r.data = o; return r; }
    std::ifstream f(r.data / "datadir.txt");   // the folder chosen in the settings (app/platform/datadir_ptr.h)
    std::string line;
    if (f && std::getline(f, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        std::error_code ec;
        if (!line.empty() && fs::is_directory(toPath(line), ec)) r.data = toPath(line);
    }
    return r;
}

bool lockFolder(const fs::path& dir) {
#ifdef _WIN32
    gLock = CreateFileW((dir / "lock").c_str(), GENERIC_WRITE, 0, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
    return gLock != INVALID_HANDLE_VALUE;
#else
    gLock = open((dir / "lock").c_str(), O_CREAT | O_RDWR | O_CLOEXEC, 0600);
    return gLock >= 0 && flock(gLock, LOCK_EX | LOCK_NB) == 0;
#endif
}

// true when no running program holds the folder and it is ours
bool abandoned(const fs::path& dir) {
    std::error_code ec;
    if (!fs::is_directory(fs::symlink_status(dir, ec))) return false;
#ifndef _WIN32
    struct stat st {};
    if (lstat(dir.c_str(), &st) != 0 || st.st_uid != geteuid()) return false;
#endif
    if (!fs::exists(dir / "lock", ec)) {   // just being made by another start, unless it is old
        const auto t = fs::last_write_time(dir, ec);
        return !ec && fs::file_time_type::clock::now() - t > std::chrono::minutes(1);
    }
#ifdef _WIN32
    HANDLE h = CreateFileW((dir / "lock").c_str(), GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (h == INVALID_HANDLE_VALUE) return false;
    CloseHandle(h);
    return true;
#else
    const int fd = open((dir / "lock").c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) return false;
    const bool free = flock(fd, LOCK_EX | LOCK_NB) == 0;
    close(fd);
    return free;
#endif
}

}  // namespace

bool active() { return !gRoot.empty(); }
std::string root() { return gRoot; }

void removeStale() {
    std::error_code ec;
    const fs::path tmp = fs::temp_directory_path(ec);
    if (ec) return;
    for (fs::directory_iterator it(tmp, fs::directory_options::skip_permission_denied, ec), last; !ec && it != last; it.increment(ec)) {
        const fs::path p = it->path();
        if (utf8(p.filename()).rfind(kPrefix, 0) != 0 || utf8(p) == gRoot || !abandoned(p)) continue;
        std::error_code e2;
        fs::remove_all(p, e2);
    }
}

bool begin(std::string& error) {
#ifdef __EMSCRIPTEN__
    error = "not in the browser";
    return false;
#else
    if (active()) return true;
    std::error_code ec;
    const fs::path tmp = fs::temp_directory_path(ec);
    if (ec) { error = "there is no temporary folder: " + ec.message(); return false; }
    std::random_device rd;
    fs::path dir;
    for (int i = 0; i < 8 && dir.empty(); i++) {
        const fs::path p = tmp / (kPrefix + std::to_string(rd()));
        if (fs::create_directory(p, ec) && !ec) dir = p;
    }
    if (dir.empty()) { error = "the throwaway folder could not be made in " + utf8(tmp); return false; }
    fs::permissions(dir, fs::perms::owner_all, ec);
    if (!lockFolder(dir)) { error = "the throwaway folder could not be locked: " + utf8(dir); return false; }

    const RealDirs real = realDirs();
    const std::string codecs = codec::userCodecDir();   // before the environment moves
    const fs::path home = dir / "home", data = dir / "data", config = dir / "config", cache = dir / "cache", temp = dir / "tmp";
    for (const fs::path& d : {home, data, config, cache, temp}) {
        fs::create_directories(d, ec);
        if (ec) { error = "the throwaway folder could not be filled: " + ec.message(); return false; }
    }
    // settings and saved lists; histories, results, logs and recordings stay behind
#ifdef _WIN32
    const fs::path cfgOut = dir / "appdata" / "OnAir";
#else
    const fs::path cfgOut = config / "onair";
#endif
    if (!real.config.empty()) seed(real.config / "settings.conf", cfgOut / "settings.conf");
    for (const char* n : {"memories.json", "frequencies.json", "layouts", "keys"}) seed(real.data / n, data / n);

#ifdef _WIN32
    const fs::path appdata = dir / "appdata", local = dir / "local";
    fs::create_directories(appdata, ec);
    fs::create_directories(local, ec);
    setEnv("APPDATA", appdata);
    setEnv("LOCALAPPDATA", local);
    setEnv("USERPROFILE", home);
    setEnv("TEMP", temp);
    setEnv("TMP", temp);
#else
    const fs::path realHome = envPath("HOME");
#ifndef __APPLE__
    // what the display and the sound server read from the home folder
    if (envPath("XAUTHORITY").empty() && fs::exists(realHome / ".Xauthority", ec)) setEnv("XAUTHORITY", realHome / ".Xauthority");
    if (envPath("PULSE_COOKIE").empty() && fs::exists(realHome / ".config/pulse/cookie", ec)) setEnv("PULSE_COOKIE", realHome / ".config/pulse/cookie");
#endif
    // bladeRF FPGA images are looked up under HOME
    if (envPath("BLADERF_SEARCH_DIR").empty())
        for (const char* n : {".config/Nuand/bladeRF", ".Nuand/bladeRF"})
            if (fs::is_directory(realHome / n, ec)) { setEnv("BLADERF_SEARCH_DIR", realHome / n); break; }
    setEnv("HOME", home);
    setEnv("TMPDIR", temp);
    setEnv("XDG_CONFIG_HOME", config);
    setEnv("XDG_CACHE_HOME", cache);
    setEnv("XDG_DATA_HOME", dir / "share");
    setEnv("XDG_STATE_HOME", dir / "state");
#endif
    setEnv("DECT2_DATA_DIR", data);
    setEnv("ONAIR_USER_CODEC_DIR", toPath(codecs));
    gRoot = utf8(dir);
    static const bool registered = std::atexit(end) == 0;
    (void)registered;
    return true;
#endif
}

void end() {
    if (!active()) return;
    std::error_code ec;
#ifdef _WIN32
    if (!std::freopen("NUL", "w", stderr)) {}   // the log file in the folder must be closed before it can go
    CloseHandle(gLock);
    gLock = INVALID_HANDLE_VALUE;
#else
    close(gLock);
    gLock = -1;
#endif
    fs::remove_all(toPath(gRoot), ec);   // what is still open goes at the next start (removeStale)
    // gRoot stays set: anything written from here on must still count as incognito
}

}  // namespace dect2::incognito
