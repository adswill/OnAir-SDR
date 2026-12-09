// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The platform layer for Linux and Windows (macOS has platform_cocoa.mm, the browser platform_web.cpp). Web requests go through the
// curl program, so no TLS library is linked in. Settings live in a text file, <config folder>/settings.conf.
#ifndef __EMSCRIPTEN__

#include "dect2/common/incognito.h"
#include "platform.h"
#include "dect2/net/netgate.h"
#include "dect2/common/diag.h"
#include "prefs_text.h"
#include "datadir_ptr.h"
#include "cjk_order.h"
#include "dect2/hdr/hdr_maps.h"
#include "../web/store_web.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>
#include <shlobj.h>
#include <direct.h>
#else
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace plat {

namespace {

namespace fs = std::filesystem;

// ---- text and environment ----

#ifdef _WIN32
std::string utf8(const std::wstring& w) {
    if (w.empty()) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    std::string s((size_t)std::max(n, 0), '\0');
    if (n > 0) WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), s.data(), n, nullptr, nullptr);
    return s;
}

std::wstring wide(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
    std::wstring w((size_t)std::max(n, 0), L'\0');
    if (n > 0) MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), w.data(), n);
    return w;
}

// The value of an environment variable, "" when it is not set.
std::string env(const char* name) {
    const std::wstring key = wide(name);
    const DWORD n = GetEnvironmentVariableW(key.c_str(), nullptr, 0);
    if (n == 0) return {};
    std::wstring v((size_t)n, L'\0');
    const DWORD got = GetEnvironmentVariableW(key.c_str(), v.data(), n);
    v.resize(got);
    return utf8(v);
}
#else
std::string env(const char* name) {
    const char* v = std::getenv(name);
    return v ? v : "";
}
#endif

const char* nullDevice() {
#ifdef _WIN32
    return "NUL";
#else
    return "/dev/null";
#endif
}

// ---- files ----

void makeDirs(const std::string& path) {
    for (size_t i = 1; i <= path.size(); ++i) {
        if (i != path.size() && path[i] != '/' && path[i] != '\\') continue;
        const std::string part = path.substr(0, i);
#ifdef _WIN32
        _wmkdir(wide(part).c_str());
#else
        mkdir(part.c_str(), 0755);
#endif
    }
}

// Moves from over to, replacing what is there. Both places have to be writable in incognito terms.
bool replaceFile(const std::string& from, const std::string& to) {
    if (!dect2::incognito::mayWrite(dataDirPath(from)) || !dect2::incognito::mayWrite(dataDirPath(to))) return false;
#ifdef _WIN32
    return MoveFileExW(wide(from).c_str(), wide(to).c_str(), MOVEFILE_REPLACE_EXISTING) != 0;
#else
    return dect2::saveRenameC(from.c_str(), to.c_str()) == 0;
#endif
}

// Writes a whole file through the incognito-aware open. A private file is readable by its owner only.
bool writeFileText(const std::string& path, const std::string& data, bool isPrivate) {
#ifdef _WIN32
    FILE* f = dect2::saveWfopen(wide(path).c_str(), L"wb");
    (void)isPrivate;
#else
    FILE* f = dect2::saveFopen(path.c_str(), "wb");
    if (f && isPrivate) fchmod(fileno(f), 0600);
#endif
    if (!f) return false;
    const bool wrote = data.empty() || std::fwrite(data.data(), 1, data.size(), f) == data.size();
    const bool closed = std::fclose(f) == 0;
    return wrote && closed;
}

// Reads at most maxBytes of a file; empty when it cannot be opened.
std::string readFileText(const std::string& path, size_t maxBytes) {
    std::ifstream f(dataDirPath(path), std::ios::binary);
    std::string out;
    if (!f) return out;
    out.resize(maxBytes);
    f.read(out.data(), (std::streamsize)maxBytes);
    out.resize((size_t)f.gcount());
    return out;
}

void removeFile(const std::string& path) {
#ifdef _WIN32
    dect2::saveDeleteW(wide(path).c_str());
#else
    dect2::saveRemoveC(path.c_str());
#endif
}

// A fresh path stem inside the cache folder, so requests running at the same time do not share a file.
std::string tempStem(const char* prefix) {
    static std::atomic<unsigned> counter{0};
    return cacheDir() + "/" + prefix + "_" + std::to_string(counter.fetch_add(1) % 1000);
}

// ---- running curl ----

#ifndef _WIN32
// Wraps one command line word in single quotes for sh.
std::string shellQuote(const std::string& s) {
    std::string out = "'";
    for (const char c : s) {
        if (c == '\'') out += "'\\''";
        else out += c;
    }
    out += '\'';
    return out;
}
#endif

#ifdef _WIN32
std::wstring quoteWindowsArg(const std::string& arg) {
    const std::wstring w = wide(arg);
    std::wstring out = L"\"";
    size_t backslashes = 0;
    for (const wchar_t c : w) {
        if (c == L'\\') { ++backslashes; continue; }
        if (c == L'"') {
            out.append(backslashes * 2 + 1, L'\\');
            out += L'"';
        } else {
            out.append(backslashes, L'\\');
            out += c;
        }
        backslashes = 0;
    }
    out.append(backslashes * 2, L'\\');
    out += L'"';
    return out;
}

std::wstring curlProgram() {
    wchar_t dir[MAX_PATH] = {};
    const UINT n = GetSystemDirectoryW(dir, MAX_PATH);
    if (n > 0 && n < MAX_PATH) {
        const std::wstring full = std::wstring(dir) + L"\\curl.exe";
        if (GetFileAttributesW(full.c_str()) != INVALID_FILE_ATTRIBUTES) return full;
    }
    return L"curl.exe";
}
#endif

// Runs curl with the arguments, waits at most waitSec seconds on Windows, and gives its exit code.
int runCurl(const std::vector<std::string>& args, int waitSec) {
#ifdef _WIN32
    std::wstring cmd = L"\"" + curlProgram() + L"\"";
    for (const std::string& a : args) cmd += L" " + quoteWindowsArg(a);
    STARTUPINFOW si{};
    si.cb = sizeof si;
    PROCESS_INFORMATION pi{};
    std::vector<wchar_t> line(cmd.begin(), cmd.end());
    line.push_back(L'\0');
    if (!CreateProcessW(nullptr, line.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) return 127;
    DWORD code = 1;
    if (WaitForSingleObject(pi.hProcess, (DWORD)waitSec * 1000) == WAIT_TIMEOUT) {
        TerminateProcess(pi.hProcess, 28);
        WaitForSingleObject(pi.hProcess, 2000);
    }
    GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return (int)code;
#else
    (void)waitSec;
    std::string cmd = "curl";
    for (const std::string& a : args) cmd += " " + shellQuote(a);
    cmd += " 2>/dev/null";
    const int st = std::system(cmd.c_str());
    if (st == -1 || !WIFEXITED(st)) return 1;
    return WEXITSTATUS(st);
#endif
}

bool hasLineBreak(const std::string& s) { return s.find_first_of("\r\n") != std::string::npos; }

// The status of the last "HTTP/" line of a header dump (redirects and 100-continue put earlier ones first).
int lastHttpStatus(const std::string& headers) {
    int status = 0;
    size_t pos = 0;
    while (pos < headers.size()) {
        size_t end = headers.find('\n', pos);
        if (end == std::string::npos) end = headers.size();
        const std::string line = prefstext::stripCR(headers.substr(pos, end - pos));
        if (line.compare(0, 5, "HTTP/") == 0) {
            const size_t sp = line.find(' ');
            status = sp == std::string::npos ? 0 : std::atoi(line.c_str() + sp + 1);
        }
        pos = end + 1;
    }
    return status;
}

HttpResult failed(int net, const char* detail) {
    HttpResult r;
    r.net = net;
    r.detail = detail;
    return r;
}

HttpResult incognitoResult() { return failed(2, "incognito: nothing is sent"); }

// Turns curl's exit code and the parsed status into the net and detail fields.
void mapExit(int rc, int status, bool onlyHttps, HttpResult& r) {
    if (rc == 0 && status > 0) {
        r.status = status;
        r.net = 0;
        return;
    }
    r.status = 0;
    if (rc == 0) { r.net = 4; r.detail = "no HTTP status in the answer"; }
    else if (rc == 6 || rc == 5) { r.net = 1; r.detail = "host name not found"; }
    else if (rc == 7) { r.net = 2; r.detail = "connection refused or unreachable"; }
    else if (rc == 28) { r.net = 3; r.detail = "timed out"; }
    else if (rc == 1 && onlyHttps) { r.net = 4; r.detail = "only https:// addresses are used"; }
    else { r.net = 4; r.detail = "curl error " + std::to_string(rc); }
}

// The POST behind postJson and postJsonReply; reply is null when the answer is not wanted.
bool postImpl(const std::string& url, const std::string& json, const std::string& userAgent, std::string* reply) {
    if (!dect2::netgate::urlAllowed(url)) return false;
    const std::string in = tempStem("post") + ".json";
    const std::string out = reply ? in + ".out" : std::string(nullDevice());
    if (!writeFileText(in, json, false)) return false;
    const int rc = runCurl({"-fsSL", "--max-time", "12", "-A", userAgent, "-H", "Content-Type: application/json", "--data-binary", "@" + in, "-o", out, url}, 15);
    if (reply) {
        *reply = readFileText(out, 65536);
        removeFile(out);
    }
    removeFile(in);
    return rc == 0;
}

// ---- settings file ----

// The folder of settings.conf.
std::string configDir() {
#ifdef _WIN32
    const std::string base = env("APPDATA");
    return (base.empty() ? std::string(".") : base) + "/OnAir";
#else
    const std::string xdg = env("XDG_CONFIG_HOME");
    if (!xdg.empty()) return xdg + "/onair";
    const std::string home = env("HOME");
    return home.empty() ? "./.config/onair" : home + "/.config/onair";
#endif
}

std::vector<std::string> splitBar(const std::string& s) {
    std::vector<std::string> parts;
    size_t from = 0;
    for (;;) {
        const size_t bar = s.find('|', from);
        if (bar == std::string::npos) { parts.push_back(s.substr(from)); break; }
        parts.push_back(s.substr(from, bar - from));
        from = bar + 1;
    }
    return parts;
}

std::string plain(std::string s) {
    for (char& c : s)
        if (c == '\n' || c == '\r' || c == '|') c = ' ';
    return s;
}

class FilePrefs : public Prefs {
public:
    FilePrefs() {
        path_ = configDir() + "/settings.conf";
        std::string text;
        const bool haveMain = prefstext::readText(dataDirPath(path_), text);
        if (!haveMain || !prefstext::complete(text)) {
            std::string backup;
            if (prefstext::readText(dataDirPath(path_ + ".bak"), backup) && prefstext::complete(backup)) {
                std::fprintf(stderr, "settings: %s is unusable, read %s.bak instead\n", path_.c_str(), path_.c_str());
                text = backup;
            }
        }
        parse(text);
    }

    bool has(const char* key) override {
        std::lock_guard<std::mutex> lock(mu_);
        return values_.count(key) != 0;
    }
    double getD(const char* key, double def) override {
        std::lock_guard<std::mutex> lock(mu_);
        const auto it = values_.find(key);
        return it == values_.end() ? def : std::atof(it->second.c_str());
    }
    long getI(const char* key, long def) override {
        std::lock_guard<std::mutex> lock(mu_);
        const auto it = values_.find(key);
        return it == values_.end() ? def : std::atol(it->second.c_str());
    }
    bool getB(const char* key, bool def) override {
        std::lock_guard<std::mutex> lock(mu_);
        const auto it = values_.find(key);
        return it == values_.end() ? def : it->second == "1";
    }
    std::string getS(const char* key, const std::string& def) override {
        std::lock_guard<std::mutex> lock(mu_);
        const auto it = values_.find(key);
        return it == values_.end() ? def : it->second;
    }
    void setD(const char* key, double v) override {
        char buf[64];
        std::snprintf(buf, sizeof buf, "%.9g", v);
        put(key, buf);
    }
    void setI(const char* key, long v) override { put(key, std::to_string(v)); }
    void setB(const char* key, bool v) override { put(key, v ? "1" : "0"); }
    void setS(const char* key, const std::string& v) override { put(key, v); }

    std::vector<Channel> getChannels() override {
        std::lock_guard<std::mutex> lock(mu_);
        return channels_;
    }
    void setChannels(const std::vector<Channel>& c) override {
        std::lock_guard<std::mutex> lock(mu_);
        channels_ = c;
        dirty_ = true;
    }

    void flush() override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!dirty_) return;
        makeDirs(configDir());
        const std::string body = render();
        const std::string tmp = path_ + ".tmp";
        if (!prefstext::writeChecked(dataDirPath(tmp), body)) {
            dect2::saveRemove(dataDirPath(tmp));
            std::fprintf(stderr, "settings: cannot write %s (the old file is kept; the changes stay in memory and are tried again)\n", tmp.c_str());
            return;
        }
        // Keep the last good file as a fallback for a damaged one.
        std::string current;
        if (prefstext::readText(dataDirPath(path_), current) && prefstext::complete(current))
            prefstext::writeChecked(dataDirPath(path_ + ".bak"), current);
        if (replaceFile(tmp, path_)) {
            dirty_ = false;
            webStoreFlush();
            return;
        }
        // A virus scanner, a sync client or a locked folder can refuse the move: write into the final place instead.
        dect2::saveRemove(dataDirPath(tmp));
        if (prefstext::writeChecked(dataDirPath(path_), body)) {
            dirty_ = false;
            webStoreFlush();
        } else {
            std::fprintf(stderr, "settings: cannot replace or write %s (the changes are kept in memory and tried again)\n", path_.c_str());
        }
    }

    std::vector<dect2::backup::PrefItem> dumpAll() override {
        std::lock_guard<std::mutex> lock(mu_);
        std::vector<dect2::backup::PrefItem> items;
        for (const auto& kv : values_) items.push_back({kv.first, 'S', kv.second});
        return items;
    }

    std::string setAside() override {
        std::lock_guard<std::mutex> lock(mu_);
        const std::string kept = configDir() + "/settings-crashed.conf";
        const bool moved = replaceFile(path_, kept);
        values_.clear();
        channels_.clear();
        dirty_ = false;
        webStoreFlush();
        return moved ? kept : std::string();
    }

private:
    void parse(const std::string& text) {
        int format = 0;
        size_t pos = 0;
        while (pos < text.size()) {
            size_t end = text.find('\n', pos);
            if (end == std::string::npos) end = text.size();
            const std::string line = prefstext::stripCR(text.substr(pos, end - pos));
            pos = end + 1;
            const size_t eq = line.find('=');
            if (eq == std::string::npos) continue;
            const std::string key = line.substr(0, eq);
            const std::string value = line.substr(eq + 1);
            if (key == prefstext::kEndKey) continue;
            if (key == prefstext::kFormatKey) {
                format = std::atoi(value.c_str());
            } else if (key == "channel") {
                const std::vector<std::string> f = splitBar(value);
                if (f.size() < 7) continue;
                Channel c;
                c.freqMhz = std::atof(f[0].c_str());
                c.bwMhz = std::atof(f[1].c_str());
                c.name = f[2];
                c.mode = f[3];
                c.snrDb = (float)std::atof(f[4].c_str());
                c.nServices = std::atoi(f[5].c_str());
                c.favourite = f[6] == "1";
                if (c.freqMhz > 0) channels_.push_back(c);
            } else {
                values_[key] = value;
            }
        }
        for (auto& kv : values_) kv.second = prefstext::fromFile(kv.second, format);
    }

    std::string render() const {
        std::string body = std::string(prefstext::kFormatKey) + "=" + std::to_string(prefstext::kFormat) + "\n";
        for (const auto& kv : values_) body += kv.first + "=" + prefstext::escape(kv.second) + "\n";
        for (const Channel& c : channels_) {
            std::ostringstream line;
            line << "channel=" << c.freqMhz << "|" << c.bwMhz << "|" << plain(c.name) << "|" << plain(c.mode) << "|" << c.snrDb << "|"
                 << c.nServices << "|" << (c.favourite ? 1 : 0) << "\n";
            body += line.str();
        }
        body += std::string(prefstext::kEndKey) + "=1\n";
        return body;
    }

    void put(const char* key, const std::string& text) {
        std::lock_guard<std::mutex> lock(mu_);
        const auto it = values_.find(key);
        if (it != values_.end() && it->second == text) return;
        values_[key] = text;
        dirty_ = true;
    }

    std::mutex mu_;
    std::string path_;
    std::map<std::string, std::string> values_;
    std::vector<Channel> channels_;
    bool dirty_ = false;
};

// ---- dialogs and fatal errors on systems with a shell ----

#ifndef _WIN32
// Runs a command and gives what it printed, without the line break at the end.
std::string captureOutput(const std::string& cmd) {
    std::string out;
    FILE* p = popen(cmd.c_str(), "r");
    if (!p) return out;
    char buf[512];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, p)) > 0) out.append(buf, n);
    pclose(p);
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) out.pop_back();
    return out;
}

// Whether an executable of that name sits in a folder of PATH.
bool onPath(const char* name) {
    const std::string path = env("PATH");
    size_t from = 0;
    while (from <= path.size()) {
        size_t colon = path.find(':', from);
        if (colon == std::string::npos) colon = path.size();
        const std::string dir = path.substr(from, colon - from);
        if (!dir.empty() && access((dir + "/" + name).c_str(), X_OK) == 0) return true;
        from = colon + 1;
    }
    return false;
}

std::string chooseWithShell(bool folder, bool save, const std::string& name) {
    if (!env("DECT2_NO_EXTERNAL").empty()) return {};
    DialogScope scope;
    if (save && !dect2::incognito::maySave()) return {};
    if (onPath("zenity")) {
        std::string cmd = "zenity --file-selection";
        if (folder) cmd += " --directory --title='Choose a folder'";
        else if (save) cmd += " --save --confirm-overwrite --filename=" + shellQuote(name);
        else cmd += " --title='Open'";
        return captureOutput(cmd + " 2>/dev/null");
    }
    if (onPath("kdialog")) {
        std::string cmd = "kdialog ";
        if (folder) cmd += "--getexistingdirectory \"$HOME\"";
        else if (save) cmd += "--getsavefilename " + shellQuote(name);
        else cmd += "--getopenfilename \"$HOME\"";
        return captureOutput(cmd + " 2>/dev/null");
    }
    std::fprintf(stderr, "no %s dialog available (install zenity or kdialog); type the path in the text field instead\n", folder ? "folder" : "file");
    return {};
}

// The Linux fonts that are in the same place on most distributions.
std::vector<std::string> fixedLinuxCjkFonts() {
    return {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc",
            "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
            "/usr/share/fonts/wenquanyi/wqy-microhei/wqy-microhei.ttc"};
}
#endif

void addUnique(std::vector<std::string>& list, const std::string& path) {
    if (std::find(list.begin(), list.end(), path) == list.end()) list.push_back(path);
}

#ifndef _WIN32
std::string lowerCase(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

bool endsWith(const std::string& s, const char* tail) {
    const size_t n = std::strlen(tail);
    return s.size() >= n && s.compare(s.size() - n, n, tail) == 0;
}

// Fedora, Slackware, Arch and others keep fonts in other places: ask fontconfig, then look through the font folders.
void addLinuxCjkFonts(std::vector<std::string>& out) {
    for (const char* pattern : {":lang=zh-cn", ":lang=zh-tw", ":lang=ja", ":lang=ko"}) {
        const std::string file = captureOutput(std::string("fc-match -f '%{file}' '") + pattern + "' 2>/dev/null");
        if (!file.empty() && access(file.c_str(), R_OK) == 0) addUnique(out, file);
    }
    const std::string home = env("HOME");
    std::vector<std::string> roots = {"/usr/share/fonts", "/usr/local/share/fonts"};
    if (!home.empty()) {
        roots.push_back(home + "/.local/share/fonts");
        roots.push_back(home + "/.fonts");
    }
    static const char* const wanted[] = {"cjk", "wqy", "sourcehan", "droidsansfallback", "unifont", "arphic", "uming", "ukai", "sarasa"};
    static const char* const unwanted[] = {"bold", "black", "light", "thin"};
    for (const std::string& root : roots) {
        std::error_code ec;
        fs::recursive_directory_iterator it(dataDirPath(root), fs::directory_options::skip_permission_denied, ec);
        const fs::recursive_directory_iterator last;
        int seen = 0;
        while (!ec && it != last && seen < 20000) {
            ++seen;
            std::error_code fec;
            if (it->is_regular_file(fec) && !fec) {
                const std::string name = lowerCase(it->path().filename().string());
                const bool font = endsWith(name, ".ttf") || endsWith(name, ".ttc") || endsWith(name, ".otf");
                bool match = false, skip = false;
                for (const char* w : wanted) match = match || name.find(w) != std::string::npos;
                for (const char* w : unwanted) skip = skip || name.find(w) != std::string::npos;
                if (font && match && !skip) {
                    const std::string full = it->path().string();
                    if (access(full.c_str(), R_OK) == 0) addUnique(out, full);
                }
            }
            it.increment(ec);
        }
    }
}
#endif

}  // namespace

// ---- dialogs ----

#ifdef _WIN32

std::string openFileDialog() {
    if (!env("DECT2_NO_EXTERNAL").empty()) return {};
    DialogScope scope;
    std::vector<wchar_t> buf(4 * MAX_PATH, L'\0');
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof ofn;
    ofn.hwndOwner = GetActiveWindow();
    ofn.lpstrFilter = L"All files\0*.*\0";
    ofn.lpstrFile = buf.data();
    ofn.nMaxFile = (DWORD)buf.size();
    ofn.Flags = OFN_EXPLORER | OFN_NOCHANGEDIR | OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST;
    if (!GetOpenFileNameW(&ofn)) return {};
    return utf8(buf.data());
}

std::string saveFileDialog(const char* defaultName) {
    if (!env("DECT2_NO_EXTERNAL").empty()) return {};
    DialogScope scope;
    if (!dect2::incognito::maySave()) return {};
    std::vector<wchar_t> buf(4 * MAX_PATH, L'\0');
    const std::wstring name = wide(defaultName ? defaultName : "");
    const size_t keep = std::min<size_t>(name.size(), MAX_PATH - 1);
    std::copy(name.begin(), name.begin() + keep, buf.begin());
    OPENFILENAMEW ofn{};
    ofn.lStructSize = sizeof ofn;
    ofn.hwndOwner = GetActiveWindow();
    ofn.lpstrFilter = L"All files\0*.*\0";
    ofn.lpstrFile = buf.data();
    ofn.nMaxFile = (DWORD)buf.size();
    ofn.Flags = OFN_EXPLORER | OFN_NOCHANGEDIR | OFN_OVERWRITEPROMPT;
    if (!GetSaveFileNameW(&ofn)) return {};
    return utf8(buf.data());
}

std::string openFolderDialog() {
    DialogScope scope;
    const HRESULT init = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED | COINIT_DISABLE_OLE1DDE);
    std::string chosen;
    wchar_t buf[MAX_PATH] = {};
    BROWSEINFOW bi{};
    bi.hwndOwner = GetActiveWindow();
    bi.lpszTitle = L"Choose a folder";
    bi.ulFlags = BIF_RETURNONLYFSDIRS | BIF_NEWDIALOGSTYLE | BIF_EDITBOX;
    if (PIDLIST_ABSOLUTE item = SHBrowseForFolderW(&bi)) {
        if (SHGetPathFromIDListW(item, buf)) chosen = utf8(buf);
        CoTaskMemFree(item);
    }
    if (SUCCEEDED(init)) CoUninitialize();
    return chosen;
}

#else

std::string openFileDialog() { return chooseWithShell(false, false, {}); }
std::string saveFileDialog(const char* defaultName) { return chooseWithShell(false, true, defaultName ? defaultName : ""); }
std::string openFolderDialog() { return chooseWithShell(true, false, {}); }

#endif

// ---- fatal error ----

void showFatalError(const char* title, const char* text) {
    DialogScope scope;
#ifdef _WIN32
    MessageBoxA(nullptr, text, title, MB_OK | MB_ICONERROR);
#else
    const std::string line = std::string(title) + ": " + text;
    std::fprintf(stderr, "%s\n", line.c_str());
    // From a desktop menu the terminal output is lost, so the same line also goes to a file.
    makeDirs(configDir());
    prefstext::writeChecked(dataDirPath(configDir() + "/startup-error.txt"), line + "\n");
    const bool desktop = !env("DISPLAY").empty() || !env("WAYLAND_DISPLAY").empty();
    if (!desktop || isatty(2) || std::getenv("ONAIR_NO_DIALOG")) return;
    const std::string t = shellQuote(title), m = shellQuote(text);
    // Every variant ends by itself after two minutes, so an unattended start still finishes.
    std::string cmd;
    if (onPath("zenity")) cmd = "zenity --error --no-markup --timeout=120 --title=" + t + " --text=" + m;
    else if (onPath("kdialog")) cmd = "timeout 120 kdialog --title " + t + " --error " + m;
    else if (onPath("notify-send")) cmd = "notify-send -u critical " + t + " " + m;
    else if (onPath("xmessage")) cmd = "timeout 120 xmessage -center " + m;
    else return;
    const int ignored = std::system((cmd + " >/dev/null 2>&1").c_str());
    (void)ignored;
#endif
}

// ---- settings ----

Prefs& basePrefs() {
    static FilePrefs store;
    return store;
}

// ---- pictures ----

bool decodeImage(const std::string& path, int& w, int& h, std::vector<uint32_t>& rgba) {
    std::ifstream f(dataDirPath(path), std::ios::binary);
    if (!f) {
        DIAG_DEBUG(173178, "The picture file %s could not be opened, so it was not decoded.", path.c_str());
        return false;
    }
    const std::string raw((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<uint8_t> px;
    int pw = 0, ph = 0;
    if (!dect2::hdr::decodePicture(reinterpret_cast<const uint8_t*>(raw.data()), raw.size(), pw, ph, px) || pw <= 0 || ph <= 0 || pw > 4096 ||
        ph > 4096) {
        DIAG_DEBUG(704587, "The picture file %s is not a PNG, JPEG or GIF OnAir SDR can decode or is larger than 4096 pixels, so it was not shown.",
                   path.c_str());
        return false;
    }
    w = pw;
    h = ph;
    rgba.assign((size_t)pw * ph, 0);
    std::memcpy(rgba.data(), px.data(), std::min(px.size(), rgba.size() * sizeof(uint32_t)));
    return true;
}

// ---- folders ----

std::string cacheDir() {
    std::string dir;
#ifdef _WIN32
    const std::string local = env("LOCALAPPDATA");
    if (!local.empty()) {
        dir = local + "\\OnAir\\cache";
    } else {
        wchar_t tmp[MAX_PATH + 2] = {};
        const DWORD n = GetTempPathW(MAX_PATH, tmp);
        dir = utf8(std::wstring(tmp, n)) + "OnAir";
    }
#else
    const std::string xdg = env("XDG_CACHE_HOME");
    if (!xdg.empty()) {
        dir = xdg + "/onair";
    } else {
        const std::string home = env("HOME");
        dir = home.empty() ? "/tmp" : home + "/.cache/onair";
    }
#endif
    makeDirs(dir);
    return dir;
}

std::string defaultDataDir() {
    std::string dir;
#ifdef _WIN32
    const std::string local = env("LOCALAPPDATA");
    if (local.empty()) return cacheDir();
    dir = local + "\\OnAir";
#else
    const std::string xdg = env("XDG_DATA_HOME");
    if (!xdg.empty()) {
        dir = xdg + "/onair";
    } else {
        const std::string home = env("HOME");
        dir = (home.empty() ? std::string("/tmp") : home) + "/.local/share/onair";
    }
#endif
    makeDirs(dir);
    return dir;
}

std::string dataDir() {
    const std::string forced = env("DECT2_DATA_DIR");
    if (!forced.empty()) {
        std::error_code ec;
        fs::create_directories(dataDirPath(forced), ec);
        return forced;
    }
    const std::string def = defaultDataDir();
    const std::string chosen = readDataDirPointer(def);
    return chosen.empty() ? def : chosen;
}

bool setDataDir(const std::string& path) { return writeDataDirPointer(defaultDataDir(), path); }

// ---- web requests ----

bool fetchUrl(const std::string& url, const std::string& file, const std::string& userAgent) {
    if (!dect2::netgate::urlAllowed(url)) return false;
    std::vector<std::string> args = {"-fsSL", "--max-time", "12", "-A", userAgent};
#ifdef _WIN32
    args.push_back("--ssl-no-revoke");
#endif
    args.insert(args.end(), {"-o", file, url});
    return runCurl(args, 15) == 0;
}

bool postJson(const std::string& url, const std::string& json, const std::string& userAgent) { return postImpl(url, json, userAgent, nullptr); }

bool postJsonReply(const std::string& url, const std::string& json, const std::string& userAgent, std::string& reply) {
    return postImpl(url, json, userAgent, &reply);
}

bool postRequest(const std::string& url, const std::string& body, const std::string& contentType, const std::vector<std::string>& headers,
                 const std::string& userAgent) {
    if (!dect2::netgate::urlAllowed(url)) return false;
    std::string head = "Content-Type: " + (contentType.empty() ? std::string("application/json") : contentType) + "\n";
    if (hasLineBreak(contentType)) return false;
    for (const std::string& h : headers) {
        if (hasLineBreak(h)) return false;
        head += h + "\n";
    }
    const std::string stem = tempStem("postr");
    const std::string dat = stem + ".dat", hdr = stem + ".hdr";
    bool ok = writeFileText(dat, body, false) && writeFileText(hdr, head, true);
    int rc = 1;
    if (ok) rc = runCurl({"-fsSL", "--max-time", "12", "-A", userAgent, "-H", "@" + hdr, "--data-binary", "@" + dat, "-o", nullDevice(), url}, 15);
    removeFile(dat);
    removeFile(hdr);
    return ok && rc == 0;
}

HttpResult httpRequest(const std::string& method, const std::string& url, const std::string& body, const std::string& userAgent, int timeoutSec) {
    if (dect2::incognito::active() || !dect2::netgate::urlAllowed(url)) return incognitoResult();
    const bool head = method == "HEAD", post = method == "POST";
    const int limit = std::max(1, timeoutSec);
    const std::string stem = tempStem("http");
    const std::string in = stem + ".in", out = stem + ".out", hdr = stem + ".hdr";
    if (post && !writeFileText(in, body, false)) {
        removeFile(in);
        return failed(4, "cannot write a temporary file");
    }
    std::vector<std::string> args = {"-sS", "--max-time", std::to_string(limit), "-A", userAgent};
    if (head) args.push_back("-I");
    if (post) args.insert(args.end(), {"-H", "Content-Type: application/json", "--data-binary", "@" + in});
    args.insert(args.end(), {"-D", hdr, "-o", head ? std::string(nullDevice()) : out, url});
    const int rc = runCurl(args, limit + 3);
    HttpResult r;
    mapExit(rc, lastHttpStatus(readFileText(hdr, 16384)), false, r);
    if (r.net == 0 && !head) r.body = readFileText(out, 65536);
    removeFile(in);
    removeFile(out);
    removeFile(hdr);
    return r;
}

HttpResult httpCall(const std::string& method, const std::string& url, const std::string& body, const std::string& contentType,
                    const std::vector<std::string>& headers, const std::string& userAgent, int timeoutSec, size_t maxReply) {
    if (dect2::incognito::active() || !dect2::netgate::urlAllowed(url)) return incognitoResult();
    if (method.empty() || !std::all_of(method.begin(), method.end(), [](char c) { return c >= 'A' && c <= 'Z'; })) return failed(4, "bad method");
    for (const std::string& h : headers)
        if (hasLineBreak(h)) return failed(4, "bad header");
    const bool sendBody = !body.empty() || method == "POST" || method == "PUT";
    if (sendBody && hasLineBreak(contentType)) return failed(4, "bad header");
    std::string head;
    if (sendBody) head += "Content-Type: " + (contentType.empty() ? std::string("application/json") : contentType) + "\n";
    for (const std::string& h : headers) head += h + "\n";
    const int limit = std::max(1, timeoutSec);
    const std::string stem = tempStem("hcall");
    const std::string in = stem + ".in", out = stem + ".out", hin = stem + ".hin", hdr = stem + ".hdr";
    if ((sendBody && !writeFileText(in, body, false)) || !writeFileText(hin, head, true)) {
        removeFile(in);
        removeFile(hin);
        DIAG(696652, "The temporary request files for %s could not be written in the cache folder, so the web request was not sent.", url.c_str());
        return failed(4, "cannot write a temporary file");
    }
    std::vector<std::string> args = {"-sS", "-L", "--max-redirs", "4", "--proto", "=https", "--max-time", std::to_string(limit), "-A", userAgent,
                                     "-X", method, "-H", "@" + hin};
    if (sendBody) args.insert(args.end(), {"--data-binary", "@" + in});
    args.insert(args.end(), {"-D", hdr, "-o", out, url});
    const int rc = runCurl(args, limit + 3);
    HttpResult r;
    mapExit(rc, lastHttpStatus(readFileText(hdr, 65536)), true, r);
    if (r.net == 0) r.body = readFileText(out, maxReply + 1);
    removeFile(in);
    removeFile(out);
    removeFile(hin);
    removeFile(hdr);
    return r;
}

// ---- position ----

void locateStart() {}

int locateState(double&, double&, double&, std::string& msg) {
    msg = "this system has no location service in OnAir SDR yet: enter the position by hand";
    return 3;
}

// ---- fonts and language ----

std::vector<std::string> uiFontCandidates() {
    return {"C:/Windows/Fonts/segoeui.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
            "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
            "/usr/share/fonts/TTF/DejaVuSans.ttf",
            "/usr/share/fonts/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/liberation/LiberationSans-Regular.ttf",
            "/usr/share/fonts/noto/NotoSans-Regular.ttf",
            "C:/Windows/Fonts/segoeui.ttf"};
}

std::vector<std::string> monoFontCandidates() {
    return {"C:/Windows/Fonts/consola.ttf",
            "C:/Windows/Fonts/lucon.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
            "/usr/share/fonts/truetype/noto/NotoSansMono-Regular.ttf",
            "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
            "/usr/share/fonts/dejavu/DejaVuSansMono.ttf",
            "/usr/share/fonts/liberation/LiberationMono-Regular.ttf",
            "C:/Windows/Fonts/consola.ttf"};
}

std::vector<std::string> cjkFontCandidates(const std::string& lang) {
    std::vector<std::string> out;
#ifdef _WIN32
    const std::vector<std::string> ja = {"C:/Windows/Fonts/YuGothM.ttc", "C:/Windows/Fonts/meiryo.ttc"};
    const std::vector<std::string> zh = {"C:/Windows/Fonts/msyh.ttc", "C:/Windows/Fonts/simsun.ttc"};
    const std::vector<std::string> ko = {"C:/Windows/Fonts/malgun.ttf"};
    for (const std::string& p : cjkFontOrder(lang, ja, zh, ko)) addUnique(out, p);
    for (const char* p : {"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
                          "/usr/share/fonts/google-noto-cjk/NotoSansCJK-Regular.ttc", "/usr/share/fonts/truetype/wqy/wqy-microhei.ttc",
                          "/usr/share/fonts/wenquanyi/wqy-microhei/wqy-microhei.ttc"})
        addUnique(out, p);
#else
    (void)lang;
    for (const std::string& p : fixedLinuxCjkFonts()) addUnique(out, p);
    addLinuxCjkFonts(out);
#endif
    return out;
}

std::string uiLanguage() {
#ifdef _WIN32
    const LANGID id = GetUserDefaultUILanguage();
    switch (PRIMARYLANGID(id)) {
        case LANG_GERMAN: return "de";
        case LANG_FRENCH: return "fr";
        case LANG_SPANISH: return "es";
        case LANG_CHINESE: return "zh";
        case LANG_LITHUANIAN: return "lt";
        case LANG_HUNGARIAN: return "hu";
        case LANG_JAPANESE: return "ja";
        case LANG_POLISH: return "pl";
        case LANG_DUTCH: return "nl";
        case LANG_ITALIAN: return "it";
        case LANG_RUSSIAN: return "ru";
        case LANG_PORTUGUESE: return SUBLANGID(id) == SUBLANG_PORTUGUESE ? "pt_PT" : "pt";
        default: return "en";
    }
#else
    for (const char* name : {"LC_ALL", "LC_MESSAGES", "LANG"}) {
        const std::string v = env(name);
        if (!v.empty() && v != "C" && v != "POSIX") return v;
    }
    return "en";
#endif
}

bool debuggerAttached() {
#ifdef _WIN32
    return IsDebuggerPresent() != 0;
#elif defined(__linux__)
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line))
        if (line.compare(0, 10, "TracerPid:") == 0) return std::atol(line.c_str() + 10) != 0;
    return false;
#else
    return false;
#endif
}

}  // namespace plat

#endif  // !__EMSCRIPTEN__
