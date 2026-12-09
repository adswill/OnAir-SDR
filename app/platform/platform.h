// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// What the program needs from the operating system: dialogs, saved settings, folders, pictures, web requests, child programs,
// notices, position, fonts and language. One implementation per system:
//   platform_cocoa.mm  macOS
//   platform_posix.cpp Linux and Windows
//   platform_web.cpp   the browser
//   spawn.cpp          spawnProgram, spawnChild, childAlive, stopChild, killChild, childName, exePath, notify
//                      (the browser build there has stubs: the start calls fail with "the browser cannot start programs", notify gives false)
// All paths are UTF-8 strings.
#pragma once
#include "dect2/backup/backup.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace plat {

// ---- modal dialogs and the hang watchdog ----

// How many blocking system dialogs are open right now. The hang watchdog ignores the time spent while this is above zero.
inline std::atomic<int>& dialogDepth() {
    static std::atomic<int> depth{0};
    return depth;
}

// Keeps dialogDepth() raised for as long as the object lives.
struct DialogScope {
    DialogScope() { dialogDepth().fetch_add(1); }
    ~DialogScope() { dialogDepth().fetch_sub(1); }
    DialogScope(const DialogScope&) = delete;
    DialogScope& operator=(const DialogScope&) = delete;
};

// True while a debugger is attached to this process (never in the browser).
#ifdef __EMSCRIPTEN__
inline bool debuggerAttached() { return false; }
#else
bool debuggerAttached();
#endif

// ---- file and folder choosers ----
// They block and give back the chosen path, or an empty string when the user cancelled or the system has no chooser (then the
// user types the path instead). openFolderDialog answers with a folder that exists.
std::string openFileDialog();
std::string saveFileDialog(const char* defaultName);
std::string openFolderDialog();

#ifdef __EMSCRIPTEN__
// In the browser the choosers do not block. openFileDialog returns "" at once and opens the browser's file chooser; the picked file turns
// up as /input/<name> and enters the app like a dropped file. saveFileDialog returns "/export/<name>" at once: the app writes that file
// in browser memory and then calls offerDownload, which hands it to the user as a download and frees it. openFolderDialog returns "".
void offerDownload(const std::string& memfsPath);
bool openUrlInBrowser(const std::string& url);   // opens a new window; http and https only; false when refused
bool revealInFolder(const std::string& path);    // nothing to show in the browser: false
bool openFolder(const std::string& path);        // likewise false
#endif

// ---- saved settings ----

// One entry of the list of scanned channels.
struct Channel {
    double freqMhz = 0, bwMhz = 8;
    std::string name, mode;
    float snrDb = 0;
    int nServices = 0;
    bool favourite = false;
};

// A store of named settings.
struct Prefs {
    virtual ~Prefs() = default;
    virtual bool has(const char* key) = 0;
    virtual double getD(const char* key, double def) = 0;
    virtual long getI(const char* key, long def) = 0;
    virtual bool getB(const char* key, bool def) = 0;
    virtual std::string getS(const char* key, const std::string& def) = 0;
    virtual void setD(const char* key, double v) = 0;
    virtual void setI(const char* key, long v) = 0;
    virtual void setB(const char* key, bool v) = 0;
    virtual void setS(const char* key, const std::string& v) = 0;
    virtual std::vector<Channel> getChannels() = 0;
    virtual void setChannels(const std::vector<Channel>& c) = 0;
    virtual void flush() {}
    // Start over with no settings. The old ones are kept aside; the answer says where (empty when they could not be kept).
    virtual std::string setAside() = 0;
    // Every key with its type letter D, I, B or S, for Tools > Backup and restore. The scan channels are not part of it.
    virtual std::vector<dect2::backup::PrefItem> dumpAll() { return {}; }
};

// The settings the app reads and writes: keys of receiver 2 and up get that receiver's prefix (rx_prefs.cpp).
Prefs& prefs();
// The platform's own store, without any prefix.
Prefs& basePrefs();
// The receiver whose settings prefs() uses; 1 is the first one and has no prefix.
extern int gPrefRx;

// ---- pictures, folders, web ----

// Reads a picture file into RGBA words (0xAABBGGRR, row by row). PNG everywhere; macOS also reads what the system can. False when unreadable.
bool decodeImage(const std::string& path, int& w, int& h, std::vector<uint32_t>& rgba);

std::string cacheDir();          // throw-away files; created when asked for
std::string dataDir();           // files that are kept; created when asked for
std::string defaultDataDir();    // the built-in data folder, where the pointer to a chosen folder lives
// Chooses the folder dataDir() gives from the next start on ("" goes back to the built-in one). Existing files are not moved.
// The environment variable DECT2_DATA_DIR always wins. False when the choice could not be saved.
bool setDataDir(const std::string& path);

// Downloads url into file with the curl program (no TLS library is linked in; no console window on Windows; gives up after about 15 s).
bool fetchUrl(const std::string& url, const std::string& file, const std::string& userAgent);
// Sends a POST with a JSON body.
bool postJson(const std::string& url, const std::string& json, const std::string& userAgent);
// A POST with its own content type and extra headers written as "Name: value". The headers reach curl through a private temporary file,
// so a token never shows up in a process list.
bool postRequest(const std::string& url, const std::string& body, const std::string& contentType, const std::vector<std::string>& headers,
                 const std::string& userAgent);
// Like postJson, and the answer (up to 64 KB) goes into reply.
bool postJsonReply(const std::string& url, const std::string& json, const std::string& userAgent, std::string& reply);
// All of these say false when the request failed, an HTTP answer of 400 and up included.

struct HttpResult {
    int status = 0;        // the HTTP status; 0 when no answer came
    int net = 0;           // 0 an answer came, 1 host name not found, 2 no connection (offline, refused, unreachable), 3 timed out, 4 anything else
    std::string body;      // up to 64 KB
    std::string detail;    // a short technical text for the log
};
// method is "GET", "HEAD" or "POST" (a body goes out as JSON).
HttpResult httpRequest(const std::string& method, const std::string& url, const std::string& body, const std::string& userAgent, int timeoutSec);
// Any method and content type, extra headers through a private temporary file; the reply is cut at maxReply bytes.
HttpResult httpCall(const std::string& method, const std::string& url, const std::string& body, const std::string& contentType,
                    const std::vector<std::string>& headers, const std::string& userAgent, int timeoutSec, size_t maxReply);

// ---- other programs and notices ----

// Starts a program and does not wait. No shell is involved: every argument stays one argument. False with err set when it did not start.
bool spawnProgram(const std::string& program, const std::vector<std::string>& args, std::string& err);
// Starts a long-running child with both output streams going to logFile. Gives its process id; 0 with err set when it did not start.
long spawnChild(const std::string& program, const std::vector<std::string>& args, const std::string& logFile, std::string& err);
bool childAlive(long pid);
void stopChild(long pid);             // asks it to end
void killChild(long pid);             // ends it at once
std::string childName(long pid);      // the program's name; "" when it is not running or the system will not say
std::string exePath();                // the full path of the running program
// A desktop notification. False when none could be shown.
bool notify(const std::string& title, const std::string& body);
// A message the user has to see before the program ends. May run before main().
void showFatalError(const char* title, const char* text);

// ---- position ----
// locateStart begins a request. locateState: 0 nothing asked, 1 working, 2 done (lat, lon, accuracy in metres), 3 failed (msg says why).
// Only macOS has a real service.
void locateStart();
int locateState(double& lat, double& lon, double& accuracyM, std::string& msg);

// ---- fonts and language ----
std::vector<std::string> uiFontCandidates();                       // paths to try, best first
std::vector<std::string> monoFontCandidates();
std::vector<std::string> cjkFontCandidates(const std::string& lang);   // system fonts for Chinese, Japanese and Korean, those of lang first
// The interface language as a code such as "de", "zh-Hans" or "lt_LT.UTF-8"; i18n::set() looks at the first letters.
std::string uiLanguage();

}  // namespace plat
