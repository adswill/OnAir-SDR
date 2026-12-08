// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The extension interface: an optional module kept outside this repository, compiled in with -DONAIR_EXT_DIR=<dir> (docs/EXTENSIONS.md).
// The module implements onairExtensionRegister() and fills the callbacks it wants; every one is optional. Without a module nothing here is
// called. What the module is told about is filtered on this side: never pager or private message text, never voice-call audio.
#pragma once
#include "dect2/automation/event.h"
#include "dect2/common/incognito.h"
#include "dect2/net/https_once.h"
#include "dect2/session/privacy.h"
#include "dect2/voicekeys/key_persist.h"
#include "dect2/watchlist/watchlist.h"
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <string>
#include <vector>

namespace onair_ext {

// status 0: no answer (net != 0, detail says why). A redirect is never followed: the 3xx status comes back with its Location header in
// location, and nothing has been sent anywhere but to the host of the url given.
struct HttpReply { int status = 0; int net = 0; std::string body, detail, location; };

// What the program lends to the module. https blocks the caller: use it from the module's own thread. Its body and headers are never written
// to disk or put on a command line.
struct Host {
    std::function<HttpReply(const std::string& method, const std::string& url, const std::string& body, const std::string& contentType,
                            const std::vector<std::string>& headers, const std::string& userAgent, int timeoutSec, size_t maxReply)> https;
    std::function<bool(const std::string& name, std::string& value)> secretGet;
    std::function<bool(const std::string& name, const std::string& value)> secretSet;
    std::function<bool(const std::string& name)> secretDel;
    std::string dataDir, version;
};

struct FileInfo { std::string path, mode, kind; };                  // kind: "picture", or the name of the export ("adsb", "sonde" ...)
struct EventNote { std::string kind; double time = 0; std::string label; std::string code = {}; };   // kind: "watchlist", "emergency" or "satellite_picture"; code: an aircraft's emergency squawk
struct UpdateNotice { std::string text, url; };                     // shown in the Updates popup, url behind a button when not empty

struct Extension {
    // the desktop app (UI thread, except event)
    std::function<void(const Host&)> start;
    std::function<void()> tick;                       // every frame
    std::function<void()> shutdown;
    std::function<void()> topBar;                     // draws one small widget (Dear ImGui) in the top bar
    std::function<bool()> topBarShown;                // asked every frame, before topBar; false: nothing to show, the bar is laid out as without it
    std::string settingsTitle;                        // a Settings entry of this name ...
    std::function<void()> settingsPanel;              // ... with this panel
    std::function<void(const FileInfo&)> pictureSaved;
    std::function<void(const FileInfo&)> exportWritten;
    // any thread, must not block; also in onair-server (without audio). kind: "audio" (broadcast radio only), "iq", "log" or "logbook".
    // A log or logbook is reported again each time it is rewritten.
    std::function<void(const FileInfo&)> fileCompleted;
    std::function<void(const EventNote&)> event;      // any thread; must not block
    std::function<bool(UpdateNotice&)> updateNotice;
    // onair-server
    std::function<int(int argc, char** argv, const Host&)> command;   // its own subcommands: the exit code, or -1 when it is not one
    std::function<void(const Host&)> serverStart;
    std::function<void()> serverStop;
    // The limited local port (docs/WEB-3.9.md). limitedWanted is asked once before the web server starts; true turns the web server and the
    // browser app on, with the limited port on 127.0.0.1 (a free one unless web_limited_port names it) and a new secret for this run. limitedReady,
    // before serverStart, gives both: requests to that port with "X-OnAir-Pass: <pass>" get the limited role. Keep the secret in memory only.
    std::function<bool(const Host&)> limitedWanted;
    std::function<void(int port, const std::string& pass)> limitedReady;
};

inline bool topBarShown(const Extension& e) { return e.topBar && (!e.topBarShown || e.topBarShown()); }

// Host::https of the app and of onair-server. plainLoopback is for tests (see dect2::HttpsOnceRequest).
inline HttpReply httpsRequest(const std::string& method, const std::string& url, const std::string& body, const std::string& contentType,
                              const std::vector<std::string>& headers, const std::string& userAgent, int timeoutSec, size_t maxReply, bool plainLoopback = false) {
    const dect2::HttpsOnceReply r = dect2::httpsOnce({method, url, body, contentType, userAgent, headers, timeoutSec, maxReply, plainLoopback});
    return {r.status, r.net, r.body, r.detail, r.location};
}

// ---- what may be handed to the module ----

// Exports that hold positions, tracks, station or channel lists and measurements. Everything else, unknown names included, is kept back.
inline bool exportShareable(const std::string& kind) {
    static const char* const ok[] = {"adsb", "adsbstats", "aero-positions", "ais", "ais-tracks", "ais_sat_months", "ais_sat_passes", "ais_sat_vessels",
                                     "asterix-tracks", "datawell_waves", "explorer", "fbr_channels", "globalstar_channels", "gnss_channels", "hf-beacons",
                                     "horus_tracks", "orbcomm_sats", "radar-tracks", "rid", "satcom_carriers", "satcom_channels", "sferics_strikes", "sonde"};
    for (const char* k : ok) if (kind == k) return true;
    return false;
}

// Audio is handed over only when it was recorded in a broadcast radio mode (ids of dect2::recordingModeId).
inline bool broadcastMode(const std::string& id) { return id == "fm" || id == "dab" || id == "drm" || id == "hdradio"; }

inline bool privateType(const std::string& type) {
    for (const char* p : {"msg.", "pager.", "voice.", "session."}) if (type.compare(0, std::strlen(p), p) == 0) return true;
    return false;
}

// A watchlist hit as a note: who or where, never the summary (it holds message text). Word and APRS lists are about message contents.
inline bool noteOfHit(const dect2::watchlist::Hit& h, EventNote& out) {
    if (privateType(h.type) || (h.kind != "aircraft" && h.kind != "ship" && h.kind != "frequency")) return false;
    out = {"watchlist", h.time, h.kind + " " + (h.kind == "frequency" ? h.matched : h.ident)};
    return true;
}

inline bool noteOfEvent(const dect2::automation::Event& e, EventNote& out) {
    auto field = [&](const char* k) { auto it = e.f.find(k); return it == e.f.end() ? std::string() : it->second.text(); };
    if (e.type == "insight.adsb_emergency") {
        // the finding's text names the squawk ("... squawks 7600 (radio failure)"); an emergency state alone has none
        const std::string text = field("text");
        const size_t at = text.find(" squawks ");
        std::string code = at == std::string::npos ? std::string() : text.substr(at + 9, 4);
        if (code != "7500" && code != "7600" && code != "7700") code.clear();
        out = {"emergency", e.time, "aircraft " + field("key"), code};
    }
    else if (e.type == "dsc.incident") out = {"emergency", e.time, "marine distress"};
    else if (e.type == "image.done" && !field("satellite").empty()) out = {"satellite_picture", e.time, field("satellite")};
    else return false;
    return true;
}

// ---- secret storage: the system keychain when the program has installed one, else a file only the owner can read ----

inline void bindSecrets(Host& h, const std::string& dir) {
    auto file = [dir](const std::string& name) {
        std::string n = name;
        for (char& c : n) if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '-' || c == '_')) c = '_';
        return dir + "/" + n + ".token";
    };
    auto account = [](const std::string& name) { return "onair.ext." + name; };
    h.secretGet = [file, account](const std::string& name, std::string& value) {
        if (dect2::incognito::active()) return false;
        std::vector<uint8_t> b;
        if (dect2::voicekeys::secretGet(account(name), b)) { value.assign(b.begin(), b.end()); return true; }
        std::ifstream in(std::filesystem::u8path(file(name)), std::ios::binary);
        if (!in) return false;
        value.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
        return true;
    };
    h.secretSet = [dir, file, account](const std::string& name, const std::string& value) {
        if (dect2::incognito::active()) return false;
        std::error_code ec;
        if (dect2::voicekeys::secretSet(account(name), std::vector<uint8_t>(value.begin(), value.end()))) { dect2::saveRemove(std::filesystem::u8path(file(name)), ec); return true; }
        return dect2::sess::makeOwnerOnlyDir(dir) && dect2::sess::writeOwnerOnlyFile(file(name), value);
    };
    h.secretDel = [file, account](const std::string& name) {
        if (dect2::incognito::active()) return false;
        dect2::voicekeys::secretDel(account(name));
        std::error_code ec;
        dect2::saveRemove(std::filesystem::u8path(file(name)), ec);
        return !ec;
    };
}

}  // namespace onair_ext

#ifdef ONAIR_HAS_EXT
void onairExtensionRegister(onair_ext::Extension& e);   // implemented by the module

namespace onair_ext {
inline Extension& extension() {
    static Extension e = [] { Extension x; onairExtensionRegister(x); return x; }();
    return e;
}
}  // namespace onair_ext
#endif
