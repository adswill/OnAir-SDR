// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Compiled only with an extension module (CMake adds it when ONAIR_EXT_DIR is set).
#include "extension.h"
#include "../app.h"
#include "../platform/keychain.h"
#include "../platform/platform.h"
#include "dect2/audio/audio_rec.h"
#include "dect2/automation/engine.h"
#include "dect2/common/file_done.h"
#include "dect2/common/incognito.h"
#include "dect2/engine/updater.h"
#include "dect2/ext/extension.h"
#include "dect2/source/iq_record.h"
#include <atomic>
#include <mutex>

namespace ext {

namespace {
std::string gMode;
std::mutex gModeLock;                  // gMode is read by recorder threads
std::atomic<bool> gOtherAudio{true};   // the audio being recorded may not be broadcast radio
int gStd = -1;
onair_ext::Extension& E() { return onair_ext::extension(); }
void fileDone(const std::string& path, const char* kind) {
    if (std::string(kind) == "audio" && gOtherAudio) return;
    std::string mode;
    { std::lock_guard<std::mutex> lk(gModeLock); mode = gMode; }
    E().fileCompleted({path, mode, kind});
}
}

void start(App& a) {
    static onair_ext::Host h;
    h.dataDir = plat::dataDir();
    h.version = ONAIR_VERSION;
    h.https = [](const std::string& method, const std::string& url, const std::string& body, const std::string& type,
                 const std::vector<std::string>& headers, const std::string& agent, int timeoutSec, size_t maxReply) {
        return onair_ext::httpsRequest(method, url, body, type, headers, agent, timeoutSec, maxReply);
    };
    if (!dect2::incognito::active()) plat::installKeychainProvider();
    onair_ext::bindSecrets(h, h.dataDir + "/ext");
    if (E().event) {
        namespace au = dect2::automation;
        au::global().setListener([](const au::Event& ev) { onair_ext::EventNote n; if (onair_ext::noteOfEvent(ev, n)) E().event(n); },
                                 au::familyBit(au::FSignal) | au::familyBit(au::FDsc) | au::familyBit(au::FImage));
    }
    if (E().fileCompleted) dect2::filedone::listener = fileDone;
    if (E().start) E().start(h);
    tick(a);
}

void tick(App& a) {
    if (const int std_ = a.engine.standardMode(); std_ != gStd) {   // FileInfo::mode is the mode id, not the shown name
        gStd = std_;
        std::lock_guard<std::mutex> lk(gModeLock);
        gMode = dect2::recordingModeId(std_);
    }
    if (E().fileCompleted) {
        // once another mode has been on during a recording, that recording stays held back
        if (!onair_ext::broadcastMode(dect2::recordingModeId(a.engine.standardMode()))) gOtherAudio = true;
        else if (!dect2::AudioRecorder::instance().active()) gOtherAudio = false;
    }
    if (E().tick) E().tick();
}

void shutdown() {
    dect2::filedone::listener = nullptr;
    dect2::automation::global().setListener({}, 0);
    dect2::watchlist::global().setOnHit({});
    if (E().shutdown) E().shutdown();
}

bool hasTopBar() { return onair_ext::topBarShown(E()); }
void topBar() { if (E().topBar) E().topBar(); }
const char* settingsTitle() { return E().settingsPanel && !E().settingsTitle.empty() ? E().settingsTitle.c_str() : nullptr; }
void settingsPanel() { if (E().settingsPanel) E().settingsPanel(); }

void pictureSaved(const std::string& path, const std::string& source) {
    if (E().pictureSaved) E().pictureSaved({path, source, "picture"});
}

void exportWritten(const std::string& path, const std::string& kind) {
    if (E().exportWritten && onair_ext::exportShareable(kind)) E().exportWritten({path, gMode, kind});
}

void watchWatchlist(dect2::watchlist::Watcher& w) {
    if (!E().event) return;
    w.setOnHit([](const dect2::watchlist::Hit& h) { onair_ext::EventNote n; if (onair_ext::noteOfHit(h, n)) E().event(n); });
}

void updateNotice() {
    onair_ext::UpdateNotice n;
    if (!E().updateNotice || !E().updateNotice(n) || n.text.empty()) return;
    ImGui::Separator();
    ImGui::TextUnformatted(n.text.c_str());
    if (!n.url.empty() && ImGui::Button(tr("Open"))) dect2::openUrl(n.url);
}

}  // namespace ext
