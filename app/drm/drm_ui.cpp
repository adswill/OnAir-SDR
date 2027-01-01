// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DRM screens: the Radio tab (the band presets, short wave and the VHF bands of DRM+, now playing, text message, time, signal summary), the services
// list, status lamps, the analysis plots (FAC / SDC / MSC cells, channel, SNR), the Receiver tab with all telemetry and the options of the test signal.
#include "dect2/common/exit_stop.h"
#include "dect2/common/incognito.h"
#include "app.h"
#include "ui/ui_common.h"
#include "dect2/ease/ease.h"
#include <memory>
#include "panels/gallery.h"
#include "panels/picsave_ui.h"
#include "panels/enhance_ui.h"
#include "panels/journaline_view.h"
#include "codec/speech_codec_ui.h"
#include "dect2/drm/drm_usac_lib.h"
#include "dect2/dab/dab_pad.h"
#include "platform/platform.h"
#include <algorithm>
#include <cctype>
#include "dect2/drm/drm_mdi.h"
#include "dect2/drm/drm_schedule.h"
#include "dect2/drm/drm_stream_rec.h"
#include "state/receivers.h"
#include "state/recdir.h"
#include <ctime>
#include "ui/kit/kit.h"
#include "dect2/common/thread_name.h"
#include <atomic>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <thread>
#include <cmath>
#include <ctime>
#include <deque>
#include <map>
#include "drm_filter_logic.h"
#include "dect2/common/version.h"

bool freqStepArrow(const char* id, ImGuiDir dir);

namespace {

constexpr int kStd = 11;   // RxTelemetry::standard of DRM (the tuning table says 12, the engine reports 11)

struct WebTex {
    gfx::Image* img = nullptr;
    int w = 0, h = 0;
    std::shared_ptr<const std::vector<uint8_t>> bytes;
    uint64_t lastUsed = 0;
    uint64_t lastUsedFrame = 0;
    size_t rgbaBytes = 0;
    bool failed = false;
};

struct State {
    float pushedVol = -1;
    bool pushedMute = false;
    int chanFilter = -1;              // 0 off, 1 10 kHz channel, 2 20 kHz channel (pref drmChanFilter); -1: not loaded yet
    int chanPushed = -1;
    gfx::Image* img = nullptr;        // the slide show picture of that service
    uint64_t imgSeq = 0;
    int imgShort = -1, imgCarrier = 0;
    gfx::Image* epgLogo = nullptr;
    uint64_t epgLogoHash = 0;
    int epgLogoW = 0, epgLogoH = 0;
    enhui::LiveTex enh;               // the Enhance control on the slide
    int objSel = -1;                  // the object of a website / EPG service whose text is shown
    std::string objSelName;
    std::string webPage, webShown, webText;
    std::vector<dect2::DrmWebBlock> webBlocks;
    std::map<std::string, WebTex> webTex;
    size_t webTexBytes = 0;
    uint64_t webTexTick = 0;
    uint64_t webFrameId = 0;
    uint64_t webSiteRev = 0;
    std::shared_ptr<const std::vector<uint8_t>> webHeld;
    bool webSource = false;
    uint64_t lastSeq = 0;
    std::deque<float> snr, audio;     // SNR of the cells and share of good audio frames, a point per report
    uint64_t prevFacOk = 0, prevFacBad = 0, prevSdcOk = 0, prevSdcBad = 0, prevAudOk = 0, prevAudBad = 0;
    double facOkAt = -1e9, facBadAt = -1e9, sdcOkAt = -1e9, sdcBadAt = -1e9, audOkAt = -1e9, audBadAt = -1e9;   // when the last good / bad block was counted
    DrmTelemetry mdiTel;
    uint64_t mdiLastSeq = 0;
    std::string mdiErr;
    int mdiRx = 0;                    // the receiver the file was opened in
    float mdiPushedVol = -1;
    bool mdiPushedMute = false;
    int mdiPushedSel = -2;
    int mdiSel = -1, mdiDataSel = -1;   // the picks in the file played; a receiver's own are in App::drmPick
};
State S;

dect2::drm::MdiPlayer& mdiPlayer() { return dect2::drm::MdiPlayer::instance(); }
bool mdiOn() { return mdiPlayer().active(); }
bool live(const App& a) { return mdiOn() || a.rx.standard == kStd; }
const DrmTelemetry& activeTel(const App& a) { return mdiOn() ? S.mdiTel : a.rx.drm; }
int& selOf(App& a) { return mdiOn() ? S.mdiSel : a.drmPick.sel; }
int& dataSelOf(App& a) { return mdiOn() ? S.mdiDataSel : a.drmPick.dataSel; }
const dect2::exitstop::AtExit gStopMdi([] {
    dect2::drm::MdiPlayer::instance().stop();
    dect2::drm::MdiRecorder::instance().stop();
});

std::filesystem::path utf8Path(const std::string& p) {
    return std::filesystem::path(std::u8string(p.begin(), p.end()));
}

std::string utf8Filename(const std::string& p) {
    const std::u8string u = utf8Path(p).filename().u8string();
    return std::string(u.begin(), u.end());
}

void push(std::deque<float>& d, float v) { d.push_back(v); if (d.size() > 600) d.pop_front(); }

std::string textHistoryTime(int64_t timestamp) {
    if (timestamp <= 0) return "";
    const std::time_t time = static_cast<std::time_t>(timestamp);
    std::tm local{};
#ifdef _WIN32
    if (localtime_s(&local, &time) != 0) return "";
#else
    if (!localtime_r(&time, &local)) return "";
#endif
    char text[16];
    return std::strftime(text, sizeof text, "%H:%M:%S", &local) ? text : "";
}

const ImVec4 kGood(0.40f, 0.85f, 0.50f, 1), kWarn(0.95f, 0.60f, 0.25f, 1), kBad(0.95f, 0.40f, 0.35f, 1);

// ---- text helpers

const char* modeText(int m) { static const char* n[] = {"A", "B", "C", "D", "E"}; return m >= 0 && m < 5 ? n[m] : "-"; }

std::string khz(float k) { char b[24]; snprintf(b, sizeof b, "%g kHz", (double)k); return b; }

std::string upper(std::string s) { for (auto& c : s) c = (char)toupper((unsigned char)c); return s; }

std::string serviceName(const DrmService& s) {
    if (!s.label.empty()) return s.label;
    char b[40]; snprintf(b, sizeof b, "service %d (%06X)", s.shortId + 1, s.id & 0xFFFFFF); return b;
}

std::string serviceFacts(const DrmService& s) {
    std::string r = s.audio ? (s.programmeName.empty() ? "audio" : s.programmeName) : s.appName.empty() ? "data" : s.appName;
    if (!s.languageName.empty() && s.languageName != "-") r += ", " + s.languageName;
    if (!s.country.empty()) r += ", " + upper(s.country);
    return r;
}

const DrmService* playing(const DrmTelemetry& t) {
    for (const auto& s : t.services) if (s.shortId == t.serviceAudioSelected) return &s;
    for (const auto& s : t.services) if (s.audio) return &s;
    return t.services.empty() ? nullptr : &t.services[0];
}

// 0 Sunday: the SDC gives a date, not a weekday
const char* weekday(int y, int m, int d) {
    static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    static const char* n[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
    if (m < 1 || m > 12) return "";
    if (m < 3) y--;
    return n[(y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7];
}

std::string timeText(const DrmTelemetry& t) {
    if (!t.timeValid) return "-";
    char b[96];
    snprintf(b, sizeof b, "%s %04d-%02d-%02d %02d:%02d UTC", weekday(t.year, t.month, t.day), t.year, t.month, t.day, t.hour, t.minute);
    std::string r = b;
    if (t.hasLocalOffset) {
        const int o = t.localOffsetHalfHours, m = std::abs(o) * 30;
        snprintf(b, sizeof b, "  (local %c%d:%02d)", o < 0 ? '-' : '+', m / 60, m % 60);
        r += b;
    }
    return r;
}

const char* stateText(int s) { return s == 2 ? "decoding" : s == 1 ? "synchronised, reading the FAC" : "searching"; }

// one lamp from the times of the last good and bad block: green while good ones keep coming, amber when bad ones mix in, red when only bad ones come
int blockLamp(double okAt, double badAt, double window, double now) {
    const bool ok = now - okAt < window, bad = now - badAt < window;
    return ok && bad ? 2 : ok ? 1 : bad ? 3 : 0;
}

// ---------------------------------------------------------------- tick

// Use the carrier from the displayed service list, including automatic selection.
const dect2::WideCarrier* shownCarrier(const App& a) {
    for (const auto& c : a.rx.wide) if (c.selected) return &c;
    return nullptr;
}
int drmCarrier(const App& a) { const auto* c = shownCarrier(a); return c ? c->id : 0; }

// the station a slide came from: the service that sent it, else the first one with a name
std::string stationOf(const DrmTelemetry& t, int shortId) {
    for (const auto& s : t.services) if (s.shortId == shortId && !s.label.empty()) return s.label;
    for (const auto& s : t.services) if (!s.label.empty()) return s.label;
    return "";
}

void tick(App& a) {
    const bool run = a.engine.running();
    if (run && mdiOn()) mdiPlayer().stop();
    const bool mdi = mdiOn();
    bool mdiUpdated = false;
    if (mdi) {
        if (a.volume != S.mdiPushedVol || a.muted != S.mdiPushedMute) {
            mdiPlayer().setVolume(a.volume);
            mdiPlayer().setMuted(a.muted);
            S.mdiPushedVol = a.volume; S.mdiPushedMute = a.muted;
        }
        if (S.mdiSel != S.mdiPushedSel) { mdiPlayer().selectService(S.mdiSel); S.mdiPushedSel = S.mdiSel; }
        int sid = 0;
        dect2::DrmSlide sl;
        while (mdiPlayer().takeSlide(sid, sl)) {
            if (sl.w <= 0 || sl.h <= 0 || sl.rgba.size() < (size_t)sl.w * (size_t)sl.h * 4) continue;
            gallery::Meta gm;
            gm.detail = sl.caption.empty() ? sl.name : sl.caption;
            if (sl.file) picui::saveSent("DRM", stationOf(S.mdiTel, sid), sl.name, *sl.file);
            gallery::publish("drm-mdi-slide-" + std::to_string(sid) + "-" + (sl.name.empty() ? std::to_string(sl.seq) : sl.name), "DRM slide show", (double)time(nullptr), sl.w, sl.h, sl.rgba.data(), gm);
        }
        mdiUpdated = mdiPlayer().telemetry(S.mdiTel, S.mdiLastSeq);
        if (mdiUpdated) S.mdiLastSeq = S.mdiTel.seq;
    } else {
        S.mdiPushedVol = -1; S.mdiPushedSel = -2;
    }
    if (!mdi && run && a.rx.standard == kStd) {
        if (!a.drmPick.running || a.volume != S.pushedVol || a.muted != S.pushedMute) {   // the sound controls are shared with the other modes
            a.engine.drm().setVolume(a.volume);
            a.engine.drm().setMuted(a.muted);
            S.pushedVol = a.volume; S.pushedMute = a.muted;
        }
    }
    if (S.chanFilter < 0) S.chanFilter = std::max(0, std::min(2, (int)plat::prefs().getI("drmChanFilter", 0)));
    if (!mdi && run && (!a.drmPick.running || S.chanFilter != S.chanPushed)) {
        a.engine.drm().setChannelFilterHz(drmfilter::passHz(S.chanFilter));
        S.chanPushed = S.chanFilter;
    }
    {
        const auto* shown = shownCarrier(a);
        const int carrier = shown ? shown->id : 0;
        a.drmPick.frame(!mdi && run, carrier, shown ? radioCenterMhz(a) * 1e6 + shown->hz : 0.0,
                        [&](int sel) { return a.engine.withDrmReceiver(carrier, [&](dect2::DrmReceiver& rx) { rx.selectService(sel); return true; }); });
    }
    if (!mdi && run && a.rx.standard == kStd) {   // slide show pictures go to the gallery (Decode > Recordings > Images), every one that completes
        int sid = 0;
        dect2::DrmSlide sl;
        const int carrier = drmCarrier(a);
        while (a.engine.withDrmReceiver(carrier, [&](dect2::DrmReceiver& rx) { return rx.takeSlide(sid, sl); })) {
            if (sl.w <= 0 || sl.h <= 0 || sl.rgba.size() < (size_t)sl.w * (size_t)sl.h * 4) continue;
            gallery::Meta gm;
            gm.detail = sl.caption.empty() ? sl.name : sl.caption;
            if (sl.file) picui::saveSent("DRM", stationOf(a.rx.drm, sid), sl.name, *sl.file);
            gallery::publish("drm-slide-" + std::to_string(sid) + "-" + (sl.name.empty() ? std::to_string(sl.seq) : sl.name), "DRM slide show", (double)time(nullptr), sl.w, sl.h, sl.rgba.data(), gm);
        }
    }
    if (!live(a)) return;
    if (mdi && !mdiUpdated) return;
    if (!mdi && a.rx.seq == S.lastSeq) return;
    if (!mdi) S.lastSeq = a.rx.seq;
    const DrmTelemetry& t = activeTel(a);
    const double now = ImGui::GetTime();
    auto count = [&](uint64_t cur, uint64_t& prev, double& at) { if (cur < prev) prev = 0; if (cur > prev) at = now; prev = cur; };
    count(t.facOk, S.prevFacOk, S.facOkAt); count(t.facBad, S.prevFacBad, S.facBadAt);
    count(t.sdcOk, S.prevSdcOk, S.sdcOkAt); count(t.sdcBad, S.prevSdcBad, S.sdcBadAt);
    const uint64_t okBefore = S.prevAudOk, badBefore = S.prevAudBad;
    count(t.blocksOk, S.prevAudOk, S.audOkAt); count(t.blocksBad, S.prevAudBad, S.audBadAt);
    if (t.snrDb > 0 || t.state > 0) push(S.snr, t.snrDb);
    const uint64_t dOk = S.prevAudOk >= okBefore ? S.prevAudOk - okBefore : 0, dBad = S.prevAudBad >= badBefore ? S.prevAudBad - badBefore : 0;
    if (dOk + dBad > 0) push(S.audio, 100.f * (float)dOk / (float)(dOk + dBad));
}

// ---------------------------------------------------------------- the Radio tab

void kvText(const App& a, const char* k, const std::string& v, float x = 110.f) {
    ImGui::TextDisabled("%s", tr(k)); kvColumn(x * gUi);   // a narrow pane: the column moves left and the value wraps
    ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(tr(v.c_str())); ImGui::PopTextWrapPos(); ImGui::PopFont();
}

// ---- data services: MOT slide show and broadcast website, EPG, TPEG (ES 201 980 clause 6.6; the application is named by the SDC)

std::string bytesText(uint64_t n) { char b[32]; if (n >= 10240) snprintf(b, sizeof b, "%.1f kB", n / 1024.0); else snprintf(b, sizeof b, "%llu B", (unsigned long long)n); return b; }

void slideImage(const dect2::DrmDataView& v, int carrier) {
    if (v.slide.seq == 0) return;
    if (S.imgSeq != v.slide.seq || S.imgShort != v.shortId || S.imgCarrier != carrier) {
        delete S.img; S.img = nullptr;
        if (gGfx && v.slide.w > 0 && v.slide.h > 0 && v.slide.rgba.size() >= (size_t)v.slide.w * (size_t)v.slide.h * 4) {
            S.img = gGfx->createImage(v.slide.w, v.slide.h, 0xFF000000u);
            S.img->update(0, 0, v.slide.w, v.slide.h, reinterpret_cast<const uint32_t*>(v.slide.rgba.data()));
            S.enh.e.setSource("DRM slide show");
            S.enh.feed(reinterpret_cast<const uint32_t*>(v.slide.rgba.data()), v.slide.w, v.slide.h, true);
        }
        S.imgSeq = v.slide.seq; S.imgShort = v.shortId; S.imgCarrier = carrier;
    }
}

// The services of the multiplex as buttons: the list of them is in a pane of its own that is folded or far away in some layouts, and a signal
// with two programmes then looked as if it had one. Nothing is drawn for a single service.
void serviceButtons(App& a, const DrmTelemetry& t) {
    if (t.services.size() < 2) return;
    const DrmService* cur = playing(t);
    const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    bool first = true;
    for (const auto& s : t.services) {
        const std::string name = serviceName(s);
        const float bw = ImGui::CalcTextSize(name.c_str()).x + 2 * ImGui::GetStyle().FramePadding.x;
        if (!first && ImGui::GetItemRectMax().x + 4 * gUi + bw <= right) ImGui::SameLine(0, 4 * gUi);
        first = false;
        const bool on = s.audio ? (cur && cur->shortId == s.shortId && dataSelOf(a) < 0) : dataSelOf(a) == s.shortId;
        ImGui::PushID(s.shortId);
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::SmallButton((name + "##svcb").c_str())) { if (s.audio) { selOf(a) = s.shortId; dataSelOf(a) = -1; } else dataSelOf(a) = s.shortId; }
        if (on) ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", serviceFacts(s).c_str());
        ImGui::PopID();
    }
    ImGui::Spacing();
}

bool eqNoCase(const std::string& s, const char* e) {
    const std::string x(e);
    if (s.size() != x.size()) return false;
    for (size_t i = 0; i < x.size(); i++) if (std::tolower((unsigned char)s[i]) != x[i]) return false;
    return true;
}

bool endsWithNoCase(const std::string& s, const char* e) {
    const std::string x(e);
    if (s.size() < x.size()) return false;
    for (size_t i = 0; i < x.size(); i++) if (std::tolower((unsigned char)s[s.size() - x.size() + i]) != x[i]) return false;
    return true;
}

bool isHtmlPageName(const std::string& name) { return endsWithNoCase(name, ".html") || endsWithNoCase(name, ".htm"); }

bool isWebImageName(const std::string& name) {
    return endsWithNoCase(name, ".png") || endsWithNoCase(name, ".jpg") ||
           endsWithNoCase(name, ".jpeg") || endsWithNoCase(name, ".gif") ||
           endsWithNoCase(name, ".bmp");
}

void clearWebTex() {
    for (auto& kv : S.webTex) delete kv.second.img;
    S.webTex.clear();
    S.webTexBytes = 0;
}

const dect2::DrmWebFile* findWebFile(const dect2::DrmWebsite& site, const std::string& path) {
    for (const auto& f : site.files) if (f.name == path) return &f;
    for (const auto& f : site.files) if (eqNoCase(f.name, path.c_str())) return &f;
    return nullptr;
}

const WebTex* getWebTexture(const dect2::DrmWebFile& f) {
    constexpr size_t kMaxTexCount = 16;
    constexpr size_t kMaxTexBytes = 64u << 20;   // a page of seven full HD pictures
    if (!gGfx || !f.bytes || f.bytes->empty()) return nullptr;
    auto it = S.webTex.find(f.name);
    if (it != S.webTex.end() && it->second.bytes == f.bytes) {
        it->second.lastUsed = ++S.webTexTick;
        it->second.lastUsedFrame = S.webFrameId;
        return (!it->second.failed && it->second.img) ? &it->second : nullptr;
    }
    if (it != S.webTex.end()) {
        if (it->second.lastUsedFrame == S.webFrameId) return nullptr;
        delete it->second.img;
        S.webTexBytes -= it->second.rgbaBytes;
        S.webTex.erase(it);
    }
    auto cacheFail = [&]() -> const WebTex* {
        if (S.webTex.size() >= kMaxTexCount) {
            auto victim = S.webTex.end();
            for (auto j = S.webTex.begin(); j != S.webTex.end(); ++j) {
                if (j->second.lastUsedFrame == S.webFrameId) continue;
                if (victim == S.webTex.end() || j->second.lastUsed < victim->second.lastUsed) victim = j;
            }
            if (victim == S.webTex.end()) return nullptr;
            delete victim->second.img;
            S.webTexBytes -= victim->second.rgbaBytes;
            S.webTex.erase(victim);
        }
        WebTex fail;
        fail.bytes = f.bytes;
        fail.lastUsed = ++S.webTexTick;
        fail.lastUsedFrame = S.webFrameId;
        fail.failed = true;
        S.webTex.emplace(f.name, std::move(fail));
        return nullptr;
    };
    // Before decoding, ensure we have capacity (count and byte budget) or an evictable entry from an earlier frame.
    size_t pinnedCount = 0, pinnedBytes = 0;
    for (const auto& kv : S.webTex) {
        if (kv.second.lastUsedFrame == S.webFrameId) { ++pinnedCount; pinnedBytes += kv.second.rgbaBytes; }
    }
    if (pinnedCount >= kMaxTexCount || pinnedBytes >= kMaxTexBytes) return nullptr;
    const int subtype = dect2::drmWebImageSubtype(f.name, f.bytes->data(), f.bytes->size());
    std::vector<uint8_t> rgba;
    int w = 0, h = 0;
    if (subtype < 0 || !dect2::decodeSlideImage(f.bytes->data(), f.bytes->size(), subtype, w, h, rgba) || w <= 0 || h <= 0) {
        return cacheFail();
    }
    const size_t pxBytes = (size_t)w * (size_t)h * 4;
    if (pxBytes > kMaxTexBytes) return cacheFail();
    while (S.webTex.size() >= kMaxTexCount || S.webTexBytes > kMaxTexBytes - pxBytes) {
        auto victim = S.webTex.end();
        for (auto j = S.webTex.begin(); j != S.webTex.end(); ++j) {
            // Never delete a texture already queued for ImGui rendering in this same frame.
            if (j->second.lastUsedFrame == S.webFrameId) continue;
            if (victim == S.webTex.end() || j->second.lastUsed < victim->second.lastUsed) victim = j;
        }
        if (victim == S.webTex.end()) return cacheFail();   // too much for one page: not decoded again on every frame
        delete victim->second.img;
        S.webTexBytes -= victim->second.rgbaBytes;
        S.webTex.erase(victim);
    }
    gfx::Image* img = gGfx->createImage(w, h, 0x00000000u);
    if (!img) return cacheFail();
    img->update(0, 0, w, h, reinterpret_cast<const uint32_t*>(rgba.data()));
    WebTex t;
    t.img = img;
    t.w = w;
    t.h = h;
    t.bytes = f.bytes;
    t.lastUsed = ++S.webTexTick;
    t.lastUsedFrame = S.webFrameId;
    t.rgbaBytes = pxBytes;
    S.webTexBytes += pxBytes;
    auto [ins, ok] = S.webTex.emplace(f.name, std::move(t));
    return ok ? &ins->second : nullptr;
}

void drawWebImage(const dect2::DrmWebFile& f, const std::string& alt, float maxH) {
    const WebTex* t = getWebTexture(f);
    if (!t || !t->img) {
        ImGui::TextDisabled("[%s]", alt.empty() ? f.name.c_str() : alt.c_str());
        return;
    }
    const float availW = std::max(64.f * gUi, ImGui::GetContentRegionAvail().x - 8.f * gUi);
    const float sc = std::min({availW / (float)t->w, maxH / (float)t->h, 2.f});
    ImGui::Image(t->img->texture(), ImVec2((float)t->w * sc, (float)t->h * sc));
    if (!alt.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", alt.c_str());
}

// Local text + image reader for the desktop. Page choices and full bytes come directly from the received BWS snapshot.
void websiteReader(App& a, const dect2::DrmDataView& v, float h) {
    ++S.webFrameId;
    const auto& site = v.website;
    if (S.webSiteRev != site.revision) {
        S.webSiteRev = site.revision;
        // Drop textures whose file disappeared from the latest carousel directory.
        for (auto it = S.webTex.begin(); it != S.webTex.end();) {
            if (!findWebFile(site, it->first)) {
                delete it->second.img;
                S.webTexBytes -= it->second.rgbaBytes;
                it = S.webTex.erase(it);
            } else {
                ++it;
            }
        }
    }
    if (site.expected) ImGui::TextDisabled(tr("Files received: %zu of %zu"), site.files.size(), site.expected);
    const dect2::DrmWebFile* home = nullptr;
    const dect2::DrmWebFile* selected = nullptr;
    std::vector<const dect2::DrmWebFile*> entries;
    for (const auto& f : site.files) {
        const bool isHtml = isHtmlPageName(f.name);
        if (!isHtml && !isWebImageName(f.name)) continue;
        entries.push_back(&f);
        if (isHtml && (!home || eqNoCase(f.name, "index.html") || (eqNoCase(f.name, "index.htm") && !eqNoCase(home->name, "index.html")))) home = &f;
        if (f.name == S.webPage) selected = &f;
    }
    if (!selected) selected = home ? home : (entries.empty() ? nullptr : entries.front());
    if (!selected) { clearWebTex(); ImGui::TextDisabled("%s", tr("Waiting for a web page")); return; }
    if (home && ImGui::SmallButton(tr("Home"))) { S.webPage.clear(); selected = home; }
    if (home) ImGui::SameLine();
    ImGui::SetNextItemWidth(-1);
    if (ImGui::BeginCombo("##website_page", selected->name.c_str())) {
        for (size_t idx = 0; idx < entries.size(); ++idx) {
            const auto* entry = entries[idx];
            ImGui::PushID((int)idx);
            if (ImGui::Selectable(entry->name.c_str(), entry == selected)) { S.webPage = entry->name; selected = entry; }
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }
    const bool pageChanged = S.webShown != selected->name;
    const bool contentChanged = pageChanged || S.webHeld != selected->bytes;
    const bool showingImage = isWebImageName(selected->name);
    if (contentChanged) {
        S.webShown = selected->name;
        S.webHeld = selected->bytes;
        if (!showingImage && selected->bytes) {
            S.webBlocks = dect2::drmWebPageBlocks(selected->bytes->data(), selected->bytes->size(), selected->name);
            S.webText.clear();
        } else {
            S.webBlocks.clear();
            S.webText.clear();
        }
    }
    const float bodyH = std::max(100.f * gUi, h * 0.45f);
    ImGui::BeginChild("##website_body", ImVec2(0, bodyH), ImGuiChildFlags_Borders);
    if (pageChanged) ImGui::SetScrollY(0);
    if (showingImage) {
        drawWebImage(*selected, selected->name, std::max(80.f * gUi, bodyH - 16.f * gUi));
    } else {
        ImGui::PushTextWrapPos(0);
        ImGui::PushFont(a.ui, 16.f);
        bool drewInlineImage = false;
        for (const auto& blk : S.webBlocks) {
            if (blk.kind == dect2::DrmWebBlock::Text) {
                ImGui::TextUnformatted(blk.text.c_str());
            } else if (const auto* imgFile = findWebFile(site, blk.src)) {
                drewInlineImage = true;
                drawWebImage(*imgFile, blk.text, std::max(80.f * gUi, bodyH * 0.85f));
            } else {
                ImGui::TextDisabled("[%s]", blk.text.empty() ? blk.src.c_str() : blk.text.c_str());
            }
        }
        // Some broadcasters ship images (e.g. logo-320x240.png) in BWS without referencing them from index.html.
        if (!drewInlineImage && selected == home) {
            bool header = false;
            size_t shownExtra = 0;
            for (const auto& f : site.files) {
                if (!isWebImageName(f.name)) continue;
                if (shownExtra >= 32) break;
                if (!header) {
                    ImGui::Spacing();
                    ImGui::Separator();
                    ImGui::TextDisabled("%s", tr("Images"));
                    header = true;
                }
                drawWebImage(f, f.name, std::max(80.f * gUi, bodyH * 0.6f));
                ++shownExtra;
            }
        }
        ImGui::PopFont();
        ImGui::PopTextWrapPos();
    }
    ImGui::EndChild();
}

void dataPanel(App& a, float w, float h, const DrmService& s) {
    using namespace dect2;
    DrmDataView v;
    const int carrier = mdiOn() ? -1 : drmCarrier(a);
    const bool have = mdiOn() ? mdiPlayer().dataView(s.shortId, v)
                              : a.engine.withDrmReceiver(carrier, [&](DrmReceiver& rx) { return rx.dataView(s.shortId, v); });
    ImGui::BeginChild("##drm_data", ImVec2(w, h), ImGuiChildFlags_Borders);
    serviceButtons(a, activeTel(a));
    ImGui::PushFont(a.ui, 26.f);
    ImGui::TextColored(pal::accent(), "%s", serviceName(s).c_str());
    ImGui::PopFont();
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s: %s", s.appName.empty() ? "data service" : s.appName.c_str(), s.appMode.empty() ? "waiting for the application information" : s.appMode.c_str());
    ImGui::PopTextWrapPos();
    ImGui::Spacing();
    if (!have) { ImGui::TextDisabled(tr("waiting for the application information (SDC)")); ImGui::EndChild(); return; }
    char b[200];
    ImGui::PushTextWrapPos(0);
    if (!v.packet) {
        ImGui::TextColored(kWarn, tr("Stream mode data, not decoded: this receiver reads the packet mode applications only."));
    } else if (!v.dataUnit && v.userApp != 0x44A) {
        ImGui::TextColored(kWarn, tr("Single packet mode (not data units): not decoded."));
    } else if (v.journaline) {
        ImGui::TextDisabled(tr("Journaline is shown in the Receiver tab (section Journaline)."));
    } else if (!v.decoded) {
        ImGui::TextColored(kWarn, tr("%s: this application is not decoded. The packets are counted below."), v.appName.c_str());
    } else if (v.userApp == 0x002) {
        slideImage(v, carrier);
        if (v.slide.seq == 0) ImGui::TextDisabled(tr("no picture received yet (the carousel sends one object after the other)"));
        else if (S.img) {
            const float sc = std::max(0.1f, std::min(std::min((ImGui::GetContentRegionAvail().x - 4 * gUi) / (float)v.slide.w, std::max(80.f * gUi, h * 0.45f) / (float)v.slide.h), 8.f));
            ImGui::Image(S.enh.texture(S.img)->texture(), ImVec2((float)v.slide.w * sc, (float)v.slide.h * sc));
            S.enh.controls("drmenh");
        }
        if (v.slide.seq) {
            if (!v.slide.caption.empty()) { ImGui::PushFont(a.ui, 18.f); ImGui::TextUnformatted(v.slide.caption.c_str()); ImGui::PopFont(); }
            snprintf(b, sizeof b, "%s, %d x %d, %s", v.slide.type.c_str(), v.slide.w, v.slide.h, bytesText(v.slide.bytes).c_str());
            kvText(a, "picture", b);
            if (!v.slide.name.empty()) kvText(a, "name", v.slide.name);
            if (!v.slide.category.empty() || v.slide.categoryId >= 0) {
                std::string cat = v.slide.category;
                if (v.slide.categoryId >= 0) cat += (cat.empty() ? "" : "  ") + std::string("(category ") + std::to_string(v.slide.categoryId) + ", slide " + std::to_string(v.slide.slideId) + ")";
                kvText(a, "category", cat);
            }
            if (!v.slide.trigger.empty()) kvText(a, N_("trigger time"), v.slide.trigger);
            if (!v.slide.clickUrl.empty()) kvText(a, "link", v.slide.clickUrl + "  (shown only, never opened)");
            if (!v.slide.altUrl.empty()) kvText(a, N_("alternative"), v.slide.altUrl);
            snprintf(b, sizeof b, "%llu picture%s received; every picture is saved to Decode > Recordings > Images", (unsigned long long)v.slide.seq, v.slide.seq == 1 ? "" : "s");
            ImGui::TextDisabled("%s", tr(b));
        }
        picui::sentRow("DRM");
    } else if (v.userApp == 0x004) {
        snprintf(b, sizeof b, "%llu frames, %s in %llu data groups", (unsigned long long)v.tpegFrames, bytesText(v.tpegBytes).c_str(), (unsigned long long)v.mot.groups);
        kvText(a, "TPEG", b);
        ImGui::TextDisabled(tr("Traffic and travel messages are identified and counted; the TPEG content (TS 102 818) is not decoded."));
    } else if (v.userApp == 0x003 && !S.webSource) {
        ImGui::Checkbox(tr("Show source files"), &S.webSource);
        websiteReader(a, v, h);
    } else {   // 0x003 broadcast website, 0x007 EPG: the object list
        if (v.userApp == 0x003) ImGui::Checkbox(tr("Show source files"), &S.webSource);
        ImGui::TextDisabled("%s", tr(v.userApp == 0x003 ? "Web pages show text and received local images only: scripts are not run and external links are not opened." : "Programme information is shown in the Radio tab. XML files can also be read here."));
        if (v.objects.empty()) ImGui::TextDisabled(tr("no object received yet"));
        else if (ImGui::BeginTable("##drm_obj", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0, std::max(70.f * gUi, h * 0.28f)))) {
            ImGui::TableSetupColumn(tr("name"), ImGuiTableColumnFlags_WidthStretch, 3.f);
            ImGui::TableSetupColumn(tr("type"), ImGuiTableColumnFlags_WidthStretch, 1.6f);
            ImGui::TableSetupColumn(tr("size"), ImGuiTableColumnFlags_WidthStretch, 1.f);
            ImGui::TableSetupColumn(tr("seen"), ImGuiTableColumnFlags_WidthStretch, 0.7f);
            tablew::headersRow();
            for (size_t i = 0; i < v.objects.size(); i++) {
                const DrmObjectInfo& o = v.objects[i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::PushID((int)i);
                if (ImGui::Selectable(o.name.c_str(), S.objSelName == o.name, ImGuiSelectableFlags_SpanAllColumns)) { S.objSel = (int)i; S.objSelName = o.name; }
                ImGui::PopID();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(o.type.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(bytesText(o.size).c_str());
                ImGui::TableNextColumn(); ImGui::Text("%llux", (unsigned long long)o.received);
            }
            ImGui::EndTable();
        }
        const DrmObjectInfo* sel = nullptr;
        for (const DrmObjectInfo& o : v.objects) if (o.name == S.objSelName) sel = &o;
        if (!sel && !v.objects.empty()) sel = &v.objects.back();
        if (sel) {
            ImGui::TextDisabled("%s%s%s", sel->name.c_str(), sel->note.empty() ? "" : "  -  ", sel->note.c_str());
            if (sel->text) {
                ImGui::BeginChild("##drm_obj_text", ImVec2(0, std::max(40.f * gUi, ImGui::GetContentRegionAvail().y - 3 * ImGui::GetTextLineHeightWithSpacing())), ImGuiChildFlags_Borders);
                ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(sel->content.c_str()); ImGui::PopTextWrapPos(); ImGui::PopFont();
                ImGui::EndChild();
            } else ImGui::TextDisabled(tr("not text: %s, %s"), sel->type.c_str(), bytesText(sel->size).c_str());
        }
    }
    ImGui::PopTextWrapPos();
    if (v.packet && v.dataUnit && v.packetLen > 0) {
        snprintf(b, sizeof b, "%llu ok, %llu bad CRC, %llu lost, %llu orphan", (unsigned long long)v.packets, (unsigned long long)v.badPackets, (unsigned long long)v.lostPackets, (unsigned long long)v.orphanPackets);
        kvText(a, "packets", b, 80);
        snprintf(b, sizeof b, "%llu ok, %llu dropped", (unsigned long long)v.unitsOk, (unsigned long long)v.unitsDropped);
        kvText(a, "data units", b, 80);
    }
    ImGui::EndChild();
}

// #893: recording the service being heard. The decoded sound is the record button beside the volume. Here, as broadcast: the xHE-AAC
// stream itself in an .m4a file, not encoded again (the AAC of DRM is a variant that other programs cannot play, so only xHE-AAC).
static void drmRecording(App& a, const DrmService& s) {
    sectionHeader(Ic::Record, "Recording");
    kit::recordingsButton("drm", "drm-recordings");
    auto name = [&](const char* ext) {
        std::string n = s.label.empty() ? std::string("drm") : s.label;
        for (char& c : n) if (!(std::isalnum((unsigned char)c) || c == '-' || c == '_' || (unsigned char)c >= 0x80)) c = '_';
        const std::time_t now = std::time(nullptr);
        char ts[32];
        std::strftime(ts, sizeof ts, "%Y%m%d_%H%M%S", std::localtime(&now));
        std::error_code ec;
        const std::string dir = recordingsSub("drm-recordings");
        std::filesystem::create_directories(utf8Path(dir), ec);
        return dir + "/" + n + "_" + ts + ext;
    };
    static std::string err;
    dect2::drm::XheRecorder& xr = dect2::drm::XheRecorder::instance();
    const bool xhe = s.codecText.find("xHE") != std::string::npos;
    const dect2::drm::StreamRecStats xs = xr.stats();
    if (!xs.active) {
        ImGui::BeginDisabled(!xhe);
        if (ImGui::Button(tr("Record as broadcast (xHE-AAC .m4a)"))) { if (!xr.start(name(".m4a"), err)) a.engine.log("DRM recording: " + err); else err.clear(); }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tr(xhe ? "Saves the xHE-AAC stream as received, not encoded again, in an .m4a file (players need an xHE-AAC decoder, e.g. VLC with FFmpeg 7 or newer)."
                                           : "Only xHE-AAC services: the AAC of DRM is a variant other programs cannot play. The record button beside the volume saves the sound."));
    } else {
        if (ImGui::Button(tr("Stop##drmxhe"))) xr.stop();
        ImGui::SameLine();
        ImGui::Text("%02d:%02d   %.2f MB%s", (int)xs.seconds / 60, (int)xs.seconds % 60, (double)xs.bytes / 1e6, xs.writing ? "" : (std::string("   ") + tr("waiting for the stream")).c_str());
    }
    if (!xs.active && !xs.error.empty()) kit::warnLine(3, (tr("The stream recording ended") + std::string(": ") + xs.error).c_str(), true);
    if (!err.empty()) kit::warnLine(3, err.c_str(), true);
    static std::string mdiRecErr;
    dect2::drm::MdiRecorder& mr = dect2::drm::MdiRecorder::instance();
    const dect2::drm::MdiRecStats ms = mr.stats();
    if (!ms.active) {
        const bool canSave = dect2::incognito::maySave();
        const bool disableRec = mdiOn() || !canSave;
        ImGui::BeginDisabled(disableRec);
        if (ImGui::Button(tr("Record MDI (.af)"))) {
            uint64_t srcId = 0;
            a.engine.withDrmReceiver(drmCarrier(a), [&](dect2::DrmReceiver& rx) { srcId = rx.mdiSourceId(); return true; });
            if (!mr.start(name(".af"), mdiRecErr, srcId)) a.engine.log("DRM MDI recording: " + mdiRecErr);
            else mdiRecErr.clear();
        }
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", !canSave ? tr(dect2::incognito::kNoSave)
                                  : mdiOn()  ? tr("Disabled while playing back an MDI file.")
                                             : tr("Saves the decoded DRM multiplex (FAC, SDC, SDCI and MSC streams) as ETSI TS 102 820/821 AF packets for replay and analysis."));
    } else {
        if (ImGui::Button(tr("Stop##drmmdi"))) mr.stop();
        ImGui::SameLine();
        ImGui::Text("%02d:%02d   %.2f MB   %llu %s%s%s", (int)ms.seconds / 60, (int)ms.seconds % 60, (double)ms.bytes / 1e6,
                    (unsigned long long)ms.frames, tr("frames"), ms.writing ? "" : "   ", ms.writing ? "" : tr("waiting for the stream"));
    }
    if (!ms.active && !ms.error.empty()) kit::warnLine(3, (tr("The MDI recording ended") + std::string(": ") + ms.error).c_str(), true);
    if (!mdiRecErr.empty()) kit::warnLine(3, mdiRecErr.c_str(), true);
    ImGui::Spacing();
}

static void mdiPlaybackBar(App& a) {
    dect2::drm::MdiPlayer& mp = mdiPlayer();
    const dect2::drm::MdiPlayStats st = mp.stats();
    const bool liveRunning = a.engine.running();
    ImGui::BeginDisabled(liveRunning);
    if (ImGui::Button(tr("Open MDI (.af / .mdi)..."))) {
        const std::string p = openFileDialog();
        if (!p.empty()) {
            S.mdiErr.clear();
            S.mdiTel = DrmTelemetry();
            S.mdiLastSeq = 0;
            S.mdiDataSel = -1;
            S.mdiSel = -1;
            S.mdiRx = a.rxId;
            if (!mp.start(p, S.mdiErr)) a.engine.log("DRM MDI playback: " + S.mdiErr);
        }
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", tr(liveRunning ? "Stop the receiver before playing an MDI file."
                                               : "Play a recorded DRM MDI file (ETSI TS 102 820/821 .af or .mdi) without a radio."));
    if (st.active) {
        ImGui::SameLine();
        if (ImGui::Button(st.paused ? tr("Resume##mdi") : tr("Pause##mdi"))) mp.setPaused(!st.paused);
        ImGui::SameLine();
        if (ImGui::Button(tr("Stop##mdiplay"))) { mp.stop(); S.mdiTel = DrmTelemetry(); S.mdiLastSeq = 0; S.mdiDataSel = -1; }
        ImGui::SameLine();
        const std::string base = utf8Filename(st.path);
        if (st.loading) {
            ImGui::Text("%s  %s", base.c_str(), tr("loading..."));
        } else {
            const char* note = st.ended ? tr("(ended)") : st.paused ? tr("(paused)") : "";
            ImGui::Text("%s  %02d:%02d / %02d:%02d  %s", base.c_str(), (int)st.positionSecs / 60, (int)st.positionSecs % 60,
                        (int)st.durationSecs / 60, (int)st.durationSecs % 60, note);
            if (st.totalFrames > 1) {
                int pos = (int)std::min(st.frameIndex, st.totalFrames - 1);
                ImGui::SetNextItemWidth(std::min(420.f * gUi, ImGui::GetContentRegionAvail().x));
                if (ImGui::SliderInt("##mdi_seek", &pos, 0, (int)(st.totalFrames - 1), "")) mp.seekFrame((size_t)pos);
            }
        }
    }
    if (!st.active && !st.error.empty()) kit::warnLine(3, st.error.c_str(), true);
    if (!S.mdiErr.empty()) kit::warnLine(3, S.mdiErr.c_str(), true);
}

std::string guideTime(int64_t timestamp) {
    const std::time_t time = static_cast<std::time_t>(timestamp);
    std::tm local{};
#ifdef _WIN32
    if (localtime_s(&local, &time) != 0) return "";
#else
    if (!localtime_r(&time, &local)) return "";
#endif
    char text[32];
    return std::strftime(text, sizeof text, "%m-%d %H:%M", &local) ? text : "";
}

void programmeGuide(App& a, const DrmService& service) {
    dect2::DrmEpgView guide;
    const bool have = mdiOn() ? mdiPlayer().epgView(service.shortId, service.id & 0xFFFFFF, guide)
                              : a.engine.withDrmReceiver(drmCarrier(a), [&](dect2::DrmReceiver& rx) {
        return rx.epgView(service.shortId, service.id & 0xFFFFFF, guide);
    });
    if (!have) return;
    sectionHeader(Ic::Clock, "Programme guide");
    if (guide.expectedObjects > 0) ImGui::TextDisabled(tr("MOT objects %d/%d"), guide.receivedObjects, guide.expectedObjects);
    if (!guide.serviceName.empty()) ImGui::TextUnformatted(guide.serviceName.c_str());
    if (S.epgLogoHash != guide.logoHash) {
        delete S.epgLogo;
        S.epgLogo = nullptr;
        S.epgLogoHash = guide.logoHash;
        std::vector<uint8_t> rgba;
        if (gGfx && !guide.logo.empty() &&
            dect2::decodeSlideImage(guide.logo.data(), guide.logo.size(), guide.logoSubtype,
                                    S.epgLogoW, S.epgLogoH, rgba)) {
            S.epgLogo = gGfx->createImage(S.epgLogoW, S.epgLogoH, 0xFF000000u);
            if (S.epgLogo) S.epgLogo->update(0, 0, S.epgLogoW, S.epgLogoH,
                                             reinterpret_cast<const uint32_t*>(rgba.data()));
        }
    }
    if (S.epgLogo) {
        const float scale = std::min(ImGui::GetContentRegionAvail().x / S.epgLogoW, 72.f * gUi / S.epgLogoH);
        if (scale > 0) ImGui::Image(S.epgLogo->texture(), ImVec2(S.epgLogoW * scale, S.epgLogoH * scale));
    }
    if (guide.programmes.empty()) {
        ImGui::TextDisabled(tr("Waiting for the programme schedule"));
        return;
    }
    const int64_t now = std::time(nullptr);
    const dect2::DrmEpgProgramme* playing = nullptr;
    const dect2::DrmEpgProgramme* next = nullptr;
    for (const auto& programme : guide.programmes) {
        if (programme.start > now) { next = &programme; break; }
        playing = &programme;
    }
    if (playing && ((playing->duration > 0 && now - playing->start >= playing->duration) ||
                    (playing->duration == 0 && !next))) playing = nullptr;
    if (playing) kvText(a, "Now", playing->title);
    if (next) kvText(a, "Next", guideTime(next->start) + "  " + next->title);
    if (ImGui::TreeNode(trw("Schedule (local time)"))) {
        if (ImGui::BeginTable("##drm_epg", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2(0, 180.f * gUi))) {
            ImGui::TableSetupColumn(tr("Time"), ImGuiTableColumnFlags_WidthFixed, ImGui::CalcTextSize("12-31 23:59").x + 6 * gUi);
            ImGui::TableSetupColumn(tr("Programme"), ImGuiTableColumnFlags_WidthStretch);
            tablew::headersRow();
            for (const auto& programme : guide.programmes) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(guideTime(programme.start).c_str());
                ImGui::TableNextColumn();
                if (&programme == playing) ImGui::TextColored(pal::accent(), "%s", programme.title.c_str());
                else ImGui::TextUnformatted(programme.title.c_str());
                if (!programme.description.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", programme.description.c_str());
            }
            ImGui::EndTable();
        }
        ImGui::TreePop();
    }
}

void nowPlaying(App& a, float w, float h) {
    const DrmTelemetry& t = activeTel(a);
    const bool on = live(a);
    const DrmService* s = on ? playing(t) : nullptr;
    if (on && dataSelOf(a) >= 0) {
        for (const auto& d : t.services) if (d.shortId == dataSelOf(a) && !d.audio) { dataPanel(a, w, h, d); return; }
    }
    ImGui::BeginChild("##drm_now", ImVec2(w, h), ImGuiChildFlags_Borders);
    if (!on || !s) {
        ImGui::PushFont(a.ui, 22.f);
        { ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(!a.engine.running() ? "stopped" : t.mode >= 0 ? "reading the multiplex" : "searching for a DRM signal"); ImGui::PopTextWrapPos(); }
        ImGui::PopFont();
        { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", a.engine.running() ? (t.status.empty() ? "" : t.status.c_str()) : "Start the receiver. Test signal: pick the synthetic source."); ImGui::PopTextWrapPos(); }
        ImGui::EndChild();
        return;
    }
    serviceButtons(a, t);
    ImGui::PushFont(a.ui, 26.f);
    ImGui::TextColored(pal::accent(), "%s", serviceName(*s).c_str());
    ImGui::PopFont();
    { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", s->audio ? "audio service" : s->appName.empty() ? "data service" : (s->appName + ", " + s->appMode).c_str()); ImGui::PopTextWrapPos(); }
    ImGui::Spacing();
    kvText(a, "programme", s->programmeName.empty() ? "-" : s->programmeName);
    kvText(a, "language", s->languageName.empty() ? "-" : s->languageName);
    kvText(a, "country", s->country.empty() ? "-" : upper(s->country));
    char b[64];
    snprintf(b, sizeof b, "%06X", s->id & 0xFFFFFF);
    kvText(a, "service id", b);
    kvText(a, "audio", s->codecText.empty() ? "-" : s->codecText);
    if (s->bitrateBps > 0) { snprintf(b, sizeof b, "%.1f kbit/s", s->bitrateBps / 1000.0); kvText(a, N_("stream rate"), b); }
    ImGui::TextDisabled(tr("state")); kvColumn(110 * gUi);
    const ImVec4 col = t.audioState == 2 ? kGood : t.audioState == 1 ? kWarn : ImVec4(0.62f, 0.65f, 0.68f, 1);
    { ImGui::PushTextWrapPos(0); ImGui::TextColored(col, "%s", t.audioState == 2 ? "playing" : t.audioState == 1 ? "frames received, cannot decode" : s->audio ? "waiting for audio" : "no audio"); ImGui::PopTextWrapPos(); }
    ImGui::PushTextWrapPos(0);
    if (!t.audioInfo.empty() && t.audioState != 0 && t.audioInfo != s->codecText) ImGui::TextDisabled("%s", t.audioInfo.c_str());
    if (t.holding) ImGui::TextColored(kWarn, tr("Fade: the receiver holds the synchronisation and bridges the sound until the signal comes back."));
    else if (t.audioState == 2 && t.audioConcealedPct >= 0.5f) ImGui::TextColored(t.audioConcealedPct > 10 ? kWarn : ImVec4(0.62f, 0.65f, 0.68f, 1), tr("%.0f %% of the sound in the last 10 s was concealed (lost frames)"), t.audioConcealedPct);
    if (t.hierarchicalUnsupported) ImGui::TextColored(kWarn, tr("The signal uses a hierarchical mapping, which this receiver does not decode."));
    if (s->conditionalAccess) ImGui::TextColored(kWarn, tr("Conditional access is flagged: the stream may be scrambled."));
    ImGui::PopTextWrapPos();
    ImGui::Spacing();
    drmRecording(a, *s);
    programmeGuide(a, *s);
    sectionHeader(Ic::Radio, "Text message");
    ImGui::PushTextWrapPos(0);
    dect2::DrmTextHistoryView hist;
    const bool haveLocal = mdiOn() ? mdiPlayer().textHistory(s->shortId, s->id & 0xFFFFFFu, hist)
        : a.engine.running() && !a.engine.remote() &&
        a.engine.withDrmReceiver(drmCarrier(a), [&](dect2::DrmReceiver& rx) {
            return rx.textHistory(s->shortId, s->id & 0xFFFFFFu, hist);
        });
    const std::string curText = haveLocal
        ? hist.current
        : (a.engine.running() && a.engine.remote() ? dect2::trimDrmTextMessage(s->text) : std::string());
    if (!s->textMessage) ImGui::TextDisabled(tr("this service sends none"));
    else if (curText.empty()) ImGui::TextDisabled(tr("waiting for the first segment"));
    else ImGui::TextUnformatted(curText.c_str());
    if (s->textMessage && haveLocal && !hist.previous.empty()) {
        ImGui::Spacing();
        if (ImGui::TreeNode("##drm_text_hist", "%s (%zu)", tr("Previous messages"), hist.previous.size())) {
            for (const auto& entry : hist.previous) {
                const std::string stamp = textHistoryTime(entry.timestamp);
                if (!stamp.empty()) {
                    ImGui::PushFont(a.mono, 0);
                    ImGui::TextDisabled("%s", stamp.c_str());
                    ImGui::PopFont();
                    ImGui::SameLine(0, 8 * gUi);
                }
                ImGui::TextUnformatted(entry.text.c_str());
            }
            ImGui::TreePop();
        }
    }
    ImGui::PopTextWrapPos();
    ImGui::EndChild();
}

void signalPanel(App& a, float w, float h) {
    const DrmTelemetry& t = activeTel(a);
    const bool on = live(a) && t.mode >= 0;
    ImGui::BeginChild("##drm_sig", ImVec2(w, h), ImGuiChildFlags_Borders);
    sectionHeader(Ic::Wave, "Signal");
    char b[96];
    kvText(a, "mode", on ? std::string("robustness ") + modeText(t.mode) : "-", 100);
    kvText(a, N_("occupancy"), on && t.occupancy >= 0 ? khz(t.bandwidthKhz) : "-", 100);
    kvText(a, N_("interleaver"), on && t.longInterleave >= 0 ? (t.longInterleave ? "long (2 s)" : "short (400 ms)") : "-", 100);
    if (on && t.mscQam) snprintf(b, sizeof b, "%d-QAM  (SDC %d-QAM)", t.mscQam, t.sdcQam); else snprintf(b, sizeof b, "-");
    kvText(a, "MSC", b, 100);
    if (on && t.numStreams > 0) {
        const bool two = t.streamLenA[0] > 0;   // part A exists: unequal error protection
        if (two && t.protRateA > 0) snprintf(b, sizeof b, "A %d (%d%%), B %d (%d%%)", t.protA, t.protRateA, t.protB, t.protRateB);
        else if (two) snprintf(b, sizeof b, "A %d, B %d", t.protA, t.protB);
        else if (t.protRateB > 0) snprintf(b, sizeof b, "level %d (rate %d%%)", t.protB, t.protRateB);
        else snprintf(b, sizeof b, "level %d", t.protB);
    } else snprintf(b, sizeof b, "-");
    kvText(a, N_("protection"), b, 100);
    snprintf(b, sizeof b, on ? "%.1f dB" : "-", t.snrDb); kvText(a, "SNR", b, 100);
    snprintf(b, sizeof b, on ? "%+.1f Hz" : "-", t.cfoHz); kvText(a, "carrier offset", b, 108);
    ImGui::Spacing();
    sectionHeader(Ic::Clock, "Time from the signal");
    ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(on ? timeText(t).c_str() : "-"); ImGui::PopFont();
    ImGui::EndChild();
}

// Band presets: DRM30 in the short wave broadcast bands, DRM+ (mode E, 100 kHz channels) in VHF bands I, II and III; in VHF the arrows step by the
// 100 kHz DRM+ raster. The receiver finds the robustness mode by itself (DRM+ needs a radio rate of 100 ksps or more).
void presets(App& a) {
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled(tr("Bands")); flowNext(6 * gUi);
    static const struct { const char* name; double mhz; const char* tip; } kP[] = {
        {"MW", 0.999, "DRM30, medium wave (531 - 1602 kHz; 530 - 1700 kHz in the Americas), on the 9 kHz raster: many DRM stations in India and China"},
        {"SW 49 m", 6.05, "DRM30, short wave 49 m band (5.9 - 6.2 MHz)"},
        {"SW 41 m", 7.325, "DRM30, short wave 41 m band (7.2 - 7.45 MHz)"},
        {"SW 31 m", 9.5, "DRM30, short wave 31 m band (9.4 - 9.9 MHz)"},
        {"SW 25 m", 11.65, "DRM30, short wave 25 m band (11.6 - 12.1 MHz)"},
        {"SW 19 m", 15.1, "DRM30, short wave 19 m band (15.1 - 15.8 MHz)"},
        {"SW 16 m", 17.6, "DRM30, short wave 16 m band (17.48 - 17.9 MHz)"},
        {"VHF I", 47.1, "DRM+, VHF band I (47 - 68 MHz)"},
        {"VHF II", 87.6, "DRM+, VHF band II (87.5 - 108 MHz), next to the FM stations"},
        {"VHF III", 174.1, "DRM+, VHF band III (174 - 240 MHz), between the DAB blocks"},
    };
    for (const auto& p : kP) {
        if (ImGui::Button(p.name)) tuneFreq(a, p.mhz);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s: %.3f MHz", p.tip, p.mhz);
        flowNext(6 * gUi);
    }
    const bool vhf = a.freqMhz >= 30;
    if (vhf) {
        if (freqStepArrow("##drmdn", ImGuiDir_Left)) tuneFreq(a, std::round(a.freqMhz * 10 - 1) / 10);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("100 kHz down (the DRM+ channel raster). Hold for a continuous change."));
        flowNext(4 * gUi);
        ImGui::AlignTextToFramePadding();
        ImGui::Text("%.1f MHz", a.freqMhz);
        flowNext(4 * gUi);
        if (freqStepArrow("##drmup", ImGuiDir_Right)) tuneFreq(a, std::round(a.freqMhz * 10 + 1) / 10);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("100 kHz up (the DRM+ channel raster). Hold for a continuous change."));
    } else {
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%.3f MHz", a.freqMhz);
    }
    flowEnd();
}

std::string schedOnAirNameAt(double khz);   // the broadcast schedule below
// "Find DRM": a few seconds on each short wave band with the AM census on; every channel it calls DRM is listed for one click to decode.
struct FindDrm { std::unique_ptr<dect2::ease::FreqHunt> h; std::vector<dect2::ease::DrmHit> hits; double lastMhz = 0, backMhz = 0, bandAt = 0; int lastIdx = -1; bool hadCensus = false; std::string note; };
FindDrm FD;

void findDrm(App& a) {
    static const std::vector<double> kBands = {5.95, 7.325, 9.6, 11.8, 15.3, 17.7};
    auto finish = [&](const char* note) {
        FD.h.reset();
        a.engine.setAmCensus(FD.hadCensus);
        if (FD.backMhz > 0) tuneFreq(a, FD.backMhz);
        FD.backMhz = 0;
        FD.note = note;
    };
    if (!FD.h) {
        if (ImGui::SmallButton(tr("Find DRM"))) {
            FD.hits.clear(); FD.note.clear(); FD.lastMhz = 0; FD.lastIdx = -1; FD.backMhz = a.freqMhz; FD.hadCensus = a.engine.amCensusOn();
            FD.h = std::make_unique<dect2::ease::FreqHunt>(kBands, 8.0);
            a.engine.setAmCensus(true);
            if (!a.engine.running()) startReceiver(a);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Looks a few seconds at each short wave band for channels shaped like DRM and lists them. A radio that captures at least 500 kHz is needed. The shape is a guess until it decodes."));
    } else {
        if (ImGui::SmallButton(tr("Stop finding##drm"))) finish(tr("Stopped."));
        else if (FD.lastMhz > 0 && std::fabs(a.freqMhz - FD.lastMhz) > 0.0001) { FD.backMhz = 0; finish(tr("Stopped: you tuned by hand.")); }
        else if (FD.lastMhz > 0 && !a.engine.running()) { FD.backMhz = 0; finish(tr("Stopped: the receiver was stopped.")); }
        else if (a.engine.running()) {
            const int i = FD.h->update(ImGui::GetTime(), 0);
            if (FD.h->finished()) finish(FD.hits.empty() ? tr("No DRM-shaped channel found right now.") : tr("Done."));
            else {
                const double m = FD.h->mhz(i);
                if (i != FD.lastIdx) { FD.lastIdx = i; FD.bandAt = ImGui::GetTime(); if (std::fabs(a.freqMhz - m) > 0.0001) tuneFreq(a, m); }
                FD.lastMhz = a.freqMhz;
                if (ImGui::GetTime() - FD.bandAt > 3.0)   // the census has had time to see this band; its rows stay from the band before until then
                    for (const auto& r : a.engine.amCensusRows()) if (r.kind == dect2::AmKind::Drm && std::fabs(r.khz / 1e3 - m) < 0.4) dect2::ease::addDrmHit(FD.hits, r.khz, r.snrDb);
                ImGui::SameLine(); ImGui::TextDisabled(tr("Looking at %.3f MHz (%d of %d)."), m, i + 1, FD.h->size());
            }
        }
    }
    if (!FD.note.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", FD.note.c_str()); }
    int id = 0;
    for (const auto& h : FD.hits) {
        ImGui::PushID(id++);
        if (ImGui::SmallButton(tr("Decode"))) tuneFreq(a, h.khz / 1e3);
        ImGui::SameLine(); ImGui::TextDisabled("%.1f kHz  %.0f dB", h.khz, h.snrDb);
        const std::string who = schedOnAirNameAt(h.khz);   // the drm.org schedule, when a copy was fetched
        if (!who.empty()) { ImGui::SameLine(); ImGui::TextDisabled(tr("scheduled now: %s"), who.c_str()); }
        ImGui::PopID();
    }
}

// ---------------------------------------------------------------- the broadcast schedule (www.drm.org)
// The DRM Association publishes the season's schedule on its web site with "All rights reserved", so OnAir does not ship it: the page is fetched
// when the user asks, read (dect2/drm/drm_schedule.h), kept as a copy in the data folder for the next start and offline use, and always
// shown with its source and date. One click tunes an entry; what is on air now comes first.
namespace sched {
namespace ds = dect2::drmsched;
struct Job { std::atomic<int> state{0}; std::mutex mu; std::string msg; std::string html; };   // 0 idle, 1 running, 2 done, 3 failed
struct St {
    bool loaded = false;
    ds::Schedule s;
    std::string fileDate;             // when the copy on disk was fetched
    std::shared_ptr<Job> job;
    std::string msg;
    bool nowOnly = true;
    int region = 0;                   // 0 all, else 1 + index into kRegions
};
St T;
const char* kRegions[] = {"region_1", "region_2", "region_3", "region_4", "region_5"};

std::string cachePath() { return plat::dataDir() + "/drm_schedule.html"; }

std::string fileDateOf(const std::string& path) {
    std::error_code ec;
    const auto ft = std::filesystem::last_write_time(std::filesystem::u8path(path), ec);
    if (ec) return std::string();
    const auto sys = std::chrono::time_point_cast<std::chrono::system_clock::duration>(ft - decltype(ft)::clock::now() + std::chrono::system_clock::now());
    const std::time_t t = std::chrono::system_clock::to_time_t(sys);
    std::tm tm{};
#ifdef _WIN32
    gmtime_s(&tm, &t);
#else
    gmtime_r(&t, &tm);
#endif
    char b[16];
    std::strftime(b, sizeof b, "%Y-%m-%d", &tm);
    return b;
}

void loadCache() {
    T.loaded = true;
    std::ifstream f(std::filesystem::u8path(cachePath()), std::ios::binary);
    if (!f) return;
    std::stringstream ss; ss << f.rdbuf();
    std::string err;
    if (ds::parsePage(ss.str(), T.s, err)) T.fileDate = fileDateOf(cachePath());
}

void startFetch() {
    if (T.job && T.job->state.load() == 1) return;
    auto job = std::make_shared<Job>();
    job->state = 1;
    T.job = job;
    T.msg.clear();
    std::thread th([job] {
        const std::string tmp = plat::cacheDir() + "/drm_schedule.tmp";
        const bool ok = plat::fetchUrl(ds::kUrl, tmp, std::string("OnAir/") + ONAIR_VERSION + " (DRM schedule)");
        std::string html;
        if (ok) { std::ifstream f(std::filesystem::u8path(tmp), std::ios::binary); std::stringstream ss; ss << f.rdbuf(); html = ss.str(); }
        std::error_code ec;
        dect2::saveRemove(std::filesystem::u8path(tmp), ec);
        std::lock_guard<std::mutex> lk(job->mu);
        if (!ok || html.empty()) { job->msg = "the download did not work (offline, or the site did not answer)"; job->state = 3; return; }
        job->html = std::move(html);
        job->state = 2;
    });
    th.detach();   // (the job is shared: a thread still running at exit touches only its own job)
}

void pollFetch() {
    if (!T.job) return;
    const int st = T.job->state.load();
    if (st < 2) return;
    std::lock_guard<std::mutex> lk(T.job->mu);
    if (st == 3) T.msg = T.job->msg;
    else {
        ds::Schedule ns;
        std::string err;
        if (ds::parsePage(T.job->html, ns, err)) {
            T.s = std::move(ns);
            dect2::SaveStream f(std::filesystem::u8path(cachePath()), std::ios::binary | std::ios::trunc);
            f << T.job->html;
            T.fileDate = fileDateOf(cachePath());
            T.msg = tr("Schedule updated.");
        } else T.msg = err;
    }
    T.job.reset();
}

// the scheduled entries on a frequency (within 2.5 kHz) that are on air now, for the Find DRM hits
std::string onAirNameAt(double khz) {
    if (!T.loaded) loadCache();
    const std::time_t now = std::time(nullptr);
    for (const auto& b : T.s.items)
        for (double f : b.khz)
            if (std::fabs(f - khz) <= 2.5 && ds::onAirAt(b, now) == ds::OnAir::Yes) return b.station + (b.language.empty() ? std::string() : " (" + b.language + ")");
    return std::string();
}

void panel(App& a) {
    if (!T.loaded) loadCache();
    pollFetch();
    if (!kit::collapsingSection(tr("Broadcast schedule (drm.org)"), false)) return;
    const bool busy = T.job && T.job->state.load() == 1;
    if (busy) ImGui::BeginDisabled(true);
    if (ImGui::SmallButton(T.s.ok() ? tr("Update from drm.org") : tr("Get the schedule from drm.org"))) startFetch();
    if (busy) ImGui::EndDisabled();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Downloads the current DRM broadcast schedule from the DRM Association's web site (one page, about 300 KB). A copy is kept for offline use. Nothing else is sent."));
    ImGui::SameLine();
    if (busy) ImGui::TextDisabled("%s", tr("Downloading..."));
    else if (!T.msg.empty()) ImGui::TextDisabled("%s", T.msg.c_str());
    ImGui::TextDisabled("%s", ds::kCredit);
    if (!T.s.ok()) { ImGui::TextDisabled("%s", tr("No schedule yet: get it from drm.org (needs the internet once).")); return; }
    ImGui::TextDisabled(tr("Season %s (%s to %s), updated %s; this copy fetched %s. All times UTC."), T.s.season.c_str(), T.s.validFrom.c_str(), T.s.validTo.c_str(),
                        T.s.updatedAt.c_str(), T.fileDate.empty() ? "?" : T.fileDate.c_str());
    kit::checkbox(tr("On air now"), &T.nowOnly);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Only the broadcasts scheduled for this minute (and the ones whose days are not known). Off: the whole schedule, the next start first."));
    ImGui::SameLine();
    ImGui::SetNextItemWidth(200 * gUi);
    const char* cur = T.region == 0 ? tr("All regions") : tr(ds::regionName(kRegions[T.region - 1]));
    if (ImGui::BeginCombo("##drmregion", cur)) {
        if (ImGui::Selectable(tr("All regions"), T.region == 0)) T.region = 0;
        for (int i = 0; i < 5; i++) if (ImGui::Selectable(tr(ds::regionName(kRegions[i])), T.region == i + 1)) T.region = i + 1;
        ImGui::EndCombo();
    }
    const std::time_t now = std::time(nullptr);
    struct Row { const ds::Broadcast* b; ds::OnAir on; int next; };
    std::vector<Row> rows;
    for (const auto& b : T.s.items) {
        if (T.region && b.region != kRegions[T.region - 1]) continue;
        const ds::OnAir on = ds::onAirAt(b, now);
        if (T.nowOnly && on != ds::OnAir::Yes && on != ds::OnAir::Maybe) continue;
        rows.push_back({&b, on, ds::minutesToNext(b, now)});
    }
    auto rank = [](const Row& r) { return r.on == ds::OnAir::Yes ? 0 : r.on == ds::OnAir::Maybe ? 1 : r.next >= 0 ? 2 : 3; };
    std::stable_sort(rows.begin(), rows.end(), [&](const Row& x, const Row& y) { return rank(x) != rank(y) ? rank(x) < rank(y) : (rank(x) == 2 && x.next != y.next ? x.next < y.next : x.b->khz[0] < y.b->khz[0]); });
    if (rows.empty()) { ImGui::TextDisabled("%s", T.nowOnly ? tr("Nothing scheduled on air right now in this region. Untick On air now for the whole list.") : tr("No entries.")); return; }
    const float h = std::min(320.f * gUi, ImGui::GetTextLineHeightWithSpacing() * (float)(rows.size() + 2));
    if (!ImGui::BeginTable("##drmsched", 6, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingStretchProp, ImVec2(0, h))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Tune"), ImGuiTableColumnFlags_WidthFixed);
    ImGui::TableSetupColumn(tr("UTC"));
    ImGui::TableSetupColumn(tr("Station"));
    ImGui::TableSetupColumn(tr("Days"));
    ImGui::TableSetupColumn(tr("Language / target"));
    ImGui::TableSetupColumn(tr("Status"));
    tablew::headersRow();
    int id = 0;
    for (const Row& r : rows) {
        const ds::Broadcast& b = *r.b;
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        for (double k : b.khz) {
            ImGui::PushID(id++);
            char lab[32];
            std::snprintf(lab, sizeof lab, "%.0f kHz", k);
            if (ImGui::SmallButton(lab)) { tuneFreq(a, k / 1e3); if (!a.engine.running()) startReceiver(a); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Tune to %.0f kHz and decode. %s"), k, b.freqText.c_str());
            ImGui::PopID();
        }
        ImGui::TableNextColumn(); ImGui::TextUnformatted(b.timeText.empty() ? "-" : b.timeText.c_str());
        ImGui::TableNextColumn(); ImGui::TextUnformatted(b.station.c_str());
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("%s\n%s, %s kW%s%s%s"), b.site.c_str(), tr(ds::regionName(b.region)), b.power.empty() ? "?" : b.power.c_str(),
                                                       b.label.empty() ? "" : "\n", b.label.c_str(), b.note.empty() ? "" : ("\n" + b.note).c_str());
        ImGui::TableNextColumn(); ImGui::TextUnformatted(b.days.c_str());
        ImGui::TableNextColumn(); ImGui::Text("%s%s%s", b.language.c_str(), b.language.empty() || b.target.empty() ? "" : " / ", b.target.c_str());
        ImGui::TableNextColumn();
        if (r.on == ds::OnAir::Yes) ImGui::TextColored(ImVec4(0.45f, 0.85f, 0.45f, 1), "%s", tr("on air now"));
        else if (r.on == ds::OnAir::Maybe) ImGui::TextColored(ImVec4(0.9f, 0.75f, 0.3f, 1), "%s", tr("maybe now (days not fixed)"));
        else if (r.next > 0) ImGui::TextDisabled(tr("in %dh %02dm"), r.next / 60, r.next % 60);
        else ImGui::TextDisabled("%s", b.mediumWave ? tr("times not listed") : "-");
    }
    ImGui::EndTable();
}
}  // namespace sched
std::string schedOnAirNameAt(double khz) { return sched::onAirNameAt(khz); }

static void alarmBanner(const App& a) {
    const DrmTelemetry& t = activeTel(a);
    if (!live(a) || (!t.alarm && t.announcements.empty())) return;
    std::string w;
    for (const auto& n : t.announcements) w += (w.empty() ? "" : ", ") + n;
    ImGui::PushTextWrapPos(0);
    if (t.alarm) ImGui::TextColored(kBad, tr("ALARM: this broadcast signals an emergency announcement%s%s"), w.empty() ? "" : " (", w.empty() ? "" : (w + ")").c_str());
    else ImGui::TextColored(kWarn, tr("Announcement: %s"), w.c_str());
    ImGui::PopTextWrapPos();
}

void tab(App& a) {
    alarmBanner(a);
    mdiPlaybackBar(a);
    presets(a);
    findDrm(a);
    sched::panel(a);
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    const float gap = 8 * gUi;
    const float sw = std::min(std::max(250.f * gUi, W * 0.34f), W * 0.5f);
    nowPlaying(a, W - sw - gap, H);
    ImGui::SameLine(0, gap);
    signalPanel(a, sw, H);
}

// ---------------------------------------------------------------- alternative frequencies (SDC types 3, 4, 11) and the station book
static void altFreqList(App& a, const DrmTelemetry& t) {
    if (t.altFreqs.empty()) return;
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Also on"));
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Other frequencies this station announces: the same multiplex, or the same programme on AM, FM or DAB. Click to tune. Greyed: not on the air now by its own schedule."));
    int shown = 0;
    for (const auto& f : t.altFreqs) {
        if (shown++ >= 24) break;
        ImGui::PushID(shown);
        char b[96];
        const char* sys = f.kind == 0 ? (f.modeE ? "DRM+" : "DRM") : f.kind == 1 ? "AM" : f.kind == 2 ? "FM" : "DAB";
        if (f.kind == 3) snprintf(b, sizeof b, "%s %s", sys, f.dabChannel.empty() ? "?" : f.dabChannel.c_str());
        else if (f.khz >= 30000) snprintf(b, sizeof b, "%.1f MHz %s", f.khz / 1000.0, sys);
        else snprintf(b, sizeof b, "%.0f kHz %s", f.khz, sys);
        if (!f.activeNow) ImGui::BeginDisabled();
        const bool canTune = f.khz > 0 && f.kind == 0;   // the same DRM receiver; another system is a different mode, the frequency is only shown
        if (canTune) { if (ImGui::SmallButton(b)) tuneFreq(a, f.khz / 1000.0); } else ImGui::TextUnformatted(tr(b));
        if (!f.activeNow) ImGui::EndDisabled();
        if (f.synchronous) { ImGui::SameLine(); ImGui::TextDisabled("%s", tr("same multiplex")); }
        else if (!f.sameService) { ImGui::SameLine(); ImGui::TextDisabled("%s", tr("alternative programme")); }
        ImGui::PopID();
    }
}

static void stationBook(App& a, const DrmTelemetry& t) {
    static dect2::DrmStationBook book; static bool loaded = false; static double savedAt = 0;
    const std::string path = plat::dataDir() + "/drm_stations.txt";
    if (!loaded) { loaded = true; book.load(path); }
    bool dirty = false;
    for (const auto& s : t.services) {
        if (!s.id || t.state < 2) continue;
        dect2::DrmBookEntry e; e.id = s.id; e.audio = s.audio; e.label = s.label; e.language = s.languageName; e.country = s.country; e.programme = s.programmeName; e.text = t.textMessage;
        e.heardKhz.push_back(std::round(a.freqMhz * 1000.0)); e.bestSnr = t.snrDb; e.lastHeard = (int64_t)std::time(nullptr);
        for (const auto& f : t.altFreqs) if (f.kind == 0 && f.khz > 0) e.altKhz.push_back(f.khz);
        book.note(e); dirty = true;
    }
    if (dirty && ImGui::GetTime() - savedAt > 30.0) { savedAt = ImGui::GetTime(); book.save(path); }
    if (book.entries().empty()) return;
    ImGui::Separator();
    if (!ImGui::TreeNode(trw("Stations heard"))) return;
    if (ImGui::BeginTable("##drmbook", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0, 180 * gUi))) {
        ImGui::TableSetupColumn(tr("Station")); ImGui::TableSetupColumn(tr("Language")); ImGui::TableSetupColumn(tr("Programme")); ImGui::TableSetupColumn(tr("Frequencies, kHz")); tablew::headersRow();
        int row = 0;
        for (const auto& e : book.newestFirst()) {
            ImGui::PushID(row++);
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            char idt[20]; snprintf(idt, sizeof idt, "%06X", e.id);
            ImGui::TextUnformatted(e.label.empty() ? idt : e.label.c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(e.language.c_str());
            ImGui::TableNextColumn(); ImGui::TextUnformatted(e.programme.c_str());
            ImGui::TableNextColumn();
            int n = 0;
            for (double k : e.heardKhz) { char b[24]; snprintf(b, sizeof b, "%.0f", k); if (n++) ImGui::SameLine(); if (ImGui::SmallButton(b)) tuneFreq(a, k / 1000.0); }
            for (double k : e.altKhz) if (std::find(e.heardKhz.begin(), e.heardKhz.end(), k) == e.heardKhz.end()) { char b[24]; snprintf(b, sizeof b, "%.0f*", k); if (n++) ImGui::SameLine(); if (ImGui::SmallButton(b)) tuneFreq(a, k / 1000.0); }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    ImGui::TreePop();
}

// ---------------------------------------------------------------- the services list

void list(App& a) {
    const DrmTelemetry& t = activeTel(a);
    if (!live(a)) { { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(a.engine.running() ? "starting" : "start the receiver to see services"); ImGui::PopTextWrapPos(); } return; }
    if (t.services.empty()) { { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(t.mode >= 0 ? "reading the multiplex" : "searching for a DRM signal"); ImGui::PopTextWrapPos(); } return; }
    { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(tr("%zu service%s, click to play or to see the data"), t.services.size(), t.services.size() == 1 ? "" : "s"); ImGui::PopTextWrapPos(); }
    const DrmService* cur = playing(t);
    for (const auto& s : t.services) {
        ImGui::PushID(s.shortId);
        const bool isCur = cur && cur->shortId == s.shortId;
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float lh = ImGui::GetTextLineHeightWithSpacing();
        const bool shown = s.audio ? (isCur && dataSelOf(a) < 0) : dataSelOf(a) == s.shortId;
        if (ImGui::Selectable("##svc", shown, 0, ImVec2(0, lh * 2 + 2 * gUi))) { if (s.audio) { selOf(a) = s.shortId; dataSelOf(a) = -1; } else dataSelOf(a) = s.shortId; }
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddText(ImVec2(p.x + 4 * gUi, p.y + 1), ImGui::GetColorU32(ImGuiCol_Text), serviceName(s).c_str());
        dl->AddText(ImVec2(p.x + 4 * gUi, p.y + lh + 1), ImGui::GetColorU32(ImGuiCol_TextDisabled), serviceFacts(s).c_str());
        if (!s.audio && ImGui::IsItemHovered()) ImGui::SetTooltip("%s%s%s", s.appName.empty() ? "data service" : s.appName.c_str(), s.appMode.empty() ? "" : ": ", (s.appMode + (s.appDecoded ? "" : " (not decoded)")).c_str());
        if (s.audio && ImGui::IsItemHovered() && !s.codecText.empty()) ImGui::SetTooltip("%s", s.codecText.c_str());
        ImGui::PopID();
    }
    altFreqList(a, t);
    stationBook(a, t);
}

// ---------------------------------------------------------------- the analysis row

void squarePlot(const char* title, const char* id, const std::vector<cf32>& pts, float side, double lim) {
    ImGui::BeginGroup();
    captionFit(side, "%s (%zu)", title, pts.size());   // never wider than the plot: the row keeps to the pane
    scatter(id, pts, ImVec2(side, side), lim, pal::accent(0.7f));
    ImGui::EndGroup();
}

void panels(App& a) {
    const DrmTelemetry& t = activeTel(a);
    const bool on = live(a);
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    const float gap = 12 * gUi;
    const float plotH = std::max(70.f, H - ImGui::GetTextLineHeightWithSpacing() - 8);
    const float side = std::min(plotH, std::max(80.f, W * 0.13f));
    const float colW = std::max(90.f, (W - 7 * gap - 3 * side) / 3.6f);
    const ImVec2 sz(colW, plotH);
    const std::vector<cf32> none;
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + gap * 0.5f);
    squarePlot("FAC cells", "##drm_fac", on ? t.facConst : none, side, 1.6);
    ImGui::SameLine(0, gap);
    squarePlot("SDC cells", "##drm_sdc", on ? t.sdcConst : none, side, 1.6);
    ImGui::SameLine(0, gap);
    squarePlot("MSC cells", "##drm_msc", on ? t.mscConst : none, side, t.mscQam == 64 ? 1.6 : 1.8);
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "Channel response (kHz)");
    if (plt::BeginPlot("##drm_tf", ImVec2(colW, plotH), plt::Flags_NoLegend | plt::Flags_NoTitle)) {
        plt::SetupAxes(nullptr, nullptr, 0, 0);
        const bool have = on && !t.chanDb.empty() && t.chanSpacingHz > 0;
        std::vector<float> x;
        if (have) {
            const int n = (int)t.chanDb.size();
            x.resize((size_t)n);
            for (int i = 0; i < n; i++) x[(size_t)i] = (float)((t.chanFirstCarrier + i * t.chanCarrierStep) * t.chanSpacingHz / 1000.0);
            float lo = 1e9f, hi = -1e9f;
            for (float v : t.chanDb) { lo = std::min(lo, v); hi = std::max(hi, v); }
            plt::SetupAxisLimits(plt::X1, x.front(), x.back(), plt::Cond_Always);
            plt::SetupAxisLimits(plt::Y1, lo - 5, std::max(hi, lo + 10.f) + 5, plt::Cond_Always);
            plt::Spec sp; sp.LineColor = pal::accent(); sp.LineWeight = 1.2f;
            plt::PlotLine("H", x.data(), t.chanDb.data(), n, sp);
        } else { plt::SetupAxisLimits(plt::X1, -5, 5, plt::Cond_Once); plt::SetupAxisLimits(plt::Y1, -20, 10, plt::Cond_Once); }
        plt::EndPlot();
    }
    ImGui::EndGroup();
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "Impulse response (ms)");
    if (plt::BeginPlot("##drm_ir", ImVec2(colW, plotH), plt::Flags_NoLegend | plt::Flags_NoTitle)) {
        plt::SetupAxes(nullptr, nullptr, 0, 0);
        if (on && !t.cirDb.empty() && t.cirStepMs > 0) {
            const int n = (int)t.cirDb.size();
            std::vector<float> x((size_t)n);
            for (int i = 0; i < n; i++) x[(size_t)i] = t.cirStartMs + i * t.cirStepMs;
            float mx = -200;
            for (float v : t.cirDb) mx = std::max(mx, v);
            plt::SetupAxisLimits(plt::X1, x.front(), x.back(), plt::Cond_Always);
            plt::SetupAxisLimits(plt::Y1, mx - 50, mx + 5, plt::Cond_Always);
            plt::Spec sp; sp.LineColor = ImVec4(0.95f, 0.65f, 0.30f, 1); sp.LineWeight = 1.2f;
            plt::PlotLine("h", x.data(), t.cirDb.data(), n, sp);
        } else { plt::SetupAxisLimits(plt::X1, -1, 5, plt::Cond_Once); plt::SetupAxisLimits(plt::Y1, -50, 5, plt::Cond_Once); }
        plt::EndPlot();
    }
    ImGui::EndGroup();
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW * 0.8f, "SNR (dB)");
    historyPlot("##drm_snr", "dB", S.snr, ImVec2(colW * 0.8f, plotH));
    ImGui::EndGroup();
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW * 0.8f, "Audio frames ok (%%)");
    historyPlot("##drm_aud", "%", S.audio, ImVec2(colW * 0.8f, plotH));
    ImGui::EndGroup();
}

// ---------------------------------------------------------------- status bar and summary

void announcedApps(const dect2::DrmDataApps& apps) {
    if (!apps.any()) return;
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    ImGui::TextDisabled("Signalled");
    flowNext(8 * gUi);
    auto indicator = [](const char* label) {
        lamp(label, 1);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The station signals this service in the SDC. Its content may take several minutes to arrive."));
        flowNext(10 * gUi);
    };
    if (apps.epg) indicator("EPG");
    if (apps.slides) indicator("Slides");
    if (apps.journaline) indicator("Journaline");
    if (apps.website) indicator("Website");
    if (apps.tpeg) indicator("TPEG");
}

void status(App& a) {
    const bool run = a.engine.running() || mdiOn(), on = live(a);
    const DrmTelemetry& t = activeTel(a);
    const double now = ImGui::GetTime();
    StatusPanel panel;   // a tinted panel behind the status lines (they wrap in a narrow window)
    statusIqLamp(a);
    lamp("Signal", !on ? 0 : t.mode >= 0 ? 1 : 0); flowNext(12 * gUi);
    lamp("Frame", !on ? 0 : t.state >= 1 ? 1 : t.mode >= 0 ? 2 : 0); flowNext(12 * gUi);
    lamp("FAC", !on ? 0 : blockLamp(S.facOkAt, S.facBadAt, 3.0, now)); flowNext(12 * gUi);
    lamp("SDC", !on ? 0 : blockLamp(S.sdcOkAt, S.sdcBadAt, 6.0, now)); flowNext(12 * gUi);
    lamp("Audio", !on ? 0 : t.audioState == 2 ? blockLamp(S.audOkAt, S.audBadAt, 3.0, now) : t.audioState == 1 ? 2 : 0); flowNext(10 * gUi);
    if (run && on) announcedApps(t.announcedApps);
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    auto ro = [&](const char* label, const std::string& val) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr(label)); ImGui::SameLine(0, 5 * gUi);
        ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(tr(val.c_str())); ImGui::PopFont();
        flowNext(15 * gUi);
    };
    char b[80];
    if (!on) { ro("State", run ? "starting" : "stopped"); return; }
    if (t.mode < 0) { ro("State", "searching"); snprintf(b, sizeof b, "%.0f dBFS", t.levelDbfs); ro("Level", b); return; }
    snprintf(b, sizeof b, "%s  %s", modeText(t.mode), t.occupancy >= 0 ? khz(t.bandwidthKhz).c_str() : "-"); ro("Mode", b);
    snprintf(b, sizeof b, "%.1f dB", t.snrDb); ro("SNR", b);
    snprintf(b, sizeof b, "%+.1f Hz", t.cfoHz); ro("CFO", b);
    snprintf(b, sizeof b, "%llu / %llu", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad); ro("Audio ok/bad", b);
    if (t.audioRealSecs > 0) { snprintf(b, sizeof b, "%.1f %%", t.audioConcealedPct); ro("Concealed", b); }
    if (t.holding) ro("State", "fade, holding");
}

void summary(const App& a, std::string& l1, std::string& l2) {
    const DrmTelemetry& t = activeTel(a);
    l1 = mdiOn() ? "DRM (MDI)" : "DRM";
    if (!live(a)) return;
    char b[160];
    if (t.mode < 0) { snprintf(b, sizeof b, "searching  %.0f dBFS", t.levelDbfs); l2 = b; return; }
    const DrmService* s = playing(t);
    snprintf(b, sizeof b, "%s  mode %s %s  SNR %.0f dB", s && !s->label.empty() ? s->label.c_str() : stateText(t.state), modeText(t.mode), t.occupancy >= 0 ? khz(t.bandwidthKhz).c_str() : "", t.snrDb);
    l2 = b;
}

// ---------------------------------------------------------------- the Receiver tab

// The xHE-AAC decoder (libfdk-aac, user-installed, never shipped: docs/CODECS.md) in plain words (#266, #247): loaded from where, or not
// found with the exact file to put where, or found but refused and why. "Look again" loads it without a restart.
static void xheDecoderState() {
    using dect2::drm::UsacLib;
    (void)UsacLib::shared();   // the first look (the decoder makes the same call)
    const UsacLib::Report r = UsacLib::lastReport();
    ImGui::PushTextWrapPos(0);
    if (r.loaded) {
        ImGui::TextColored(kGood, tr("xHE-AAC decoder: libfdk-aac loaded"));
        ImGui::SameLine(); ImGui::TextDisabled("(%s)", r.path.c_str());
    } else {
#if defined(_WIN32)
        const char* file = "libfdk-aac-2.dll (64-bit)";
#elif defined(__APPLE__)
        const char* file = "libfdk-aac.2.dylib (or brew install fdk-aac)";
#else
        const char* file = "libfdk-aac.so.2 (or the fdk-aac package of your distribution)";
#endif
        ImGui::TextColored(kWarn, tr("xHE-AAC decoder: not installed. Most DRM stations (AAC) play without it; xHE-AAC ones (e.g. CNR-1) need it."));
        ImGui::TextDisabled(tr("To add it: put %s in the codecs folder, then press Look again. OnAir SDR never ships it (patent licence): you install it yourself."), file);
        ImGui::TextDisabled(tr("codecs folder: %s"), appcodec::codecsFolder().c_str());
        for (const std::string& f : r.failed) ImGui::TextColored(kBad, tr("found but not loaded: %s"), f.c_str());
    }
    appcodec::openCodecFolderButtons();
    ImGui::SameLine();
    if (ImGui::Button(tr("Look again##xhe"))) UsacLib::rescan();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Look for libfdk-aac in the codecs folders again (after copying it there), no restart needed"));
    ImGui::PopTextWrapPos();
}

void receiver(App& a) {
    const DrmTelemetry& t = activeTel(a);
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    ImGui::BeginChild("##drm_rcv", ImVec2(0, 0));
    char b[200];
    auto kv = [&](const char* k, const std::string& v) { kvText(a, k, v, 150); };
    auto kf = [&](const char* k, const char* fmt, auto... v) { snprintf(b, sizeof b, fmt, v...); kvText(a, k, b, 150); };
    sectionHeader(Ic::Chip, "Receiver");
    {
        static const char* cf[] = {"automatic", "10 kHz channel", "20 kHz channel"};
        ImGui::TextDisabled("%s", tr("Channel filter")); ImGui::SameLine(150 * gUi);
        int v = S.chanFilter;
        ImGui::SetNextItemWidth(160 * gUi);
        if (ImGui::BeginCombo("##drmcf", cf[std::max(0, std::min(2, v))])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(cf[i], v == i)) { S.chanFilter = i; plat::prefs().setI("drmChanFilter", i); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Keeps only the DRM channel width and drops the AM stations beside it. 10 kHz: most DRM30 broadcasts. The box in the spectrum follows this choice (off: the occupancy found in the signal). The receiver still detects the occupancy itself. Changing it restarts the search."));
    }
    kv("state", t.holding ? "holding through a fade (frequency, timing and clock frozen)" : stateText(t.state));
    kv("status", t.status.empty() ? "-" : t.status);
    if (!t.sdcExtra.altFreq.empty()) { char b[64]; snprintf(b, sizeof b, "%zu lists, first %d kHz", t.sdcExtra.altFreq.size(), t.sdcExtra.altFreq[0].freqKhz.empty() ? 0 : t.sdcExtra.altFreq[0].freqKhz[0]); kv(N_("alternative frequencies"), b); }
    for (const auto& r : t.regionTexts) kv(N_("region"), r);
    {
        static const char* dn[] = {"Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"};
        for (const auto& x : t.sdcExtra.schedules) {
            std::string days;
            for (int d = 0; d < 7; d++) if (x.dayCode & (0x40 >> d)) days += (days.empty() ? "" : ", ") + std::string(dn[d]);
            char sb[160]; snprintf(sb, sizeof sb, "id %d: %s, from %02d:%02d UTC for %d min", x.id, days.empty() ? "no day" : days.c_str(), x.startMin / 60, x.startMin % 60, x.durationMin);
            kv(N_("schedule"), sb);
        }
    }
    for (const auto& x : t.sdcExtra.announcements) {
        std::string sup, sw;
        for (const auto& n : dect2::drm::announcementNames(x.support)) sup += (sup.empty() ? "" : ", ") + n;
        for (const auto& n : dect2::drm::announcementNames(x.switching)) sw += (sw.empty() ? "" : ", ") + n;
        kv(N_("announcements"), "supported: " + (sup.empty() ? std::string("none") : sup) + "; on now: " + (sw.empty() ? std::string("none") : sw));
    }
    for (const auto& x : t.sdcExtra.packetFec) kv(N_("packet FEC"), "stream " + std::to_string(x.streamId) + ", R " + std::to_string(x.r) + ", C " + std::to_string(x.c) + ", packet length " + std::to_string(x.packetLen));
    for (const auto& x : t.sdcExtra.ca) { std::string h; for (size_t i = 0; i < x.info.size() && i < 16; i++) { char hb[8]; snprintf(hb, sizeof hb, "%02X ", x.info[i]); h += hb; } kv(N_("conditional access"), std::string("service ") + std::to_string(x.shortId + 1) + (x.audio ? ", audio" : "") + (x.data ? ", data" : "") + (h.empty() ? "" : ": " + h)); }
    for (const auto& u : t.unknownEntities) kv(N_("other SDC data"), u);
    if (t.numServicesCode >= 0) kf("services signalled", "%d audio, %d data (code %d)", t.numAudioServices, t.numDataServices, t.numServicesCode);
    kv("FAC", std::string(t.facEnhancement ? "enhancement" : "base") + " layer, toggle " + (t.facToggle ? "1" : "0"));
    kf("level", "%.1f dBFS in the %s channel", t.levelDbfs, t.mode == 4 ? "192 kHz" : "48 kHz");
    kf("quality", "%.0f %%", t.quality * 100.0);
    sectionHeader(Ic::Wave, "Signal");
    kv(N_("robustness mode"), t.mode >= 0 ? modeText(t.mode) : "-");
    kv(N_("occupancy"), t.occupancy >= 0 ? khz(t.bandwidthKhz) + "  (code " + std::to_string(t.occupancy) + ")" : "-");
    kv(N_("interleaver"), t.longInterleave < 0 ? "-" : t.longInterleave ? "long (2 s)" : "short (400 ms)");
    kf("MSC / SDC mapping", "%d-QAM / %d-QAM", t.mscQam, t.sdcQam);
    if (t.protRateB > 0) kf("protection", "A %d (%d%%)  B %d (%d%%)", t.protA, t.protRateA, t.protB, t.protRateB);
    else kf("protection", "level A %d, level B %d  (part A is %s)", t.protA, t.protB, t.streamLenA[0] > 0 ? "used" : "empty");
    snprintf(b, sizeof b, "%d:", t.numStreams);
    {
        std::string s = b;
        for (int i = 0; i < t.numStreams && i < 4; i++) { snprintf(b, sizeof b, " [%d] A %d B %d", i, t.streamLenA[i], t.streamLenB[i]); s += b; }
        kv(N_("streams (bytes)"), t.numStreams ? s + "  per logical frame" : "-");
    }
    kf("frame identity", "%d", t.identity);
    kv(N_("reconfiguration"), t.reconfiguration ? "announced" : "none");
    kv("time", timeText(t));
    sectionHeader(Ic::Gauge, "Measurements");
    kf("SNR", "%.1f dB (pilot MER)", t.snrDb);
    kf("carrier offset", "%+.2f Hz", t.cfoHz);
    kf("sample clock offset", "%+.1f ppm", t.sroPpm);
    kf("Doppler spread", "%.2f Hz", t.dopplerHz);
    kf("delay spread", "%.3f ms", t.delaySpreadMs);
    kf("strongest path at", "%+.3f ms", t.timingMs);
    kf("guard correlation", "%.2f", t.correlation);
    kf("fades held", "%llu  (re-synchronised at once %llu times)", (unsigned long long)t.fades, (unsigned long long)t.resyncs);
    sectionHeader(Ic::Layers, "Counters");
    kf("FAC blocks", "%llu ok, %llu bad", (unsigned long long)t.facOk, (unsigned long long)t.facBad);
    kf("SDC blocks", "%llu ok, %llu bad", (unsigned long long)t.sdcOk, (unsigned long long)t.sdcBad);
    kf("multiplex frames", "%llu ok, %llu bad", (unsigned long long)t.mscFramesOk, (unsigned long long)t.mscFramesBad);
    kf("audio frames", "%llu ok, %llu bad", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
    kf("text segments", "%llu ok, %llu bad", (unsigned long long)t.textSegmentsOk, (unsigned long long)t.textSegmentsBad);
    sectionHeader(Ic::Speaker, "Audio");
    kv(N_("decoder"), t.audioState == 2 ? "decoding" : t.audioState == 1 ? "frames received, no usable decoder" : "no audio stream");
    kv(N_("detail"), t.audioInfo.empty() ? "-" : t.audioInfo);
    kf("samples out", "%llu  (%.1f s at 48 kHz)", (unsigned long long)t.audioSamples, t.audioSamples / 48000.0);
    kf("concealed", "%.1f %% of the last 10 s;  %.1f s in all (%.1f s faded to silence), %llu times", t.audioConcealedPct, t.audioConcealedSecs + t.audioMutedSecs, t.audioMutedSecs,
       (unsigned long long)t.audioConcealEvents);
    kf("playout", "%.2f s queued, sound card %+.0f ppm from the radio, %d underruns", t.audioQueueSecs, t.audioDriftPpm, t.audioUnderruns);
    xheDecoderState();
    sectionHeader(Ic::Layers, "Services");
    if (t.services.empty()) ImGui::TextDisabled(tr("none yet"));
    for (const auto& s : t.services) {
        snprintf(b, sizeof b, "%d  %s", s.shortId + 1, serviceName(s).c_str());
        ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(tr(b)); ImGui::PopFont();
        ImGui::SameLine(0, 10 * gUi);
        // the facts wrap in a narrow pane (they ran 15 px past it at 150 %)
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%06X  %s%s%s", s.id & 0xFFFFFF, serviceFacts(s).c_str(), s.codecText.empty() ? "" : ", ", s.codecText.c_str());
        ImGui::PopTextWrapPos();
        if (s.conditionalAccess) { ImGui::SameLine(0, 6 * gUi); ImGui::TextColored(kWarn, s.audioCa && s.dataCa ? "CA audio+data" : s.audioCa ? "CA audio" : "CA data"); }
        if (s.alarm) { ImGui::SameLine(0, 6 * gUi); ImGui::TextColored(kBad, tr("ALARM")); }
        if (!s.text.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("    %s", s.text.c_str()); ImGui::PopTextWrapPos(); }
    }
    const auto pages = [](dect2::JournalineDecoder& jl, int station) {
        static JlViewState jv;
        static int from = 0;
        if (station != from) { from = station; jv = JlViewState(); }   // another station: its pages use the same numbers
        sectionHeader(Ic::Doc, "Journaline");
        journalineView("drmjl", jl, jv, -1);
    };
    if (mdiOn()) { if (mdiPlayer().hasJournaline()) pages(mdiPlayer().journaline(), -1); }
    else {
        const int carrier = drmCarrier(a);
        a.engine.withDrmReceiver(carrier, [&](dect2::DrmReceiver& rx) { if (rx.hasJournaline()) pages(rx.journaline(), carrier); return true; });
    }
    sectionHeader(Ic::Warning, "Not supported");
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled(tr("AAC with SBR or parametric stereo: only the AAC core plays (no SBR for 960-sample frames in the audio library), so the sound is band-limited and mono for PS services."));
    ImGui::TextDisabled(tr("xHE-AAC: some streams need the optional libfdk-aac (install it yourself, OnAir SDR loads it at run time and never ships it); the state above says whether it is used. See docs/CODECS.md, section AAC, xHE-AAC."));
    ImGui::TextDisabled(tr("Data services: the MOT slide show, MOT broadcast website, EPG, TPEG and Journaline applications are decoded (the website as text, EPG in the programme guide, TPEG identified and counted). Not decoded: stream mode data, single packet mode, compressed MOT directories, scrambled MOT bodies, other applications (named only), alternative frequency applications and hierarchical mappings. DRM+ with unequal error protection is untested."));
    ImGui::TextDisabled(tr("DRM+ (mode E, 100 kHz) needs a radio rate of at least 100 ksps. Below 30 MHz a HackRF needs an upconverter or a long antenna."));
    ImGui::PopTextWrapPos();
    ImGui::EndChild();
    smart5DrmCard(a);   // round-5 smart checks (app/smart5, docs/SMART5-UI-3.9.md)
}

// ---------------------------------------------------------------- the test signal

bool combo(const char* id, float w, const char* const* items, int n, int cur, int& out, const bool* disabled = nullptr) {
    bool ch = false;
    float tw = 0;   // never narrower than its longest choice (at 125 or 150 % the text grows faster than the box)
    for (int i = 0; i < n; i++) tw = std::max(tw, ImGui::CalcTextSize(items[i]).x);
    ImGui::SetNextItemWidth(std::max(w * gUi, tw + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x));
    if (ImGui::BeginCombo(id, items[std::max(0, std::min(n - 1, cur))])) {
        for (int i = 0; i < n; i++) {
            if (disabled && disabled[i]) ImGui::BeginDisabled();
            if (ImGui::Selectable(items[i], cur == i)) { out = i; ch = true; }
            if (disabled && disabled[i]) ImGui::EndDisabled();
        }
        ImGui::EndCombo();
    }
    return ch;
}

void synth(App& a, bool& changed) {
    SynthConfig& sc = a.tune.synth;
    static const char* modes[] = {"mode A", "mode B", "mode C", "mode D", "mode E (DRM+)"};
    static const char* occ[] = {"usual (10 kHz)", "4.5 kHz", "5 kHz", "9 kHz", "10 kHz", "18 kHz", "20 kHz"};
    static const char* occE[] = {"100 kHz"};
    static const char* qam[] = {"64-QAM", "16-QAM"};
    static const char* qamE[] = {"16-QAM", "4-QAM"};
    static const char* prot[] = {"usual protection", "protection 0", "protection 1", "protection 2", "protection 3"};
    static const char* il[] = {"long interleaver", "short interleaver"};
    static const char* aud[] = {"melody", "1 kHz tone", "silence", "noise-like", "not AAC"};
    static const char* chn[] = {"no channel", "AWGN", "Rice, delay", "US consortium", "CCIR poor", "channel 5", "channel 6"};
    const int mode = sc.modeOpt[0] == 0 ? 1 : std::max(0, std::min(4, sc.modeOpt[0] - 1));
    const bool E = mode == 4;
    int v = 0;
    ImGui::TextDisabled(tr("test signal"));
    flowNext();
    if (combo("##dm", 78, modes, 5, mode, v)) { sc.modeOpt[0] = v + 1; if (v >= 2 && sc.modeOpt[1] != 0 && sc.modeOpt[1] != 4 && sc.modeOpt[1] != 6) sc.modeOpt[1] = 0; changed = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Modes A to D: DRM30 (below 30 MHz). Mode E: DRM+ (VHF), a 100 kHz channel; the radio needs 100 ksps or more."));
    flowNext(6 * gUi);
    bool dis[7] = {};
    if (mode >= 2) for (int i : {1, 2, 3, 5}) dis[i] = true;   // modes C and D only have 10 and 20 kHz
    if (E) { int z = 0; combo("##doE", 110, occE, 1, 0, z); }   // mode E has one occupancy
    else if (combo("##do", 110, occ, 7, sc.modeOpt[1], v, dis)) { sc.modeOpt[1] = v; changed = true; }
    flowNext(6 * gUi);
    if (combo("##dq", 76, E ? qamE : qam, 2, sc.modeOpt[2], v)) { sc.modeOpt[2] = v; if (!E && v == 1 && sc.modeOpt[3] > 2) sc.modeOpt[3] = 2; changed = true; }
    flowNext(6 * gUi);
    bool pdis[5] = {};
    if (!E && sc.modeOpt[2] == 1) pdis[3] = pdis[4] = true;   // 16-QAM in modes A to D has protection levels 0 and 1 only
    if (combo("##dp", 120, prot, 5, sc.modeOpt[3], v, pdis)) { sc.modeOpt[3] = v; changed = true; }
    flowNext(6 * gUi);
    if (combo("##di", 130, il, 2, sc.modeOpt[4], v)) { sc.modeOpt[4] = v; changed = true; }
    flowNext(6 * gUi);
    if (combo("##da", 100, aud, 5, sc.modeOpt[5], v)) { sc.modeOpt[5] = v; changed = true; }
    flowNext(6 * gUi);
    if (E) ImGui::BeginDisabled();
    if (combo("##dc", 110, chn, 7, sc.modeOpt[6], v)) { sc.modeOpt[6] = v; changed = true; }
    if (E) { ImGui::EndDisabled(); if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip(tr("The channels of Annex B.1 are short wave channels (DRM30 only)")); }
    flowNext(8 * gUi);
    bool text = sc.modeOpt[7] == 0;
    if (ImGui::Checkbox(tr("text message"), &text)) { sc.modeOpt[7] = text ? 0 : 1; changed = true; }
}

// ---------------------------------------------------------------- the meter bank

void meters(const App& a, std::vector<ModeMeter>& out) {
    const DrmTelemetry& t = activeTel(a);
    const uint64_t n = t.blocksOk + t.blocksBad;
    const double okPct = n ? 100.0 * (double)t.blocksOk / (double)n : 0;
    out.push_back({"SNR  dB", "%.1f", t.snrDb, 0, 40, t.state == 0 ? 0 : t.snrDb >= 15 ? 1 : t.snrDb >= 8 ? 2 : 3});
    out.push_back({"QUALITY  %", "%.0f", t.quality * 100.0, 0, 100, t.state == 0 ? 0 : t.quality > 0.9 ? 1 : t.quality > 0.5 ? 2 : 3});
    out.push_back({"AUDIO OK  %", "%.0f", okPct, 0, 100, n == 0 ? 0 : okPct > 95 ? 1 : okPct > 70 ? 2 : 3});
    out.push_back({"CONCEALED  %", "%.1f", t.audioConcealedPct, 0, 100, t.audioRealSecs <= 0 ? 0 : t.audioConcealedPct < 2 ? 1 : t.audioConcealedPct < 15 ? 2 : 3});
    out.push_back({"LEVEL  dBFS", "%.0f", t.levelDbfs, -100, 0, t.levelDbfs > -6 ? 3 : 0});
}

} // namespace

extern const ModeUi kDrmUi;
const ModeUi kDrmUi = {
    .sideTitle = "SERVICES",
    .tabName = "Radio",
    .tabIcon = Ic::Radio,
    .tab = tab,
    .receiver = receiver,
    .stream = false,
    .list = list,
    .panels = panels,
    .status = status,
    .summary = summary,
    .synth = synth,
    .tick = tick,
    .meters = meters,
};

void drmMdiLeave(App& a) {
    if (!mdiOn()) return;
    const App* r = receiverById(S.mdiRx);
    if (a.engine.running() || !r || modeUi(r->family) != &kDrmUi) mdiPlayer().stop();
}
