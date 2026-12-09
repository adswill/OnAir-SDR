// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The shell of the new interface around the body: the menu bar, the top bar with the mode combo and the summary, the bottom bar, the
// mode list and the side bar, the status line and the log console. Shared declarations are in ui2_internal.h.
#include "dect2/common/incognito.h"
#include "dect2/common/time_fmt.h"
#include "dect2/dsp/baseband_filter.h"
#include "dect2/engine/overload_hint.h"
#include "dect2/engine/updater.h"
#include "view_switch.h"
#include "streamer.h"
#include "../transcribe/transcribe_app.h"
#include "input_map.h"
#include "ui2_internal.h"
#include "menu_groups.h"
#include "ui_preview.h"
#include "../general/general_panels.h"
#include "../state/listen_freq.h"
#include "../state/receivers.h"
#include "../memory/memory_options.h"
#include "../codec/speech_codec_ui.h"
#include "../voice/voice_monitor_ui.h"
#include "ui_common.h"
#include "incognito_ui.h"
#include "tour_logic.h"
#include "touch_logic.h"
#include "status_strip.h"
#include "row_tint.h"
#include "title_text_logic.h"
#include "../platform/proc_cpu.h"
#include "../platform/platform.h"
#include "../state/workspace.h"
#include "../state/layout.h"
#include "../canvas/canvas.h"
#include "../platform/discord_rpc.h"
#include "../panels/debug_report.h"
#include "../panels/backup_ui.h"
#include "../badges/badges_ui.h"
#include "../gfx/render_caps.h"
#include "../keys/keys_ui.h"
#include "ui_drive.h"
#include "../ext/extension.h"
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <sys/resource.h>
#endif

using namespace ui2;

namespace ui2 { ImVec2 gViewMenuCentre; }

// update_ui.cpp: the Clear all button without a SameLine of its own
void clearAllButtonAt(App& a, bool sameLine);

namespace {

// the byte length of the UTF-8 character that starts with this byte
int utf8Len(char lead) {
    const unsigned char c = (unsigned char)lead;
    return c >= 0xF0 ? 4 : c >= 0xE0 ? 3 : c >= 0xC0 ? 2 : 1;
}

ImVec4 greyWord() { return ImVec4(0.6f, 0.64f, 0.68f, 1); }
ImVec4 amberWord() { return ImVec4(0.90f, 0.70f, 0.28f, 1); }

contrast::Rgb toRgb(const ImVec4& c) { return {c.x, c.y, c.z}; }
ImU32 fromRgb(const contrast::Rgb& c) { return IM_COL32((int)(c.r * 255.f + 0.5f), (int)(c.g * 255.f + 0.5f), (int)(c.b * 255.f + 0.5f), 255); }

// the text width at the raw font size (no pushed font: a pushed font with an already scaled size scaled twice, #502)
float textW(ImFont* f, float size, const std::string& s) { return f->CalcTextSizeA(size, FLT_MAX, 0.f, s.c_str()).x; }

// the current mode: the last row of the table that is selected
const ModeDef& currentMode(const App& a) {
    const ModeDef* cur = &kModes[0];
    for (int i = 0; i < kNumModes; i++) if (modeSelected(a, kModes[i])) cur = &kModes[i];
    return *cur;
}

bool contains(const std::string& hay, const char* needle) { return hay.find(needle) != std::string::npos; }

std::string trimFm(const std::string& s) {
    size_t b = 0, e = s.size();
    while (b < e && (s[b] == ' ' || s[b] == '-')) b++;
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '-')) e--;
    return s.substr(b, e - b);
}

// the fold state of a mode-list group, by the group's name (regrouping cannot open the wrong ones)
bool groupOpen(const App& a, int g) {
    const std::string hay = "|" + a.modeGroupsOpen + "|";
    return hay.find(std::string("|") + kGroupNames[g] + "|") != std::string::npos;
}
void setGroupOpen(App& a, int g, bool on) {
    std::string out;
    for (int i = 0; i < kNumGroups; i++) {
        const bool open = i == g ? on : groupOpen(a, i);
        if (!open) continue;
        if (!out.empty()) out += "|";
        out += kGroupNames[i];
    }
    a.modeGroupsOpen = out;
    savePrefs(a);
}

// text cut to maxW with an ellipsis; true when it was cut. bold: the semibold font when there is one, else drawn twice
bool drawCut(ImDrawList* dl, ImVec2 p, ImU32 col, const std::string& s, float maxW, bool bold) {
    ImFont* f = ImGui::GetFont();
    const float sz = ImGui::GetFontSize();
    const std::string shown = titletext::ellipsize(s, maxW, [&](const std::string& t) { return textW(f, sz, t); });
    ImFont* bf = bold ? typo::fonts().semibold : nullptr;
    if (bf) dl->AddText(bf, sz, p, col, shown.c_str());
    else {
        dl->AddText(f, sz, p, col, shown.c_str());
        if (bold) dl->AddText(f, sz, ImVec2(p.x + 0.6f * gUi, p.y), col, shown.c_str());
    }
    return shown != s;
}

const char* const kVariantNames[8] = {N_("Sidebar"), N_("Scope"), N_("Tiles"), N_("Faceplate"), N_("Scope: Cinema"), N_("Scope: Meters"), N_("Scope: Dock"), N_("Panel")};

}  // namespace

namespace ui2 {

// ---- summary and mode list ----

void summaryText(App& a, std::string& l1, std::string& l2) {
    const ModeDef& cur = currentMode(a);
    const bool run = a.engine.running();
    l1 = cur.name;
    l2 = tr(run ? "starting" : a.scanner.progress().running ? "channel scan has the radio" : "stopped");
    if (!run) return;
    const ModeUi* mu = modeUi(a.family);
    const RxTelemetry& rx = a.rx;
    char b[160];
    if (mu && mu->summary) {
        l1.clear(); l2.clear();
        mu->summary(a, l1, l2);
    } else if (engineStd(a) == 6) {
        const std::string ps = trimFm(rx.fm.psName);
        if (rx.fm.carrier) {
            l1 = ps.empty() ? std::string("FM") : ps;
            const char* st = rx.fm.state == 2 ? "locked" : rx.fm.state == 1 ? "weak" : "searching";
            snprintf(b, sizeof b, "%.0f", (double)rx.fm.snrDb);
            l2 = std::string(tr(st)) + "  " + tr(rx.fm.stereo ? "stereo" : "mono") + "  SNR " + b + " dB";
        } else {
            l1 = tr("FM: no station");
            l2 = tr("searching");
        }
    } else if (engineStd(a) == 3) {
        l1 = rx.dab.ensembleLabel.empty() ? std::string("DAB") : rx.dab.ensembleLabel;
        snprintf(b, sizeof b, tr("%s  SNR %.0f dB  %d services"), tr(rx.dab.state == 2 ? "locked" : "searching"), (double)rx.dab.snrDb, (int)rx.dab.services);
        l2 = b;
    } else {
        snprintf(b, sizeof b, "%s  SNR %.1f dB  CFO %+.0f Hz", tr(rx.state == 2 ? "locked" : "searching"), (double)rx.dataSnrDb, (double)rx.cfoHz);
        l2 = b;
    }
    if (mapFamilySends(a.family)) {
        const std::string s = mapSendStatusLine();
        if (!s.empty()) l2 += (l2.empty() ? "" : "  ") + s;
    }
}

float summaryWidth(App& a, float scale) {
    std::string l1, l2;
    summaryText(a, l1, l2);
    ImFont* f = ImGui::GetFont();
    const float s1 = ImGui::GetFontSize() * scale;
    const float s2 = ImGui::GetFontSize() * (scale > 1.f ? 1.15f : 1.f);
    return std::max(textW(f, s1, l1), textW(f, s2, l2));
}

void summary(App& a, float x, float y, float scale, float maxW) {
    std::string l1, l2;
    summaryText(a, l1, l2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImFont* f = ImGui::GetFont();
    const float s1 = ImGui::GetFontSize() * scale;
    const float s2 = ImGui::GetFontSize() * (scale > 1.f ? 1.15f : 1.f);
    auto cut = [&](const std::string& s, float sz) {
        return titletext::ellipsize(s, maxW, [&](const std::string& t) { return textW(f, sz, t); });
    };
    const std::string t1 = cut(l1, s1), t2 = cut(l2, s2);
    const ImU32 c1 = u32(T.bright);
    dl->AddText(f, s1, ImVec2(x, y), c1, t1.c_str());
    dl->AddText(f, s1, ImVec2(x + 0.6f * gUi, y), c1, t1.c_str());
    ImVec4 c2 = T.dim;
    if (a.engine.running()) {
        if (contains(l2, tr("locked"))) c2 = pal::okGreen();
        else if (contains(l2, tr("searching")) || contains(l2, tr("weak"))) c2 = ImVec4(230 / 255.f, 180 / 255.f, 70 / 255.f, 1);
    }
    dl->AddText(f, s2, ImVec2(x, y + s1 + 3 * gUi), u32(c2), t2.c_str());
}

void modeList(App& a) {
    const ImGuiStyle& st = ImGui::GetStyle();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec4 childBg = ImGui::GetStyleColorVec4(ImGuiCol_ChildBg);
    const contrast::Rgb pane = toRgb(childBg.w > 0.5f ? childBg : ImGui::GetStyleColorVec4(ImGuiCol_WindowBg));
    const rowtint::Look look = a.highContrast ? rowtint::Look::HighContrast : (a.lightUi || a.uiTheme == 7) ? rowtint::Look::Light : rowtint::Look::Dark;
    const contrast::Rgb bright = toRgb(T.bright), accent = toRgb(T.accent);
    auto lifted = [&](const contrast::Rgb& fill, const ImVec4& text) { return fromRgb(rowtint::liftText(fill, toRgb(text), look)); };

    static char query[64] = "";
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputTextWithHint("##modeside", tr("search modes (FT8, LoRa, APRS...)"), query, sizeof query);
    if (ImGui::IsItemFocused() && ImGui::IsKeyPressed(ImGuiKey_Escape)) query[0] = 0;
    const bool searching = query[0] != 0;
    const int partsPref = titletext::clampParts(plat::prefs().getI(titletext::kPrefKey, titletext::Both));
    const float fh = ImGui::GetFrameHeight();
    const ImVec2 first = ImGui::GetCursorScreenPos();
    bool anyGroup = false;

    for (int g = 0; g < kNumGroups; g++) {
        std::vector<int> members, matches;
        int selected = -1;
        for (int i = 0; i < kNumModes; i++) {
            const ModeDef& m = kModes[i];
            if (m.group != g) continue;
            if (!searching && !modeListed(a, m, "")) continue;
            members.push_back(i);
            if (searching && modeMatches(m, query)) matches.push_back(i);
            if (modeSelected(a, m)) selected = i;
        }
        if (members.empty() || (searching && matches.empty())) continue;
        if (anyGroup) ImGui::Dummy(ImVec2(0, 1 * gUi));
        anyGroup = true;
        const bool unfolded = searching || groupOpen(a, g);

        // heading
        ImGui::PushID(1000 + g);
        const float hh = fh - 4 * gUi;
        const ImVec2 hp = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x;
        const bool hclick = ImGui::InvisibleButton("##grp", ImVec2(w, hh));
        const bool hhov = ImGui::IsItemHovered();
        const bool hfocus = ImGui::IsItemFocused() && ImGui::GetCurrentContext()->NavCursorVisible;
        if (hclick && !searching) setGroupOpen(a, g, !unfolded);
        const contrast::Rgb headFill = rowtint::rowFill(pane, bright, hhov ? 0.11f : 0.07f, look);
        const float rectH = hh + (unfolded ? st.ItemSpacing.y : 0.f);
        dl->AddRectFilled(hp, ImVec2(hp.x + w, hp.y + rectH), fromRgb(headFill));
        dl->AddRectFilled(hp, ImVec2(hp.x + 2 * gUi, hp.y + rectH), kGroupCols[g]);
        if (hfocus) dl->AddRect(ImVec2(hp.x + 1, hp.y + 1), ImVec2(hp.x + w - 1, hp.y + hh - 1), u32(T.accent), 0.f, 0, 1 * gUi);
        const float lineH = ImGui::GetTextLineHeight();
        const float ty = hp.y + (hh - lineH) * 0.5f;
        ImGui::RenderArrow(dl, ImVec2(hp.x + 7 * gUi, ty), lifted(headFill, T.dim), unfolded ? ImGuiDir_Down : ImGuiDir_Right, 0.7f);
        const std::string gname = tr(kGroupNames[g]);
        dl->AddText(ImVec2(hp.x + 22 * gUi, ty), lifted(headFill, T.text), gname.c_str());
        char cnt[32];
        if (searching) snprintf(cnt, sizeof cnt, "%d/%d", (int)matches.size(), (int)members.size());
        else snprintf(cnt, sizeof cnt, "%d", (int)members.size());
        const float nameEnd = hp.x + 22 * gUi + ImGui::CalcTextSize(gname.c_str()).x;
        const float cntX = nameEnd + 7 * gUi;
        dl->AddText(ImVec2(cntX, ty), lifted(headFill, T.dim), cnt);
        if (!unfolded && selected >= 0) {
            const std::string sel = kModes[selected].name;
            const float sw = ImGui::CalcTextSize(sel.c_str()).x;
            const float sx = hp.x + w - 6 * gUi - sw;
            if (sx > cntX + ImGui::CalcTextSize(cnt).x + 12 * gUi) dl->AddText(ImVec2(sx, ty), lifted(headFill, T.accent), sel.c_str());
        }
        ImGui::PopID();
        if (!unfolded) continue;

        // rows
        const std::vector<int>& rows = searching ? matches : members;
        for (size_t r = 0; r < rows.size(); r++) {
            const int i = rows[r];
            const ModeDef& m = kModes[i];
            const bool isSel = modeSelected(a, m);
            const bool hiddenNow = modeHiddenNow(a, m);
            ImGui::PushID(i);
            const ImVec2 rp = ImGui::GetCursorScreenPos();
            const float rw = ImGui::GetContentRegionAvail().x;
            const float rh = fh - 2 * gUi;
            const bool click = ImGui::InvisibleButton("##mode", ImVec2(rw, rh));
            uidrive::tagMode(i);
            const bool hov = ImGui::IsItemHovered();
            const bool focus = ImGui::IsItemFocused() && ImGui::GetCurrentContext()->NavCursorVisible;
            const bool last = r + 1 == rows.size();
            const float rectH2 = rh + (last ? 0.f : st.ItemSpacing.y);
            const contrast::Rgb fill = isSel ? rowtint::rowFill(pane, accent, 0.22f, look) : rowtint::rowFill(pane, bright, hov ? 0.10f : 0.f, look);
            dl->AddRectFilled(rp, ImVec2(rp.x + rw, rp.y + rectH2), fromRgb(fill));
            if (isSel) dl->AddRectFilled(rp, ImVec2(rp.x + 3 * gUi, rp.y + rectH2), u32(T.accent));
            if (focus) dl->AddRect(ImVec2(rp.x + 1, rp.y + 1), ImVec2(rp.x + rw - 1, rp.y + rh - 1), u32(T.accent), 0.f, 0, 1 * gUi);
            std::string name = m.name;
            if (hiddenNow) name += std::string(" (") + tr("hidden") + ")";
            const std::string sub = hiddenNow || !m.sub ? std::string() : std::string(tr(m.sub));
            const float ry = rp.y + (rh - lineH) * 0.5f;
            const float nx = rp.x + 28 * gUi;
            const float right = rp.x + rw - 6 * gUi;
            bool cut = false;
            const bool subOnly = partsPref == titletext::SubOnly && !sub.empty();
            if (subOnly) {
                cut = drawCut(dl, ImVec2(nx, ry), lifted(fill, isSel ? T.bright : T.dim), sub, right - nx, false);
            } else {
                const ImVec4 nameCol = isSel ? T.bright : (a.engine.running() || hiddenNow) ? T.dim : T.text;
                const ImU32 nc = isSel ? lifted(fill, nameCol) : u32(nameCol);
                cut = drawCut(dl, ImVec2(nx, ry), nc, name, right - nx - 6 * gUi, isSel);
                if (partsPref == titletext::Both && !sub.empty()) {
                    const float used = std::min(right - nx, ImGui::CalcTextSize(name.c_str()).x);
                    const float room = right - nx - used - 10 * gUi;
                    if (room > 4 * gUi) {
                        ImFont* f = ImGui::GetFont();
                        const std::string shown = titletext::ellipsize(sub, room, [&](const std::string& t) { return textW(f, ImGui::GetFontSize(), t); });
                        if (shown != sub) cut = true;
                        const float sw = textW(f, ImGui::GetFontSize(), shown);
                        dl->AddText(ImVec2(right - sw, ry), u32(isSel ? T.text : T.dim), shown.c_str());
                    } else cut = true;
                }
            }
            if (click) selectMode(a, m.family, m.subId);
            if (hov) {
                if (cut) ImGui::SetTooltip("%s%s%s", name.c_str(), sub.empty() ? "" : "\n", sub.c_str());
                else if (a.engine.running() && !isSel) ImGui::SetTooltip("%s", tr("Click to switch mode and restart receiver automatically"));
            }
            ImGui::PopID();
        }
    }
    if (!anyGroup) ImGui::TextDisabled(tr("no mode matches \"%s\""), query);
    const ImVec2 cur = ImGui::GetCursorScreenPos();
    a.tgMin[TgSwitch] = first;
    a.tgMax[TgSwitch] = ImVec2(ImGui::GetWindowPos().x + ImGui::GetWindowContentRegionMax().x, cur.y);
}

// ---- side-bar bodies ----

void sideDisplayBody(App& a) {
    const float lx = ImGui::GetCursorPosX() + ImGui::CalcTextSize(tr("Waterfall")).x + 8 * gUi;
    auto label = [&](const char* t) { ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted(tr(t)); ImGui::SameLine(lx); };
    if (ImGui::Checkbox(tr("Peak hold"), &a.peakHold)) savePrefs(a);

    label("Spectrum");
    ImGui::SetNextItemWidth(std::min(150 * gUi, ImGui::GetContentRegionAvail().x));
    if (ImGui::DragFloatRange2("##specdb", &a.yMin, &a.yMax, 1.f, -160.f, 20.f, "%.0f", "%.0f")) a.specAutoDb = false;

    label("Waterfall");
    const float autoW = ImGui::CalcTextSize(tr("Auto")).x + 2 * ImGui::GetStyle().FramePadding.x + 4 * gUi;
    ImGui::SetNextItemWidth(std::min(104 * gUi, ImGui::GetContentRegionAvail().x - autoW));
    if (ImGui::DragFloatRange2("##wfdb", &a.wf.minDb, &a.wf.maxDb, 1.f, -160.f, 20.f, "%.0f", "%.0f")) { a.wf.autoTrack = false; a.specAutoDb = false; }
    ImGui::SameLine(0, 4 * gUi);
    wfAutoButton(a);

    label("Layout");
    ImGui::SetNextItemWidth(std::min(150 * gUi, ImGui::GetContentRegionAvail().x));
    {
        const char* names[2] = {N_("Classic"), N_("Unified")};
        const int cur = a.layoutUnified ? 1 : 0;
        if (ImGui::BeginCombo("##layoutsel", tr(names[cur]))) {
            for (int i = 0; i < 2; i++) {
                if (ImGui::Selectable(tr(names[i]), i == cur)) { a.layoutUnified = i == 1; savePrefs(a); }
                uiprev::item(a, uiprev::Opt::Unified, i);
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Unified: the spectrum and waterfall stay on screen above the decoded views (F6 folds them)"));
    }

    label("Look");
    ImGui::SetNextItemWidth(std::min(150 * gUi, ImGui::GetContentRegionAvail().x));
    {
        const char* names[6] = {N_("Classic"), N_("Dev A"), N_("Dev B"), N_("Studio"), N_("Mono Pro"), N_("Daylight")};
        const int cur = a.uiTheme == 3 ? 1 : a.uiTheme == 4 ? 2 : a.uiTheme >= 5 ? a.uiTheme - 2 : 0;
        if (ImGui::BeginCombo("##looksel", tr(names[std::clamp(cur, 0, 5)]))) {
            for (int i = 0; i < 6; i++) {
                if (ImGui::Selectable(tr(names[i]), i == cur)) { a.uiTheme = i == 0 ? 1 : 2 + i; savePrefs(a); }
                uiprev::item(a, uiprev::Opt::Theme, i == 0 ? 1 : 2 + i);
            }
            ImGui::EndCombo();
        }
    }

    if (ImGui::SmallButton(tr("Reset spectrum"))) resetSpectrum(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Restore the default spectrum and waterfall levels and the usual half-and-half split (does not change panel layout)"));

    label("Palette");
    ImGui::SetNextItemWidth(std::min(150 * gUi, ImGui::GetContentRegionAvail().x));
    if (ImGui::BeginCombo("##wfmap", Waterfall::mapName(a.wf.effMap()))) {
        for (int i = 0; i < Waterfall::NumMaps; i++) {
            if (ImGui::Selectable(Waterfall::mapName(i), i == a.wf.effMap())) { a.wf.map = i; a.wf.palette(); savePrefs(a); }
            uiprev::item(a, uiprev::Opt::WfMap, i);
        }
        ImGui::EndCombo();
    }

    label("Tuner style");
    ImGui::SetNextItemWidth(std::min(150 * gUi, ImGui::GetContentRegionAvail().x));
    {
        const char* names[2] = {N_("Classic"), N_("Simple")};
        const int cur = std::clamp(a.tunerStyle, 0, 1);
        if (ImGui::BeginCombo("##tunerstyle", tr(names[cur]))) {
            for (int i = 0; i < 2; i++) {
                if (ImGui::Selectable(tr(names[i]), i == cur)) { a.tunerStyle = i; savePrefs(a); }
                uiprev::item(a, uiprev::Opt::TunerStyle, i);
            }
            ImGui::EndCombo();
        }
    }
}

bool sideDecoderShown(const App& a) {
    if (a.family == 0 || a.family == 3 || captureRowShown(a)) return true;
    const ModeUi* mu = modeUi(a.family);
    if (mu && mu->decoder) return true;
    return dect2::bbf::keyForFamily(a.family)[0] != 0;
}

void sideToolsBody(App& a) {
    bool& tx = txViewFlag();
    auto row = [&](const char* label, bool& flag, const char* tip = nullptr) {
        if (ImGui::Checkbox(tr(label), &flag)) savePrefs(a);
        if (tip && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip));
    };
    row(N_("Passes"), a.passesOpen);
    row(N_("Scheduler..."), a.schedulerOpen);
    row(N_("Recordings..."), a.recmgrOpen);
    row(N_("Direction finder"), a.dfOpen);
    row(N_("Interference hunter"), a.rfiOpen);
    row(N_("Passive radar"), a.passiveRadarOpen);
    row(N_("Images"), a.galleryOpen);
    row(N_("Data feeds..."), a.feedsOpen);
    row(N_("EchoLink..."), a.echolinkOpen);
    row(N_("Wireshark..."), a.wiresharkOpen);
    row(N_("LAN swarm..."), a.swarmOpen);
    row(N_("Messages..."), a.msgdbOpen);
    row(N_("Protocol lab..."), a.protolabOpen);
    row(N_("nRF24 / ESP32 radio..."), a.esp32Open);
    row(N_("Signal Lab..."), a.signallabOpen);
    row(N_("Mode Builder..."), a.modeBuilderOpen);
    row(N_("TX studio..."), a.txStudioOpen);
    row(N_("Digital video generator..."), a.videoGenOpen);
    row(N_("Integrations..."), a.integrationsOpen);
    row(N_("Conversations..."), a.ssbConvOpen);
    row(N_("Watchlists..."), a.watchlistOpen);
    row(N_("Automations..."), a.automationOpen);
    row(N_("Plugins..."), a.pluginsOpen);
    row(N_("Memory..."), a.memoryOpen);
    row(N_("Datasets..."), a.datasetsOpen);
    row(N_("Data packs..."), a.packsOpen);
    row(N_("Frequencies..."), a.freqOpen);
    row(N_("Transmit..."), tx);
    if (skyViewOffered()) {
        bool sk = currentView() == View::Sky;
        if (ImGui::Checkbox(tr("Skywave"), &sk)) setView(sk ? View::Sky : View::Rx);
    }
    row(N_("Map"), a.mapOpen);
    row(N_("Propagation..."), a.propOpen);
    row(N_("Antenna designer..."), a.antdOpen);
    row(N_("Antenna rotator..."), a.rotatorOpen);
    row(N_("Sweep scanner"), a.sweepOpen);
    row(N_("Search everything heard"), a.heardOpen);
    row(N_("Insights"), a.insightOpen);
    row(N_("My station"), a.stationOpen);
    ImGui::Separator();
    themeChoice(a, false);
    accentMenu();
    typographyChoice(false, &a);
    dataFolderChoice();
    timeDisplayChoice(false);
    int pct = (int)std::lround(a.uiTextScale * 100.f);
    ImGui::SetNextItemWidth(-FLT_MIN);
    const std::string f2 = tr("Text size %d%%");
    ImGui::SliderInt("##sidetxt", &pct, 80, 200, f2.c_str());
    a.uiTextScale = std::clamp(pct / 100.f, 0.8f, 2.0f);
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    if (ImGui::Checkbox(tr("Touch interface"), &a.touchUi)) savePrefs(a);
    if (ImGui::IsItemHovered()) {
        ImGui::BeginTooltip();
        ImGui::PushTextWrapPos(280 * gUi);
        ImGui::TextUnformatted(tr("For tablets and touch screens: big buttons, an on-screen keypad for the frequency, a full-screen mode picker."));
        ImGui::PopTextWrapPos();
        ImGui::EndTooltip();
    }
    uiprev::item(a, uiprev::Opt::Touch, a.touchUi ? 0 : 1);
}

void sideLogBody(App& a) {
    if (ImGui::Checkbox(tr("Verbose"), &a.verboseLog)) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Adds USB transfer counts, bytes per second, stall restarts and frame times to the log."));
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Save log..."))) {
        const std::string path = saveFileDialog("onair-log.txt");
        if (!path.empty()) {
            if (FILE* f = dect2::saveFopen(path.c_str(), "wb")) {
                size_t total = 0;
                for (const std::string& l : a.engine.logSnapshot(total)) { fwrite(l.data(), 1, l.size(), f); fputc('\n', f); }
                fclose(f);
            }
        }
    }
    logConsole(a, std::max(40 * gUi, ImGui::GetContentRegionAvail().y - 4 * gUi));
}

float statusStripBlockHeight() { return ImGui::GetFrameHeight(); }

}  // namespace ui2


namespace {
menugroups::TopMenu gAltMenu = menugroups::TopMenu::None;   // the menu an Alt+letter asked for this frame (set in menuBar)
float gBarRestW = 0;                                         // the right-hand chip row's width as measured last frame
}  // namespace

namespace ui2 {

void sidebar(App& a) {
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8 * gUi, 4 * gUi));
    const float x0 = ImGui::GetWindowPos().x, x1 = x0 + ImGui::GetWindowWidth();
    auto mark = [&](const char* id, float y0, float y1) { tourMark(id, ImVec2(x0, y0), ImVec2(x1, y1)); };
    auto cy = [] { return ImGui::GetCursorScreenPos().y; };
    const float ind = 6 * gUi;

    const float ySource = cy();
    if (section(tr(N_("Source")))) {
        ImGui::Indent(ind); toolbarParts(a, TbSource, true); ImGui::Unindent(ind); ImGui::Spacing();
    }
    const float yGain = cy();
    mark("source", ySource, yGain);
    if (section(tr(N_("Gain")))) {
        ImGui::Indent(ind); toolbarParts(a, TbGain, true); ImGui::Unindent(ind); ImGui::Spacing();
    }
    const float yTuner = cy();
    mark("gain", yGain, yTuner);
    const int std_ = engineStd(a);
    const std::string tunerLabel = std::string(std_ == 6 ? tr(N_("Tuner (FM)")) : std_ == 3 ? tr(N_("Tuner (DAB)")) : tr(N_("Tuner"))) + "###Tuner";
    if (section(tunerLabel.c_str())) {
        ImGui::Indent(ind); toolbarParts(a, TbTuner, true); ImGui::Unindent(ind); ImGui::Spacing();
    }
    mark("tuning", yGain, cy());
    if (section(tr("Mode"))) {
        ImGui::Indent(ind); modeList(a); ImGui::Unindent(ind); ImGui::Spacing();
    }
    if (section(tr("Display"))) {
        ImGui::Indent(ind); sideDisplayBody(a); ImGui::Unindent(ind); ImGui::Spacing();
    }
    if (sideDecoderShown(a) && section(tr("Decoder"))) {
        ImGui::Indent(ind); toolbarParts(a, TbDecoder, true); ImGui::Unindent(ind);
    }
    if (section(tr("Tools"), false)) {
        ImGui::Indent(ind); sideToolsBody(a); ImGui::Unindent(ind); ImGui::Spacing();
    }
    if (section(tr("Log"))) sideLogBody(a);
    ImGui::PopStyleVar();
}

// ---- status bar ----

namespace {
enum class SKind { State, Freq, Mode, Rx, Signal, Rate, Level, Load, Drop, Cpu };
struct SItem { SKind k; std::string label, value; ImVec4 col; float w = 0; };

float measureCpuPct(App& a) {
    static double lastWall = -1, lastCpu = 0;
    static float pct = 0;
    const double now = ImGui::GetTime();
    if (lastWall < 0) { lastWall = now; lastCpu = plat::processCpuSeconds(); return pct; }
    if (now - lastWall >= 1.0) {
        const double cpu = plat::processCpuSeconds();
        pct = (float)(100.0 * (cpu - lastCpu) / std::max(1e-3, now - lastWall));
        if (const char* fake = std::getenv("DECT2_FAKE_CPU")) pct = (float)std::atof(fake);
        lastWall = now; lastCpu = cpu;
        cpuReliefTick(a, pct, (int)std::max(1u, std::thread::hardware_concurrency()));
    }
    return pct;
}
}  // namespace

static void statusLine(App& a) {
    const bool run = a.engine.running();
    const ModeDef& cur = currentMode(a);
    const bool scanning = !run && a.scanner.progress().running;
    const float cpuPct = measureCpuPct(a);
    gCpuPct = cpuPct;
    const int cores = (int)std::max(1u, std::thread::hardware_concurrency());
    const SampleLoss sl = a.engine.sampleLoss();
    static dect2::OverloadHint hint;
    if (run && hint.update(sl.cpuEvents, ImGui::GetTime()))
        a.engine.log(tr("This mode is too slow for this computer: samples are being dropped. Try a lower sample rate or a narrower mode."));

    std::string l1, l2;
    if (run) summaryText(a, l1, l2);
    ImVec4 stateCol = greyWord();
    std::string stateWord = tr("Stopped");
    if (scanning) { stateWord = tr("Channel scan"); stateCol = pal::warnAmber(); }
    else if (run) {
        if (contains(l2, tr("locked"))) { stateWord = tr("Locked"); stateCol = pal::okGreen(); }
        else if (contains(l2, tr("searching")) || contains(l2, tr("weak"))) { stateWord = tr("Searching"); stateCol = amberWord(); }
        else { stateWord = tr("Running"); stateCol = pal::okGreen(); }
    }

    const float rowH = statusStripBlockHeight();
    const float fs = ImGui::GetFontSize();
    ImFont* normal = ImGui::GetFont();
    ImFont* mono = typo::fonts().mono ? typo::fonts().mono : a.mono ? a.mono : normal;
    const float pad = 8 * gUi, divW = 2 * pad + 1, lampW = 10 * gUi, sparkW = 28 * gUi;
    const float barW = ImGui::GetContentRegionAvail().x;
    const ImVec2 origin = ImGui::GetCursorScreenPos();
    const float lineH = ImGui::GetTextLineHeight();
    const float ty = origin.y + (rowH - lineH) * 0.5f;
    ImDrawList* dl = ImGui::GetWindowDrawList();

    char b[96];
    std::vector<SItem> items;
    std::vector<int> prio;
    auto add = [&](SKind k, const std::string& label, const std::string& value, ImVec4 col, int p) {
        SItem it{k, label, value, col, 0};
        items.push_back(it); prio.push_back(p);
    };
    add(SKind::State, "", stateWord, run || scanning ? T.bright : T.dim, 0);
    add(SKind::Freq, "", statusstrip::groupedMhz(listenMhz(a)) + " MHz", T.bright, 0);
    add(SKind::Mode, tr("mode"), cur.name, T.text, 1);
    snprintf(b, sizeof b, "%d", a.rxId);
    add(SKind::Rx, "RX", b, T.text, 7);
    if (run) {
        add(SKind::Signal, "", "", T.text, 4);
        snprintf(b, sizeof b, "%.3f Msps", a.engine.sampleRate() / 1e6);
        add(SKind::Rate, tr("rate"), b, T.text, 5);
        snprintf(b, sizeof b, "%.1f dBFS", (double)a.spec.stats.rmsDbfs);
        add(SKind::Level, tr("level"), b, T.text, 6);
        if (sl.live) {
            snprintf(b, sizeof b, "%.0f%%", (double)sl.loadPct);
            add(SKind::Load, tr("load"), b, sl.loadPct > 90.f ? pal::warnAmber() : T.text, 6);
        }
        if (sl.radioEvents || sl.cpuEvents || sl.rateLow) add(SKind::Drop, tr("dropped"), lossText(sl), lossColour(sl, T.text), 2);
    }
    const int lvl = statusstrip::cpuLevel(cpuPct);
    snprintf(b, sizeof b, "%.0f%%", (double)cpuPct);
    add(SKind::Cpu, "cpu", b, lvl == 2 ? pal::badRed() : lvl == 1 ? pal::warnAmber() : T.text, 3);

    std::vector<statusstrip::Seg> segs;
    for (size_t i = 0; i < items.size(); i++) {
        SItem& it = items[i];
        float w = 0;
        if (it.k == SKind::Signal) w = signalStripWidth(a);
        else {
            if (!it.label.empty()) w += textW(normal, fs, it.label) + 5 * gUi;
            w += textW(it.k == SKind::State ? normal : mono, fs, it.value);
            if (it.k == SKind::State) w += lampW;
            if (it.k == SKind::Cpu) w += 5 * gUi + sparkW;
        }
        it.w = w;
        statusstrip::Seg s; s.w = w; s.prio = prio[i];
        segs.push_back(s);
    }

    const bool clockShown = barW > 520 * gUi;
    const std::string clock = clockText((int64_t)std::time(nullptr)) + " " + dect2::timefmt::headZone();
    const float clockW = textW(mono, fs, clock);
    const float blockW = rowH + pad + (clockShown ? clockW + divW : 0.f);
    const float rightX = origin.x + barW - blockW;
    statusstrip::fit(segs, barW - blockW, divW);

    float x = origin.x;
    bool firstShown = true;
    const ImU32 edgeCol = u32(T.edge);
    for (size_t i = 0; i < items.size(); i++) {
        if (!segs[i].on) continue;
        const SItem& it = items[i];
        if (!firstShown) {
            dl->AddLine(ImVec2(x + pad, origin.y + 4 * gUi), ImVec2(x + pad, origin.y + rowH - 4 * gUi), edgeCol, 1.f);
            x += divW;
        }
        firstShown = false;
        ImGui::PushID((int)i);
        ImGui::SetCursorScreenPos(ImVec2(x, origin.y));
        ImGui::InvisibleButton("##seg", ImVec2(std::max(1.f, it.w), rowH));
        const bool hov = ImGui::IsItemHovered();
        float vx = x;
        switch (it.k) {
        case SKind::State:
            dl->AddCircleFilled(ImVec2(x + 3.5f * gUi, origin.y + rowH * 0.5f), 3.5f * gUi, u32(stateCol));
            dl->AddText(normal, fs, ImVec2(x + lampW, ty), u32(it.col), it.value.c_str());
            if (hov) ImGui::SetTooltip("%s", run ? tr("The receiver is running; the word follows the mode's lock") : scanning ? tr("A channel scan has the radio") : tr("The receiver is stopped: press Start (Space)"));
            break;
        case SKind::Signal:
            signalStripCell(a, x, origin.y, rowH);
            break;
        case SKind::Freq:
            dl->AddText(normal, fs, ImVec2(x, ty), u32(it.col), it.value.c_str());
            if (hov) ImGui::SetTooltip("%s", tr("The listening frequency, to the hertz"));
            break;
        default:
            if (!it.label.empty()) {
                dl->AddText(normal, fs, ImVec2(x, ty), u32(T.dim), it.label.c_str());
                vx = x + textW(normal, fs, it.label) + 5 * gUi;
            }
            dl->AddText(mono, fs, ImVec2(vx, ty), u32(it.col), it.value.c_str());
            if (it.k == SKind::Cpu) {
                const float sx = vx + textW(mono, fs, it.value) + 5 * gUi;
                cpuSparkDraw(dl, ImVec2(sx, origin.y + 0.3f * rowH), ImVec2(sparkW, 0.4f * rowH), lvl ? u32(it.col) : u32(T.dim), edgeCol, cores);
                if (hov) {
                    ImGui::BeginTooltip();
                    ImGui::Text("Process CPU: %.0f%% (100%% = one core). The line is the last 30 s; the thin rule is 85%% of the cores.", (double)cpuPct);
                    if (run && sl.live) ImGui::Text("DSP load: %.0f%% of real time on the sample thread (processing time, not lost samples)", (double)sl.loadPct);
                    if (sl.deliveredPct >= 0.f)
                        ImGui::Text(sl.rateLow ? "Samples arriving: %.1f%% of the set rate (below 97%%: the radio or its driver)" : "Samples arriving: %.1f%% of the set rate", (double)sl.deliveredPct);
                    ImGui::TextDisabled("Drawing is slowed when nothing moves and paused while hidden.");
                    ImGui::EndTooltip();
                }
            } else if (it.k == SKind::Load || it.k == SKind::Drop) {
                if (hov) lossTooltip(sl);
            } else if (it.k == SKind::Mode) {
                if (hov) ImGui::SetTooltip("%s", tr(cur.blurb));
            }
            break;
        }
        ImGui::PopID();
        x += it.w;
    }

    // right side
    ImGui::SetCursorScreenPos(ImVec2(x + pad, ty));
    if (cpuReliefStrip(a, rightX)) x = ImGui::GetItemRectMax().x;
    size_t total = 0;
    const std::vector<std::string> logLines = a.engine.logSnapshot(total);
    const float room = rightX - x - divW;
    if (!logLines.empty() && room > 60 * gUi) {
        dl->AddLine(ImVec2(x + pad, origin.y + 4 * gUi), ImVec2(x + pad, origin.y + rowH - 4 * gUi), edgeCol, 1.f);
        const std::string shown = titletext::ellipsize(logLines.back(), room, [&](const std::string& t) { return textW(normal, fs, t); });
        dl->AddText(normal, fs, ImVec2(x + divW, ty), u32(T.dim), shown.c_str());
    }
    if (clockShown) {
        dl->AddLine(ImVec2(rightX + pad, origin.y + 4 * gUi), ImVec2(rightX + pad, origin.y + rowH - 4 * gUi), edgeCol, 1.f);
        ImGui::SetCursorScreenPos(ImVec2(rightX + divW, origin.y));
        ImGui::InvisibleButton("##clock", ImVec2(clockW + pad, rowH));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The time, as set in Settings > Time display"));
        dl->AddText(mono, fs, ImVec2(rightX + divW, ty), u32(T.dim), clock.c_str());
    }
    ImGui::SetCursorScreenPos(ImVec2(origin.x + barW - rowH, origin.y));
    if (iconFlat(a.muted ? Ic::Mute : Ic::Speaker, a.muted ? tr("Unmute") : tr("Mute"))) {
        a.muted = !a.muted;
        a.engine.player().setMuted(a.muted);
        a.engine.dabAudio().setMuted(a.muted);
    }
}

// ---- the Tools menus ----

static void toolMenuItem(App& a, const menugroups::ToolItem& it) {
    using menugroups::Tool;
    if (!menugroups::toolOffered(it.id, skyViewOffered())) return;
    const char* lbl = tr(it.label);
    auto flag = [&](bool& f, const char* tip = nullptr, const char* shortcut = nullptr, bool save = false) {
        if (ImGui::MenuItem(lbl, shortcut, f)) { f = !f; if (save) savePrefs(a); }
        if (tip && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip));
    };
    auto plain = [&](const char* tip = nullptr, bool enabled = true) {
        const bool c = ImGui::MenuItem(lbl, nullptr, false, enabled);
        if (tip && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip));
        return c;
    };
    switch (it.id) {
    case Tool::Transcripts: { bool& f = tx::windowOpen(); flag(f); break; }
    case Tool::Passes: flag(a.passesOpen); break;
    case Tool::Scheduler: flag(a.schedulerOpen, N_("Timed jobs and satellite passes: tune the radio, record audio, IQ or the log, then put everything back")); break;
    case Tool::Recordings: flag(a.recmgrOpen); break;
    case Tool::SatNogs: flag(a.satnogsOpen); break;
    case Tool::Df: flag(a.dfOpen); break;
    case Tool::Rfi: flag(a.rfiOpen); break;
    case Tool::PassiveRadar: flag(a.passiveRadarOpen); break;
    case Tool::Images: flag(a.galleryOpen); break;
    case Tool::Feeds: flag(a.feedsOpen); break;
    case Tool::EchoLink: flag(a.echolinkOpen); break;
    case Tool::Wireshark: flag(a.wiresharkOpen); break;
    case Tool::Swarm: flag(a.swarmOpen); break;
    case Tool::Messages: flag(a.msgdbOpen); break;
    case Tool::ProtoLab: flag(a.protolabOpen); break;
    case Tool::Esp32: flag(a.esp32Open); break;
    case Tool::SignalLab: flag(a.signallabOpen, N_("Blind analysis of an unknown digital signal: select it on the spectrum (Identify or Shift+drag) or load a recording")); break;
    case Tool::ModeBuilder: flag(a.modeBuilderOpen); break;
    case Tool::TxStudio: flag(a.txStudioOpen, N_("Make a transmit signal as a file, with spectrum, waterfall, measurements and a decoder check. No radio, nothing is transmitted.")); break;
    case Tool::VideoGen: flag(a.videoGenOpen, N_("Encode a camera, a still picture or a video file with an overlay into an MPEG transport stream: a .ts file or a UDP / RTP stream (port 5000)"), nullptr, true); break;
    case Tool::Integrations: flag(a.integrationsOpen); break;
    case Tool::Conversations: flag(a.ssbConvOpen); break;
    case Tool::Watchlists: flag(a.watchlistOpen); break;
    case Tool::Automations: flag(a.automationOpen); break;
    case Tool::RecordOnDecode: flag(a.triggerOpen); break;
    case Tool::Plugins: flag(a.pluginsOpen); break;
    case Tool::PluginStore: if (plain()) pluginStoreOpen(a); break;
    case Tool::Backup: flag(a.backupOpen); break;
    case Tool::Memory: { const std::string sc = inputmap::shortcut(inputmap::Action::MemoryWin); flag(a.memoryOpen, N_("Memories: the frequencies you keep, with mode and settings (Ctrl+M)"), sc.c_str()); break; }
    case Tool::Datasets: flag(a.datasetsOpen); break;
    case Tool::Packs: flag(a.packsOpen); break;
    case Tool::Frequencies: { const std::string sc = inputmap::shortcut(inputmap::Action::FreqDbWin); flag(a.freqOpen, nullptr, sc.c_str()); break; }
    case Tool::FreqTab: if (ImGui::MenuItem(lbl, nullptr, a.freqTab)) freqdbTabToggle(a); break;
    case Tool::Transmit: flag(txViewFlag()); break;
    case Tool::Skywave: {
        const bool sky = currentView() == View::Sky;
        if (ImGui::MenuItem(lbl, nullptr, sky)) setView(sky ? View::Rx : View::Sky);
        break;
    }
    case Tool::Map: flag(a.mapOpen, N_("A world map: find a position by coordinates or Maidenhead locator, distance and bearing from your location")); break;
    case Tool::VoiceScout: flag(a.voiceScoutOpen); break;
    case Tool::Sweep: flag(a.sweepOpen); break;
    case Tool::Heard: flag(a.heardOpen); break;
    case Tool::Insights: flag(a.insightOpen); break;
    case Tool::SignalCheck: if (plain()) signalCheckStart(a); break;
    case Tool::MyStation: flag(a.stationOpen); break;
    case Tool::WideAll: flag(a.wideAllOpen); break;
    case Tool::Trunking: flag(a.trunkPoolOpen); break;
    case Tool::Propagation: flag(a.propOpen, N_("Where a transmitter can be received: predicted SNR on the map from power, frequency, time and the SNR you need. No terrain.")); break;
    case Tool::AntDesigner: flag(a.antdOpen, N_("Design and model wire antennas: templates, impedance and SWR across a band, radiation pattern, optimiser, calculators")); break;
    case Tool::Rotator: flag(a.rotatorOpen); break;
    case Tool::VoiceKeys: flag(a.voiceKeysOpen, N_("Your own decryption keys for digital voice (P25, NXDN). Nothing is decrypted without a key you add.")); break;
    case Tool::SharedChannels: if (plain(nullptr, sharedChannelsAvailable(a))) openSharedChannels(a); break;
    case Tool::Calibrate: if (plain()) calibrateFrequencyOpen(a); break;
    }
}

static void movedStubs(menugroups::Menu m, int sub) {
    int n = 0;
    const menugroups::MovedItem* mv = menugroups::movedItems(n);
    std::vector<std::string> done;
    for (int i = 0; i < n; i++) {
        if (mv[i].menu != m || mv[i].sub != sub) continue;
        const std::string lbl = tr(mv[i].label);
        if (std::find(done.begin(), done.end(), lbl) != done.end()) continue;
        done.push_back(lbl);
        ImGui::MenuItem(lbl.c_str(), nullptr, false, false);
    }
}

static void toolsOfMenu(App& a, menugroups::Menu m, bool memorySubmenu) {
    int n = 0;
    const menugroups::ToolItem* items = menugroups::toolItems(n);
    for (int i = 0; i < n; i++) {
        if (items[i].menu != m || items[i].sub != menugroups::kTopLevel) continue;
        if (items[i].id == menugroups::Tool::Memory && memorySubmenu) memoryMenu(a, false);
        else toolMenuItem(a, items[i]);
    }
    movedStubs(m, menugroups::kTopLevel);
    for (int s = 0; s < menugroups::kNumSubMenus; s++) {
        if (menugroups::subMenu(s).menu != m) continue;
        if (!ImGui::BeginMenu(tr(menugroups::subMenu(s).title))) continue;
        for (int i = 0; i < n; i++) if (items[i].menu == m && items[i].sub == s) toolMenuItem(a, items[i]);
        movedStubs(m, s);
        ImGui::EndMenu();
    }
}

static void toolMenu(App& a, menugroups::Menu m, menugroups::TopMenu accel) {
    menuAccelOpen((int)accel, tr(menugroups::menuTitle(m)));
    if (ImGui::BeginMenu(tr(menugroups::menuTitle(m)))) { toolsOfMenu(a, m, true); ImGui::EndMenu(); }
}

// ---- the View menu ----

static void viewMenu(App& a) {
    using inputmap::Action;
    const ImVec2 c0 = ImGui::GetCursorScreenPos();
    const float x0 = c0.x;
    gViewMenuCentre = ImVec2(c0.x + ImGui::CalcTextSize(tr("View")).x * 0.5f + 6 * gUi, c0.y + ImGui::GetFrameHeight() * 0.5f);
    struct Mark { float x0; ~Mark() { tourMark("view", ImVec2(x0, ImGui::GetWindowPos().y), ImVec2(ImGui::GetCursorScreenPos().x, ImGui::GetWindowPos().y + ImGui::GetWindowHeight())); } } mark{x0};
    menuAccelOpen((int)menugroups::TopMenu::View, tr("View"));
    if (!ImGui::BeginMenu(tr("View"))) return;

    if (ImGui::BeginMenu(tr("Layout"))) {
        ImGui::TextDisabled("%s", tr("Screen arrangement"));
        for (int v = 0; v < 8; v++) {
            if (ImGui::MenuItem(tr(kVariantNames[v]), nullptr, a.uiVariant == v)) { a.uiVariant = v; savePrefs(a); }
            uiprev::item(a, uiprev::Opt::Variant, v);
        }
        ImGui::Separator();
        ImGui::TextDisabled("%s", tr("Panels"));
        const std::string sc = inputmap::shortcut(Action::LayoutToggle);
        if (ImGui::MenuItem(tr("Classic"), sc.c_str(), !a.layoutUnified && !canvas::on())) { a.layoutUnified = false; canvas::setOn(false); savePrefs(a); }
        uiprev::item(a, uiprev::Opt::Unified, 0);
        if (ImGui::MenuItem(tr("Unified"), sc.c_str(), a.layoutUnified && !canvas::on())) { a.layoutUnified = true; canvas::setOn(false); savePrefs(a); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Try the new layout: the spectrum and waterfall stay on screen above the decoded views"));
        uiprev::item(a, uiprev::Opt::Unified, 1);
        canvas::layoutMenuItem(a);
        if (ImGui::MenuItem(tr("Fit panels to their content"), nullptr, a.fitPanels)) { a.fitPanels = !a.fitPanels; savePrefs(a); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The list on the right and the lower row take only the room they need: an empty row is hidden, a small plot moves beside the list, a list of a line or two becomes a strip over the spectrum. Off: the fixed sizes."));
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Touch interface"), nullptr, a.touchUi)) { a.touchUi = !a.touchUi; savePrefs(a); }
        uiprev::item(a, uiprev::Opt::Touch, a.touchUi ? 0 : 1);
        if (ImGui::BeginMenu(tr("Touch control size"))) {
            for (int i = 0; i < touch::kTouchSizes; i++)
                if (ImGui::MenuItem(tr(touch::touchSizeNames()[i]), nullptr, a.touchSize == i)) { a.touchSize = i; savePrefs(a); }
            ImGui::EndMenu();
        }
        dockMenu(a);
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Classic interface"))) { a.newUi = false; savePrefs(a); }
        uiprev::item(a, uiprev::Opt::NewUi, 0);
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu(tr("Theme"))) {
        ImGui::TextDisabled("%s", tr("Colour scheme"));
        const char* names[8] = {N_("Terminal palette"), N_("Instrument palette"), N_("Mono palette"), N_("Dev A (graphite)"), N_("Dev B (terminal green)"),
                                N_("Studio (slate, rounded)"), N_("Mono Pro (OLED, amber)"), N_("Daylight (light, blue)")};
        for (int i = 0; i < 8; i++) {
            if (ImGui::MenuItem(tr(names[i]), nullptr, a.uiTheme == i)) { a.uiTheme = i; savePrefs(a); }
            uiprev::item(a, uiprev::Opt::Theme, i);
        }
        ImGui::Separator();
        ImGui::TextDisabled("%s", tr("Brightness"));
        themeChoice(a, true);
        ImGui::Separator();
        accentMenu();
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu(tr("Text"))) {
        ImGui::TextDisabled("%s", tr("Text size"));
        int pct = (int)std::lround(a.uiTextScale * 100.f);
        ImGui::SetNextItemWidth(160 * gUi);
        ImGui::SliderInt("##txtsz", &pct, 80, 200, "%d%%");
        a.uiTextScale = std::clamp(pct / 100.f, 0.8f, 2.0f);
        if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
        const int presets[5] = {80, 100, 125, 150, 200};
        for (int p : presets) {
            char t[16];
            snprintf(t, sizeof t, "%d%%", p);
            if (ImGui::MenuItem(t, nullptr, pct == p)) { a.uiTextScale = p / 100.f; savePrefs(a); }
            uiprev::item(a, uiprev::Opt::TextScale, p / 100.0);
        }
        ImGui::TextDisabled("%s", tr("Ctrl + / Ctrl - / Ctrl 0"));
        ImGui::Separator();
        typographyChoice(true, &a);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("Time"))) { timeDisplayChoice(true); ImGui::EndMenu(); }
    if (ImGui::BeginMenu(tr("Language"))) { languageMenuItems(a); ImGui::EndMenu(); }

    {
        const std::string sc = inputmap::shortcut(Action::ControlsWin);
        bool& open = inputmap::windowOpen();
        if (ImGui::MenuItem(tr("Controls (keys and mouse) ..."), sc.c_str(), open)) open = !open;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("What the mouse wheel, keys and extra mouse buttons do on the spectrum and waterfall: zoom, tune, pan, step size, shortcuts"));
    }
    ImGui::Separator();

    if (ImGui::BeginMenu(tr("Power and system"))) {
        if (ImGui::MenuItem(tr("Performance overlay"), nullptr, a.perfOverlay)) { a.perfOverlay = !a.perfOverlay; savePrefs(a); }
        if (ImGui::MenuItem(tr("Verbose logging"), nullptr, a.verboseLog)) { a.verboseLog = !a.verboseLog; savePrefs(a); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Adds USB transfer counts, bytes per second, stall detections and restarts and frame times to the log. For bug reports: switch it on, reproduce the problem, then Save bug report (Diagnostics)."));
        ImGui::Separator();
        if (ImGui::BeginMenu(tr("Power"))) {
            const char* low[3] = {N_("Low power mode: off"), N_("Low power mode: automatic (on battery or hot)"), N_("Low power mode: always")};
            for (int i = 0; i < 3; i++) {
                if (ImGui::MenuItem(tr(low[i]), nullptr, a.powerLowMode == i)) { a.powerLowMode = i; savePrefs(a); }
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("While it applies: the spectrum and telemetry update less often, the window redraws at 30 fps when you type and at 10 fps behind other windows. A playing TV picture keeps its frame rate."));
            }
            ImGui::Separator();
            if (ImGui::MenuItem(tr("Reduce CPU when hidden"), nullptr, a.reduceCpuHidden)) { a.reduceCpuHidden = !a.reduceCpuHidden; savePrefs(a); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("No drawing while the window is minimised or hidden. Decoding goes on."));
            const char* hid[3] = {N_("Save power when hidden: off"), N_("Save power when hidden: on battery"), N_("Save power when hidden: always")};
            for (int i = 0; i < 3; i++)
                if (ImGui::MenuItem(tr(hid[i]), nullptr, a.powerHidden == i)) { a.powerHidden = i; savePrefs(a); }
            ImGui::EndMenu();
        }
        rcaps::viewMenuItem();
        ImGui::Separator();
        const bool have = discord::appId() && discord::appId()[0];
        ImGui::BeginDisabled(!have);
        if (ImGui::MenuItem(tr("Show in Discord"), nullptr, a.discordOn)) { a.discordOn = !a.discordOn; savePrefs(a); }
        ImGui::Indent();
        ImGui::BeginDisabled(!a.discordOn);
        if (ImGui::MenuItem(tr("Show the frequency"), nullptr, a.discordFreq)) { a.discordFreq = !a.discordFreq; savePrefs(a); }
        ImGui::EndDisabled();
        ImGui::SameLine();
        ImGui::TextDisabled("(?)");
        ImGui::EndDisabled();
        ImGui::Unindent();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tr(have ? "Shows on your Discord profile that you are using OnAir SDR, the mode and the frequency. Needs the Discord desktop app running." : "Discord application ID not set in this build"));
        ImGui::EndMenu();
    }

    if (ImGui::BeginMenu(tr("Reset view"))) {
        const std::string sc = inputmap::shortcut(Action::RestoreView);
        if (ImGui::MenuItem(tr("Restore the default view"), sc.c_str())) restoreDefaultView(a);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Back to the default interface: the new interface with classic panels, the Sidebar arrangement, no docking, no touch mode"));
        if (ImGui::MenuItem(tr("Reset layout"))) {
            if (!a.touchUi) layoutReset();
            ownWindowsReset();
            a.splitSide = a.splitRight = a.splitBottom = a.splitDock = a.splitBot2 = 0;
            a.panelSizes.clear();
            specWaterfallSplit() = 0.5f;
            generalLayoutReset();
            uniLayoutReset(a);
            savePrefs(a);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forgets the saved window positions of every mode and the sizes of the panels"));
        if (ImGui::MenuItem(tr("Reset spectrum"))) resetSpectrum(a);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Put the panels back to their automatic sizes (drag the bars between panels to resize them)"));
        ImGui::EndMenu();
    }

    {
        const std::string sc = inputmap::shortcut(Action::Fullscreen);
        const bool fs = gWindow && glfwGetWindowMonitor(gWindow);
        if (ImGui::MenuItem(tr("Full screen"), sc.c_str(), fs)) toggleFullscreen();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", inputmap::tip(tr("Fill the display, hiding the taskbar (F11 or Alt+Enter). The same shortcut leaves it."), Action::Fullscreen).c_str());
    }
    ImGui::EndMenu();
}

// ---- the right end of the menu bar ----

static bool discordButton() {
    ImGui::PushID("discord_invite");
    const float lh = ImGui::GetTextLineHeight();
    const ImVec2 sz(1.5f * lh, lh);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool clicked = ImGui::InvisibleButton("##dc", sz);
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (hov) dl->AddRectFilled(p, ImVec2(p.x + sz.x, p.y + sz.y), IM_COL32(88, 101, 242, 255), 2 * gUi);
    icons::draw(Ic::Discord, ImVec2(p.x + sz.x * 0.5f, p.y + sz.y * 0.5f), 0.72f * lh, hov ? IM_COL32(255, 255, 255, 255) : IM_COL32(150, 165, 245, 255), dl);
    if (hov) ImGui::SetTooltip("%s", tr("Join the OnAir SDR Discord"));
    ImGui::PopID();
    return clicked;
}

static void menuBarRight(App& a) {
    const float g = 6 * gUi, margin = 12 * gUi;
    const float lh = ImGui::GetTextLineHeight();
    const float y = std::max(1 * gUi, std::floor((ImGui::GetWindowHeight() - lh) / 2));
    auto noBaseShift = [] { ImGui::GetCurrentWindow()->DC.CurrLineTextBaseOffset = 0; };
    const ImVec4 dim(0.62f, 0.68f, 0.75f, 1);
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.f);
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1, 1, 1, 0.09f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1, 1, 1, 0.14f));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
    ImGui::PushStyleColor(ImGuiCol_Text, dim);
    const float restW = gBarRestW > 0 ? gBarRestW : 400 * gUi;
    const float startX = ImGui::GetWindowWidth() - margin - restW;
    const float minX = ImGui::GetCursorPosX() + 20 * gUi;
    if (startX < minX) {
        ImGui::PopStyleColor(5);
        ImGui::PopStyleVar();
        return;
    }
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 ruleCol = IM_COL32(255, 255, 255, 34);
    auto rule = [&] {
        const float rx = ImGui::GetItemRectMax().x + g;
        const float top = ImGui::GetWindowPos().y;
        dl->AddLine(ImVec2(rx, top + 2 * gUi), ImVec2(rx, top + ImGui::GetWindowHeight() - 2 * gUi), ruleCol, 1.f);
    };
    // the credit text is a legal notice: kept as it is, shown when it fits
    const char* credit = tr("by: Kristijonas Adomaitis, made with help from the community");
    const float creditW = ImGui::CalcTextSize(credit).x + 2 * ImGui::GetStyle().FramePadding.x;
    float x = startX;
    if (gBarRestW > 0 && startX - 2 * g - 1 - creditW > minX) {
        ImGui::SetCursorPosX(startX - 2 * g - 1 - creditW);
        ImGui::SetCursorPosY(y); noBaseShift();
        if (ImGui::SmallButton(credit)) { a.creditsOpen = true; a.creditsTab = 0; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Thank you to everyone who reported bugs, sent recordings and opened pull requests."));
        rule();
    }
    ImGui::SetCursorPosX(x);
    ImGui::SetCursorPosY(y); noBaseShift();
    const float x0 = ImGui::GetCursorScreenPos().x;
    if (ImGui::SmallButton(tr("Credits"))) { a.creditsOpen = true; a.creditsTab = 0; }
    rule();
    ImGui::SameLine(0, 2 * g + 1);
    ImGui::SetCursorPosY(y); noBaseShift();
    if (ext::hasTopBar()) {
        ext::topBar();
        rule();
        ImGui::SameLine(0, 2 * g + 1);
        ImGui::SetCursorPosY(y); noBaseShift();
    }
    supportButton();
    rule();
    ImGui::SameLine(0, 2 * g + 1);
    ImGui::SetCursorPosY(y); noBaseShift();
    if (discordButton()) dect2::openUrl(appcodec::discordInviteUrl());
    rule();
    ImGui::SameLine(0, 2 * g + 1);
    ImGui::SetCursorPosY(y); noBaseShift();
    updateButton(a);
    rule();
    ImGui::SameLine(0, 2 * g + 1);
    ImGui::SetCursorPosY(y); noBaseShift();
    clearAllButtonAt(a, false);
    gBarRestW = ImGui::GetItemRectMax().x - x0;
    ImGui::PopStyleColor(5);
    ImGui::PopStyleVar();
}

void restoreDefaultView(App& a) {
    a.newUi = true;
    a.touchUi = false;
    a.layoutUnified = false;
    a.uiVariant = 0;
    a.dockOn = false;
    canvas::setOn(false);
    savePrefs(a);
}

// ---- the menus of the bar ----

static void startStopItem(App& a, bool running) {
    if (ImGui::MenuItem(running ? tr("Stop receiver") : tr("Start receiver"), "Space")) {
        if (running) a.engine.stop();
        else startReceiver(a);
    }
}

static void fullMenus(App& a) {
    using menugroups::TopMenu;
    using menugroups::Menu;
    const bool running = a.engine.running();
    const float y0 = ImGui::GetWindowPos().y, y1 = y0 + ImGui::GetWindowHeight();

    menuAccelOpen((int)TopMenu::File, tr("File"));
    if (ImGui::BeginMenu(tr("File"))) {
        startStopItem(a, running);
        ImGui::Separator();
        workspaceMenu(a);
        ImGui::Separator();
        incognitoMenuItem();
        if (ImGui::MenuItem(tr("Streamer mode"), nullptr, streamer::on())) plat::prefs().setB("streamerMode", !streamer::on());
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Exit program"), "Alt+F4") && gWindow) glfwSetWindowShouldClose(gWindow, GLFW_TRUE);
        ImGui::EndMenu();
    }

    menuAccelOpen((int)TopMenu::Mode, tr("Mode"));
    if (ImGui::BeginMenu(tr("Mode"))) {
        static std::vector<int> keyOf;
        keyOf.assign((size_t)kNumModes, 0);
        int next = 1;
        for (int g = 0; g < kNumGroups; g++)
            for (int i = 0; i < kNumModes; i++)
                if (kModes[i].group == g && modeListed(a, kModes[i])) keyOf[(size_t)i] = next++;
        auto modeItem = [&](int i) {
            const ModeDef& m = kModes[i];
            const int k = keyOf[(size_t)i];
            char sc[8] = "";
            if (k >= 1 && k <= 9) snprintf(sc, sizeof sc, "%d", k);
            if (ImGui::MenuItem(m.name, sc, modeSelected(a, m))) selectMode(a, m.family, m.subId);
        };
        for (int g = 0; g < kNumGroups; g++) {
            if (!modeGroupListed(a, g)) continue;
            std::vector<int> rows;
            bool hasCur = false;
            for (int i = 0; i < kNumModes; i++)
                if (kModes[i].group == g && modeListed(a, kModes[i])) { rows.push_back(i); hasCur = hasCur || modeSelected(a, kModes[i]); }
            const int n = (int)rows.size();
            const std::string title = std::string(tr(kGroupNames[g])) + "  (" + std::to_string(n) + ")" + (hasCur ? "  *" : "") + "###modegrp" + std::to_string(g);
            if (!ImGui::BeginMenu(title.c_str())) continue;
            const int chunks = menugroups::chunkCount(n);
            if (chunks == 1) {
                for (int i : rows) modeItem(i);
            } else {
                for (int c = 0; c < chunks; c++) {
                    int cb = 0, ce = 0;
                    menugroups::chunkRange(n, c, cb, ce);
                    if (ce <= cb) continue;
                    bool curIn = false;
                    for (int r = cb; r < ce; r++) curIn = curIn || modeSelected(a, kModes[rows[(size_t)r]]);
                    const std::string ct = std::string(kModes[rows[(size_t)cb]].name) + "  ...  " + kModes[rows[(size_t)ce - 1]].name + "  (" + std::to_string(ce - cb) + ")" +
                                           (curIn ? "  *" : "") + "###modegrp" + std::to_string(g) + "_" + std::to_string(c);
                    if (!ImGui::BeginMenu(ct.c_str())) continue;
                    for (int r = cb; r < ce; r++) modeItem(rows[(size_t)r]);
                    ImGui::EndMenu();
                }
            }
            ImGui::EndMenu();
        }
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Browse all modes..."), "M")) modePickerOpen(a);
        if (ImGui::MenuItem(tr("Modes shown..."))) a.modeVisOpen = true;
        ImGui::EndMenu();
    }

    viewMenu(a);

    if (gAltMenu == TopMenu::Memory) gAltMenu = TopMenu::Receive;
    const float rx0 = ImGui::GetCursorScreenPos().x;
    toolMenu(a, Menu::Receive, TopMenu::Receive);
    const float rx1 = ImGui::GetCursorScreenPos().x;
    tourMark("memory", ImVec2(rx0, y0), ImVec2(rx1, y1));
    toolMenu(a, Menu::Decode, TopMenu::Decode);
    toolMenu(a, Menu::Analyse, TopMenu::Analyse);
    mapSendServerMenu(a);
    toolMenu(a, Menu::Advanced, TopMenu::Advanced);

    if (gAltMenu == TopMenu::Settings) { settingsOpen() = !settingsOpen(); gAltMenu = TopMenu::None; }
    {
        const std::string sc = inputmap::shortcut(inputmap::Action::OpenSettings);
        if (ImGui::MenuItem(tr("Settings"), sc.c_str(), settingsOpen())) settingsOpen() = !settingsOpen();
    }
    tourMark("server", ImVec2(rx1, y0), ImVec2(ImGui::GetCursorScreenPos().x, y1));

    const float hx0 = ImGui::GetCursorScreenPos().x;
    menuAccelOpen((int)TopMenu::Help, tr("Help"));
    if (ImGui::BeginMenu(tr("Help"))) {
        if (ImGui::BeginMenu(tr("Setup and lessons"))) {
            if (ImGui::MenuItem(tr("Run setup again"))) setupWizardOpen(a);
            if (ImGui::MenuItem(tr("Lessons"))) a.lessonsOpen = true;
            if (ImGui::MenuItem(tr("Continue the lessons"))) lessonsStart(a);
            ImGui::EndMenu();
        }
        ImGui::MenuItem(tr("Moved: use Signal check (was Checkup)"), nullptr, false, false);
        ImGui::MenuItem(tr("Moved: use the (?) tips (was Concepts glossary)"), nullptr, false, false);
        if (ImGui::BeginMenu(tr("Guided tours"))) {
            if (ImGui::MenuItem(tr("Overview"))) tourStart(a);
            ImGui::Separator();
            int n = 0;
            const tour::Tour* ts = tour::tours(&n);
            for (int i = 0; i < n; i++)
                if (ImGui::MenuItem(tr(ts[i].title))) tourStartTour(a, i);
            ImGui::EndMenu();
        }
        if (ImGui::MenuItem(tr("Get me listening"))) listenWizardOpen(a);
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Documentation"))) dect2::openUrl("https://on-air.dev/docs/");
        if (ImGui::MenuItem(tr("Troubleshooting"))) dect2::openUrl("https://on-air.dev/docs/troubleshooting/");
        if (ImGui::MenuItem(tr("Hardware"))) a.hardwareOpen = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("This computer, the minimum requirements and which video and audio formats work here"));
        if (ImGui::MenuItem(tr("Voice codecs"))) a.voiceCodecsOpen = true;
        if (ImGui::MenuItem(tr("Voice monitor"))) voiceui::open();
        if (ImGui::MenuItem(tr("Website"))) dect2::openUrl("https://on-air.dev/");
        if (ImGui::MenuItem(tr("Join the OnAir SDR Discord"))) dect2::openUrl(appcodec::discordInviteUrl());
        if (ImGui::MenuItem(tr("Credits and licences"))) { a.creditsOpen = true; a.creditsTab = 1; }
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Report a problem"), "Ctrl+D")) debugReportRequest();
        ImGui::EndMenu();
    }
    tourMark("help", ImVec2(hx0, y0), ImVec2(ImGui::GetCursorScreenPos().x, y1));
}

bool simpleMenus() {
    if (const char* e = std::getenv("DECT2_SIMPLEMENUS")) return e[0] == '1';
    return plat::prefs().getB("uiSimpleMenus", false);
}

static void toolById(App& a, menugroups::Tool id) {
    int n = 0;
    const menugroups::ToolItem* items = menugroups::toolItems(n);
    for (int i = 0; i < n; i++)
        if (items[i].id == id) { toolMenuItem(a, items[i]); return; }
}

static void simpleMenuBar(App& a) {
    using menugroups::Tool;
    const bool running = a.engine.running();
    if (ImGui::BeginMenu(tr("Listen"))) {
        startStopItem(a, running);
        if (ImGui::MenuItem(tr("Choose a mode..."), "M")) modePickerOpen(a);
        if (ImGui::MenuItem(tr("Get me listening"))) listenWizardOpen(a);
        ImGui::Separator();
        toolById(a, Tool::Frequencies);
        memoryMenu(a);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("Decode"))) {
        if (ImGui::MenuItem(tr("Choose a mode..."), "M")) modePickerOpen(a);
        if (ImGui::MenuItem(tr("Modes shown..."))) a.modeVisOpen = true;
        ImGui::Separator();
        toolById(a, Tool::Messages);
        toolById(a, Tool::Transcripts);
        toolById(a, Tool::Map);
        toolById(a, Tool::Heard);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("Record"))) {
        noSaveBegin();
        if (ImGui::MenuItem(tr("Record the radio signal (IQ)"))) toggleIqRecording(a);
        noSaveEnd();
        toolById(a, Tool::Recordings);
        toolById(a, Tool::Scheduler);
        toolById(a, Tool::Backup);
        ImGui::EndMenu();
    }
    {
        const std::string sc = inputmap::shortcut(inputmap::Action::OpenSettings);
        if (ImGui::MenuItem(tr("Settings"), sc.c_str(), settingsOpen())) settingsOpen() = !settingsOpen();
    }
    if (ImGui::BeginMenu(tr("Help"))) {
        if (ImGui::MenuItem(tr("Guided tour"))) tourStart(a);
        ImGui::MenuItem(tr("Moved: use Signal check (was Checkup)"), nullptr, false, false);
        ImGui::MenuItem(tr("Moved: use the (?) tips (was Concepts glossary)"), nullptr, false, false);
        if (ImGui::MenuItem(tr("Run setup again"))) setupWizardOpen(a);
        if (ImGui::MenuItem(tr("Documentation"))) dect2::openUrl("https://on-air.dev/docs/");
        if (ImGui::MenuItem(tr("Troubleshooting"))) dect2::openUrl("https://on-air.dev/docs/troubleshooting/");
        if (ImGui::MenuItem(tr("Report a problem"), "Ctrl+D")) debugReportRequest();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("More"))) { fullMenus(a); ImGui::EndMenu(); }
}

float menuBar(App& a) {
    gAltMenu = menugroups::TopMenu::None;
    ImGuiIO& io = ImGui::GetIO();
    if (io.KeyAlt && !io.KeyCtrl && !io.KeyShift && !io.KeySuper && !io.WantTextInput && !io.ConfigMacOSXBehaviors) {
        for (int k = ImGuiKey_A; k <= ImGuiKey_Z; k++) {
            if (ImGui::IsKeyPressed((ImGuiKey)k, false)) {
                gAltMenu = menugroups::menuForAccelerator((char)('a' + (k - ImGuiKey_A)));
                break;
            }
        }
    }
    const bool simple = simpleMenus();
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImGui::GetStyle().FramePadding.x, ImGui::GetStyle().FramePadding.y + (simple ? 6 : 3) * gUi));
    float menuH = 0;
    if (ImGui::BeginMainMenuBar()) {
        menuH = ImGui::GetWindowHeight();
        if (simple) simpleMenuBar(a);
        else fullMenus(a);
        menuBarRight(a);
        ImGui::EndMainMenuBar();
    }
    ImGui::PopStyleVar();
    workspaceDialogs(a);
    creditsWindow(a);
    appcodec::voiceCodecsWindow(a);
    hardwareWindow(a);
    voiceui::window(a);
    voiceKeysWindow(a);
    inputmap::window();
    tx::windowPanel(a);
    modeVisibilityWindow(a);
    settingsWindow(a);
    badgesui::window(a);
    backupWindow(a);
    tx::captionsWindow(a);
    return menuH;
}

// ---- the top bar ----

static void quickStrip(App& a, float x0, float x1, float y, float h) {
    if (x1 - x0 < 60 * gUi) return;
    const float fs = ImGui::GetFontSize();
    const float pad = 8 * gUi, divW = 2 * pad + 1;
    const float fh = ImGui::GetFrameHeight();
    const float ty = y + (h - ImGui::GetTextLineHeight()) * 0.5f;
    const float by = y + (h - fh) * 0.5f;
    ImFont* normal = ImGui::GetFont();
    ImFont* mono = typo::fonts().mono ? typo::fonts().mono : a.mono ? a.mono : normal;

    double offKhz = (a.freqMhz - radioCenterMhz(a)) * 1000.0;
    char offBuf[32], bwBuf[32];
    if (std::fabs(offKhz) < 0.0005) snprintf(offBuf, sizeof offBuf, "+0.000 kHz");
    else snprintf(offBuf, sizeof offBuf, "%+.3f kHz", offKhz);
    const double bw = a.tune.bandwidthMhz;
    if (bw > 0 && bw < 1.0) snprintf(bwBuf, sizeof bwBuf, "%.1f kHz", bw * 1000.0);
    else snprintf(bwBuf, sizeof bwBuf, "%.3f MHz", bw);

    const bool recording = a.engine.recordingStats().active;
    std::vector<statusstrip::Seg> segs(4);
    const float recW = 12 * gUi + textW(mono, fs, recording ? "00:00  000.0 MB" : tr("rec")) + 8 * gUi;
    const float memW = textW(normal, fs, tr("Memory")) + 2 * ImGui::GetStyle().FramePadding.x;
    const float offW = textW(normal, fs, tr("offset")) + 5 * gUi + textW(mono, fs, offBuf);
    const float bwW = textW(normal, fs, tr("bw")) + 5 * gUi + textW(mono, fs, bwBuf);
    segs[0].w = recW; segs[0].prio = 1;
    segs[1].w = memW; segs[1].prio = 2;
    segs[2].w = offW; segs[2].prio = 3;
    segs[3].w = bwW;  segs[3].prio = 4;
    const float used = statusstrip::fit(segs, x1 - x0, divW);
    bool any = false;
    for (const auto& s : segs) any = any || s.on;
    if (!any || used > x1 - x0) return;

    ImDrawList* dl = ImGui::GetWindowDrawList();
    float x = x1 - used;
    dl->AddLine(ImVec2(x - pad - 1, y + 4 * gUi), ImVec2(x - pad - 1, y + h - 6 * gUi), IM_COL32(255, 255, 255, 28), 1.f);
    bool first = true;
    for (int i = 0; i < 4; i++) {
        if (!segs[(size_t)i].on) continue;
        if (!first) {
            dl->AddLine(ImVec2(x - pad, y + 3 * gUi), ImVec2(x - pad, y + h - 3 * gUi), u32(T.edge), 1.f);
            x += divW;
        }
        first = false;
        ImGui::PushID(i);
        if (i == 0) {
            ImGui::SetCursorScreenPos(ImVec2(x, by));
            recordCompact(a);
        } else if (i == 1) {
            ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0, 0, 0, 0));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.f);
            ImGui::SetCursorScreenPos(ImVec2(x, by));
            memoryToolbarButton(a);
            ImGui::PopStyleVar();
            ImGui::PopStyleColor();
        } else {
            const char* label = i == 2 ? tr("offset") : tr("bw");
            const char* value = i == 2 ? offBuf : bwBuf;
            dl->AddText(normal, fs, ImVec2(x, ty), u32(T.dim), label);
            dl->AddText(mono, fs, ImVec2(x + textW(normal, fs, label) + 5 * gUi, ty), u32(T.text), value);
            ImGui::SetCursorScreenPos(ImVec2(x, y));
            ImGui::InvisibleButton("##qs", ImVec2(std::max(1.f, segs[(size_t)i].w), h));
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", i == 2 ? tr("How far the listening frequency is from the radio's centre frequency")
                                               : tr("The bandwidth of the mode's channel filter (Reset this mode puts the default back)"));
        }
        ImGui::PopID();
        x += segs[(size_t)i].w;
    }
}

void topBar(App& a, ImVec2 disp) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kRail);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8 * gUi, 4 * gUi));
    ImGui::BeginChild("##top", ImVec2(0, 50 * gUi), ImGuiChildFlags_AlwaysUseWindowPadding,
                      ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    a.tgMin[TgToolbar] = ImGui::GetWindowPos();
    a.tgMax[TgToolbar] = ImVec2(ImGui::GetWindowPos().x + ImGui::GetWindowWidth(), ImGui::GetWindowPos().y + ImGui::GetWindowHeight());
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float W = ImGui::GetContentRegionAvail().x;
    const bool running = a.engine.running();
    ImDrawList* dl = ImGui::GetWindowDrawList();

    if (runButton(running, 40 * gUi) || (!running && a.wizStart)) {
        if (running) a.engine.stop();
        else startReceiver(a);
        a.wizStart = false;
    }
    ImGui::SetCursorScreenPos(ImVec2(o.x + 58 * gUi, o.y));
    float digitsEnd = freqDigits(a);
    {
        const float h = ImGui::GetFrameHeight();
        ImGui::SetCursorScreenPos(ImVec2(digitsEnd + 6 * gUi, o.y + 8 * gUi));
        const bool on = memoryQuickStarred(a);
        if (iconFlat(Ic::Star, on ? tr("Bookmarked. Click to remove") : tr("Click to bookmark this frequency, mode and filter"), on)) memoryStoreQuick(a);
        digitsEnd = digitsEnd + 6 * gUi + h;
    }
    if (isGeneralFamily(a.family)) {
        ImGui::SetCursorScreenPos(ImVec2(digitsEnd + 12 * gUi, o.y + 8 * gUi));
        digitsEnd = generalDemodChip(a);
    }
    tourMark("freq", ImVec2(o.x - 4 * gUi, o.y), ImVec2(digitsEnd, o.y + 40 * gUi));

    const float sumX = digitsEnd + 34 * gUi;
    const float modesW = ImGui::CalcTextSize(tr("Modes")).x + 2 * ImGui::GetStyle().FramePadding.x + 12 * gUi;
    float mw = 260 * gUi, vw = 230 * gUi;
    const float spare = o.x + W - sumX - modesW - summaryWidth(a, 1.0f) - 40 * gUi;
    if (spare < vw + mw) {
        const float k = std::max(0.f, spare) / (vw + mw);
        vw = std::max(150 * gUi, vw * k);
        mw = std::max(130 * gUi, mw * k);
        if ((o.x + W - vw - mw - 20 * gUi) < sumX + 120 * gUi) mw = 0;
    }
    const float meterX = o.x + W - vw - mw - 20 * gUi;

    const ImU32 ruleCol = IM_COL32(255, 255, 255, 28);
    auto vrule = [&](float x) { dl->AddLine(ImVec2(x, o.y + 4 * gUi), ImVec2(x, o.y + 38 * gUi), ruleCol, 1.f); };
    vrule(o.x + 49 * gUi);
    vrule(sumX - 17 * gUi);
    if (mw > 0) vrule(meterX - 9 * gUi);
    vrule(o.x + W - vw - 4 * gUi);

    ImGui::SetCursorScreenPos(ImVec2(sumX, o.y + 8 * gUi));
    modePickerButton(a, "##modes_top");
    const float sumMax = (mw > 0 ? meterX : o.x + W - vw) - 16 * gUi - sumX - modesW;
    summary(a, sumX + modesW, o.y + 6 * gUi, 1.0f, sumMax);
    if (!simpleMenus()) {
        const float qx0 = sumX + modesW + std::min(summaryWidth(a, 1.0f), sumMax) + 24 * gUi;
        const float qx1 = (mw > 0 ? meterX : o.x + W - vw) - 18 * gUi;
        quickStrip(a, qx0, qx1, o.y, 40 * gUi);
    }
    if (mw > 0) levelMeter(a, meterX, o.y, mw);

    ImGui::SetCursorScreenPos(ImVec2(o.x + W - vw + 4 * gUi, o.y + 8 * gUi));
    if (isGeneralFamily(a.family)) {
        volumeControl(a, vw - 64 * gUi);
        ImGui::SameLine(0, 6 * gUi);
        generalRecordButton(a);
    } else {
        volumeControl(a, vw);
    }
    tourMark("audio", ImVec2(o.x + W - vw, o.y), ImVec2(o.x + W, o.y + 40 * gUi));
    ImGui::EndChild();
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    const ImVec2 c = ImGui::GetCursorScreenPos();
    ImGui::GetWindowDrawList()->AddLine(ImVec2(c.x, c.y), ImVec2(c.x + disp.x, c.y), u32(kEdge), 1.f);
}

void bottomBar(App& a, ImVec2 disp) {
    kit::statusBarBegin(disp.x);
    statusLine(a);
    kit::statusBarEnd();
}

void tgRect(App& a, int id) {
    a.tgMin[id] = ImGui::GetWindowPos();
    a.tgMax[id] = ImVec2(ImGui::GetWindowPos().x + ImGui::GetWindowWidth(), ImGui::GetWindowPos().y + ImGui::GetWindowHeight());
}

void logConsole(App& a, float h) {
    ImGui::BeginChild("##logc", ImVec2(0, h), ImGuiChildFlags_Borders);
    size_t total = 0;
    for (const std::string& l : a.engine.logSnapshot(total)) ImGui::TextDisabled("%s", l.c_str());
    if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 2.f) ImGui::SetScrollHereY(1.f);
    ImGui::EndChild();
}

void modeCombo(App& a, float w) {
    const ModeDef& cur = currentMode(a);
    ImGui::SetNextItemWidth(w);
    if (ImGui::BeginCombo("##modec", cur.name)) {
        const char* q = modeSearchBox();
        for (int g = 0; g < kNumGroups; g++) {
            if (!modeGroupListed(a, g, q)) continue;
            ImGui::Separator();
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(kGroupCols[g]), "%s", tr(kGroupNames[g]));
            for (int i = 0; i < kNumModes; i++) {
                const ModeDef& m = kModes[i];
                if (m.group != g || !modeListed(a, m, q)) continue;
                ImGui::PushID(i);
                std::string label = m.name;
                if (modeHiddenNow(a, m)) label += std::string(" (") + tr("hidden") + ")";
                if (ImGui::Selectable(label.c_str(), modeSelected(a, m))) selectMode(a, m.family, m.subId);
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s%s", tr(m.tip), modeCreditsLine(m.name).c_str());
                ImGui::PopID();
            }
        }
        ImGui::EndCombo();
    }
    ImGui::SameLine(0, 4 * gUi);
    modePickerButton(a);
}

void displayControls(App& a, bool wide) {
    if (ImGui::Checkbox(tr("Peak hold"), &a.peakHold)) savePrefs(a);
    const float w = (wide ? 130.f : 104.f) * gUi;
    ImGui::SameLine(0, 12 * gUi);
    ImGui::TextDisabled("%s", tr("Spectrum"));
    ImGui::SameLine(0, 4 * gUi);
    ImGui::SetNextItemWidth(w);
    if (ImGui::DragFloatRange2("##specdb", &a.yMin, &a.yMax, 1.f, -160.f, 20.f, "%.0f", "%.0f")) a.specAutoDb = false;
    ImGui::SameLine(0, 12 * gUi);
    ImGui::TextDisabled("%s", tr("Waterfall"));
    ImGui::SameLine(0, 4 * gUi);
    ImGui::SetNextItemWidth(w);
    if (ImGui::DragFloatRange2("##wfdb", &a.wf.minDb, &a.wf.maxDb, 1.f, -160.f, 20.f, "%.0f", "%.0f")) { a.wf.autoTrack = false; a.specAutoDb = false; }
    ImGui::SameLine(0, 4 * gUi);
    wfAutoButton(a);
}

}  // namespace ui2

void serverToolItems(App& a) { toolsOfMenu(a, menugroups::Menu::Server, false); }

void menuAccelOpen(int menu, const char* popupId) {
    if (menu <= 0 || (int)gAltMenu != menu) return;
    ImGui::OpenPopup(popupId);
    gAltMenu = menugroups::TopMenu::None;
}
