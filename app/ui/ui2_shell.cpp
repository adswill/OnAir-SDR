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
        const bool hfocus = ImGui::IsItemFocused() && ImGui::GetCurrentContext()->NavVisible;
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
            const bool focus = ImGui::IsItemFocused() && ImGui::GetCurrentContext()->NavVisible;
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
