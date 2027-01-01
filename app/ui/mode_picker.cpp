// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The mode list: a drop-down under the mode button of the control row, with a search field, the groups on the left and the modes in two plain
// columns (docs/MODE-PICKER.md). With the touch interface, or in a narrow window, it fills the window with larger tiles. The logic (filter, layout, keys, radio fit) is in mode_picker_logic.h and is unit-tested.
#include "dect2/ease/ease.h"
#include "../app.h"
#include "../i18n/i18n.h"
#include "dect2/engine/mode_tuning.h"
#include "mode_picker_logic.h"
#include "mode_visibility.h"
#include "scale.h"
#include <cfloat>
#include <cstring>
#include <string_view>
#include "input_map.h"
#include "ui_drive.h"
#include "icons.h"
#include "kit/kit.h"
#include "typography.h"

namespace {

using namespace modepick;

struct State {
    bool want = false, open = false;
    char q[48] = "";
    int tab = TabAll, group = -1;
    uint32_t tags = 0;
    bool showHidden = false;
    int focus = 0;                 // flat index over the tiles drawn
    bool menu = false;             // "Put on key" is open over a row: the arrows, Enter and letters are not for the list
    bool kbd = false;              // the keyboard moved the focus (show it, show the card)
    bool scrollTo = false, focusActive = false, focusSearch = false;
    float scroll = 0;
    int hoverFlat = -1;
    double hoverT = 0;
    std::vector<int> lastSizes, lastFlat;   // last frame's layout, for the keys
    int lastCols = 1;
    ImVec2 anchor;                 // the bottom left corner of the mode button, where the drop-down opens
    int anchorFrame = -100;
};
State S;
bool gDevKeepQuery = false;   // the DECT2_MODEPICK test hook sets the search text before the window opens

std::string trimTo(std::string_view text, float maxW, ImFont* font = nullptr) {
    if (text.empty() || maxW <= 0) return {};
    if (!font) font = ImGui::GetFont();
    const float size = ImGui::GetFontSize();
    const char* begin = text.data();
    const char* end = begin + text.size();
    if (font->CalcTextSizeA(size, FLT_MAX, 0.f, begin, end).x <= maxW) return std::string(text);
    const float dots = font->CalcTextSizeA(size, FLT_MAX, 0.f, "..").x;
    if (dots > maxW) return {};
    const char* cut = begin;
    // ImGui stops at a UTF-8 character boundary, using the font that will draw the row.
    font->CalcTextSizeA(size, maxW - dots, 0.f, begin, end, &cut);
    return std::string(begin, cut) + "..";
}

// Keep full lines above the badge strip. Fit the final line with the same
// UTF-8-aware truncation as a compact row.
void drawDescription(ImDrawList* dl, ImVec2 pos, ImU32 colour, std::string_view text, float width, float bottom) {
    if (text.empty() || width <= 0) return;
    ImFont* font = ImGui::GetFont();
    const float size = ImGui::GetFontSize();
    const char* line = text.data();
    const char* end = line + text.size();
    while (line < end && pos.y + size <= bottom) {
        if (pos.y + 2 * size > bottom) {
            dl->AddText(pos, colour, trimTo(std::string_view(line, end), width).c_str());
            break;
        }
        const char* next = font->CalcWordWrapPosition(size, line, end, width);
        if (next <= line || (next < end && ((unsigned char)*next & 0xc0) == 0x80)) break;
        dl->AddText(pos, colour, line, next);
        line = next;
        while (line < end && (*line == ' ' || *line == '\t')) ++line;
        pos.y += size;
    }
}

void drawStar(ImDrawList* dl, ImVec2 c, float r, bool on, ImU32 col) {
    ImVec2 pt[10];
    for (int i = 0; i < 10; i++) {
        const float ang = -1.5708f + i * 0.62832f, rr = (i & 1) ? r * 0.42f : r;
        pt[i] = ImVec2(c.x + cosf(ang) * rr, c.y + sinf(ang) * rr);
    }
    if (on) {
        ImVec2 mid[5];
        for (int i = 0; i < 5; i++) mid[i] = pt[i * 2 + 1];
        dl->AddConvexPolyFilled(mid, 5, col);
        for (int i = 0; i < 5; i++) dl->AddTriangleFilled(pt[i * 2], pt[(i * 2 + 9) % 10], pt[i * 2 + 1], col);
    }
    dl->AddPolyline(pt, 10, col, ImDrawFlags_Closed, 1.2f * gUi);
}

void badge(ImDrawList* dl, ImVec2& right, float y, const char* txt, ImU32 col) {   // drawn right to left
    const ImVec2 ts = ImGui::CalcTextSize(txt);
    const float pad = 3 * gUi, h = ts.y + 1 * gUi;
    const ImVec2 a(right.x - ts.x - 2 * pad, y - h), b(right.x, y);
    dl->AddRectFilled(a, b, (col & 0x00FFFFFF) | 0x38000000, 3 * gUi);
    dl->AddText(ImVec2(a.x + pad, a.y + 0.5f * gUi), col, txt);
    right.x = a.x - 3 * gUi;
}

std::vector<std::string> recentOf(const App& a) { return recentParse(a.modeRecent); }

void closeIt() { S.open = false; ImGui::CloseCurrentPopup(); }

void pick(App& a, const ModeDef& m, bool keep) {
    selectMode(a, m.family, m.subId);
    if (!keep) closeIt();
}

void toggleFav(App& a, const ModeDef& m) {
    std::set<std::string> f = modevis::parseList(a.modeFavs);
    if (!f.erase(m.name)) f.insert(m.name);
    a.modeFavs = modevis::joinList(f);
    modeVisibilitySync(a);
    savePrefs(a);
}

void card(const App& a, const ModeDef& m, const ModeFit& fit, float conf, bool detected) {
    ImGui::BeginTooltip();
    ImGui::PushTextWrapPos(380 * gUi);
    ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(kGroupCols[m.group]), "%s", m.name);
    ImGui::SameLine(); ImGui::TextDisabled("%s", groupLabel(m.group));
    if (m.sub && *m.sub) ImGui::TextUnformatted(tr(m.sub));
    if (m.blurb && *m.blurb && (!m.sub || std::strcmp(m.sub, m.blurb) != 0)) ImGui::TextUnformatted(tr(m.blurb));
    if (const dect2::ModeTuning* t = dect2::modeTuning(m.family + 2)) {
        ImGui::Spacing();
        ImGui::TextDisabled("%s %.4g MHz   %s %.3g Msps   %s %.3g MHz", tr("Starts at"), t->defMhz, tr("Rate"), t->sampleRate / 1e6, tr("Width"), t->bandwidthMhz);
    }
    std::string needs;
    auto add = [&](bool on, const char* s) { if (on) { if (!needs.empty()) needs += ", "; needs += tr(s); } };
    add(m.needs & NDish, "a dish with an LNA"); add(m.needs & NActiveAnt, "an active antenna"); add(m.needs & NCable, "a cable feed");
    add(m.needs & NWideRadio, "a radio with a wide sample rate"); add(m.needs & NPlugin, "a plugin"); add(m.needs & NCodec, "a voice codec you install");
    if (!needs.empty()) ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.45f, 1), "%s: %s", tr("Needs"), needs.c_str());
    if (const std::string use = radioUseLine(a, m); !use.empty()) ImGui::TextColored(ImVec4(0.55f, 0.85f, 0.6f, 1), "%s: %s", tr("Uses"), use.c_str());
    if (!fit.ok) ImGui::TextColored(ImVec4(0.95f, 0.55f, 0.45f, 1), "%s: %s. %s", tr("Your radio"), tr(fit.reason.c_str()), tr("You can still pick it."));
    if (!fit.antenna.empty()) ImGui::TextDisabled("%s", tr(fit.antenna.c_str()));
    if (!fit.note.empty()) ImGui::TextColored(ImVec4(0.95f, 0.78f, 0.45f, 1), "%s. %s", tr(fit.note.c_str()), tr("You can still pick it."));
    if (m.name && dect2::ease::modeNotUsedIn(m.name, plat::prefs().getS("locCountry", ""))) ImGui::TextDisabled("%s", tr("Not used in your region, for recordings or travel"));
    if (detected) ImGui::TextColored(ImVec4(0.45f, 0.9f, 0.5f, 1), "%s (%.0f%%)", tr("Signal detected"), conf * 100);
    const std::string cr = modeCreditsLine(m.name);
    if (!cr.empty()) ImGui::TextDisabled("%s", cr.c_str() + 2);
    ImGui::PopTextWrapPos();
    ImGui::EndTooltip();
    (void)a;
}

struct Sec { std::string title; ImU32 col; std::vector<int> idx; };

}  // namespace

void modeRecordRecent(App& a, int family, const char* subId) {
    for (const auto& m : allModes()) {
        if (m.family != family) continue;
        if (subId ? (m.subId && !strcmp(m.subId, subId)) : (m.subId == nullptr)) {
            std::vector<std::string> r = recentOf(a);
            recentPush(r, m.name);
            a.modeRecent = recentJoin(r);
            return;
        }
    }
}

void modePickerOpen(App&) { S.want = true; }

// the two "what a mode change keeps" options: the Mode Browser, and the small arrow beside every Modes button (#894, #868)
static void modeKeepChecks(bool row) {
    bool keep = plat::prefs().getB("modeKeepFreq", false);
    if (ImGui::Checkbox(tr("Keep frequency"), &keep)) plat::prefs().setB("modeKeepFreq", keep);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Picking a mode leaves the radio on the frequency it is on now (Shift-click does this for one pick)"));
    if (row) ImGui::SameLine();
    bool radio = plat::prefs().getB("modeKeepRadio", false);
    if (ImGui::Checkbox(tr("Keep radio"), &radio)) plat::prefs().setB("modeKeepRadio", radio);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Picking a mode keeps the radio you chose: OnAir SDR does not switch to another one (useful when another program uses one of your radios)"));
}

// The mode button: the name of the current mode and a down arrow; a click opens the list under it.
void modePickerButtonSized(App& a, const char* id, float w);   // also in ui2_internal.h
void modePickerButton(App& a, const char* id) { modePickerButtonSized(a, id, std::floor(170 * gUi)); }

void modePickerButtonSized(App& a, const char* id, float w) {
    const ModeDef* cur = &kModes[0];
    for (int i = 0; i < kNumModes; i++) if (modeSelected(a, kModes[i])) cur = &kModes[i];
    const float h = ImGui::GetFrameHeight(), pad = std::floor(9 * gUi), tri = std::floor(4 * gUi);
    const ImVec2 p = ImGui::GetCursorScreenPos(), p1(p.x + w, p.y + h);
    if (ImGui::InvisibleButton((std::string(cur->name) + "###modebtn" + id).c_str(), ImVec2(w, h))) modePickerOpen(a);
    const bool hov = ImGui::IsItemHovered();
    if (hov) ImGui::SetTooltip("%s", tr("Choose a mode (M)"));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, p1, ImGui::GetColorU32(ImGui::IsItemActive() || S.open ? ImGuiCol_ButtonActive : hov ? ImGuiCol_ButtonHovered : ImGuiCol_Button));
    dl->AddRect(p, p1, ImGui::GetColorU32(ImGuiCol_Border));
    const std::string name = trimTo(cur->name, w - 2 * pad - 3 * tri);
    dl->AddText(ImVec2(p.x + pad, p.y + std::floor((h - ImGui::GetFontSize()) * 0.5f)), ImGui::GetColorU32(ImGuiCol_Text), name.c_str());
    const ImVec2 c(p1.x - pad - tri, std::floor(p.y + h * 0.5f));
    dl->AddTriangleFilled(ImVec2(c.x - tri, c.y - tri * 0.6f), ImVec2(c.x + tri, c.y - tri * 0.6f), ImVec2(c.x, c.y + tri * 0.7f), ImGui::GetColorU32(ImGuiCol_TextDisabled));
    if (!S.open) { S.anchor = ImVec2(p.x, p1.y); S.anchorFrame = ImGui::GetFrameCount(); }
}

void modePicker(App& a) {
    ImGuiIO& io = ImGui::GetIO();
    modeInfoFill();
    if (!S.open && !S.want && inputmap::pressed(inputmap::Action::ModePicker)
        && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
    { S.want = true; io.InputQueueCharacters.resize(0); }   // the M that opened it must not land in the search box
    {   // dev/test only: DECT2_MODEPICK="tab=3,group=2,q=adsb,hidden=1,tags=2" opens the window on frame 3 of a hidden --shot run
        static const char* env = getenv("DECT2_MODEPICK");
        static int frame = 0;
        if (env && ++frame == 3) {
            std::string e = env;
            auto val = [&](const char* k) { size_t p = e.find(std::string(k) + "="); if (p == std::string::npos) return std::string(); p += strlen(k) + 1; size_t q = e.find(',', p); return e.substr(p, q == std::string::npos ? q : q - p); };
            S.want = true;
            S.tab = val("tab").empty() ? 0 : atoi(val("tab").c_str());
            S.group = val("group").empty() ? -1 : atoi(val("group").c_str());
            S.tags = (uint32_t)atoi(val("tags").c_str());
            S.showHidden = val("hidden") == "1";
            snprintf(S.q, sizeof S.q, "%s", val("q").c_str());
            gDevKeepQuery = true;
        }
    }
    static const char* kTitle = "###modepicker";
    const std::string title = std::string(tr("Choose a mode")) + kTitle;
    if (S.want) {
        S.want = false;
        ImGui::OpenPopup(kTitle);
        S.open = true; S.focusSearch = true; S.focusActive = true; S.kbd = false;
        if (!gDevKeepQuery) S.q[0] = 0;
        gDevKeepQuery = false;
    }
    if (!S.open && !ImGui::IsPopupOpen(kTitle)) return;

    const ImVec2 disp = io.DisplaySize;
    const float railW = std::floor(214 * gUi);   // the groups, left of the list ("Weather sats - low rate" and its count were cut at 188)
    const bool phone = a.touchUi || disp.x < 700 * gUi;
    const bool big = plat::prefs().getI("modePickerStyle", 0) == 1;   // the large window with the mode cards instead of the list under the button
    const bool full = phone || big;
    const ImVec2 sz = phone ? disp : big ? ImVec2(std::floor(std::min(disp.x, std::max(disp.x * 0.8f, 640 * gUi))), std::floor(std::min(disp.y, std::max(disp.y * 0.8f, 420 * gUi)))) : ImVec2(std::floor(std::min(disp.x - 16 * gUi, 920 * gUi)), std::floor(std::min(disp.y - 16 * gUi, 360 * gUi)));
    bool openFlag = true;
    if (!full) {   // under the mode button (opened by its key where there is no button: at the top of the window)
        const bool at = ImGui::GetFrameCount() - S.anchorFrame < 100000 && S.anchorFrame >= 0;
        const ImVec2 want = at ? S.anchor : ImVec2((disp.x - sz.x) * 0.5f, 80 * gUi);
        ImGui::SetNextWindowPos(ImVec2(std::clamp(want.x, 0.f, std::max(0.f, disp.x - sz.x)), std::clamp(want.y, 0.f, std::max(0.f, disp.y - sz.y))), ImGuiCond_Always);
        ImGui::SetNextWindowSizeConstraints(sz, sz);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(1, 1));
        const bool shown = ImGui::BeginPopup(kTitle, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PopStyleVar();
        if (!shown) { S.open = false; return; }
    } else {
    ImGui::SetNextWindowSize(sz, ImGuiCond_Always);
    ImGui::SetNextWindowPos(phone ? ImVec2(0, 0) : ImVec2(std::floor((disp.x - sz.x) * 0.5f), std::floor((disp.y - sz.y) * 0.5f)), ImGuiCond_Always);
    if (!ImGui::BeginPopupModal(title.c_str(), &openFlag, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings)) { S.open = false; return; }
    if (!openFlag) { closeIt(); ImGui::EndPopup(); return; }
    }
    S.open = true;

    // ---- items: one per mode-table row, same order ----
    static std::vector<Item> items;
    static std::vector<std::string> baseText, baseHead, baseDesc;
    static int baseN = 0;
    if (baseN != kNumModes) {
        baseText.assign((size_t)kNumModes, std::string());
        baseHead.assign((size_t)kNumModes, std::string());
        baseDesc.assign((size_t)kNumModes, std::string());
        for (int i = 0; i < kNumModes; i++) {
            const ModeDef& m = kModes[i];
            auto z = [](const char* t) { return std::string(t ? t : ""); };
            baseHead[i] = lower(z(m.name) + " " + z(m.sub) + " " + (m.sub ? z(tr(m.sub)) : std::string()) + " " + z(m.keys) + " " + squash(z(m.name) + z(m.sub)));
            baseDesc[i] = lower(z(m.blurb) + " " + z(kGroupNames[m.group]));
            baseText[i] = lower(z(m.name) + " " + z(m.sub) + " " + (m.sub ? z(tr(m.sub)) : std::string()) + " " + z(m.blurb) + " " + z(m.keys) + " " + z(kGroupNames[m.group]) + " " + squash(z(m.name) + z(m.sub)));   // "adsb" finds "ADS-B"
        }
        baseN = kNumModes;
    }
    const std::set<std::string> favs = modevis::parseList(a.modeFavs);
    items.resize((size_t)kNumModes);
    // "Only my region": modes used only in other countries than the one set in the setup count as hidden (Show hidden or a search lists them)
    const bool onlyMyRegion = plat::prefs().getB("modesOnlyMyRegion", false);
    const std::string myCountry = plat::prefs().getS("locCountry", "");
    for (int i = 0; i < kNumModes; i++) {
        const ModeDef& m = kModes[i];
        Item& it = items[i];
        if (it.name != m.name || it.text != baseText[i] || it.head != baseHead[i] || it.desc != baseDesc[i]) {   // the same strings every frame: no copies, the search scores kept
            it.name = m.name; it.text = baseText[i]; it.head = baseHead[i]; it.desc = baseDesc[i]; it.scoredOk = false;
        }
        it.groupIdx = m.group; it.tags = m.tags;
        it.active = modeSelected(a, m); it.hidden = modeHiddenNow(a, m) || (onlyMyRegion && !myCountry.empty() && m.name && dect2::ease::modeNotUsedIn(m.name, myCountry)); it.fav = favs.count(m.name) > 0; it.fits = modeFit(a, m).ok;
    }
    const std::vector<std::string> recent = recentOf(a);
    Query q;
    q.text = S.q; q.tab = S.tab; q.tags = S.tags; q.showHidden = S.showHidden; q.group = S.group; q.recent = &recent;

    // ---- header: search, show hidden ----
    bool searchActive = false;
    const auto onlyRegionCheck = [] {
        bool only = plat::prefs().getB("modesOnlyMyRegion", false);
        if (ImGui::Checkbox(tr("Only my region"), &only)) plat::prefs().setB("modesOnlyMyRegion", only);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Hide the modes that are used only in other countries than the one in the setup (for example DTMB or DVB-T2 when you are in North America). Show hidden lists them again."));
    };
    const auto tagChips = [&](float right) {
        for (int t = 0; t < kNumTags; t++) {
            const char* nm = tr(tagName(t));
            const float w = ImGui::CalcTextSize(nm).x + 16 * gUi;
            if (t && ImGui::GetItemRectMax().x + 4 * gUi + w < right) ImGui::SameLine(0, 4 * gUi);   // else the chip starts a new row
            const bool on = (S.tags >> t) & 1;
            const bool dim = !on && countWithTag(items, q, t) == 0;
            ImGui::PushStyleVar(ImGuiStyleVar_Alpha, dim ? 0.4f : 1.f);
            ImGui::PushStyleColor(ImGuiCol_Button, on ? ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive) : ImVec4(0, 0, 0, 0.0f));
            ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 1.f);
            char lbl[64]; snprintf(lbl, sizeof lbl, "%s##chip%d", nm, t);
            if (ImGui::SmallButton(lbl)) S.tags ^= (1u << t);
            ImGui::PopStyleVar(2);
            ImGui::PopStyleColor();
        }
    };
    // Capture both sides of Combo: Enter can close the child popup on this frame.
    const bool hadChildPopup = ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId);
    const int rowText = clampRowText(plat::prefs().getI(kRowTextPref, RowBoth));
    const auto rowTextCombo = [&](float width, bool showLabel) {
        int cur = rowText;
        const char* labels[3] = {tr("Title and subtitle"), tr("Title only"), tr("Subtitle only")};
        if (showLabel) ImGui::TextUnformatted(tr("Mode list: title and subtitle"));
        if (width > 0) ImGui::SetNextItemWidth(width);
        if (ImGui::Combo("##mprowtext", &cur, labels, 3)) plat::prefs().setI(kRowTextPref, clampRowText(cur));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Each row of the mode list shows the mode name and a short description. Both (default), only the title, or only the subtitle. Long text is cut with an ellipsis; hover a row to read all of it."));
    };
    if (!full) {   // the search field from edge to edge, the rarely used filters behind one button
        const float rowH = std::floor(30 * gUi);
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(9 * gUi, std::floor((rowH - ImGui::GetFontSize()) * 0.5f)));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.f);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
        const bool filtered = S.tags || S.showHidden || S.tab == TabFit || onlyMyRegion || rowText != RowBoth || plat::prefs().getB("modeKeepFreq", false) || plat::prefs().getB("modeKeepRadio", false);
        const float optW = std::floor(ImGui::CalcTextSize(tr("Options")).x + 18 * gUi);
        ImGui::SetNextItemWidth(sz.x - 2 - optW);
        if (S.focusSearch) { ImGui::SetKeyboardFocusHere(); S.focusSearch = false; }
        ImGui::InputTextWithHint("##mpq", tr("Search: ft8, 1090, pager"), S.q, sizeof S.q, ImGuiInputTextFlags_EscapeClearsAll);
        searchActive = ImGui::IsItemActive();
        ImGui::SameLine(0, 0);
        if (filtered) ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_CheckMark));
        if (ImGui::Button((std::string(tr("Options")) + "##mpopt").c_str(), ImVec2(optW, rowH))) ImGui::OpenPopup("##mpoptions");
        if (filtered) ImGui::PopStyleColor();
        ImGui::PopStyleVar(3);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10 * gUi, 8 * gUi));
        ImGui::SetNextWindowSizeConstraints(ImVec2(300 * gUi, 0), ImVec2(380 * gUi, 600 * gUi));
        if (ImGui::BeginPopup("##mpoptions")) {
            modeKeepChecks(false);
            ImGui::Separator();
            bool fitOnly = S.tab == TabFit;
            if (ImGui::Checkbox(tr("Compatible with my radio"), &fitOnly)) S.tab = fitOnly ? TabFit : TabAll;
            onlyRegionCheck();
            ImGui::Checkbox(tr("Show hidden"), &S.showHidden);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("List the modes you hid in Modes shown (a search finds them anyway)"));
            if (ImGui::Button(tr("Modes shown..."))) { a.modeVisOpen = true; closeIt(); }
            if (ImGui::Button(tr("Use the large window"))) plat::prefs().setI("modePickerStyle", 1);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Choose modes in a large window with a card for each mode, as before, instead of this list"));
            ImGui::Separator();
            rowTextCombo(240 * gUi, true);
            ImGui::Separator();
            tagChips(ImGui::GetWindowPos().x + 370 * gUi);
            ImGui::EndPopup();
        }
        ImGui::PopStyleVar();
        if (!S.open) { ImGui::CloseCurrentPopup(); ImGui::EndPopup(); return; }
    } else {
    ImGui::AlignTextToFramePadding();
    // widths measured, so the row never runs past the dialog in any language: the second checkbox drops to its own line when it does not fit
    const float cbW1 = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(tr("Show hidden")).x;
    const float cbW2 = ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(tr("Only my region")).x;
    const float hgap = 12 * gUi, hAvail = ImGui::GetContentRegionAvail().x;
    const float sp = ImGui::GetStyle().ItemSpacing.x;
    const bool oneRow = hAvail - cbW1 - cbW2 - 2 * hgap - 2 * sp >= 220 * gUi;   // both boxes beside a search field of a usable width, else the second one wraps
    ImGui::SetNextItemWidth(std::max(120.f * gUi, hAvail - cbW1 - hgap - sp - (oneRow ? cbW2 + hgap + sp : 0.f)));
    if (S.focusSearch) { ImGui::SetKeyboardFocusHere(); S.focusSearch = false; }
    ImGui::InputTextWithHint("##mpq", tr("search: FT8, LoRa, APRS, 1090..."), S.q, sizeof S.q, ImGuiInputTextFlags_EscapeClearsAll);
    searchActive = ImGui::IsItemActive();
    ImGui::SameLine(0, hgap);
    ImGui::Checkbox(tr("Show hidden"), &S.showHidden);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("List the modes you hid in Modes shown (a search finds them anyway)"));
    {
        const bool fits = ImGui::GetItemRectMax().x + hgap + cbW2 <= ImGui::GetWindowPos().x + ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x;
        if (fits) ImGui::SameLine(0, hgap);
        onlyRegionCheck();
    }
    {   // #651: choose the decoder for the signal you are on, without the radio jumping to the mode's usual frequency; #868: nor to another radio
        modeKeepChecks(true);
    }
    if (!phone) {   // back to the list under the mode button
        ImGui::SameLine(0, 12 * gUi);
        if (ImGui::SmallButton(tr("Use the list"))) plat::prefs().setI("modePickerStyle", 0);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Choose modes in a list under the mode button instead of this window"));
    }
    {
        const float comboW = 170 * gUi;
        if (ImGui::GetItemRectMax().x + 12 * gUi + comboW <= ImGui::GetWindowPos().x + ImGui::GetWindowWidth() - ImGui::GetStyle().WindowPadding.x)
            ImGui::SameLine(0, 12 * gUi);
        rowTextCombo(std::min(comboW, ImGui::GetContentRegionAvail().x), false);
    }

    // ---- tabs ----
    Query qn = q; qn.tab = TabAll; qn.tags = 0;   // counts for the tab labels: everything but the tab and the chips
    int nAll = 0, nFav = 0, nRecent = 0, nFit = 0;
    for (const Item& it : items) if (passes(it, qn)) { nAll++; nFav += it.fav; nRecent += inTab(it, TabRecent, q); nFit += it.fits; }
    const int counts[kNumTabs] = {nAll, nFav, nRecent, nFit};
    const char* const tabNames[kNumTabs] = {N_("All"), N_("Favourites"), N_("Recent"), N_("Compatible with my radio")};
    for (int t = 0; t < kNumTabs; t++) {
        if (t) ImGui::SameLine(0, 4 * gUi);
        const bool on = S.tab == t;
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        char lbl[96]; snprintf(lbl, sizeof lbl, "%s (%d)###mptab%d", tr(tabNames[t]), counts[t], t);
        if (ImGui::Button(lbl)) S.tab = t;
        if (on) ImGui::PopStyleColor();
    }

    // ---- tag chips ----
    tagChips(ImGui::GetWindowPos().x + ImGui::GetWindowWidth() - 20 * gUi);
    }
    q.tags = S.tags; q.tab = S.tab;

    // ---- body ----
    const float footH = 2 * ImGui::GetTextLineHeightWithSpacing() + 6 * gUi;
    const float bodyH = full ? std::max(80.f * gUi, ImGui::GetContentRegionAvail().y - footH) : sz.y - 2 - std::floor(30 * gUi);
    std::vector<int> groupCount(kNumGroups, 0);
    {
        Query qg = q; qg.group = -1;
        for (int i = 0; i < kNumModes; i++) if (passes(items[i], qg) && inTab(items[i], q.tab, q)) groupCount[items[i].groupIdx]++;
    }
    int total = 0;
    for (int c : groupCount) total += c;
    const float rowH24 = std::floor(24 * gUi);
    if (!full) {   // the groups: plain 24 px rows with their counts
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::BeginChild("##mprail", ImVec2(railW, bodyH));
        ImGui::PopStyleVar();
        const kit::Tokens& k = kit::tokens();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const auto row = [&](const char* id, const char* text, int n, bool on) {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const float w = ImGui::GetContentRegionAvail().x;
            const bool hit = ImGui::InvisibleButton((std::string(text) + id).c_str(), ImVec2(w, rowH24));
            if (on || ImGui::IsItemHovered()) dl->AddRectFilled(p, ImVec2(p.x + w, p.y + rowH24), kit::u32(on ? k.bg3 : k.bg2));
            char c[16]; snprintf(c, sizeof c, "%d", n);
            const float ty = p.y + std::floor((rowH24 - ImGui::GetFontSize()) * 0.5f), cw = ImGui::CalcTextSize(c).x;
            dl->AddText(ImVec2(p.x + 9 * gUi, ty), kit::u32(on ? k.text : k.textDim), trimTo(text, w - cw - 26 * gUi).c_str());
            dl->AddText(ImVec2(p.x + w - cw - 8 * gUi, ty), kit::u32(k.textDim), c);
            return hit;
        };
        int nFav = 0, nRecent = 0;
        for (const Item& it : items) { nFav += it.fav; nRecent += inTab(it, TabRecent, q); }
        const bool plain = S.tab == TabAll || S.tab == TabFit;
        const int base = S.tab == TabFit ? TabFit : TabAll;
        if (row("##railall", tr("All modes"), plain ? total : kNumModes, plain && S.group < 0)) { S.tab = base; S.group = -1; S.scroll = 0; }
        // #977: always there, empty too, so the mode favourites are found (the star at the top bar bookmarks a frequency, not a mode)
        if (row("##railfav", tr("Favourites"), nFav, S.tab == TabFav)) { S.tab = TabFav; S.group = -1; S.scroll = 0; }
        if (nRecent && row("##railrec", tr("Recent"), nRecent, S.tab == TabRecent)) { S.tab = TabRecent; S.group = -1; S.scroll = 0; }
        for (int g = 0; g < kNumGroups; g++) {
            if (plain && !groupCount[g] && S.group != g) continue;
            char id[24]; snprintf(id, sizeof id, "##rail%d", g);
            int n = groupCount[g];
            if (!plain) { n = 0; for (const Item& it : items) n += it.groupIdx == g && !it.hidden; }
            if (row(id, groupLabel(g), n, plain && S.group == g)) { S.tab = base; S.group = g; S.scroll = 0; }
        }
        ImGui::EndChild();
        ImGui::SameLine(0, 0);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddLine(p, ImVec2(p.x, p.y + bodyH), ImGui::GetColorU32(ImGuiCol_Border));
        ImGui::SetCursorScreenPos(ImVec2(p.x + 1, p.y));
        ImGui::PopStyleVar();
        q.tab = S.tab;
    } else {   // narrow / touch: the families as a strip of chips above the grid
        ImGui::BeginChild("##mpstrip", ImVec2(0, 34 * gUi), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
        char lbl[96];
        snprintf(lbl, sizeof lbl, "%s (%d)##stripall", tr("All"), total);
        if (ImGui::Selectable(lbl, S.group < 0, 0, ImVec2(ImGui::CalcTextSize(lbl).x, 0))) S.group = -1;
        for (int g = 0; g < kNumGroups; g++) {
            if (!groupCount[g] && S.group != g) continue;
            ImGui::SameLine(0, 10 * gUi);
            snprintf(lbl, sizeof lbl, "%s (%d)##strip%d", groupLabel(g), groupCount[g], g);
            if (ImGui::Selectable(lbl, S.group == g, 0, ImVec2(ImGui::CalcTextSize(lbl).x, 0))) S.group = S.group == g ? -1 : g;
        }
        ImGui::EndChild();
    }

    // the sections of the grid
    q.group = S.group;
    std::vector<int> vis = filter(items, q);
    const std::string homeCountry = plat::prefs().getS("locCountry", "");   // modes used only elsewhere sort last in their group, never hidden
    auto elsewhere = [&](int x) { return kModes[x].name && dect2::ease::modeNotUsedIn(kModes[x].name, homeCountry); };
    const bool ranked = !q.text.empty() && q.tab != TabRecent;   // a search lists the best matches first, in one section
    if (q.tab != TabRecent && !ranked) std::stable_sort(vis.begin(), vis.end(), [&](int x, int y) { if (items[x].groupIdx != items[y].groupIdx) return items[x].groupIdx < items[y].groupIdx; return (int)elsewhere(x) < (int)elsewhere(y); });
    std::vector<Sec> secs;
    std::vector<float> conf((size_t)kNumModes, 0.f);
    std::vector<char> detected((size_t)kNumModes, 0);
    if (gModeSignalHint) {
        Sec d{tr("Detected"), IM_COL32(110, 220, 130, 255), {}};
        for (int i : vis) { float c = 0; if (gModeSignalHint(kModes[i], &c)) { detected[i] = 1; conf[i] = c; d.idx.push_back(i); } }
        if (!d.idx.empty()) secs.push_back(d);
    }
    if (q.tab == TabRecent) {
        Sec r{tr("Recent"), IM_COL32(150, 162, 178, 255), {}};
        for (int i : vis) if (!detected[i]) r.idx.push_back(i);
        if (!r.idx.empty()) secs.push_back(r);
    } else if (ranked) {
        Sec r{tr("Best matches"), IM_COL32(150, 162, 178, 255), {}};
        for (int i : vis) if (!detected[i]) r.idx.push_back(i);
        if (!r.idx.empty()) secs.push_back(r);
    } else {
        for (int i : vis) {
            if (detected[i]) continue;
            if (secs.empty() || secs.back().title != groupLabel(items[i].groupIdx) || secs.back().col != kGroupCols[items[i].groupIdx])
                secs.push_back({groupLabel(items[i].groupIdx), kGroupCols[items[i].groupIdx], {}});
            secs.back().idx.push_back(i);
        }
    }
    std::vector<int> flat, sizes;
    for (const Sec& s : secs) { sizes.push_back((int)s.idx.size()); flat.insert(flat.end(), s.idx.begin(), s.idx.end()); }

    // ---- keys (the layout of last frame) ----
    if (S.focusActive) {
        for (int k = 0; k < (int)flat.size(); k++) if (items[flat[k]].active) { S.focus = k; S.scrollTo = true; break; }
        S.focusActive = false;
    }
    S.focus = flat.empty() ? 0 : std::clamp(S.focus, 0, (int)flat.size() - 1);
    const bool keyMenu = S.menu;   // as of the last frame
    S.menu = false;
    if (!keyMenu && !hadChildPopup && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)) {
        auto go = [&](Move m) { S.focus = moveFocus(sizes, S.lastCols, S.focus, m); S.kbd = true; S.scrollTo = true; };
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) go(Down);
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) go(Up);
        if (ImGui::IsKeyPressed(ImGuiKey_PageDown)) go(PageDown);
        if (ImGui::IsKeyPressed(ImGuiKey_PageUp)) go(PageUp);
        if (!searchActive) {
            if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) go(Right);
            if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) go(Left);
            if (ImGui::IsKeyPressed(ImGuiKey_Home)) go(Home);
            if (ImGui::IsKeyPressed(ImGuiKey_End)) go(End);
            if (ImGui::IsKeyPressed(ImGuiKey_Slash, false)) S.focusSearch = true;
            else if (S.kbd && !flat.empty() && ImGui::IsKeyPressed(ImGuiKey_F, false)) toggleFav(a, kModes[flat[S.focus]]);
            else if (io.InputQueueCharacters.Size > 0 && !io.KeyCtrl && !io.KeySuper) {   // typing starts a search
                for (ImWchar c : io.InputQueueCharacters) if (c > 32 && c < 127 && strlen(S.q) + 1 < sizeof S.q) { size_t n = strlen(S.q); S.q[n] = (char)c; S.q[n + 1] = 0; }
                S.focusSearch = true; S.kbd = false;
            }
        }
        if (!flat.empty() && (ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false))) {
            pick(a, kModes[flat[S.focus]], io.KeyShift || io.KeyCtrl);
            if (!S.open) { ImGui::EndPopup(); return; }
        }
    }

    // ---- the rows of the drop-down: the name and one line about it, in two columns ----
    if (!full) {
        const kit::Tokens& k = kit::tokens();
        const float listW = sz.x - 3 - railW;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
        ImGui::BeginChild("##mpgrid", ImVec2(listW, bodyH));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const int cols = S.lastCols = 2;
        const float colW = std::floor((listW - ImGui::GetStyle().ScrollbarSize) / cols), pad = std::floor(9 * gUi), sr = 5 * gUi;
        ImFont* medium = typo::fonts().medium ? typo::fonts().medium : ImGui::GetFont();
        const float fs = ImGui::GetFontSize();
        // the name column as wide as the longest name shown (146 px cut "STL link (studio-to-transm..."), at most 60 % of the column
        float nameW = std::floor(146 * gUi);
        for (const Sec& s : secs) for (int mi : s.idx) nameW = std::max(nameW, medium->CalcTextSizeA(fs, FLT_MAX, 0.f, kModes[mi].name).x + 10 * gUi);
        nameW = std::floor(std::min(nameW, colW * 0.6f));
        int flatI = 0, hoveredFlat = -1;
        for (const Sec& s : secs) {
            if (secs.size() > 1 || S.group < 0) {
                const ImVec2 hp = ImGui::GetCursorScreenPos();
                dl->AddText(ImVec2(hp.x + pad, hp.y + std::floor((rowH24 - fs) * 0.5f)), kit::u32(k.textDim), s.title.c_str());
                dl->AddLine(ImVec2(hp.x, hp.y + rowH24 - 1), ImVec2(hp.x + listW, hp.y + rowH24 - 1), kit::u32(k.border));
                ImGui::Dummy(ImVec2(listW - ImGui::GetStyle().ScrollbarSize, rowH24));
            }
            for (int j = 0; j < (int)s.idx.size() && S.open; j++, flatI++) {
                const int mi = s.idx[j];
                const ModeDef& m = kModes[mi];
                const Item& it = items[mi];
                if (j % cols) ImGui::SameLine(0, 0);
                ImGui::PushID(mi);
                const ImVec2 p = ImGui::GetCursorScreenPos(), p1(p.x + colW, p.y + rowH24);
                const bool clicked = ImGui::InvisibleButton("##t", ImVec2(colW, rowH24));
                uidrive::tagMode(mi);
                const bool hov = ImGui::IsItemHovered(), kfocus = S.kbd && flatI == S.focus;
                const ImVec2 starC(p1.x - 12 * gUi, p.y + rowH24 * 0.5f);
                const bool onStar = hov && std::fabs(io.MousePos.x - starC.x) < 10 * gUi;
                if (S.scrollTo && flatI == S.focus) { ImGui::SetScrollHereY(0.5f); S.scrollTo = false; }
                if (hov) hoveredFlat = flatI;
                if (ImGui::IsItemVisible() || hov || kfocus) {
                    const ModeFit fit = modeFit(a, m);
                    if (it.active) dl->AddRectFilled(p, p1, ImGui::GetColorU32(ImGuiCol_Header));
                    else if (hov || kfocus) dl->AddRectFilled(p, p1, kit::u32(k.bg2));
                    if (kfocus) dl->AddRect(p, p1, kit::u32(k.accent));
                    const float ty = p.y + std::floor((rowH24 - fs) * 0.5f);
                    const bool off = !fit.ok || it.hidden;   // the radio cannot receive it, or it is hidden: still pickable
                    const auto labels = rowLabels(rowText, m.name, m.sub, m.blurb);
                    const float rightLim = p1.x - 24 * gUi;
                    float dx = p.x + pad;
                    if (rowText == RowBoth) {
                        dl->AddText(medium, fs, ImVec2(dx, ty), kit::u32(off ? k.textDim : k.text), trimTo(m.name, nameW - 4 * gUi, medium).c_str());
                        dx += nameW;
                    }
                    if (detected[mi]) { dl->AddCircleFilled(ImVec2(dx + 4 * gUi, p.y + rowH24 * 0.5f), 3.5f * gUi, kit::u32(k.ok)); dx += 13 * gUi; }
                    if (rowText != RowBoth && labels.title)
                        dl->AddText(medium, fs, ImVec2(dx, ty), kit::u32(off ? k.textDim : k.text), trimTo(labels.title, rightLim - dx, medium).c_str());
                    else if (labels.subtitle)
                        dl->AddText(ImVec2(dx, ty), kit::u32(off || rowText == RowBoth ? k.textDim : k.text), trimTo(tr(labels.subtitle), rightLim - dx).c_str());
                    // #970: a favourite's star is yellow (it looked like the empty one); the empty star under the pointer stays grey
                    if (it.fav || hov) drawStar(dl, starC, sr, it.fav, it.fav ? IM_COL32(240, 200, 70, 255) : kit::u32(onStar ? k.text : k.textDim));
                    const bool showCard = (hov ? S.hoverFlat == flatI : kfocus) && ImGui::GetTime() - S.hoverT > 0.6;
                    if (showCard && !onStar) card(a, m, fit, conf[mi], detected[mi]);
                }
                if (clicked) { if (onStar) toggleFav(a, m); else pick(a, m, io.KeyShift || io.KeyCtrl); }
                if (modeKeyMenu(a, m, hov)) S.menu = true;
                ImGui::PopID();
            }
        }
        if (hoveredFlat != S.hoverFlat) { S.hoverFlat = hoveredFlat; S.hoverT = ImGui::GetTime(); }
        if (io.MouseDelta.x != 0 || io.MouseDelta.y != 0) S.kbd = false;
        if (flat.empty()) {
            ImGui::SetCursorPos(ImVec2(pad, pad));
            ImGui::PushTextWrapPos(listW - pad);
            ImGui::TextDisabled("%s", tr("No mode matches. Clear the search or the filters."));
            ImGui::PopTextWrapPos();
        }
        S.lastSizes = sizes; S.lastFlat = flat;
        ImGui::EndChild();
        ImGui::PopStyleVar(2);
        ImGui::EndPopup();
        return;
    }

    // ---- the grid ----
    ImGui::BeginChild("##mpgrid", ImVec2(0, bodyH), ImGuiChildFlags_Borders);
    if (S.scroll > 0 && ImGui::GetScrollY() == 0 && ImGui::IsWindowAppearing()) ImGui::SetScrollY(S.scroll);
    const bool touch = a.touchUi;
    const float gap = (touch ? 12.f : 8.f) * gUi;
    const float tileH = modeTileHeight(touch, gUi, ImGui::GetTextLineHeight(), gap);
    const Cols cols = columns(ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ScrollbarSize, gap, 150 * gUi, 220 * gUi);
    S.lastCols = cols.n;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(gap, gap));
    int flatI = 0, hoveredFlat = -1;
    for (const Sec& s : secs) {
        ImGui::Spacing();
        const ImVec2 hp = ImGui::GetCursorScreenPos();
        dl->AddRectFilled(hp, ImVec2(hp.x + 4 * gUi, hp.y + ImGui::GetTextLineHeight()), s.col);
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + 10 * gUi);
        ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(s.col), "%s  (%d)", s.title.c_str(), (int)s.idx.size());
        for (int k = 0; k < (int)s.idx.size(); k++, flatI++) {
            const int mi = s.idx[k];
            const ModeDef& m = kModes[mi];
            const Item& it = items[mi];
            if (k % cols.n) ImGui::SameLine(0, gap);
            ImGui::PushID(mi);
            const ImVec2 p = ImGui::GetCursorScreenPos(), size(cols.tileW, tileH);
            const bool clicked = ImGui::InvisibleButton("##t", size);
            uidrive::tagMode(mi);
            const bool hov = ImGui::IsItemHovered();
            const ImVec2 mp = io.MousePos;
            const float sr = 8 * gUi;
            const ImVec2 starC(p.x + size.x - 12 * gUi, p.y + 12 * gUi);
            const bool onStar = hov && fabsf(mp.x - starC.x) < sr + 3 * gUi && fabsf(mp.y - starC.y) < sr + 3 * gUi;
            const bool kfocus = S.kbd && flatI == S.focus;
            const ModeFit fit = modeFit(a, m);
            const float alpha = fit.ok ? 1.f : 0.55f;
            ImVec4 bgc = ImGui::GetStyleColorVec4(ImGuiCol_FrameBg);
            if (hov || kfocus) { bgc.x += 0.07f; bgc.y += 0.07f; bgc.z += 0.07f; }
            dl->AddRectFilled(p, ImVec2(p.x + size.x, p.y + size.y), ImGui::ColorConvertFloat4ToU32(bgc), 5 * gUi);
            const ImU32 gc = kGroupCols[m.group];
            dl->AddRectFilled(p, ImVec2(p.x + 4 * gUi, p.y + size.y), (gc & 0x00FFFFFF) | ((ImU32)(alpha * 255) << 24), 3 * gUi, ImDrawFlags_RoundCornersLeft);
            if (it.active) dl->AddRect(p, ImVec2(p.x + size.x, p.y + size.y), ImGui::ColorConvertFloat4ToU32(m.accent), 5 * gUi, 0, 2 * gUi);
            else if (kfocus) dl->AddRect(p, ImVec2(p.x + size.x, p.y + size.y), IM_COL32(230, 230, 240, 220), 5 * gUi, 0, 1.5f * gUi);
            else if (hov) dl->AddRect(p, ImVec2(p.x + size.x, p.y + size.y), (gc & 0x00FFFFFF) | 0xA0000000, 5 * gUi);
            const float tx = p.x + 12 * gUi, tw = size.x - 12 * gUi - 24 * gUi;
            ImVec4 tc = ImGui::GetStyleColorVec4(ImGuiCol_Text); tc.w *= alpha;
            ImVec4 dc = ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled); dc.w *= alpha;
            dl->PushClipRect(p, ImVec2(p.x + size.x, p.y + size.y), true);
            const auto labels = rowLabels(rowText, m.name, m.sub, m.blurb);
            const bool regionNote = m.name && dect2::ease::modeNotUsedIn(m.name, homeCountry);
            const bool wrapSubtitle = !labels.title && fit.ok && !regionNote;
            const float marks = (it.active ? 16.f : 0.f) + (detected[mi] ? 13.f : 0.f);
            const char* heading = labels.title ? labels.title : tr(labels.subtitle);
            const std::string nm = trimTo(heading, tw - marks * gUi);
            if (!wrapSubtitle) dl->AddText(ImVec2(tx, p.y + 6 * gUi), ImGui::ColorConvertFloat4ToU32(tc), nm.c_str());
            const float nw = wrapSubtitle ? tw - marks * gUi : ImGui::CalcTextSize(nm.c_str()).x;
            if (it.active) {   // a check mark after the name
                const ImVec2 c(tx + nw + 8 * gUi, p.y + 6 * gUi + ImGui::GetTextLineHeight() * 0.55f);
                const ImVec2 ck[3] = {ImVec2(c.x - 4 * gUi, c.y), ImVec2(c.x - 1 * gUi, c.y + 3 * gUi), ImVec2(c.x + 4 * gUi, c.y - 4 * gUi)};
                dl->AddPolyline(ck, 3, ImGui::ColorConvertFloat4ToU32(m.accent), 0, 2 * gUi);
            }
            if (detected[mi]) dl->AddCircleFilled(ImVec2(tx + nw + (it.active ? 24 : 8) * gUi, p.y + 6 * gUi + ImGui::GetTextLineHeight() * 0.5f), 3.5f * gUi, IM_COL32(90, 220, 120, 255));
            const bool hiddenBadge = it.hidden || (q.showHidden && modeHiddenNow(a, m));
            const bool badges = hiddenBadge || (m.needs & NPlugin) || m.isNew || detected[mi] || modeCodecMissing(m);
            const float bottom = p.y + size.y - 6 * gUi - (badges ? ImGui::GetTextLineHeight() + 1 * gUi : 0);
            const float ly = p.y + 6 * gUi + ImGui::GetTextLineHeightWithSpacing();
            if (!fit.ok) {   // a padlock and the reason
                const ImU32 lc = ImGui::ColorConvertFloat4ToU32(dc);
                dl->AddRectFilled(ImVec2(tx, ly + 5 * gUi), ImVec2(tx + 8 * gUi, ly + 11 * gUi), lc, 1.5f * gUi);
                dl->AddRect(ImVec2(tx + 1.5f * gUi, ly + 1 * gUi), ImVec2(tx + 6.5f * gUi, ly + 6 * gUi), lc, 2 * gUi, 0, 1.2f * gUi);
                dl->PushClipRect(ImVec2(tx + 12 * gUi, ly), ImVec2(tx + tw, std::min(bottom, ly + 2 * ImGui::GetTextLineHeight() + 1 * gUi)), true);
                dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), ImVec2(tx + 12 * gUi, ly), ImGui::ColorConvertFloat4ToU32(dc), tr(fit.reason.c_str()), nullptr, tw - 12 * gUi);
                dl->PopClipRect();
            } else if (regionNote) {   // what the row is for here, in place of its subtitle
                dl->PushClipRect(ImVec2(tx, ly), ImVec2(tx + tw, std::min(bottom, ly + 2 * ImGui::GetTextLineHeight() + 1 * gUi)), true);
                dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), ImVec2(tx, ly), ImGui::ColorConvertFloat4ToU32(dc), tr("Not used in your region, for recordings or travel"), nullptr, tw);
                dl->PopClipRect();
            } else if (labels.subtitle) {
                const float top = wrapSubtitle ? p.y + 6 * gUi : ly;
                const float lines = wrapSubtitle ? 3.f : 2.f;
                const float ww = tw - (wrapSubtitle ? marks * gUi : 0);
                drawDescription(dl, ImVec2(tx, top), ImGui::ColorConvertFloat4ToU32(wrapSubtitle ? tc : dc),
                                tr(labels.subtitle), ww, std::min(bottom, top + lines * ImGui::GetTextLineHeight() + 1 * gUi));
            }
            ImVec2 br(p.x + size.x - 6 * gUi, p.y + size.y - 5 * gUi);
            if (hiddenBadge) badge(dl, br, br.y, tr("hidden"), IM_COL32(170, 170, 180, 255));
            if (m.needs & NPlugin) badge(dl, br, br.y, "PLUGIN", IM_COL32(150, 170, 240, 255));
            if (modeCodecMissing(m)) badge(dl, br, br.y, "CODEC", IM_COL32(240, 170, 90, 255));
            if (m.isNew) badge(dl, br, br.y, "NEW", IM_COL32(110, 220, 130, 255));
            if (detected[mi]) badge(dl, br, br.y, tr("Signal detected"), IM_COL32(110, 220, 130, 255));
            drawStar(dl, starC, sr, it.fav, onStar ? IM_COL32(255, 220, 90, 255) : it.fav ? IM_COL32(240, 200, 70, 255) : IM_COL32(150, 150, 160, hov ? 200 : 110));
            dl->PopClipRect();
            if (S.scrollTo && flatI == S.focus) { ImGui::SetScrollHereY(0.5f); S.scrollTo = false; }
            if (hov) hoveredFlat = flatI;
            if (clicked) {
                if (onStar) toggleFav(a, m);
                else { pick(a, m, io.KeyShift || io.KeyCtrl); }
            }
            const bool showCard = hov ? (hoveredFlat == flatI && S.hoverFlat == flatI && ImGui::GetTime() - S.hoverT > 0.35) : (kfocus && ImGui::GetTime() - S.hoverT > 0.35);
            if (showCard && S.open) card(a, m, fit, conf[mi], detected[mi]);
            if (modeKeyMenu(a, m, hov)) S.menu = true;
            ImGui::PopID();
            if (!S.open) break;
        }
        if (!S.open) break;
    }
    ImGui::PopStyleVar();
    if (hoveredFlat != S.hoverFlat) { S.hoverFlat = hoveredFlat; S.hoverT = ImGui::GetTime(); }
    if (io.MouseDelta.x != 0 || io.MouseDelta.y != 0) S.kbd = false;
    if (flat.empty()) {
        const char* msg = q.tab == TabFav ? tr("No favourites yet. Click the star on a mode (or press F on the highlighted one).")
                        : q.tab == TabRecent ? tr("Modes you pick appear here.")
                        : tr("No mode matches. Clear the search or the filters.");
        ImGui::Spacing(); ImGui::TextDisabled("%s", tr(msg));
        // the chips narrow the list (every lit chip must match): two of them can leave nothing, so offer a way out
        if (S.tags && (S.tags & (S.tags - 1)) && ImGui::SmallButton(tr("Clear"))) S.tags = 0;
    }
    if (S.open) S.scroll = ImGui::GetScrollY();
    S.lastSizes = sizes; S.lastFlat = flat;
    ImGui::EndChild();

    // ---- footer ----
    ImGui::Spacing();
    ImGui::TextDisabled("%s", tr("Click = pick, Shift-click = keep open, arrows move, Enter picks, F = favourite, Esc closes"));
    const int shownFlat = hoveredFlat >= 0 ? hoveredFlat : (S.kbd ? S.focus : -1);
    if (shownFlat >= 0 && shownFlat < (int)flat.size()) {
        const ModeDef& m = kModes[flat[shownFlat]];
        const std::string line = std::string(m.name) + ": " + (m.tip ? m.tip : "");
        ImGui::TextUnformatted(trimTo(line, ImGui::GetContentRegionAvail().x).c_str());
    } else ImGui::TextDisabled("%d %s", (int)flat.size(), tr("modes shown"));
    ImGui::EndPopup();
}
