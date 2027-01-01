// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (C) 2026 Maciej Malinowski (webglobepl)

// The main window's small widgets: bordered panes, the big frequency digits, the run button, section headings, the level bars, the volume
// and the splitters. The shared declarations are in ui2_internal.h.
#include "kit/anim.h"
#include "kit/anim_logic.h"
#include <map>
#include <functional>
#include "panel_layout.h"
#include "freq_digits.h"
#include "ui2_internal.h"
#include "setpos_guard.h"
#include "../state/listen_freq.h"
#include "dect2/source/converter.h"
#include <cfloat>

using namespace ui2;

bool freqStepArrow(const char* id, ImGuiDir dir);   // widgets.cpp

namespace ui2 {

// set the waterfall range from the spectrum: the noise floor is the 20th percentile, the top is the strongest signal (at most 45 dB above the floor)
void autoRange(App& a) { a.wf.fitRange(a.smooth, true); }

ImU32 u32(ImVec4 c) { return ImGui::ColorConvertFloat4ToU32(c); }

// A bordered pane with square corners. autoH: grow with the contents.
// A pane with autoH is as tall as its contents. ImGui sizes it from the last frame, so a status line whose values change width (and so
// wrap onto one line more or less) made it flick between heights, a line cut off every other frame: the height it needs is kept here
// and it shrinks only after a second without the extra line.
struct PaneH { ImGuiID key; bool autoH; };

std::vector<PaneH> gPanes;

constexpr int kPaneHold = 60;   // frames

void beginPane(const char* id, ImVec2 size, bool autoH) {
    ImGui::PushStyleColor(ImGuiCol_Border, kEdge);
    // 5.5 flat look: a pane is a block of the panel grey, no outline (it is set apart by its fill); one that already has a fill keeps it
    const ImVec4 fill = ImGui::GetStyleColorVec4(ImGuiCol_ChildBg);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, fill.w > 0.f ? fill : T.rail);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 0);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 0);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(7 * gUi, 4 * gUi));
    const ImGuiID key = ImGui::GetID(id);
    const float held = autoH ? ImGui::GetStateStorage()->GetFloat(key, 0.f) : 0.f;
    if (held > 0) size.y = held;
    gPanes.push_back({key, autoH});
    ImGui::BeginChild(id, size, ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding | (autoH && held <= 0 ? ImGuiChildFlags_AutoResizeY : 0));
}

void endPane() {
    const PaneH p = gPanes.back();
    gPanes.pop_back();
    // the height of what was drawn: down to the last line, and the padding below it
    // A row that ends with SameLine (flowNext() with nothing after it: VDL4's "synthetic" with no options) leaves the cursor at the top of
    // that row, so the bottom of the drawn items counts too: else the pane shrank to its padding and the row was cut off.
    const ImGuiWindow* w = ImGui::GetCurrentWindow();
    const float bottom = std::max(ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y, w->DC.CursorMaxPos.y - w->Pos.y + w->Scroll.y);
    const float need = p.autoH ? bottom + ImGui::GetStyle().WindowPadding.y : 0.f;
    ui::closeCursorMove();   // a mode body that ends with SetCursorPos and no item: grow the pane instead of the Debug-build assert (#104)
    ImGui::EndChild();
    if (p.autoH) {
        ImGuiStorage* st = ImGui::GetStateStorage();
        const ImGuiID ageKey = p.key + 1;
        const float held = st->GetFloat(p.key, 0.f);
        const int age = st->GetInt(ageKey, 0);
        if (need > held + 0.5f || held <= 0) { st->SetFloat(p.key, need); st->SetInt(ageKey, 0); }   // grows at once
        else if (need < held - 0.5f) {                                                             // shrinks after a while
            if (age >= kPaneHold) { st->SetFloat(p.key, need); st->SetInt(ageKey, 0); } else st->SetInt(ageKey, age + 1);
        } else st->SetInt(ageKey, 0);
    }
    ImGui::PopStyleVar(3);
    ImGui::PopStyleColor(2);
}

// A flat button with a 1 px outline; returns true when clicked.
bool flatButton(const char* label, float w, ImU32 textCol, ImU32 edgeCol) {
    const ImVec2 sz(w, ImGui::GetFrameHeight() + 4 * gUi);
    const bool clicked = ImGui::InvisibleButton(label, sz);
    const bool hov = ImGui::IsItemHovered();
    const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 fill = anim::controlCol(ImGui::GetItemID(), 0, hov ? IM_COL32(255, 255, 255, 14) : 0, hov);
    if (fill & IM_COL32_A_MASK) dl->AddRectFilled(p0, p1, fill);
    dl->AddRect(p0, p1, hov ? textCol : edgeCol);
    const ImVec2 ts = ImGui::CalcTextSize(label);
    dl->AddText(ImVec2(p0.x + (sz.x - ts.x) * 0.5f, p0.y + (sz.y - ts.y) * 0.5f), textCol, label);
    return clicked;
}

// a text link: dim, brighter on hover, underlined on hover
bool textLink(const char* label) {
    const ImVec2 ts = ImGui::CalcTextSize(label);
    const bool clicked = ImGui::InvisibleButton(label, ts);
    const bool hov = ImGui::IsItemHovered();
    const ImVec2 p = ImGui::GetItemRectMin();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddText(p, u32(hov ? kBright : kDim), label);
    if (hov) dl->AddLine(ImVec2(p.x, p.y + ts.y), ImVec2(p.x + ts.x, p.y + ts.y), u32(kBright));
    return clicked;
}

// ---- Frequency readout: hover a digit to reveal its step buttons; clicking the digit opens the full-frequency editor.
// Scrolling and typing over a digit still work, as do the arrow keys (up/down step, left/right select).
bool gFreqHovered = false;   // last frame: the mouse was over the digits (the 1-9 mode keys stay off then)

float freqDigitsImpl(App& a, double& mhzRef, double lo, double hi, const std::function<void(double)>& tune, float fontSize) {
    static int kbIdx = -1;               // the digit the keyboard works on after typing or left/right (-1: the one under the mouse)
    static ImGuiID kbOwner = 0;          // which readout kbIdx belongs to: several readouts (main, TX panel) share these statics, and each one used to act on the same key press (#547: two digits per key)
    static int keyFrame = -1;            // the frame whose arrow/number keys a readout already took
    const ImGuiID myId = ImGui::GetID("##freqdigits");
    static ImVec2 kbMouse;               // where the mouse was then: moving it gives the digit back to the mouse
    static char typed[32] = "";
    long long hz = (long long)std::llround(mhzRef * 1e6);
    constexpr int kD = fdigits::kDigits;   // thirteen digits: up to 1000 GHz (10^12 Hz); the arithmetic is ui/freq_digits.h
    char buf[24];
    snprintf(buf, sizeof buf, "%013lld", hz);
    ImGui::PushFont(typo::fonts().monoBold ? typo::fonts().monoBold : a.mono, fontSize);
    const ImVec2 cs = ImGui::CalcTextSize("0");
    const float cw = cs.x + 1 * gUi, ch = cs.y;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    ImFontBaked* digitFont = ImGui::GetFontBaked();
    const bool editorOpen = ImGui::IsPopupOpen("##freqtype");
    // The step arrows float above and below the hovered digit in small windows of their own, so the readout keeps its height and a click
    // on an arrow never reaches what is under it. Moving from the digit onto an arrow keeps that digit's arrows.
    static ImGuiID arrowOwner = 0;       // the readout the arrows belong to (several readouts share these statics)
    static int arrowCol = -1;            // the digit they step
    static ImRect arrowRect[2];          // where they were drawn last frame: up, down
    const bool mineArrows = arrowOwner == myId && arrowCol >= 0;
    const bool overArrow = mineArrows && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId)
                                      && (ImGui::IsMouseHoveringRect(arrowRect[0].Min, arrowRect[0].Max, false)
                                          || ImGui::IsMouseHoveringRect(arrowRect[1].Min, arrowRect[1].Max, false));
    float x = o.x;
    long long delta = 0;
    bool leading = true, edit = false;
    int hovIdx = -1;
    // a digit that changes rolls over: up when the frequency rises, down when it falls (anim_logic.h: Roll). Each readout keeps its own.
    struct Rolls { fdigits::DigitWheel wheel; animlogic::Roll d[kD]; long long hz = 0; float dir = 1; int frame = -1000; };
    static std::map<ImGuiID, Rolls> rolls;
    Rolls& rl = rolls[myId];
    const bool freshRoll = rl.frame < anim::tick() - 2;
    if (freshRoll) rl.wheel = {};
    if (hz != rl.hz) { rl.dir = hz > rl.hz ? 1.f : -1.f; rl.hz = hz; }
    float digitX[kD], digitTop[kD], digitBottom[kD];
    for (int i = 0; i < kD; i++) {
        digitX[i] = x;
        // the glyph's own top and bottom, so the arrows sit at the digit and not at the font's line padding
        const ImFontGlyph* glyph = digitFont->FindGlyph(buf[i]);
        digitTop[i] = o.y + std::clamp(glyph->Y0 - 1.5f * gUi, 0.f, ch * 0.25f);
        digitBottom[i] = o.y + std::clamp(glyph->Y1 + 1.5f * gUi, ch * 0.75f, ch);
        ImGui::SetCursorScreenPos(ImVec2(x, o.y));
        ImGui::PushID(i);
        ImGui::InvisibleButton("##d", ImVec2(cw, ch));
        ImGui::PopID();
        const bool onDigit = ImGui::IsItemHovered();
        const bool hov = onDigit || (overArrow && i == arrowCol);
        if (onDigit && ImGui::IsItemClicked(0)) edit = true;
        if (hov) hovIdx = i;
        if (onDigit) ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);
        if (hov) dl->AddRectFilled(ImVec2(x, o.y), ImVec2(x + cw, o.y + ch), IM_COL32(255, 255, 255, 18));
        if (buf[i] != '0') leading = false;
        // leading zeros stay as faint place holders (a click on one still tunes in GHz): "0.000.522.000.000" read as a number
        const bool dim = leading && i < kD - 3;
        const ImVec4 faint(T.dim.x, T.dim.y, T.dim.z, 0.32f);
        const char c[2] = {buf[i], 0};
        const ImVec4 ink = dim ? faint : T.bright;
        const ImVec2 at(x + (cw - cs.x) * 0.5f, o.y);
        animlogic::Roll& r = rl.d[i];
        if (rl.frame != anim::tick()) r.step(buf[i], ImGui::GetIO().DeltaTime, anim::on() && !freshRoll);
        if (r.t < 1.f) {
            const float e = animlogic::easeOut(r.t), run = ch * 0.5f * rl.dir;
            const char old[2] = {r.from, 0};
            dl->PushClipRect(ImVec2(x, o.y), ImVec2(x + cw, o.y + ch), true);
            dl->AddText(ImVec2(at.x, at.y - run * e), u32(ImVec4(ink.x, ink.y, ink.z, ink.w * (1.f - e))), old);
            dl->AddText(ImVec2(at.x, at.y + run * (1.f - e)), u32(ImVec4(ink.x, ink.y, ink.z, ink.w * e)), c);
            dl->PopClipRect();
            anim::moving();
        } else dl->AddText(at, u32(ink), c);
        x += cw;
        if (i < kD - 1 && (kD - 1 - i) % 3 == 0) { dl->AddText(ImVec2(x - cs.x * 0.275f, o.y), u32(dim ? faint : T.dim), "."); x += cs.x * 0.45f; }   // the dot centred in the gap
    }
    rl.frame = anim::tick();
    if (hovIdx >= 0) { arrowOwner = myId; arrowCol = hovIdx; }
    else if (arrowOwner == myId) arrowCol = -1;
    ImGui::SetCursorScreenPos(ImVec2(x + 8 * gUi, o.y + ch * 0.5f - ImGui::GetTextLineHeight() * 0.35f));
    ImGui::PopFont();
    ImGui::AlignTextToFramePadding();
    ImGui::TextDisabled("%s", tr("Hz"));
    const float endX = ImGui::GetItemRectMax().x;
    ImGuiIO& io = ImGui::GetIO();
    const int steps = rl.wheel.steps(hovIdx, io.MouseWheel);
    if (hovIdx >= 0) {
        io.MouseWheel = 0;
        if (steps != 0) delta = (long long)steps * fdigits::placeOf(hovIdx);
    }
    if (kbOwner != myId && kbIdx >= 0 && hovIdx >= 0) kbIdx = -1;   // the mouse moved to another readout
    const bool mineKb = kbIdx >= 0 && kbOwner == myId;
    gFreqHovered = hovIdx >= 0 || (mineKb && io.MousePos.x == kbMouse.x && io.MousePos.y == kbMouse.y);
    if (mineKb && (io.MousePos.x != kbMouse.x || io.MousePos.y != kbMouse.y)) kbIdx = -1;
    const int cur = (kbIdx >= 0 && kbOwner == myId) ? kbIdx : hovIdx;
    const int frame = ImGui::GetFrameCount();
    if (cur >= 0 && keyFrame != frame && !io.WantTextInput && !io.KeyCtrl && !io.KeyAlt && !io.KeySuper) {
        keyFrame = frame;
        kbOwner = myId;
        const long long place = fdigits::placeOf(cur);
        for (int k = 0; k < 10; k++)
            if (ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_0 + k), false) || ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_Keypad0 + k), false)) {
                delta = fdigits::typeDelta(hz, cur, k);
                kbIdx = std::min(kD - 1, cur + 1); kbMouse = io.MousePos;
            }
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) delta = place;
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) delta = -place;
        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) { kbIdx = std::max(0, cur - 1); kbMouse = io.MousePos; }
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) { kbIdx = std::min(kD - 1, cur + 1); kbMouse = io.MousePos; }
        if (kbIdx >= 0 && kbOwner == myId && kbIdx != hovIdx) {   // show where the keyboard is when it is not under the mouse
            const float kx = digitX[kbIdx];
            dl->AddRect(ImVec2(kx, o.y), ImVec2(kx + cw, o.y + ch), u32(T.dim), 2.f);
        }
    }
    if (arrowOwner == myId && arrowCol >= 0 && !editorOpen && !edit) {
        const float arrowH = 16 * gUi, ax = digitX[arrowCol];
        const ImRect r[2] = {ImRect(ax, digitTop[arrowCol] - arrowH, ax + cw, digitTop[arrowCol]),
                             ImRect(ax, digitBottom[arrowCol], ax + cw, digitBottom[arrowCol] + arrowH)};
        for (int row = 0; row < 2; ++row) {
            char name[48];
            snprintf(name, sizeof name, "##freqarrow%08x_%d", (unsigned)myId, row);
            ImGui::SetNextWindowPos(r[row].Min);
            ImGui::SetNextWindowSize(r[row].GetSize());
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
            const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing
                                         | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoScrollWithMouse;
            if (ImGui::Begin(name, nullptr, flags)) {
                ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
                ImGui::InvisibleButton("##step", r[row].GetSize());
                const bool on = ImGui::IsItemHovered();
                if (on) ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);
                if (ImGui::IsItemClicked(0)) delta = row == 0 ? fdigits::placeOf(arrowCol) : -fdigits::placeOf(arrowCol);
                ImDrawList* adl = ImGui::GetWindowDrawList();
                adl->AddRectFilled(r[row].Min, r[row].Max, u32(ImVec4(kRail.x, kRail.y, kRail.z, 0.92f)), 3.f * gUi);
                const float cx = ax + cw * 0.5f, cy = (r[row].Min.y + r[row].Max.y) * 0.5f;
                const float halfW = std::min(6 * gUi, cw * 0.3f), halfH = 3.5f * gUi, dir = row == 0 ? 1.f : -1.f;
                adl->AddTriangleFilled(ImVec2(cx - halfW, cy + dir * halfH), ImVec2(cx + halfW, cy + dir * halfH), ImVec2(cx, cy - dir * halfH),
                                       u32(on ? T.bright : T.dim));
            }
            ImGui::End();
            ImGui::PopStyleVar(3);
            arrowRect[row] = r[row];
        }
    } else if (arrowOwner == myId) {
        arrowRect[0] = arrowRect[1] = ImRect();
    }
    if (edit) {
        snprintf(typed, sizeof typed, "%.6f", mhzRef);
        ImGui::OpenPopup("##freqtype");
    }
    if (ImGui::BeginPopup("##freqtype")) {
        ImGui::TextDisabled(tr("Frequency in MHz (%.3f to %.3f)"), lo, hi);
        if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
        ImGui::SetNextItemWidth(170 * gUi);
        const bool enter = ImGui::InputText("##ftext", typed, sizeof typed, ImGuiInputTextFlags_CharsDecimal | ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);
        ImGui::SameLine();
        if (enter || ImGui::Button(tr("Tune"))) {
            char* e = nullptr;
            const double v = strtod(typed, &e);
            if (e != typed && v > 0) tune(std::min(hi, std::max(lo, v)));
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (delta) {
        const double mhz = fdigits::applyMhz(hz, delta, lo, hi);
        if (std::fabs(mhz - mhzRef) > 1e-9) tune(mhz);
    }
    return endX;
}


// The big readout: the frequency being LISTENED to (SDR++), or the radio centre (right click: the choice, kept). Beside it a small line
// names the other one, and the hardware frequency when a converter moves it (freq_model.h), so the three are never confused (user report:
// an AM station on 11.710 MHz while the readout said 11.520.000, the radio centre).
float freqDigits(App& a, float fontSize) {
    const ModeTuning* mt = a.family >= 6 ? modeTuning(a.family + 2) : nullptr;
    static int showCentre = -1;
    if (showCentre < 0) showCentre = plat::prefs().getB("bigReadoutCentre", false) ? 1 : 0;
    const double centreMhz = radioCenterMhz(a);
    double shown = showCentre ? centreMhz : listenMhz(a);
    float end = freqDigitsImpl(a, shown, mt ? mt->minMhz : 0.001, dect2::kMaxTuneMhz,
                               [&a](double v) {
                                   if (!showCentre) { tuneListen(a, v); return; }
                                   if (fileVfoActive(a)) { tuneFreq(a, v); return; }   // a recording: the axis never moves, no tune offset
                                   // the readout is the radio's centre, which sits the mode's tune offset above the dial (#304): tuneFreq wants the dial, so a click
                                   // on a digit of 3.876 MHz did not make 3.886 but moved the radio by the digit plus the offset every time
                                   const double shiftMhz = a.engine.running() ? a.engine.decodeShiftHz() / 1e6 : 0.0;
                                   tuneFreq(a, v - (radioCenterMhz(a) - (a.freqMhz - shiftMhz)));
                               }, fontSize);
    const ImVec2 hzPos = ImGui::GetItemRectMin();   // the "Hz" label
    if (gFreqHovered && ImGui::IsMouseClicked(ImGuiMouseButton_Right)) ImGui::OpenPopup("##readoutopt");
    if (ImGui::BeginPopup("##readoutopt")) {
        ImGui::TextDisabled("%s", tr("The big readout shows"));
        if (ImGui::RadioButton(tr("Listening frequency (the VFO)"), showCentre == 0)) { showCentre = 0; plat::prefs().setB("bigReadoutCentre", false); }
        if (ImGui::RadioButton(tr("Radio centre"), showCentre == 1)) { showCentre = 1; plat::prefs().setB("bigReadoutCentre", true); }
        ImGui::EndPopup();
    }
    // the small line: the other frequency, and the radio's own when a converter is in the way
    double hwHz = centreMhz * 1e6;
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size() && a.devices[a.devIdx].isRadio()) {
        const dect2::Converter c = dect2::converterFromRadio(a.tune.radio);
        if (c.active && c.reachable(hwHz)) hwHz = c.rfToIf(hwHz);
    }
    const fmodel::Freqs f = fmodel::compute(listenMhz(a) * 1e6, 0, centreMhz * 1e6, hwHz);
    std::string line = fmodel::secondaryLine(f, showCentre == 1);
    {   // the tuning step the wheel and the Step keys use, in small text to the right of the readout
        const std::string st = std::string(tr("step")) + " " + fdigits::stepText(currentTuneStepHz(a));
        line = line.empty() ? st : st + "   " + line;
    }
    if (!line.empty()) {
        const ImVec2 p = hzPos;
        const float fs = ImGui::GetFontSize() * 0.85f;
        ImGui::GetWindowDrawList()->AddText(ImGui::GetFont(), fs, ImVec2(end + 10 * gUi, p.y + 1 * gUi), u32(T.dim), line.c_str());
        const float w = ImGui::GetFont()->CalcTextSizeA(fs, FLT_MAX, 0, line.c_str()).x;
        // one step down and up, in every mode: under the text beside the tall digits, after it in the lower row
        ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0, std::floor(1 * gUi)));
        const float bs = ImGui::GetFrameHeight(), gp = std::floor(3 * gUi);
        const bool under = fontSize >= 34.f;
        ImVec2 at(std::floor(end + 10 * gUi + (under ? 0.f : w + 6 * gUi)), std::floor(under ? p.y + fs + 3 * gUi : p.y + (ImGui::GetFontSize() - bs) * 0.5f));
        const char* name[2] = {tr("Down one step. Hold for a continuous change."), tr("Up one step. Hold for a continuous change.")};
        for (int i = 0; i < 2; i++) {
            ImGui::SetCursorScreenPos(ImVec2(at.x + (float)i * (bs + gp), at.y));
            if (freqStepArrow((std::string(name[i]) + (i ? "##stepup" : "##stepdn")).c_str(), i ? ImGuiDir_Right : ImGuiDir_Left)) tuneOneStep(a, i ? 1 : -1);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", name[i]);
        }
        ImGui::PopStyleVar();
        end = under ? std::max(end + 10 * gUi + w, at.x + 2 * bs + gp) : at.x + 2 * bs + gp;
    }
    return end;
}

// the same readout for any frequency (the transmitter's): `tune` gets every change
float freqDigitsFor(App& a, double& mhz, const std::function<void(double)>& tune, float fontSize) {
    return freqDigitsImpl(a, mhz, 0.001, dect2::kMaxTuneMhz, tune, fontSize);
}

// The start / stop button: a glyph and the word on a bordered key, `size` high.
bool runButton(bool running, float size, const char* tip, bool rxWord) {
    const char* word = tr(running ? "Stop" : rxWord ? "Receive" : "Start");
    const float w = std::floor(std::max(size * 68.f / 30.f, size * 0.9f + ImGui::CalcTextSize(word).x + 10 * gUi));
    const bool clicked = ImGui::InvisibleButton((std::string(tip ? tip : "") + "##run").c_str(), ImVec2(w, size));   // the tip is the name (#667)
    const bool hov = ImGui::IsItemHovered();
    const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImGuiID id = ImGui::GetItemID();
    dl->AddRectFilled(p0, p1, anim::controlCol(id, ImGui::GetColorU32(ImGuiCol_Button), ImGui::GetColorU32(ImGui::IsItemActive() ? ImGuiCol_ButtonActive : hov ? ImGuiCol_ButtonHovered : ImGuiCol_Button), hov));
    if (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible) dl->AddRect(p0, p1, u32(T.accent));   // flat: an outline only for the keyboard focus
    const float g = std::floor(5 * gUi), cy = std::floor((p0.y + p1.y) * 0.5f), x = p0.x + std::floor((w - 2 * g - 7 * gUi - ImGui::CalcTextSize(word).x) * 0.5f);
    const float stop = anim::state(id, running);   // the triangle opens into the square, and back
    const ImVec4 go = pal::okGreen();
    const ImU32 col = u32(ImVec4(go.x + (T.text.x - go.x) * stop, go.y + (T.text.y - go.y) * stop, go.z + (T.text.z - go.z) * stop, 1));
    if (stop >= 1.f) dl->AddRectFilled(ImVec2(x, cy - g), ImVec2(x + 2 * g, cy + g), col);
    else if (stop <= 0.f) dl->AddTriangleFilled(ImVec2(x, cy - g), ImVec2(x, cy + g), ImVec2(x + 1.8f * g, cy), col);
    else {
        const float rx = x + (1.8f + 0.2f * stop) * g;
        dl->AddQuadFilled(ImVec2(x, cy - g), ImVec2(rx, cy - g * stop), ImVec2(rx, cy + g * stop), ImVec2(x, cy + g), col);
    }
    dl->AddText(ImVec2(x + 2 * g + 7 * gUi, cy - std::floor(ImGui::GetFontSize() * 0.5f)), ImGui::GetColorU32(ImGuiCol_Text), word);
    if (hov) ImGui::SetTooltip(tr("%s (space)"), tip ? tip : tr(running ? "Stop the receiver" : "Start the receiver"));
    return clicked;
}

// a collapsible sidebar section; returns whether it is open
bool section(const char* title, bool openByDefault) {
    const bool open = kit::collapsingSection(trw(title), openByDefault);
    if (open) { panel::gSectionTopY = ImGui::GetCursorPosY(); panel::gSectionTopFrame = ImGui::GetFrameCount(); }
    return open;
}

// The two level bars of the control row: the signal to noise ratio of the mode's receiver, and the level at the converter with its peaks (amber:
// hot, red: the input overloads), each with its number.
void signalMeters(App& a, float x, float y, float w, float h) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    ImFont* mono = typo::fonts().mono ? typo::fonts().mono : a.mono;
    const float fs = ImGui::GetFontSize(), row = std::floor(h * 0.5f), labW = std::floor(32 * gUi), barH = std::floor(4 * gUi);
    const float valW = std::ceil(mono->CalcTextSizeA(fs, FLT_MAX, 0.f, "-100.0 dBFS").x + 6 * gUi), barW = std::max(w - labW - valW, barH);   // the longest number, and a gap between it and the bar
    float snr = 0;
    const bool run = a.engine.running(), haveSnr = run && signalSnr(a, snr);
    const SignalStats& st = a.spec.stats;
    const AdcStatus adc = classifyAdc(st.rmsDbfs, st.peak, st.clipFraction);
    char v[2][24];
    if (haveSnr) snprintf(v[0], sizeof v[0], "%.1f dB", snr); else snprintf(v[0], sizeof v[0], "-");
    if (run) snprintf(v[1], sizeof v[1], "%.1f dBFS", st.rmsDbfs); else snprintf(v[1], sizeof v[1], "-");
    const char* const lab[2] = {"SNR", "ADC"};
    kit::LevelSpec sp[2];   // SNR 0 .. 60 dB, ADC -80 .. 0 dBFS
    auto adcAt = [](float db) { return std::clamp((db + 80.f) / 80.f, 0.f, 1.f); };
    sp[0].dim = !haveSnr; sp[0].colour = T.accent;   // blue: a quality; the converter below it has the traffic light
    sp[1].dim = !run;
    sp[1].warnAt = adcAt(-11); sp[1].errorAt = adcAt(-3);
    sp[1].lowAt = adc == AdcStatus::Low || adc == AdcStatus::NoSignal ? 1.f : 0.f;
    sp[1].peak = st.peak > 0 ? adcAt(20.f * std::log10(st.peak)) : 0.f;
    sp[1].clip = run && adc == AdcStatus::Overload;
    const float part[2] = {snr / 60.f, adcAt(st.rmsDbfs)};
    const ImGuiID id[2] = {ImGui::GetID("##snrbar"), ImGui::GetID("##adcbar")};
    for (int i = 0; i < 2; i++) {
        const float ry = y + i * row, ty = ry + std::floor((row - fs) * 0.5f), by = ry + std::floor((row - barH) * 0.5f);
        dl->AddText(ImVec2(x, ty), u32(T.dim), lab[i]);
        kit::levelBar(dl, id[i], ImVec2(x + labW, by), ImVec2(barW, barH), part[i], sp[i]);
        dl->AddText(mono, fs, ImVec2(x + w - mono->CalcTextSizeA(fs, FLT_MAX, 0.f, v[i]).x, ty), u32(sp[i].clip ? pal::badRed() : sp[i].dim ? T.dim : T.text), v[i]);
    }
    if (ImGui::IsWindowHovered() && ImGui::IsMouseHoveringRect(ImVec2(x, y), ImVec2(x + w, y + h)))
        ImGui::SetTooltip("%s\n%s", tr("SNR: how far the signal stands above the noise, as this mode's receiver measures it. ADC: the level at the radio's converter; keep it below about -3 dBFS (less gain), above that the input overloads."),
                          tr("The bright mark holds the highest level for a second. ADC: grey is weak, amber is hot, a red end means it clipped."));
}

void volumeControl(App& a, float w, bool record) {
    if (iconFlat(a.muted ? Ic::Mute : Ic::Speaker, tr(a.muted ? "Unmute" : "Mute"), false, true)) {
        a.muted = !a.muted;
        a.engine.player().setMuted(a.muted); a.engine.dabAudio().setMuted(a.muted);
    }
    ImGui::SameLine(0, 6 * gUi);
    // the speaker, the slider, the sound button and the record button all fit in w: the slider takes what is left
    const float buttons = 3 * ImGui::GetFrameHeight() + 14 * gUi + (record ? recordButtonWidth(a) + 4 * gUi : 0.f);
    ImGui::SetNextItemWidth(std::max(30.f * gUi, w - buttons));
    float vol = a.volume * 100.f;
    if (ImGui::SliderFloat("##vol", &vol, 0, 100, "%.0f %%")) { a.volume = vol / 100.f; a.engine.player().setVolume(a.volume); a.engine.dabAudio().setVolume(a.volume); a.engine.setWideVolume(a.volume); }
    if (ImGui::IsItemHovered() && a.family != 9) ImGui::SetTooltip("%s", tr("Volume of the sound you hear (the speaker button mutes). Only modes that play sound use it."));   // #761: the slider had no tooltip
    if (ImGui::IsItemHovered() && a.family == 9) ImGui::SetTooltip("%s", tr("DMR voice is played when an AMBE+2 codec plug-in is installed (DMR panel, ? button); the volume applies to it."));
    ImGui::SameLine(0, 4 * gUi);
    // hear the tuned signal itself in any mode (FT8, pagers, data): the monitor; its demodulator and outputs are in the sound pop-up's Listen tab
    if (a.engine.remote()) {   // an OnAir server: no IQ here for the monitor to demodulate, and the server's own is always on for its listeners
        ImGui::BeginDisabled();
        iconFlat(Ic::Wave, "##monremote", false, true);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("The OnAir server plays the signal itself. This switch is for a radio on this computer."));
    } else if (iconFlat(Ic::Wave, a.monOn ? tr("Stop hearing the signal") : tr("Hear the signal"), a.monOn, true)) audioMonitorToggle(a);
    ImGui::SameLine(0, 4 * gUi);
    audioControlButton(a);
    if (record) { ImGui::SameLine(0, 4 * gUi); recordButton(a); }
}

// ---- draggable splitters between the fixed panels: sizes are kept in unscaled points (0 = automatic), a double click puts the automatic size back
// sign -1: the value is the size of the panel to the right of / below the bar
bool splitter(const char* id, bool vertical, float thick, float len, float& val, float curPx, float minPx, float maxPx, float sign, App& a) {
    ImGui::InvisibleButton(id, vertical ? ImVec2(thick, len) : ImVec2(len, thick));
    const bool hov = ImGui::IsItemHovered(), act = ImGui::IsItemActive();
    if (hov || act) ImGui::SetMouseCursor(vertical ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
    const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax();
    if (hov || act) {
        const float m = vertical ? (p0.x + p1.x) * 0.5f : (p0.y + p1.y) * 0.5f;
        ImGui::GetWindowDrawList()->AddRectFilled(vertical ? ImVec2(m - 1 * gUi, p0.y) : ImVec2(p0.x, m - 1 * gUi), vertical ? ImVec2(m + 1 * gUi, p1.y) : ImVec2(p1.x, m + 1 * gUi), u32(act ? kBright : kDim));
        if (hov && !act) ImGui::SetTooltip("%s", tr("Drag to resize, double click for the automatic size"));
    }
    bool changed = false;
    if (hov && ImGui::IsMouseDoubleClicked(0)) { if (val != 0) { val = 0; changed = true; } }
    else if (act && ImGui::IsMouseDragging(0, 0)) {
        const float d = vertical ? ImGui::GetIO().MouseDelta.x : ImGui::GetIO().MouseDelta.y;
        if (d != 0) { val = std::max(minPx, std::min(std::max(minPx, maxPx), curPx + sign * d)) / gUi; changed = true; }
    }
    if (ImGui::IsItemDeactivated() || changed) savePrefs(a);
    return changed;
}

float clampPx(float v, float lo, float hi) { return std::max(lo, std::min(std::max(lo, hi), v)); }

// a small toggle: "TX = RX"
void chip(const char* label, bool sel, bool& clicked) {
    const ImVec2 ts = ImGui::CalcTextSize(label);
    const ImVec2 sz(ts.x + 14 * gUi, ImGui::GetFrameHeight());
    clicked = ImGui::InvisibleButton(label, sz);
    const bool hov = ImGui::IsItemHovered();
    const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (sel) dl->AddRectFilled(p0, p1, IM_COL32(255, 255, 255, 30));
    else if (hov) dl->AddRectFilled(p0, p1, IM_COL32(255, 255, 255, 14));
    dl->AddRect(p0, p1, u32(sel ? T.bright : T.edge));
    dl->AddText(ImVec2(p0.x + 7 * gUi, p0.y + (sz.y - ts.y) * 0.5f), u32(sel ? T.bright : T.text), label);
}

}  // namespace ui2
