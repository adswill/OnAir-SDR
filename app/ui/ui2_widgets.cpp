// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (C) 2026 Maciej Malinowski (webglobepl)

// The small widgets every layout of the new interface shares: panes, the big frequency readout, the run button, the level meter,
// the volume row, splitters, tiles, modules and chips. Declarations: ui2_internal.h.
#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>
#include "panel_layout.h"
#include "freq_digits.h"
#include "ui2_internal.h"
#include "setpos_guard.h"
#include "icons.h"
#include "../state/listen_freq.h"
#include "../state/freq_model.h"
#include "dect2/source/converter.h"
#include "dect2/engine/mode_tuning.h"

namespace ui2 {

const ImVec4 kChassis(0.705f, 0.712f, 0.720f, 1.f), kSilk(0.20f, 0.21f, 0.22f, 1.f);
bool gFreqHovered = false;

void autoRange(App& a) { a.wf.fitRange(a.smooth, true); }

ImU32 u32(ImVec4 c) { return ImGui::ColorConvertFloat4ToU32(c); }

float clampPx(float v, float lo, float hi) { return std::max(lo, std::min(std::max(lo, hi), v)); }

// ---- panes -------------------------------------------------------------------------------------------------------------------------

namespace {
constexpr int kPaneHold = 60;   // frames a smaller height is kept before the pane shrinks
struct PaneRec { ImGuiID id; bool autoH; };
std::vector<PaneRec>& paneStack() { static std::vector<PaneRec> s; return s; }
}  // namespace

void beginPane(const char* id, ImVec2 size, bool autoH) {
    ImGui::PushStyleColor(ImGuiCol_Border, kEdge);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, 1.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(7 * gUi, 4 * gUi));
    const ImGuiID pid = ImGui::GetID(id);
    ImGuiStorage* st = ImGui::GetStateStorage();
    const float held = st->GetFloat(pid, 0.f);
    ImGuiChildFlags cf = ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding;
    if (autoH && held <= 0.f) cf |= ImGuiChildFlags_AutoResizeY;
    if (autoH && held > 0.f) size.y = held;
    paneStack().push_back({pid, autoH});
    ImGui::BeginChild(id, size, cf);
}

void endPane() {
    PaneRec rec{0, false};
    if (!paneStack().empty()) { rec = paneStack().back(); paneStack().pop_back(); }
    float need = 0.f;
    if (rec.autoH) {
        // a row that ends in a same-line call leaves the cursor at the row top, so the item extents count as well
        const ImGuiWindow* w = ImGui::GetCurrentWindowRead();
        const float cursorBottom = ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y;
        const float extentBottom = w->DC.CursorMaxPos.y - w->Pos.y + w->Scroll.y;
        need = std::max(cursorBottom, extentBottom) + ImGui::GetStyle().WindowPadding.y;
    }
    ui::closeCursorMove();
    ImGui::EndChild();
    if (rec.autoH) {
        ImGuiStorage* st = ImGui::GetStateStorage();
        const float held = st->GetFloat(rec.id, 0.f);
        int age = st->GetInt(rec.id + 1, 0);
        if (held <= 0.f || need > held + 0.5f) { st->SetFloat(rec.id, need); age = 0; }
        else if (need < held - 0.5f) { if (++age >= kPaneHold) { st->SetFloat(rec.id, need); age = 0; } }
        else age = 0;
        st->SetInt(rec.id + 1, age);
    }
    ImGui::PopStyleVar(3);
    ImGui::PopStyleColor();
}

// ---- flat button, text link ---------------------------------------------------------------------------------------------------------

bool flatButton(const char* label, float w, ImU32 textCol, ImU32 edgeCol) {
    const float h = ImGui::GetFrameHeight() + 4 * gUi;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool hit = ImGui::InvisibleButton(label, ImVec2(w, h));
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (hov) dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(255, 255, 255, 14));
    dl->AddRect(p, ImVec2(p.x + w, p.y + h), hov ? textCol : edgeCol, 0.f, 0, 1.f);
    const ImVec2 ts = ImGui::CalcTextSize(label, nullptr, true);
    dl->AddText(ImVec2(p.x + (w - ts.x) * 0.5f, p.y + (h - ts.y) * 0.5f), textCol, label);
    return hit;
}

bool textLink(const char* label) {
    const ImVec2 ts = ImGui::CalcTextSize(label);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool hit = ImGui::InvisibleButton(label, ts);
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddText(p, u32(hov ? kBright : kDim), label);
    if (hov) dl->AddLine(ImVec2(p.x, p.y + ts.y), ImVec2(p.x + ts.x, p.y + ts.y), u32(kBright), 1.f);
    return hit;
}

// ---- the frequency readout ------------------------------------------------------------------------------------------------------------

namespace {

struct ReadoutState {
    int keyDigit = -1;                 // the digit the keyboard works on
    ImGuiID keyOwner = 0;              // the readout that owns it
    int lastKeyFrame = -1;             // only one readout handles keys per frame (#547)
    ImVec2 keyMouse{0, 0};             // the mouse position when the keyboard was last used
    char text[32] = "";                // the editor's buffer
    ImGuiID arrowOwner = 0;
    int arrowDigit = -1;
    ImRect arrowRect[2];               // the arrow rectangles of the previous frame
    float wheelAcc = 0.f;
};
ReadoutState& RS() { static ReadoutState s; return s; }

float freqDigitsImpl(App& a, double mhz, double lo, double hi, const std::function<void(double)>& tune, float fontSize) {
    ReadoutState& S = RS();
    const ImGuiID rid = ImGui::GetID("##freqdigits");
    const ImGuiIO& io = ImGui::GetIO();
    const long long hz = std::llround(mhz * 1e6);
    const int N = fdigits::kDigits;
    ImFont* font = typo::fonts().monoBold ? typo::fonts().monoBold : a.mono;
    ImGui::PushFont(font, fontSize);
    const float cw = ImGui::CalcTextSize("0").x + 1 * gUi;
    const float ch = ImGui::GetTextLineHeight();
    const float gap = 0.45f * cw;
    char digits[32];
    snprintf(digits, sizeof digits, "%0*lld", N, hz < 0 ? 0LL : hz);
    ImDrawList* dl = ImGui::GetWindowDrawList();

    int hovered = -1;
    bool clicked = false;
    long long delta = 0;
    bool leading = true;
    const ImVec2 start = ImGui::GetCursorScreenPos();
    float x = start.x;
    ImGui::PushID(rid);
    for (int i = 0; i < N; i++) {
        const ImVec2 p(x, start.y);
        ImGui::SetCursorScreenPos(p);
        ImGui::PushID(i);
        ImGui::InvisibleButton("##d", ImVec2(cw, ch));
        ImGui::PopID();
        const bool hov = ImGui::IsItemHovered();
        if (hov) hovered = i;
        if (ImGui::IsItemClicked(0)) clicked = true, S.keyDigit = -1;
        if (hov && io.MouseWheel != 0.f) {
            const int steps = fdigits::wheelSteps(S.wheelAcc, io.MouseWheel);
            delta += (long long)steps * fdigits::placeOf(i);
            ImGui::GetIO().MouseWheel = 0.f;
        }
        const bool arrowHover = S.arrowOwner == rid && S.arrowDigit == i;
        if (hov || arrowHover) dl->AddRectFilled(p, ImVec2(p.x + cw, p.y + ch), IM_COL32(255, 255, 255, 18));
        if (leading && digits[i] != '0') leading = false;
        const bool dimZero = leading && i < N - 3;
        ImVec4 col = kBright;
        if (dimZero) col = ImVec4(kDim.x * 0.8f, kDim.y * 0.8f, kDim.z * 0.8f, kDim.w);
        const char one[2] = {digits[i], 0};
        const float gw = ImGui::CalcTextSize(one).x;
        dl->AddText(ImVec2(p.x + (cw - gw) * 0.5f, p.y), u32(col), one);
        x += cw;
        if (i < N - 1 && (N - 1 - i) % 3 == 0) {
            const float dw = ImGui::CalcTextSize(".").x;
            dl->AddText(ImVec2(x + (gap - dw) * 0.5f, p.y), u32(kDim), ".");
            x += gap;
        }
    }
    ImGui::PopID();
    const float endX = x;
    ImGui::PopFont();

    // the unit, 8 gUi right of the digits, centred vertically
    ImGui::SetCursorScreenPos(ImVec2(endX + 8 * gUi, start.y + (ch - ImGui::GetTextLineHeight()) * 0.5f));
    ImGui::AlignTextToFramePadding();
    const ImVec2 unitPos = ImGui::GetCursorScreenPos();
    ImGui::TextDisabled("%s", tr("Hz"));
    const float hzEnd = ImGui::GetItemRectMax().x;

    // the pointer on one of the arrow rectangles keeps its digit
    bool onArrow = false;
    if (S.arrowOwner == rid) for (const ImRect& r : S.arrowRect) if (r.Contains(io.MousePos)) onArrow = true;
    if (hovered < 0 && onArrow) hovered = S.arrowDigit;

    // keyboard
    const int fr = ImGui::GetFrameCount();
    const bool owns = S.keyOwner == rid && S.keyDigit >= 0;
    if (owns && (io.MousePos.x != S.keyMouse.x || io.MousePos.y != S.keyMouse.y)) { S.keyDigit = -1; }
    else if (!owns && S.keyOwner == rid) S.keyDigit = -1;
    const bool keepKb = S.keyOwner == rid && S.keyDigit >= 0;
    const int cur = keepKb ? S.keyDigit : hovered;
    if (cur >= 0 && !io.WantTextInput && !io.KeyCtrl && !io.KeyAlt && !io.KeySuper && S.lastKeyFrame != fr) {
        bool used = false;
        for (int d = 0; d <= 9 && !used; d++) {
            if (ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_0 + d), false) || ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_Keypad0 + d), false)) {
                delta += fdigits::typeDelta(hz, cur, d);
                S.keyDigit = std::min(cur + 1, N - 1);
                used = true;
            }
        }
        if (!used && ImGui::IsKeyPressed(ImGuiKey_UpArrow, true)) { delta += fdigits::placeOf(cur); S.keyDigit = cur; used = true; }
        if (!used && ImGui::IsKeyPressed(ImGuiKey_DownArrow, true)) { delta -= fdigits::placeOf(cur); S.keyDigit = cur; used = true; }
        if (!used && ImGui::IsKeyPressed(ImGuiKey_LeftArrow, true)) { S.keyDigit = std::max(cur - 1, 0); used = true; }
        if (!used && ImGui::IsKeyPressed(ImGuiKey_RightArrow, true)) { S.keyDigit = std::min(cur + 1, N - 1); used = true; }
        if (used) { S.keyOwner = rid; S.lastKeyFrame = fr; S.keyMouse = io.MousePos; }
    }
    if (S.keyOwner == rid && S.keyDigit >= 0 && hovered < 0 && !keepKb) S.keyDigit = -1;
    // mark the keyboard digit when it is not the hovered one
    if (S.keyOwner == rid && S.keyDigit >= 0 && S.keyDigit != hovered) {
        float kx = start.x;
        for (int i = 0; i < S.keyDigit; i++) { kx += cw; if ((N - 1 - i) % 3 == 0) kx += gap; }
        dl->AddRect(ImVec2(kx, start.y), ImVec2(kx + cw, start.y + ch), u32(kDim), 3 * gUi, 0, 2.f);
    }
    gFreqHovered = hovered >= 0 || (S.keyOwner == rid && S.keyDigit >= 0);

    // the editor
    if (clicked) {
        snprintf(S.text, sizeof S.text, "%.6f", mhz);
        ImGui::OpenPopup("##freqtype");
    }
    const bool editing = ImGui::IsPopupOpen("##freqtype");
    bool popupTune = false;
    double popupMhz = 0;
    if (ImGui::BeginPopup("##freqtype")) {
        ImGui::TextDisabled(tr("Frequency in MHz (%.3f to %.3f)"), lo, hi);
        if (ImGui::IsWindowAppearing()) ImGui::SetKeyboardFocusHere();
        ImGui::SetNextItemWidth(170 * gUi);
        bool enter = ImGui::InputText("##mhz", S.text, sizeof S.text,
                                      ImGuiInputTextFlags_CharsDecimal | ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll);
        ImGui::SameLine();
        if (ImGui::Button(tr("Tune"))) enter = true;
        if (enter) {
            char* e = nullptr;
            const double v = std::strtod(S.text, &e);
            if (e != S.text && v > 0) { popupTune = true; popupMhz = std::max(lo, std::min(hi, v)); }
            ImGui::CloseCurrentPopup();
        }
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    if (popupTune) tune(popupMhz);

    // the step arrows
    S.arrowRect[0] = S.arrowRect[1] = ImRect();
    if (hovered >= 0 && !editing && !clicked) {
        float dx = start.x;
        for (int i = 0; i < hovered; i++) { dx += cw; if ((N - 1 - i) % 3 == 0) dx += gap; }
        const float gTop = 0.18f * ch, gBot = 0.82f * ch;   // where the glyphs sit in the line
        const float top = start.y + std::max(0.f, std::min(gTop - 1.5f * gUi, 0.25f * ch));
        const float bot = start.y + std::max(0.75f * ch, std::min(gBot + 1.5f * gUi, ch));
        const float ah = 16 * gUi;
        const float ys[2] = {top - ah, bot};
        for (int r = 0; r < 2; r++) {
            const ImVec2 pos(dx, ys[r]);
            S.arrowRect[r] = ImRect(pos, ImVec2(pos.x + cw, pos.y + ah));
            ImGui::SetNextWindowPos(pos);
            ImGui::SetNextWindowSize(ImVec2(cw, ah));
            char wn[64];
            snprintf(wn, sizeof wn, "##fdarrow%u_%d", (unsigned)rid, r);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
            ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
            ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0, 0, 0, 0));
            ImGui::Begin(wn, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                          ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
            const bool hit = ImGui::InvisibleButton("##a", ImVec2(cw, ah));
            const bool hv = ImGui::IsItemHovered();
            ImDrawList* wd = ImGui::GetWindowDrawList();
            ImVec4 bg = kRail; bg.w = 0.92f;
            wd->AddRectFilled(pos, ImVec2(pos.x + cw, pos.y + ah), u32(bg), 3 * gUi);
            const float hw = std::min(6 * gUi, 0.3f * cw), hh = 3.5f * gUi;
            const ImVec2 c(pos.x + cw * 0.5f, pos.y + ah * 0.5f);
            const ImU32 tc = u32(hv ? kBright : kDim);
            if (r == 0) wd->AddTriangleFilled(ImVec2(c.x - hw, c.y + hh), ImVec2(c.x + hw, c.y + hh), ImVec2(c.x, c.y - hh), tc);
            else wd->AddTriangleFilled(ImVec2(c.x - hw, c.y - hh), ImVec2(c.x + hw, c.y - hh), ImVec2(c.x, c.y + hh), tc);
            if (hit) delta += (r == 0 ? 1 : -1) * fdigits::placeOf(hovered);
            ImGui::End();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar(2);
        }
        S.arrowOwner = rid;
        S.arrowDigit = hovered;
    } else if (S.arrowOwner == rid) {
        S.arrowOwner = 0;
        S.arrowDigit = -1;
    }

    // apply a step
    if (delta != 0) {
        const double nm = fdigits::applyMhz(hz, delta, lo, hi);
        if (std::fabs(nm - mhz) > 1e-9) tune(nm);
    }
    ImGui::SetCursorScreenPos(ImVec2(start.x, start.y + ch));
    ImGui::Dummy(ImVec2(0, 0));
    (void)unitPos;
    return hzEnd;
}

}  // namespace

float freqDigits(App& a, float fontSize) {
    static int showCentre = -1;
    if (showCentre < 0) showCentre = plat::prefs().getB("bigReadoutCentre", false) ? 1 : 0;
    double lo = 0.001;
    if (a.family >= 6) if (const dect2::ModeTuning* mt = dect2::modeTuning(a.family + 2)) lo = mt->minMhz;
    const double hi = dect2::kMaxTuneMhz;
    const bool centre = showCentre == 1;
    const double shown = centre ? radioCenterMhz(a) : listenMhz(a);
    std::function<void(double)> tune;
    if (!centre) tune = [&a](double v) { tuneListen(a, v); };
    else if (fileVfoActive(a)) tune = [&a](double v) { tuneFreq(a, v); };
    else tune = [&a](double v) {
        const double shift = a.engine.running() ? a.engine.decodeShiftHz() / 1e6 : 0.0;
        tuneFreq(a, v - (radioCenterMhz(a) - (a.freqMhz - shift)));   // the centre sits the mode's tune offset above the dial (#304)
    };
    const float end = freqDigitsImpl(a, shown, lo, hi, tune, fontSize);
    const bool digitHover = gFreqHovered;
    if (digitHover && ImGui::IsMouseClicked(ImGuiMouseButton_Right)) ImGui::OpenPopup("##readoutopt");
    if (ImGui::BeginPopup("##readoutopt")) {
        ImGui::TextDisabled("%s", tr("The big readout shows"));
        if (ImGui::RadioButton(tr("Listening frequency (the VFO)"), showCentre == 0)) { showCentre = 0; plat::prefs().setB("bigReadoutCentre", false); }
        if (ImGui::RadioButton(tr("Radio centre"), showCentre == 1)) { showCentre = 1; plat::prefs().setB("bigReadoutCentre", true); }
        ImGui::EndPopup();
    }
    // the small line at the right: the step, then the centre or hardware frequency
    const double centreHz = radioCenterMhz(a) * 1e6;
    double hardwareHz = centreHz;
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size() && a.devices[a.devIdx].isRadio()) {
        const dect2::Converter c = dect2::converterFromRadio(a.tune.radio);
        if (c.active && c.reachable(centreHz)) hardwareHz = c.rfToIf(centreHz);
    }
    const fmodel::Freqs f = fmodel::compute(listenMhz(a) * 1e6, 0, centreHz, hardwareHz);
    std::string line = std::string(tr("step")) + " " + fdigits::stepText(currentTuneStepHz(a));
    const std::string sec = fmodel::secondaryLine(f, centre);
    if (!sec.empty()) line += "   " + sec;
    const float fs = ImGui::GetFontSize() * 0.85f;
    ImGui::PushFont(nullptr, fs);
    const ImVec2 tp(end + 10 * gUi, ImGui::GetItemRectMin().y + 1 * gUi);
    ImGui::GetWindowDrawList()->AddText(tp, u32(T.dim), line.c_str());
    const float tw = ImGui::CalcTextSize(line.c_str()).x;
    ImGui::PopFont();
    return end + 10 * gUi + tw;
}

float freqDigitsFor(App& a, double& mhz, const std::function<void(double)>& tune, float fontSize) {
    return freqDigitsImpl(a, mhz, 0.001, dect2::kMaxTuneMhz, tune, fontSize);
}

// ---- run button -----------------------------------------------------------------------------------------------------------------------

bool runButton(bool running, float size, const char* tip) {
    const std::string id = std::string(tip ? tip : "") + "##run";
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool hit = ImGui::InvisibleButton(id.c_str(), ImVec2(size, size));
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (hov) dl->AddRectFilled(p, ImVec2(p.x + size, p.y + size), IM_COL32(255, 255, 255, 16));
    dl->AddRect(p, ImVec2(p.x + size, p.y + size), running ? u32(pal::badRed()) : u32(T.edge));
    const float m = 0.28f * size;
    if (running) dl->AddRectFilled(ImVec2(p.x + m, p.y + m), ImVec2(p.x + size - m, p.y + size - m), u32(pal::badRed()));
    else dl->AddTriangleFilled(ImVec2(p.x + m + 2 * gUi, p.y + m), ImVec2(p.x + m + 2 * gUi, p.y + size - m), ImVec2(p.x + size - m + 1 * gUi, p.y + size * 0.5f), u32(pal::okGreen()));
    if (hov) {
        if (tip && *tip) ImGui::SetTooltip(tr("%s (space)"), tip);
        else ImGui::SetTooltip("%s", running ? tr("Stop the receiver") : tr("Start the receiver"));
    }
    return hit;
}

// ---- section ----------------------------------------------------------------------------------------------------------------------

bool section(const char* title, bool openByDefault) {
    bool open;
    if (kit::tokens().devLook && pal::dev()) {
        open = kit::collapsingSection(trw(title), openByDefault);
    } else {
        ImGui::PushStyleColor(ImGuiCol_Header, ImVec4(1, 1, 1, 0.045f));
        ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
        ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.f);
        open = typo::collapsingHeader(trw(title), openByDefault ? ImGuiTreeNodeFlags_DefaultOpen : 0);
        ImGui::PopStyleVar();
        ImGui::PopStyleColor(2);
    }
    if (open) { panel::gSectionTopY = ImGui::GetCursorPosY(); panel::gSectionTopFrame = ImGui::GetFrameCount(); }
    return open;
}

// ---- level meter, volume ------------------------------------------------------------------------------------------------------

void levelMeter(App& a, float x, float y, float w) {
    const bool run = a.engine.running();
    const double db = run ? a.spec.stats.rmsDbfs : -120.0;
    const int segs = 26;
    const int lit = (int)std::lround(std::max(0.0, std::min(1.0, (db + 60.0) / 60.0)) * segs);
    const float sw = (w - (segs - 1) * 2 * gUi) / segs;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float top = y + 20 * gUi, h = 12 * gUi;
    for (int i = 0; i < segs; i++) {
        ImU32 c;
        if (i < lit) c = i >= 24 ? u32(pal::badRed()) : i >= 21 ? u32(pal::warnAmber()) : u32(ImVec4(0.62f, 0.70f, 0.64f, 1));
        else c = u32(ImVec4(0.25f, 0.26f, 0.27f, 1));
        const float sx = x + i * (sw + 2 * gUi);
        dl->AddRectFilled(ImVec2(sx, top), ImVec2(sx + sw, top + h), c);
    }
    char v[32];
    if (run) snprintf(v, sizeof v, "%.1f dBFS", db); else snprintf(v, sizeof v, "-");
    const float vw = ImGui::CalcTextSize(v).x;
    dl->AddText(ImVec2(x + w - vw, y), u32(T.text), v);
    const float room = w - vw - 8 * gUi;
    const char* cap = tr("ADC level");
    if (ImGui::CalcTextSize(cap).x > room) cap = "ADC";
    if (ImGui::CalcTextSize(cap).x <= room) dl->AddText(ImVec2(x, y), u32(T.dim), cap);
}

void volumeControl(App& a, float w) {
    const float fh = ImGui::GetFrameHeight();
    ImGui::PushID("##volctl");
    const ImVec2 p = ImGui::GetCursorScreenPos();
    if (ImGui::InvisibleButton("##mute", ImVec2(fh, fh))) {
        a.muted = !a.muted;
        a.engine.player().setMuted(a.muted);
        a.engine.dabAudio().setMuted(a.muted);
    }
    const bool hov = ImGui::IsItemHovered();
    icons::draw(a.muted ? Ic::Mute : Ic::Speaker, ImVec2(p.x + fh * 0.5f, p.y + fh * 0.5f), fh * 0.6f, u32(hov ? kBright : kDim));
    if (hov) ImGui::SetTooltip("%s", a.muted ? tr("Unmute") : tr("Mute"));
    ImGui::SameLine(0, 6 * gUi);
    float vol = a.volume * 100.f;
    ImGui::SetNextItemWidth(std::max(30 * gUi, w - 4 * fh - 18 * gUi));
    if (ImGui::SliderFloat("##vol", &vol, 0, 100, "%.0f %%")) {
        a.volume = vol / 100.f;
        a.engine.player().setVolume(a.volume);
        a.engine.dabAudio().setVolume(a.volume);
        a.engine.setWideVolume(a.volume);
    }
    if (ImGui::IsItemHovered()) {
        if (a.family != 9) ImGui::SetTooltip("%s", tr("Volume of the sound you hear (the speaker button mutes). Only modes that play sound use it."));
        else ImGui::SetTooltip("%s", tr("DMR voice is played when an AMBE+2 codec plug-in is installed (DMR panel, ? button); the volume applies to it."));
    }
    ImGui::SameLine(0, 4 * gUi);
    audioControlButton(a);
    ImGui::SameLine(0, 4 * gUi);
    audioCleanupButton(a);
    ImGui::SameLine(0, 4 * gUi);
    voiceInversionButton(a);
    ImGui::PopID();
}

// ---- splitter -------------------------------------------------------------------------------------------------------------------------

bool splitter(const char* id, bool vertical, float thick, float len, float& val, float curPx, float minPx, float maxPx, float sign, App& a) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton(id, vertical ? ImVec2(thick, len) : ImVec2(len, thick));
    const bool hov = ImGui::IsItemHovered(), act = ImGui::IsItemActive();
    bool changed = false;
    if (hov || act) {
        ImGui::SetMouseCursor(vertical ? ImGuiMouseCursor_ResizeEW : ImGuiMouseCursor_ResizeNS);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImU32 c = u32(act ? kBright : kDim);
        if (vertical) dl->AddLine(ImVec2(p.x + thick * 0.5f, p.y), ImVec2(p.x + thick * 0.5f, p.y + len), c, 2 * gUi);
        else dl->AddLine(ImVec2(p.x, p.y + thick * 0.5f), ImVec2(p.x + len, p.y + thick * 0.5f), c, 2 * gUi);
        if (hov && !act) ImGui::SetTooltip("%s", tr("Drag to resize, double click for the automatic size"));
    }
    if (hov && ImGui::IsMouseDoubleClicked(0) && val != 0.f) { val = 0.f; changed = true; }
    if (act && ImGui::IsMouseDragging(0, 0.f)) {
        const float d = vertical ? ImGui::GetIO().MouseDelta.x : ImGui::GetIO().MouseDelta.y;
        // MouseDelta is per frame, so the position comes from the pixel value the caller passed in
        const float nv = clampPx(curPx + sign * d, minPx, std::max(minPx, maxPx)) / gUi;
        if (d != 0.f && nv != val) { val = nv; changed = true; }
    }
    if (changed || ImGui::IsItemDeactivated()) savePrefs(a);
    return changed;
}

// ---- tiles, modules, chips --------------------------------------------------------------------------------------------------------------

void beginTile(const char* id, const char* title, ImVec2 size) {
    beginPane(id, size, false);
    ImGui::TextDisabled("%s", tr(title));
    ImGui::Separator();
}

void beginModule(const char* id, const char* label, ImVec2 size) {
    const char* t = tr(label);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const ImVec2 ts = ImGui::CalcTextSize(t);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddText(ImVec2(p.x + 2 * gUi, p.y), u32(kSilk), t);
    const float right = size.x > 0 ? p.x + size.x : p.x + ImGui::GetContentRegionAvail().x;
    const float ly = p.y + ts.y * 0.5f;
    dl->AddLine(ImVec2(p.x + 2 * gUi + ts.x + 8 * gUi, ly), ImVec2(right, ly), u32(ImVec4(0.45f, 0.46f, 0.47f, 1)), 1.f);
    ImGui::Dummy(ImVec2(1, ImGui::GetTextLineHeight() + 1 * gUi));
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kBg);
    beginPane(id, ImVec2(size.x, size.y > 0 ? size.y - ImGui::GetTextLineHeight() - 3 * gUi : 0.f), false);
}

void endModule() {
    endPane();
    const ImVec2 a = ImGui::GetItemRectMin(), b = ImGui::GetItemRectMax();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 c = IM_COL32(255, 255, 255, 110);
    dl->AddLine(ImVec2(a.x, b.y + 1), ImVec2(b.x + 1, b.y + 1), c, 1.f);
    dl->AddLine(ImVec2(b.x + 1, a.y), ImVec2(b.x + 1, b.y + 1), c, 1.f);
    ImGui::PopStyleColor();
}

void chip(const char* label, bool sel, bool& clicked) {
    const ImVec2 ts = ImGui::CalcTextSize(label);
    const float w = ts.x + 14 * gUi, h = ImGui::GetFrameHeight();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    clicked = ImGui::InvisibleButton(label, ImVec2(w, h));
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (sel) dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(255, 255, 255, 30));
    else if (hov) dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), IM_COL32(255, 255, 255, 14));
    dl->AddRect(p, ImVec2(p.x + w, p.y + h), u32(sel ? T.bright : T.edge));
    dl->AddText(ImVec2(p.x + 7 * gUi, p.y + (h - ts.y) * 0.5f), u32(sel ? T.bright : T.text), label);
}

}  // namespace ui2
