// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The main window (docs/UI-LAYOUT.md): the menu row, the control row, the receiver tabs, then the settings on the left, the spectrum and
// waterfall in the middle and the mode's data on the right, and the status line. This file holds the entry point drawShell2() and the
// body; the rows are in ui2_shell.cpp, the small widgets in ui2_widgets.cpp, the colours in palette_data.h and ui2_theme.cpp.
#include "ui2_internal.h"
#include "input_map.h"
#include "stage_logic.h"
#include "kit/kit.h"
#include "../general/general_panels.h"
#include "../canvas/canvas.h"
#include "../state/receivers.h"
#include "../tv/hbbtv_ui.h"

using namespace ui2;

float gContentOverflow = 0;   // how far the receiver body could scroll in the last frame, in pixels
static int gRoomAsked = -10;   // the frame in which a tab last asked for height
void tabsWantRoom() { gRoomAsked = ImGui::GetFrameCount(); }
bool tabsWantedRoom() { return ImGui::GetFrameCount() - gRoomAsked <= 1; }
static int gStageFrame = -10;  // the frame in which the picture was last above the spectrum
bool stageActive() { return ImGui::GetFrameCount() == gStageFrame; }
void stageSwitch(App& a) {
    if (ImGui::Checkbox(tr("Picture above the spectrum##stage"), &a.stageOn)) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Show the received picture large in the middle, with the spectrum and waterfall under it. Off: the picture is in this tab."));
}

namespace ui2 {

// ---- the stage: the received picture above the spectrum and waterfall, large and with both in view (stage_logic.h)
enum class StageKind { None, Video, Analog };
static StageKind stageKind(App& a) {
    if (!a.stageOn || a.popOut || a.videoOnly) return StageKind::None;
    if (a.rx.standard == 9 || a.rx.standard == 102) return a.engine.running() && analogHasPicture(a) ? StageKind::Analog : StageKind::None;
    const ModeUi* mu = modeUi(a.family);
    if (a.family == 209 || a.fmMode || (mu && !mu->stream) || !a.video.has()) return StageKind::None;   // Internet TV has a screen of its own
    const Player& pl = a.engine.player();
    if (pl.selected() < 0 && !(a.dabMode && a.engine.running())) return StageKind::None;                // the texture outlives the programme it came from
    return pl.stats().hasVideo ? StageKind::Video : StageKind::None;
}

static void stagePicture(App& a, StageKind kind, float h) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0, 0, 0, 1));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::BeginChild("##stage", ImVec2(0, h), 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    ImGui::PopStyleColor();
    const ImVec2 at = ImGui::GetCursorPos(), box = ImGui::GetContentRegionAvail();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    static ImDrawListSplitter layers;   // the two buttons take the mouse before the picture under them, and are drawn over it
    layers.Split(dl, 2);
    bool overButtons = false;
    if (ImGui::IsWindowHovered()) {
        layers.SetCurrentChannel(dl, 1);
        const float b = std::floor(kit::px(kit::tokens().controlH)), m = std::floor(6 * gUi);
        const ImVec2 p(at.x + box.x - 2 * b - m, at.y + m), o = ImGui::GetWindowPos();
        dl->AddRectFilled(ImVec2(o.x + p.x - 2 * gUi, o.y + p.y - 2 * gUi), ImVec2(o.x + p.x + 2 * b + 2 * gUi, o.y + p.y + b + 2 * gUi), IM_COL32(18, 19, 21, 215));
        ImGui::SetCursorPos(p);
        if (kit::iconButton("##stagefull", Ic::Fullscreen, tr("Full screen (Esc to leave)"), false)) { a.videoOnly = true; if (!glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
        overButtons |= ImGui::IsItemHovered();
        ImGui::SetCursorPos(ImVec2(p.x + b, p.y));
        if (kit::iconButton("##stageoff", Ic::Right, tr("Move the picture into the tab on the right"), false)) { a.stageOn = false; savePrefs(a); }
        overButtons |= ImGui::IsItemHovered();
        ImGui::SetCursorPos(at);
    }
    layers.SetCurrentChannel(dl, 0);
    if (kind == StageKind::Video) {
        a.video.draw(box);
        hbbtv::pictureShown(a, box);
        if (ImGui::IsWindowHovered() && !overButtons && ImGui::IsMouseDoubleClicked(0)) { a.videoOnly = true; if (!glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
        if (!a.dabMode && ImGui::IsWindowHovered() && !ImGui::GetIO().WantTextInput) tvPictureKeys(a);
    } else analogStage(a, box);   // it has its own double click
    layers.Merge(dl);
    ImGui::EndChild();
}

// The mode's data, its tabs and its list, one under the other: the right column of the receiver, or the content of its own window (#1052)
static void decoderSide(App& a, float colW, float availH, float gap, bool folded) {
    ImGui::BeginGroup();
    const float top = ImGui::GetCursorPosY();
    dataPanel(a, folded);
    const float colH = availH - (ImGui::GetCursorPosY() - top);
    ImGuiStorage* stg = ImGui::GetStateStorage();
    const ImGuiID kEmpty = ImGui::GetID(("##rcvListEmpty" + std::to_string(a.family)).c_str());
    const ImGuiID kShown = ImGui::GetID(("##rcvListShown" + std::to_string(a.family)).c_str());
    const bool listEmpty = stg->GetBool(kEmpty, false);   // measured: this mode's list is only a note, so the tabs take the column
    float listH = std::floor(std::max(150.f * gUi, std::min(colH * 0.45f, colH - 220.f * gUi)));
    if (tabsWantedRoom()) listH = std::floor(std::max(110.f * gUi, colH * 0.22f));   // the TV player: the picture gets the height, the list a strip
    if (a.splitBottom > 0) listH = clampPx(a.splitBottom * gUi, 110 * gUi, colH - gap - 200 * gUi);
    const float tabsH = std::max(60.f * gUi, listEmpty ? colH : colH - listH - 2 * gap);   // the spacing under the tabs and the divider
    beginPane("##right2", ImVec2(0, tabsH));
    decoderColumn(a);
    endPane();
    const float emptyLimit = ImGui::GetTextLineHeightWithSpacing() * 3.2f + 10 * gUi;
    if (listEmpty) {   // drawn out of sight to learn when the list has something to show
        a.tgMin[TgRight] = a.tgMax[TgRight] = ImVec2(0, 0);
        const ImVec2 p = ImGui::GetCursorScreenPos();
        // the probe takes no room: as an item of listH under a column already as tall as the body, it made the screen scroll by
        // its height and left an empty band at the bottom (5.4, Analog TV and every mode with an empty list)
        ImGuiWindow* win = ImGui::GetCurrentWindow();
        const ImVec2 keepPos = win->DC.CursorPos, keepMax = win->DC.CursorMaxPos, keepLine = win->DC.CursorPosPrevLine;
        ImGui::PushClipRect(p, p, false);
        ImGui::BeginChild("##rcvListProbe", ImVec2(colW, listH), 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoInputs);
        const float y0 = ImGui::GetCursorPosY();
        rightPanel(a);
        const float used = ImGui::GetCursorPosY() - y0;
        ImGui::EndChild();
        ImGui::PopClipRect();
        win->DC.CursorPos = keepPos; win->DC.CursorMaxPos = keepMax; win->DC.CursorPosPrevLine = keepLine;
        GImGui->LastItemData.Rect = ImRect(keepMax, keepMax);   // EndGroup also takes the last item's rectangle: the probe's would count again
        if (used > emptyLimit) stg->SetBool(kEmpty, false);
    } else {
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
        splitter("##splitList", false, gap, ImGui::GetContentRegionAvail().x, a.splitBottom, listH, 110 * gUi, colH - gap - 200 * gUi, -1, a);
        ImGui::PopStyleVar();
        beginPane("##rcvList", ImVec2(0, std::max(listH, ImGui::GetContentRegionAvail().y)));
        tgRect(a, TgRight);
        const float y0 = ImGui::GetCursorPosY();
        rightPanel(a);
        // a list that has shown something keeps its place: coming and going with its rows, it resized the map above it under the mouse
        if (ImGui::GetCursorPosY() - y0 > emptyLimit) stg->SetBool(kShown, true);
        else if (!stg->GetBool(kShown, false)) stg->SetBool(kEmpty, true);
        endPane();
    }
    ImGui::EndGroup();
    a.tgMin[TgConst] = a.tgMax[TgConst] = ImVec2(0, 0);
}

static int gDecoderRx = 1;   // the receiver the main window shows

}  // namespace ui2

void decoderWindowBody() {
    receiverDraw(ui2::gDecoderRx, [](App& a) {
    const float gap = std::max(1.f, std::floor(4 * gUi));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(gap, gap));
    ui2::decoderSide(a, ImGui::GetContentRegionAvail().x, ImGui::GetContentRegionAvail().y, gap, false);
    ImGui::PopStyleVar();
    a.tgMin[TgRight] = a.tgMax[TgRight] = ImVec2(0, 0);   // these places are the main window's
    });
}

namespace ui2 {

// The spectrum and waterfall at full height in the middle, under the received picture when there is one; on the right one column with the mode's data, its tabs and its list (stations,
// aircraft, messages). Both dividers can be dragged, a double click puts them back.
static void receiverBody(App& a, float availH) {
    const float gap = std::max(1.f, std::floor(4 * gUi));
    const float W = ImGui::GetContentRegionAvail().x;
    float colW = std::floor(std::min(W * 0.46f, std::max(430.f * gUi, W * 0.36f)));   // 430: the tabs of the TV and DAB modes and their tables, without cut names
    if (a.splitRight > 0) colW = std::floor(clampPx(a.splitRight * gUi, 300 * gUi, W - gap - 420 * gUi));
    const bool out = decoderInOwnWindow();   // the decoder is in a window of its own: the spectrum has the whole width
    if (!out && inputmap::pressed(inputmap::Action::UnifiedColumn)) uniSpecFold(a, !uniSpecFolded(a));   // F6 by default
    const float foldBtn = std::floor(kit::px(kit::tokens().controlH + 2));
    const bool folded = !out && uniSpecFolded(a);
    if (folded) {   // the decoder takes the whole width; the button that brings the spectrum back is in its title bar (dataPanel)
        colW = W;
        a.tgMin[TgMain] = a.tgMax[TgMain] = ImVec2(0, 0);
    } else {
        // no background of its own: the line above and the two plots cover it
        ImGui::BeginChild("##main2", ImVec2(out ? 0.f : W - colW - gap, availH), 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        tgRect(a, TgMain);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
        if (const StageKind kind = stageKind(a); kind != StageKind::None && stage::fits(availH, gap, gUi)) {
            gStageFrame = ImGui::GetFrameCount();
            const float sw = ImGui::GetContentRegionAvail().x;
            const float sh = stage::height(sw, availH, gap, kind == StageKind::Video ? a.video.aspect() : analogAspect(a), a.splitStage, gUi);
            stagePicture(a, kind, sh);
            splitter("##splitStage", false, gap, sw, a.splitStage, sh, stage::kMinPicture * gUi, availH - gap - stage::kMinPlots * gUi, 1, a);
        }
        const ImVec2 at = ImGui::GetCursorPos();
        plotInfoLine(a, foldBtn);
        const ImVec2 under = ImGui::GetCursorPos();
        ImGui::SetCursorPos(ImVec2(at.x + ImGui::GetContentRegionAvail().x - foldBtn, at.y));
        if (out) { if (kit::iconButton("##decIn", Ic::Left, tr("Bring the decoder back into this window"), false)) decoderSetOwnWindow(false); }
        else if (kit::iconButton("##specHide", Ic::Left, tr("Hide the spectrum and waterfall (F6)"), false)) uniSpecFold(a, true);
        ImGui::SetCursorPos(under);
        ImGui::PopStyleVar();
        gSpectrumInShell = true;
        spectrumWaterfall(a, specWaterfallSplit(), true);
        gSpectrumInShell = false;
        ImGui::EndChild();
        if (out) {
            for (int t : {TgRight, TgConst}) a.tgMin[t] = a.tgMax[t] = ImVec2(0, 0);
        } else {
            ImGui::SameLine(0, 0);
            splitter("##splitRight", true, gap, availH, a.splitRight, colW, 300 * gUi, W - gap - 420 * gUi, -1, a);
            ImGui::SameLine(0, 0);
        }
    }
    if (!out) decoderSide(a, colW, availH, gap, folded);
}

static void receiveView(App& a, float bodyH, ImVec2 disp) {
    float sideW = std::floor(std::min(272.f * gUi, std::max(220.f * gUi, disp.x * 0.24f)));   // a narrow window: the settings give up width before the spectrum does
    if (a.splitSide > 0) sideW = std::floor(clampPx(a.splitSide * gUi, 170 * gUi, disp.x * 0.5f));
    static const bool noSide = getenv("ONAIR_FILM_NOSIDE") != nullptr;
    if (!noSide) {
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kRail);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));   // the section bars run from edge to edge; their rows are indented
    ImGui::BeginChild("##side", ImVec2(sideW, bodyH));
    anim::fadeThisWindow();   // back from Transmit, Ham or Scan: the view comes up
    ImGui::PopStyleVar();
    sidebar(a);
    ImGui::EndChild();
    ImGui::PopStyleColor();
    ImGui::SameLine(0, 0);
    splitter("##splitSide", true, std::max(1.f, std::floor(4 * gUi)), bodyH, a.splitSide, sideW, 170 * gUi, disp.x * 0.5f, 1, a);
    ImGui::SameLine(0, 0);
    }
    // scrolls only when even the smallest panes do not fit (a 1366 x 768 screen at 150 %)
    ImGui::BeginChild("##content", ImVec2(0, bodyH));
    anim::fadeThisWindow();
    const float gap = std::max(1.f, std::floor(4 * gUi));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(gap, gap));
    if (decoderInOwnWindow() || ImGui::GetContentRegionAvail().x >= 820 * gUi) receiverBody(a, ImGui::GetContentRegionAvail().y);
    else {   // no room for a column of its own: the spectrum above, the data and the tabs below
        dataPanel(a);
        beginPane("##main2", ImVec2(0, std::max(186.f * gUi, ImGui::GetContentRegionAvail().y)));
        tgRect(a, TgMain);
        mainTabs(a);
        endPane();
        a.tgMin[TgRight] = a.tgMax[TgRight] = a.tgMin[TgConst] = a.tgMax[TgConst] = ImVec2(0, 0);
    }
    ImGui::PopStyleVar();
    gContentOverflow = ImGui::GetScrollMaxY();   // the --shot runs report it (main.cpp): above 0 the receiver screen scrolls
    ImGui::EndChild();
}

// the Ham, Scan and Transmit views: one panel that fills the body
template <class F> static void wholeBody(const char* id, float bodyH, F&& draw) {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(8 * gUi, 6 * gUi));
    ImGui::BeginChild(id, ImVec2(0, bodyH), ImGuiChildFlags_AlwaysUseWindowPadding);
    anim::fadeThisWindow();
    ImGui::PopStyleVar();
    draw();
    ImGui::EndChild();
}

}  // namespace ui2

void drawShell2(App& a, ImVec2 disp) {
    ui2::gDecoderRx = a.rxId;
    {   // keyboard: 1-9 pick a mode, space starts and stops (not while typing)
        ImGuiIO& io = ImGui::GetIO();
        if (!io.WantTextInput && !ImGui::IsAnyItemActive()) {   // the keys are Settings > Keys and mouse (ui/input_map.h): Space, 1-9 by default, with exactly their modifiers
            if (!gFreqHovered) for (int k = 0; k < 9; k++) if (inputmap::pressed((inputmap::Action)((int)inputmap::Action::Mode1 + k))) {
                if (const int i = modeKeyIndex(a, k); i >= 0) selectMode(a, kModes[i].family, kModes[i].subId);
            }
            const bool spaceTaken = gSpaceClaimFrame >= ImGui::GetFrameCount() - 1 || txViewFlag() || scanViewFlag();   // the TV picture or the transmitter has it
            if (!spaceTaken && inputmap::pressed(inputmap::Action::StartStop)) { if (a.engine.running()) a.engine.stop(); else startReceiver(a); }
            if (inputmap::pressed(inputmap::Action::Mute)) { a.muted = !a.muted; a.engine.player().setMuted(a.muted); a.engine.dabAudio().setMuted(a.muted); }
            for (int d : {1, -1}) if (inputmap::pressed(d > 0 ? inputmap::Action::VolUp : inputmap::Action::VolDown)) {   // #928: 5 % a press
                a.volume = std::clamp(std::round(a.volume * 20.f + (float)d) / 20.f, 0.f, 1.f);
                a.engine.player().setVolume(a.volume); a.engine.dabAudio().setVolume(a.volume); a.engine.setWideVolume(a.volume);
            }
            if (isGeneralFamily(a.family)) for (int d : {1, -1})   // #930: the next filter width up or down
                if (inputmap::pressed(d > 0 ? inputmap::Action::FilterWider : inputmap::Action::FilterNarrower)) generalFilterStep(a, d);
            if (inputmap::pressed(inputmap::Action::ControlsWin)) inputmap::windowOpen() = !inputmap::windowOpen();
            if (inputmap::pressed(inputmap::Action::RecordIq)) toggleIqRecording(a);
            if (inputmap::pressed(inputmap::Action::SpecReset)) resetSpectrum(a);
            // only on the receiver's screen, where the button and its Undo are
            if (!txViewFlag() && !scanViewFlag() && !hamViewFlag() && inputmap::pressed(inputmap::Action::ModeReset)) resetThisMode(a);
        }
    }
    if (a.kitGallery) { kit::gallery(a, disp); return; }
    if (a.devViewMenu > 0) {   // dev: --viewmenu opens the View menu by a click, for a hidden screenshot
        static int n = 0; ImGuiIO& io = ImGui::GetIO();
        if (++n == 60) io.AddMousePosEvent(gViewMenuCentre.x, gViewMenuCentre.y);
        if (n == 62) io.AddMouseButtonEvent(0, true);
        if (n == 64) io.AddMouseButtonEvent(0, false);
        if (n == 140 && a.devViewMenu == 2) io.AddMousePosEvent(gViewMenuCentre.x + 40 * gUi, gViewMenuCentre.y + 22 * gUi);   // on the first item
    }
    const float menuH = menuBar(a);
    {   // the waterfall range is set automatically once, two seconds after the receiver starts
        static bool wasRunning = false, done = false;
        static double t0 = 0;
        const bool run = a.engine.running();
        if (run && !wasRunning) { t0 = ImGui::GetTime(); done = false; }
        wasRunning = run;
        if (run && !done && ImGui::GetTime() - t0 > 2.5) { autoRange(a); done = true; }
    }
    const bool ham = hamViewFlag(), scan = scanViewFlag(), tx = txViewFlag();
    const bool blocks = canvas::active(a) && !ham && !tx && !scan;
    ImGui::GetIO().ConfigWindowsMoveFromTitleBarOnly = blocks;   // a drag on a block's frequency scale moved the whole block (#1117)
    if (blocks) {   // View > Workspace: blocks on a canvas (app/canvas), with the receiver tabs on top
        const float tabs = receiverTabsHeight(a);
        receiverTabsWindow(ImVec2(0, menuH), disp.x);
        canvas::frame(a, disp, menuH + tabs);
        return;
    }
    ImGui::SetNextWindowPos(ImVec2(0, menuH));
    ImGui::SetNextWindowSize(ImVec2(disp.x, disp.y - menuH));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    const ImGuiWindowFlags cleared = a.lightUi || a.highContrast ? 0 : ImGuiWindowFlags_NoBackground;   // main.cpp cleared the picture to this colour
    // the window is the screen: it never scrolls. A few pixels past the status line, or the wheel handed on by a list at its end, moved the whole
    // interface up and off the screen.
    ImGui::Begin("##root", nullptr, cleared | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    if (ImGui::GetScrollY() != 0.f) ImGui::SetScrollY(0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, 0));   // the rows touch: their 1 px rules are the gaps
    if (tx) txTopBar(a, disp);   // the transmitter has its own control row (the same frequency digits)
    else if (!ham && !scan) topBar(a, disp);
    if (!ham && !scan && !tx) receiverTabs(disp.x);
    ImGui::PopStyleVar();
    const float statusH = std::floor(statusStripBlockHeight() + 4 * gUi);
    const float noticeH = kit::noticeStripHeight();   // 5.5: notices (Rare catch...) get their own rows above the status line, over nothing
    const float bodyH = std::max(40.f, ImGui::GetContentRegionAvail().y - statusH - noticeH);
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, 0));
    ImGui::BeginGroup();
    ImGui::PopStyleVar();
    // disabled controls in the light brightness were grey on grey (#320 for Transmit; LNA / VGA and Whole span in the receiver too)
    const bool lightDim = a.lightUi;   // held: a click in the body may change the look
    if (lightDim) ImGui::PushStyleVar(ImGuiStyleVar_DisabledAlpha, 0.85f);
    if (ham) wholeBody("##hambody", bodyH, [&] { hamPanel(a); });
    else if (scan) wholeBody("##scanbody", bodyH, [&] { scanPanel(a); });
    else if (tx) wholeBody("##txbody", bodyH, [&] { txPanel(a); });
    else if (dockActive(a)) dockBody(a, bodyH);   // View > Docking: the panels are windows in a dock space
    else if (generalScreenActive(a)) generalScreen(a, bodyH, disp);   // the General receiver's own screen (general/general_screen.cpp)
    else receiveView(a, bodyH, disp);
    if (lightDim) ImGui::PopStyleVar();
    ImGui::EndGroup();
    kit::noticeStripAt(ImVec2(ImGui::GetWindowPos().x, ImGui::GetWindowPos().y + ImGui::GetWindowHeight() - statusH - noticeH), disp.x);
    ImGui::SetCursorPosY(ImGui::GetWindowHeight() - statusH);
    bottomBar(a, disp);
    ImGui::End();
    if (dockActive(a) && !ham && !tx && !scan) dockPanes(a);
}
