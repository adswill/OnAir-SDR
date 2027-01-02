// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// drawUI() runs one receiver's per-frame work and draws the main window (drawShell2, or the touch shell), then the floating windows.
#ifdef __linux__
#include <unistd.h>
#endif
#include "../dmr/dmr_csv_pump.h"
#include "app.h"
#include "../station/station_loc.h"
#include "window_groups.h"
#include "../scan/alerts_ui.h"
#include "ui/input_guard.h"
#include "ui/ui2_internal.h"
#include "adsb/adsb_map.h"
#include "ui/contrast.h"
#include "ui/touch.h"
#include "ui/command_palette.h"
#include "clips/clips_ui.h"
#include "dect2/source/iq_file.h"
#include "panels/gallery.h"
#include "dect2/engine/crash_report.h"
#include "platform/discord_rpc.h"
#include "dect2/power/power.h"
#include "dect2/tv/teletext.h"
#include "dect2/ui/layout.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#if defined(__linux__)
#include <dlfcn.h>
#endif
#include "../main_internal.h"
#include "dect2/codec/codec_guard.h"
#include "input_map.h"
#include "../ext/extension.h"
#include "../memory/mode_bookmark.h"
#include "../tv/hbbtv_ui.h"

bool gIdentifyDev = false;   // --identify
void sondePredict40FeedFollow();   // app/sonde/sonde_predict_ui.cpp

// the per-frame work of a receiver: ingest, the mode's tick, scans, EPG, gain control, the video and subtitles (drawn or not)
static void tickReceiver(App& a) {
    stationloc::radioTick(a);   // before anything reads the location
    bbfSyncPrefs();
    ingestSpectrum(a);
    ingestRx(a);
    dabHistory(a);
    fmHistory(a);
    if (const ModeUi* mu = modeUi(a.family)) if (mu->tick) { modeset::Scope ms(a.family); mu->tick(a); }
    dmrCsvPump(a);   // finished DMR calls go to the CSV file, whatever mode is shown now
    modeSettingsFrame(a);
    sondePredict40FeedFollow();   // in every mode: the radiosonde network feed drops at once when Offline or its switch goes off
    horusListenLeave(a);
    drmMdiLeave(a);
    syncAdsbReference(a);
    wideSync(a);
    a.engine.monitor().setMasterVolume(a.volume);
    a.engine.monitor().setMuted(a.muted);   // every frame: the Source panel that configures the monitor is not always drawn
    if (const auto rc = a.engine.remote()) rc->setAudio(!a.muted, a.volume);   // an OnAir server's sound is played by the client itself: the same two controls
    secondModeTick(a);
    dabScanStep(a);
    fmScanStep(a);
    harvestScan(a);
    firstStartTick(a);
    scanDbTick(a);
    if (a.engine.running() && glfwGetTime() - a.epgT > 1.0) {
        a.epg = a.engine.epg();
        if (a.fakeEpg) {
            const int64_t base = (int64_t)time(nullptr) / 1800 * 1800 - 1800;
            static const char* titles[] = {"Morning News", "The Garden Show", "Football: Derby", "Documentary: Oceans", "Quiz Night", "Late Film"};
            for (auto& sv : a.ts.services) for (int k = 0; k < 8; k++) {
                EpgEvent e; e.eventId = k + 1; e.start = base + k * 3600; e.duration = 3600; e.running = k == 1 ? 4 : 0; e.genre = 1 + k % 5;
                e.title = std::string(titles[(k + sv.id) % 6]); e.text = "Short synopsis of " + e.title; e.extended = "A longer description of the programme, with details about the presenters, guests and what to expect during the hour.";
                a.epg[sv.id].push_back(e);
            }
        }
        a.epgT = glfwGetTime();
    }
    if (!a.engine.running()) { a.epg.clear(); }
    tvRecTick(a);
    audioCleanupTick(a);
    audioControlTick(a);
    voiceInversionTick(a);
    recordTick(a);
    voiceKeysTick(a);
    timeMachineTick(a);
    triggerTick(a);
    gainControl(a);
    followBandwidth(a);
    feedDirection(a);
    a.video.update(a.engine.player());
    subsUpdate(a);   // subtitle services, the teletext / subtitle decoders' PIDs, the overlay
    if (a.playReq >= 0) for (auto& sv : a.ts.services) if (sv.id == a.playReq && sv.havePmt) { a.engine.player().select(sv.id); a.engine.player().setVolume(a.volume); a.playReq = -1; break; }
}

// analog TV (standard 9) and FPV (102): their pictures in the video-only view (#326)
bool atvFullPicture(App& a, ImVec2 disp); bool atvHasPicture(); void atvStage(App& a, ImVec2 box); float atvAspect(const App& a);
void fpvStage(App& a, ImVec2 box); float fpvAspect(const App& a);
bool fpvFullPicture(App& a, ImVec2 disp); bool fpvHasPicture();
bool analogFullPicture(App& a, ImVec2 disp) { return a.rx.standard == 9 ? atvFullPicture(a, disp) : a.rx.standard == 102 ? fpvFullPicture(a, disp) : false; }
bool analogStage(App& a, ImVec2 box) { if (a.rx.standard == 9) atvStage(a, box); else if (a.rx.standard == 102) fpvStage(a, box); else return false; return true; }
float analogAspect(const App& a) { return a.rx.standard == 9 ? atvAspect(a) : fpvAspect(a); }
bool analogHasPicture(const App& a) { return a.rx.standard == 9 ? atvHasPicture() : a.rx.standard == 102 ? fpvHasPicture() : false; }

// F toggles the video-only view; Escape leaves it
static void videoOnlyKeys(App& a) {
    clipsui::tick(a);   // radio clips: settings, the audio ring, the C key and the dialog
    ImGuiIO& io = ImGui::GetIO();
    // I toggles the Identify tool (a click or a drag on the spectrum identifies the signal), Escape leaves it
    if (inputmap::pressed(inputmap::Action::IdentifyTool)) a.identifyTool = !a.identifyTool;
    if (a.identifyTool && !io.WantTextInput && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) a.identifyTool = false;
    if (inputmap::pressed(inputmap::Action::VideoOnly)) {
        if (a.videoOnly) { a.videoOnly = false; if (glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
        else if (a.video.has() || analogHasPicture(a)) { a.videoOnly = true; if (!glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
    }
    if (a.videoOnly && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) { a.videoOnly = false; if (glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
}

// the video over the whole window (video-only view)
static void videoOnlyWindow(App& a, ImVec2 disp) {
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(disp);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0, 0, 0, 1));
    ImGui::Begin("##vonly", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
    if (a.video.has()) { a.video.draw(disp); hbbtv::pictureShown(a, disp); } else if (analogFullPicture(a, disp)) {} else { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr("no picture - press Esc")); ImGui::PopTextWrapPos(); }
    if (ImGui::IsWindowHovered() && ImGui::IsMouseDoubleClicked(0)) { a.videoOnly = false; if (glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
    ImGui::End();
    ImGui::PopStyleColor();
}

// T toggles the teletext-only view; Escape leaves it
static void teletextOnlyKeys(App& a) {
    ImGuiIO& io = ImGui::GetIO();
    if (inputmap::pressed(inputmap::Action::TeletextOnly)) {
        if (a.teletextOnly) { a.teletextOnly = false; if (glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
        else if (a.engine.teletext().pid() >= 0) { a.teletextOnly = true; if (!glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
    }
    if (a.teletextOnly && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) { a.teletextOnly = false; if (glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
    if (a.teletextOnly && !io.WantTextInput) {
        TeletextDecoder& tx = a.engine.teletext();
        TtxPage pg;
        // 3-digit page entry (like the regular teletext tab): first digit 1..8, then two more
        for (int d = 0; d < 10; d++) {
            if (ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_0 + d), false) || ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_Keypad0 + d), false)) {
                if (a.ttxEntry == 0) { if (d < 1 || d > 8) continue; a.ttxEntryVal = d; a.ttxEntry = 1; }
                else { a.ttxEntryVal = a.ttxEntryVal * 10 + d; if (++a.ttxEntry == 3) { a.ttxPage = std::max(100, std::min(899, a.ttxEntryVal)); a.ttxEntry = 0; } }
            }
        }
        if (a.ttxEntry && ImGui::IsKeyPressed(ImGuiKey_Escape, false)) a.ttxEntry = 0;

        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow, false)) {
            int p = std::max(100, a.ttxPage - 1);
            while (p >= 100 && !tx.page(p, pg, a.ttxSub) && p > 100) p--;
            if (tx.page(p, pg, a.ttxSub)) a.ttxPage = p;
        }
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow, false)) {
            int p = std::min(899, a.ttxPage + 1);
            while (p <= 899 && !tx.page(p, pg, a.ttxSub) && p < 899) p++;
            if (tx.page(p, pg, a.ttxSub)) a.ttxPage = p;
        }
    }
}

// the teletext page over the whole window (teletext-only view)
static void teletextOnlyWindow(App& a, ImVec2 disp) {
    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(disp);
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0, 0, 0, 1));
    ImGui::Begin("##ttonly", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);

    // Use actual content region (handles any padding/margins)
    ImVec2 avail = ImGui::GetContentRegionAvail();

    TeletextDecoder& tx = a.engine.teletext();
    TtxPage pg;
    if (a.ttxHold) pg = a.ttxHeld;
    else if (!tx.page(a.ttxPage, pg, a.ttxSub)) {
        // Center the "page not received" message
        ImGui::SetCursorPos(ImVec2(avail.x * 0.5f, avail.y * 0.5f));
        ImGui::PushTextWrapPos(avail.x * 0.8f);
        ImGui::TextDisabled("%s", tr("page %d has not been received yet (pages repeat every few seconds)"), a.ttxPage);
        ImGui::PopTextWrapPos();
    } else {
        TtxGrid grid;
        ttxRender(pg, grid);

        // Compute layout using shared function (tested in test_teletext_fullscreen.cpp)
        dect2::GridLayout layout = dect2::computeTeletextLayout(avail.x, avail.y);
        ImVec2 o(layout.ox, layout.oy);

        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(o, ImVec2(o.x + layout.gridW, o.y + layout.gridH), IM_COL32(0, 0, 0, 255));
        drawTtxGrid(dl, a.mono, o, layout.cw, layout.ch, grid, false, a.ttxReveal);
        char title[64];
        snprintf(title, sizeof title, "P%d%s%s", pg.number, pg.subtitle ? "  (subtitle page)" : "", a.ttxHold ? "  HOLD" : "");
        dl->AddText(ImVec2(o.x + 2, o.y + 1), IM_COL32(255, 255, 255, 255), title);
    }

    if (ImGui::IsWindowHovered() && ImGui::IsMouseDoubleClicked(0)) { a.teletextOnly = false; if (glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
    ImGui::End();
    ImGui::PopStyleColor();
}

// the windows over the interface (passes, images, scanner, tours, feeds, map, rotator) and the per-frame ticks of the shared services
static void floatingWindows(App& a, ImVec2 disp) {
    windowGroupsTick(a);
    ui::closeStrayModals();   // #590: a modal drawn at a few pixels would swallow every click behind it (the wizard "reacts to hover, ignores clicks")
    passesWindow(a);
    soundCuesTick(a);
    schedulerWindow(a);
    recmgrWindow(a);
    satnogsWindow(a);
    dfWindow(a);
    passiveRadarWindow(a);
    rfiWindow(a);
    galleryWindow(a);
    scannerFrame(a);
    sweepFrame(a);
    heardWindow(a);
    insightTick(a);
    wideAllWindow(a);
    trunkPoolWindow(a);
    calibrateFrequencyDraw(a);
    memoryWindow(a);
    freqdbWindow(a);
    packsWindow(a);
    datasetsWindow(a);
    // the "add a radio" windows: here, not with the source controls, so they open whichever layout is up and from the setup wizard too
    netRadioWindow(a);
    synthGroupWindow(a);
    kiwiFindWindow(a);
    hamlibRigWindow(a);
    setupWizard(a, disp);
    if (gIdentifyDev && a.engine.running() && ImGui::GetFrameCount() > 120) { gIdentifyDev = false; identifyStart(a, radioCenterMhz(a) * 1e6, 0, 0, radioCenterMhz(a) * 1e6); }
    identifyWindow(a);
    generalAutoFrame(a);
    vfoSync(a);
    vfoPanelWindow(a);
    dect2::PskReporter::get().setDialHz(a.freqMhz * 1e6);
    dect2::WsprNet::get().setDialHz(a.freqMhz * 1e6);
    a.engine.setWideDecode(a.wideDecode && modeSupportsWideHf(a.family) && !onlyTunedHere(a));
    a.engine.setMultiChannel(a.mtvOn && wholeSpanTvOffered(a), a.mtvMax, a.mtvGrid);
    feedsWindow(a);
    if (a.rxId == 1) echolinkWindow(a);   // one EchoLink client for the program
    wiresharkWindow(a);
    swarmWindow(a);
    automationWindow(a);
    protolabWindow(a);
    signallabWindow(a);
    esp32Window(a);
    kscopeWindow(a);
    modeBuilderFrame(a);
    modeBuilderWindow(a);
    txStudioWindow(a);
    videoGenWindow(a);
    pluginFrame(a);
    pluginManagerWindow(a);
    msgdbWindow(a);
    watchlistWindow(a);
    triggerWindow(a);
    scanAlertsWindow(a);
    ssbConvWindow(a);
    integrationsWindow(a);
    txTick(a);
    autodetTick(a);
    bandPlanTick(a);
    undoTick(a);   // #1000: notes the frequency, mode and settings; Ctrl+Z / Ctrl+Shift+Z
    stationGpsTick(a);
    shareTick(a);
    midiTick(a);
    remoteApiTick(a);
    mapWindow(a);
    propagationWindow(a);
    antennaDesignerWindow(a);
    rotatorTick(a);
    rotatorWindow(a);
}

// a voice codec (plug-in, mbelib or mbelib-neo) crashed or hung and the codec guard disabled it: said once, in plain words
static void codecNotePopup(ImVec2 disp) {
    static std::string note;
    if (note.empty()) note = dect2::codec::guardTakeNotice();
    if (note.empty() || !gCrashNote.empty()) return;   // one modal at a time
    if (!ImGui::IsPopupOpen(trw("Voice codec disabled")) && !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
        ImGui::OpenPopup(trw("Voice codec disabled"));
    ImGui::SetNextWindowPos(ImVec2(disp.x * 0.5f, disp.y * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal(trw("Voice codec disabled"), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::PushTextWrapPos(520 * gUi);
        ImGui::TextUnformatted(tr(note.c_str()));
        ImGui::PopTextWrapPos();
        if (ImGui::Button(tr("OK"))) { note.clear(); ImGui::CloseCurrentPopup(); }
        ImGui::EndPopup();
    }
}

// a modal note once per start when the last run crashed or the startup guard acted
static void crashNotePopup(ImVec2 disp) {
    if (!gCrashNote.empty()) {   // once per start; the same text is in the log panel
        // asked again until OK is pressed: another popup opened at the same level (the data-sharing consent) closes this one unanswered,
        // so it only opens while nothing else is up and the two dialogs take turns
        if (!ImGui::IsPopupOpen(trw("OnAir SDR crashed")) &&
            !ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
            ImGui::OpenPopup(trw("OnAir SDR crashed"));
        ImGui::SetNextWindowPos(ImVec2(disp.x * 0.5f, disp.y * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        ImGui::SetNextWindowSizeConstraints(ImVec2(420 * gUi, 0), ImVec2(560 * gUi, 400 * gUi));
        if (ImGui::BeginPopupModal(trw("OnAir SDR crashed"), nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::PushTextWrapPos(520 * gUi);
            ImGui::TextUnformatted(tr(gCrashNote.c_str()));
            ImGui::PopTextWrapPos();
            if (ImGui::Button(tr("OK"))) { gCrashNote.clear(); ImGui::CloseCurrentPopup(); }
            ImGui::EndPopup();
        }
    }
}

// --hidden: the pop-out video is a panel inside the main window (popout.cpp makes the real window otherwise)
static void hiddenPopOut(App& a) {
    if (a.popOut && gNoOsWindows) {   // --hidden: no OS window, the pop-out is a panel (popout.cpp makes the real window)
        firstWindowSize(640 * gUi, 380 * gUi);
        ImGui::SetNextWindowPos(ImVec2(200, 160), ImGuiCond_FirstUseEver);
        ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0, 0, 0, 1));
        if (ImGui::Begin(trw("Video"), &a.popOut)) {
            if (a.video.has()) a.video.draw(ImGui::GetContentRegionAvail()); else ImGui::TextDisabled("%s", tr("no picture"));
            if (ImGui::IsWindowHovered() && ImGui::IsMouseDoubleClicked(0)) { a.videoOnly = true; if (!glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }
        }
        ImGui::End();
        ImGui::PopStyleColor();
    }
}

void drawUI(App& a, ImVec2 disp, bool draw) {
    modeBuilderRegister(a);   // before the toolbar: it reads the tuning of the mode on screen, and a saved or --pick mode is on screen from the first frame (#465)
    pluginRegister(a);
    {   // the user's power choices (View > Power) to the policy the engine and the background threads read
        dect2::power::Settings ps;
        ps.lowPower = (dect2::power::LowPowerMode)std::clamp(a.powerLowMode, 0, 2);
        ps.saveWhenHidden = (dect2::power::HiddenPolicy)std::clamp(a.powerHidden, 0, 2);
        dect2::power::setSettings(ps);
    }
    tickReceiver(a);
    if (!draw) return;   // a receiver whose tab is not shown: ticked above, not drawn
    hbbtv::receiverFrame(a);   // the channel's app closes when the channel changes
    dockFrameBegin(a);   // View > Docking: the placement hook (ui2_dock.cpp)
    videoOnlyKeys(a);
    if (a.videoOnly) { videoOnlyWindow(a, disp); return; }
    teletextOnlyKeys(a);
    if (a.teletextOnly) { teletextOnlyWindow(a, disp); return; }
    fmTmcWindow(a);   // #838: the full-size traffic messages window, when opened
    applyUiTheme(a);
    if (modeacFullMap(a, disp) || adsbFullMap(a, disp)) return;   // the ADS-B map popped out over the whole window (in Mode A/C too, #235)
    if (adsbmap::fullDraw(&a, a.family, disp)) return;   // any other map screen: the tab it is on over the whole window (the "full screen" button on the map)
    {   // Ctrl+Shift+M (Cmd+Shift+M): the default view back, from any interface (also Settings > Appearance > Restore the default view)
        ImGuiIO& io = ImGui::GetIO();
        if (inputmap::pressed(inputmap::Action::RestoreView)) ui2::restoreDefaultView(a);
        (void)io;
    }
    if (a.touchUi) touch::shell(a, disp);   // the touch interface (ui/touch_shell.cpp)
    else drawShell2(a, disp);
    floatingWindows(a, disp);
    commandPalette(a);   // Ctrl+K (ui/command_palette.h)
    bookmarkDialogs();   // the bookmark dialog opened from the spectrum
    modePicker(a);       // the Mode Browser: M key and the window (ui/mode_picker.cpp)
    crashNotePopup(disp);
    codecNotePopup(disp);
    hiddenPopOut(a);
    if (a.dabMode) dabSlideWindow(a);
    dockFrameEnd(a);
}
