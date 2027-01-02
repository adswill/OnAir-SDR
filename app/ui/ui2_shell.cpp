// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The rows around the body: the menu row, the control row and the status line; the settings on the left, the data panel and the log.
// Split from ui2.cpp; the shared declarations are in ui2_internal.h.
#include "dect2/common/incognito.h"
#include "window_groups.h"
#include "view_switch.h"
#include "view_switch_ui.h"
#include "../simtx/simtx_ui.h"
#include "streamer.h"
#include "transcribe/transcribe_app.h"
#include "input_map.h"
#include "dect2/dsp/baseband_filter.h"
#include "ui2_internal.h"
#include "mode_picker_logic.h"
#include "mode_visibility.h"
#include "menu_groups.h"
#include "panel_layout.h"
#include "typography.h"
#include "../general/general_panels.h"
#include "../state/listen_freq.h"
#include "../memory/memory_options.h"
#include "../codec/speech_codec_ui.h"
#include "../voice/voice_monitor_ui.h"
#include "ui_common.h"
#include "incognito_ui.h"
#include "touch_logic.h"   // the touch control sizes (View > Touch control size)
#include "status_strip.h"
#include "dect2/common/time_fmt.h"
#include "dect2/net/netradio.h"
#include "../platform/proc_cpu.h"
#include <ctime>
#include <thread>
#include "../state/workspace.h"
#include "../state/layout.h"
#include "../canvas/canvas.h"
#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#else
#include <sys/resource.h>
#endif
#include "dect2/engine/overload_hint.h"
#include "../platform/discord_rpc.h"
#include "../panels/debug_report.h"
#include "../panels/backup_ui.h"
#include "../badges/badges_ui.h"
#include "../gfx/render_caps.h"
#include "ui_drive.h"
#include "../ext/extension.h"

// the byte length of the UTF-8 character that starts with `lead` (1 for ASCII and for a stray byte)
static size_t utf8Len(char lead) { const unsigned char c = (unsigned char)lead; return c >= 0xF0 ? 4 : c >= 0xE0 ? 3 : c >= 0xC0 ? 2 : 1; }


using namespace ui2;

namespace ui2 {
ImVec2 gViewMenuCentre;   // where the View menu is in the menu bar (the dev --viewmenu shot clicks it)

// two lines about what is being received, in the top bar: the station or ensemble, the state and the main numbers
void summaryText(App& a, std::string& l1, std::string& l2) {
    const bool run = a.engine.running();
    const ModeDef* cur = &kModes[0];
    for (int i = 0; i < kNumModes; i++) if (modeSelected(a, kModes[i])) cur = &kModes[i];
    l1 = cur->name; l2 = tr(run ? "starting" : a.scanner.progress().running ? "channel scan has the radio" : "stopped");
    char b[96];
    if (run) {
        const RxTelemetry& rx = a.rx;
        const ModeUi* mu = modeUi(a.family);
        if (mu && mu->summary) {
            mu->summary(a, l1, l2);
        } else if (a.fmMode && rx.standard == 6) {
            const FmTelemetry& f = rx.fm;
            std::string ps = f.psName;
            while (!ps.empty() && (ps.back() == ' ' || ps.back() == '-')) ps.pop_back();
            while (!ps.empty() && (ps.front() == ' ' || ps.front() == '-')) ps.erase(ps.begin());
            l1 = f.carrier ? (ps.empty() ? "FM" : ps) : tr("FM: no station");
            snprintf(b, sizeof b, "%s  %s  SNR %.0f dB", tr(f.state == 2 ? "locked" : f.state == 1 ? "weak" : "searching"), tr(f.stereo ? "stereo" : "mono"), f.snrDb);
            l2 = f.carrier ? b : tr("searching");
        } else if (a.dabMode && rx.standard == 3) {
            l1 = rx.dab.ensembleLabel.empty() ? "DAB" : rx.dab.ensembleLabel;
            snprintf(b, sizeof b, tr("%s  SNR %.0f dB  %d services"), tr(rx.dab.state == 2 ? "locked" : "searching"), rx.dab.snrDb, rx.dab.services);
            l2 = b;
        } else {
            snprintf(b, sizeof b, "%s  SNR %.1f dB  CFO %+.0f Hz", tr(rx.state == 2 ? "locked" : "searching"), rx.dataSnrDb, rx.cfoHz);
            l2 = b;
        }
        if (mapFamilySends(a.family)) {
            const std::string m = mapSendStatusLine();
            if (!m.empty()) {
                if (!l2.empty()) l2 += "  ";
                l2 += m;
            }
        }
    }
}

// the bodies of the sidebar sections (sidebar() below; the General screen of 4.0 puts them in its own sidebar, general/general_screen.cpp)
using panel::gridRow;

void sideDisplayBody(App& a) {
    static const int kFft[] = {0, 4096, 8192, 16384, 32768, 65536, 131072, 262144};
    char cur[48];
    if (a.specFft == 0) snprintf(cur, sizeof cur, "%s (%zu)", tr("auto"), a.spec.dbfs.size()); else snprintf(cur, sizeof cur, "%d", a.specFft);
    gridRow(tr("FFT size"));
    if (ImGui::BeginCombo("##gfft", cur)) {
        for (int v : kFft) {
            char lb[24]; if (v == 0) snprintf(lb, sizeof lb, "%s", tr("auto")); else snprintf(lb, sizeof lb, "%d", v);
            if (ImGui::Selectable(lb, a.specFft == v)) { a.specFft = v; a.engine.setSpectrumFft(v); savePrefs(a); }
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("FFT size: bins in the spectrum. More is finer but costs more CPU; Auto follows the sample rate."));
    gridRow(tr("Averaging"));
    ImGui::SliderFloat("##gavg", &a.specAvgSec, 0.f, 2.f, a.specAvgSec <= 0.001f ? tr("off") : "%.2f s", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Time constant of the averaged spectrum line: longer is calmer"));
    gridRow(tr("Zoom"), tr("Frequency zoom (right = narrowest view, down to about 1 kHz). The wheel over the spectrum zooms too."));
    freqZoomSlider(a);
    gridRow(tr("Spectrum dB"));
    if (dbRangeDrag(a, "##specdb", a.yMin, a.yMax)) a.specAutoDb = false;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Bottom and top of the level scale (drag)"));
    gridRow(tr("Waterfall dB"));
    if (dbRangeDrag(a, "##wfdb", a.wf.minDb, a.wf.maxDb)) a.wf.autoTrack = a.specAutoDb = false;
    static const float kRates[] = {0, 30, 15, 10, 5, 2, 1, 0.5f, 0.2f, 100};
    char rc[32];
    if (a.wf.rowsPerSec <= 0) snprintf(rc, sizeof rc, "%s", tr("max")); else snprintf(rc, sizeof rc, tr("%g rows/s"), a.wf.rowsPerSec);
    gridRow(tr("Waterfall speed"));
    if (ImGui::BeginCombo("##gwfrate", rc)) {
        for (float r : kRates) {
            char lb[32]; if (r <= 0) snprintf(lb, sizeof lb, "%s", tr("max (a row a frame)")); else snprintf(lb, sizeof lb, r >= 50 ? tr("%g rows/s (CW, fast)") : tr("%g rows/s"), r);
            if (ImGui::Selectable(lb, std::fabs(a.wf.rowsPerSec - r) < 1e-4f)) { a.wf.setRate(r); savePrefs(a); }
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Waterfall speed. Slower rows hold a longer time in the picture; the Waterfall corner button has every rate, the detail and the export."));
    gridRow(tr("Waterfall colours"));
    if (ImGui::BeginCombo("##wfmap", tr(Waterfall::mapName(a.wf.effMap())))) {   // also in the Waterfall popup on the plot
        for (int i = 0; i < Waterfall::NumMaps; i++)
            if (ImGui::Selectable(tr(Waterfall::mapName(i)), a.wf.effMap() == i)) { a.wf.map = i; a.wf.palette(); savePrefs(a); }
        ImGui::EndCombo();
    }
    if (ImGui::Checkbox(tr("Peak hold"), &a.peakHold)) savePrefs(a);
    ImGui::SameLine(0, 12 * gUi);
    wfAutoButton(a);
    sameLineIf(ImGui::CalcTextSize(tr("Reset spectrum")).x + 2 * ImGui::GetStyle().FramePadding.x, 6 * gUi);   // wraps: cut as "Spektrum zur..." in German
    if (ImGui::Button(tr("Reset spectrum"))) resetSpectrum(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Restore the default spectrum and waterfall levels and the usual half-and-half split (does not change panel layout)"));
}

bool sideDecoderShown(const App& a) { return a.family == 0 || a.family == 3 || captureRowShown(a) || ((modeUi(a.family) && modeUi(a.family)->decoder) || *dect2::bbf::keyForFamily(a.family)); }

void sideLogBody(App& a) {
    if (ImGui::Checkbox(tr("Verbose"), &a.verboseLog)) savePrefs(a);   // 3.5: the same switch as View > Verbose logging
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Adds USB transfer counts, bytes per second, stall restarts and frame times to the log."));
    ImGui::SameLine();
    size_t nl = 0;
    const std::vector<std::string> all = a.engine.logSnapshot(nl);
    if (ImGui::SmallButton(tr("Save log..."))) {   // the lines shown below, as a text file to send with a bug report
        const std::string path = saveFileDialog("onair-log.txt");
        if (!path.empty()) { if (FILE* f = dect2::saveFopen(path.c_str(), "wb")) { for (const std::string& l : all) { fputs(l.c_str(), f); fputc('\n', f); } fclose(f); } }
    }
    ImGui::BeginChild("##logc", ImVec2(0, std::max(40.f * gUi, ImGui::GetContentRegionAvail().y - 4 * gUi)), ImGuiChildFlags_Borders);
    size_t n = 0;
    const std::vector<std::string> lines = all;
    for (const std::string& l : lines) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr(l.c_str())); ImGui::PopTextWrapPos(); }
    if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 2) ImGui::SetScrollHereY(1.f);
    ImGui::EndChild();
}

// #987: the modes in use, one click away where the eyes already are: the starred modes of the mode list, then the recent ones; the whole
// list stays a click away (the button, or M)
static void sideModesBody(App& a) {
    const std::set<std::string> favs = modevis::parseList(a.modeFavs);
    std::vector<std::string> names(favs.begin(), favs.end());
    for (const std::string& r : modepick::recentParse(a.modeRecent)) if (std::find(names.begin(), names.end(), r) == names.end()) names.push_back(r);
    int shown = 0;
    for (const std::string& n : names) {
        if (shown >= 8) break;
        const ModeDef* m = nullptr;
        for (int i = 0; i < kNumModes && !m; i++) if (n == kModes[i].name) m = &kModes[i];
        if (!m) continue;
        shown++;
        ImGui::PushID(m->name);
        if (ImGui::Selectable(tr(m->name), modeSelected(a, *m))) selectMode(a, m->family, m->subId);
        if (ImGui::IsItemHovered() && m->blurb) ImGui::SetTooltip("%s%s%s", favs.count(n) ? tr("Favourite") : "", favs.count(n) ? ". " : "", tr(m->blurb));
        modeKeyMenu(a, *m, ImGui::IsItemHovered());
        ImGui::PopID();
    }
    if (!shown) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr("The modes you star or pick appear here.")); ImGui::PopTextWrapPos(); }
    if (ImGui::Button(tr("All modes..."), ImVec2(ImGui::GetContentRegionAvail().x, 0))) modePickerOpen(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The whole mode list, with search and favourites (M)"));
}

void sidebar(App& a) {
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(8 * gUi, 4 * gUi));
    const ModeDef* cur = &kModes[0];
    for (int i = 0; i < kNumModes; i++) if (modeSelected(a, kModes[i])) cur = &kModes[i];
    const auto rows = [](auto&& draw) {   // the rows of a section, inset from its edge-to-edge bar
        const float pad = std::floor(8 * gUi);
        ImGui::Dummy(ImVec2(0, 1 * gUi));
        ImGui::Indent(pad);
        ImGui::PushItemWidth(-pad);
        ImGuiWindow* w = ImGui::GetCurrentWindow();   // the right margin of everything in the section
        const float r0 = w->WorkRect.Max.x, c0 = w->ContentRegionRect.Max.x;
        w->WorkRect.Max.x -= pad; w->ContentRegionRect.Max.x -= pad;
        draw();
        w->WorkRect.Max.x = r0; w->ContentRegionRect.Max.x = c0;
        ImGui::PopItemWidth();
        ImGui::Unindent(pad);
        ImGui::Dummy(ImVec2(0, 3 * gUi));
    };
    if (section(N_("Modes"))) rows([&] { sideModesBody(a); });
    if (section(N_("Source"))) rows([&] {
        toolbarParts(a, TbSource | TbRate | TbGain, true);
        if (sourceOptionsOpen(a)) sourceOptions(a);
    });
    if (section((std::string(tr(cur->name)) + "###Tuner").c_str())) rows([&] {
        toolbarParts(a, TbTuner, true);
        if (sideDecoderShown(a)) toolbarParts(a, TbDecoder, true);
    });
    if (section(N_("Display"))) rows([&] { sideDisplayBody(a); });
    if (section(N_("Advanced"), false)) rows([&] { toolbarParts(a, TbAdvanced, true); });
    ImGui::PopStyleVar();
}

// the panel at the top of the right column: the mode's name and the lines its receiver has to say
void dataPanel(App& a, bool specShow) {
    const ModeDef* cur = &kModes[0];
    for (int i = 0; i < kNumModes; i++) if (modeSelected(a, kModes[i])) cur = &kModes[i];
    std::string l1, l2;
    summaryText(a, l1, l2);
    static bool open = true;
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
    if (specShow) {   // inside the mode's window, not a strip of its own beside it
        if (kit::iconButton("##specShow", Ic::Right, tr("Show the spectrum and waterfall (F6)"), false)) uniSpecFold(a, false);
        ImGui::SameLine(0, 0);
    }
    if (!gNoOsWindows && !decoderInOwnWindow()) {
        if (kit::iconButton("##decOut", Ic::Popout, tr("Move the decoder into a window of its own"), false)) decoderSetOwnWindow(true);
        ImGui::SameLine(0, 0);
    }
    kit::panelHeader(l1.empty() ? cur->name : l1.c_str(), &open, l2.c_str());
    ImGui::PopStyleVar();
    if (!open) return;
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kRail);
    beginPane("##status", ImVec2(0, 0), true);
    statusBar(a);
    endPane();
    ImGui::PopStyleColor();
}

// height of the status bar: one thin row, the height of a frame (the mute button), so it follows the text size and the compact typography
float statusStripBlockHeight() { return ImGui::GetFrameHeight(); }

// The status line: the state (a dot and a word), then while running the signal, sample rate, load and dropped samples; the CPU with a one-line
// sparkline and the memory. What the control row above already shows (frequency, mode, level, volume) is not repeated. Labels are muted in the
// text font, numbers in the monospaced font, a thin rule between segments. On the right: the "too slow" fix while it applies, the last log
// line and the clock. On a narrow window the segments drop out from the right, the least important first (statusstrip::fit).
void statusLine(App& a) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const bool run = a.engine.running();
    const bool scanning = !run && a.scanner.progress().running;   // the receiver let go of the radio for a channel scan
    static double cpuPct = 0, lastCpu = 0, lastWall = 0, memMb = 0;   // this process's CPU (100 = one core), measured once a second
    {
        const double wall = ImGui::GetTime();
        static std::time_t tick = 0;   // together with the seconds of the clock beside it: one redraw a second while nothing else moves, not two
        const std::time_t sec = std::time(nullptr);
        if (sec != tick && wall - lastWall >= 0.5) {
            tick = sec;
            const double cpu = plat::processCpuSeconds();
            if (lastWall > 0) cpuPct = (cpu - lastCpu) / (wall - lastWall) * 100;
            lastCpu = cpu; lastWall = wall;
            memMb = (double)plat::processMemoryBytes() / 1e6;
            if (const char* fk = getenv("DECT2_FAKE_CPU")) cpuPct = atof(fk);   // dev: simulate a load (percent of one core) to see the "Too slow" warning
            cpuReliefTick(a, (float)cpuPct, (int)std::max(1u, std::thread::hardware_concurrency()));
        }
        gCpuPct = (float)cpuPct;
    }
    static const int cores = (int)std::max(1u, std::thread::hardware_concurrency());   // Linux reads it from /sys
    const SampleLoss sl = a.engine.sampleLoss();
    const ImVec2 o = ImGui::GetCursorScreenPos();
    const float R = o.x + ImGui::GetContentRegionAvail().x;
    // #502 (m6c7l): the text is measured and drawn at fs directly. PushFont(f, fs) took fs (GetFontSize(), already scaled) as the unscaled
    // size, so ImGui scaled it again by the interface scale: at 150 % or more (GNOME / Wayland at 2x) the text outgrew the bar and was cut off.
    const float rowH = statusStripBlockHeight(), fs = ImGui::GetFontSize(), ty = o.y + (rowH - fs) * 0.5f;
    const float pad = 8 * gUi, divW = 2 * pad + 1, lamp = 10 * gUi, sparkW = 28 * gUi;
    ImFont* mono = typo::fonts().mono ? typo::fonts().mono : a.mono;
    const auto textW = [&](const std::string& t, ImFont* f) { if (!f) f = ImGui::GetFont(); return f->CalcTextSizeA(fs, FLT_MAX, 0.f, t.c_str()).x; };
    const auto put = [&](float x, ImFont* f, ImU32 c, const std::string& t) { if (!f) f = ImGui::GetFont(); dl->AddText(f, fs, ImVec2(x, ty), c, t.c_str()); return x + textW(t, f); };
    // the state word: Locked / Searching / Running while the receiver runs (from the mode's own summary line), else Stopped or Channel scan
    std::string stateTxt = tr(scanning ? "Channel scan" : "Stopped");
    ImVec4 stateCol = scanning ? pal::warnAmber() : pal::grey();
    if (run) {
        std::string l1, l2;
        summaryText(a, l1, l2);
        if (l2.find(tr("locked")) != std::string::npos) { stateTxt = tr("Locked"); stateCol = pal::okGreen(); }
        else if (l2.find(tr("searching")) != std::string::npos || l2.find(tr("weak")) != std::string::npos) { stateTxt = tr("Searching"); stateCol = pal::warnAmber(); }
        else { stateTxt = tr("Running"); stateCol = pal::okGreen(); }
    }
    dect2::PlutoFastState piiodFast;
    const bool showPiiodFast = run && a.devIdx >= 0 && a.devIdx < (int)a.devices.size() &&
                               a.devices[a.devIdx].kind == DeviceInfo::Native && a.devices[a.devIdx].board == "pluto" &&
                               dect2::plutoFastState(a.devices[a.devIdx].nativeArgs, piiodFast);
    enum Kind { KState, KPiiodFast, KSignal, KRate, KLoad, KDrop, KCpu, KMem };
    struct Item { Kind k; std::string label, value; ImU32 col; };
    std::vector<Item> items;
    char b[96];
    const int cpuLv = statusstrip::cpuLevel((float)cpuPct);
    const ImVec4 cpuCol = cpuLv == 2 ? pal::badRed() : cpuLv == 1 ? pal::warnAmber() : T.text;
    items.push_back({KState, "", stateTxt, u32(run || scanning ? T.bright : T.dim)});
    if (showPiiodFast) items.push_back({KPiiodFast, "", "piiod-fast", u32(pal::okGreen())});
    if (run) {
        items.push_back({KSignal, "", "", 0});
        snprintf(b, sizeof b, "%.3f Msps", a.engine.sampleRate() / 1e6); items.push_back({KRate, tr("rate"), b, u32(T.text)});
        static OverloadHint hint;   // once per start: DSP drops repeating within 5 s
        if (hint.update(sl.cpuEvents, ImGui::GetTime())) a.engine.log(tr("This mode is too slow for this computer: samples are being dropped. Try a lower sample rate or a narrower mode."));
        if (sl.live) { snprintf(b, sizeof b, "%.0f%%", sl.loadPct); items.push_back({KLoad, tr("load"), b, u32(sl.loadPct > 90 ? pal::warnAmber() : T.text)}); }
        if (sl.radioEvents || sl.cpuEvents || sl.rateLow) items.push_back({KDrop, tr("drop"), lossText(sl), u32(lossColour(sl, T.text))});
        else items.push_back({KDrop, tr("drop"), "0", u32(T.text)});
    }
    snprintf(b, sizeof b, "%.0f%%", cpuPct);
    items.push_back({KCpu, "cpu", b, u32(cpuCol)});
    if (memMb > 0) { snprintf(b, sizeof b, "%.0f MB", memMb); items.push_back({KMem, "mem", b, u32(T.text)}); }
    // widths and priorities (0 = always shown): the state, then dropped samples, CPU, memory, signal, rate, load
    std::vector<statusstrip::Seg> segs;
    for (const Item& it : items) {
        float w = (it.label.empty() ? 0.f : textW(it.label, nullptr) + 5 * gUi) + (it.value.empty() ? 0.f : textW(it.value, mono));
        int prio = 0;
        switch (it.k) {
            case KState: w += lamp; prio = 0; break;
            case KPiiodFast: w += 18 * gUi; prio = 0; break;
            case KDrop: prio = 2; break;
            case KCpu: w += 5 * gUi + sparkW; prio = 3; break;
            case KMem: prio = 4; break;
            case KSignal: w = signalStripWidth(a); prio = 5; break;
            case KRate: prio = 6; break;
            case KLoad: prio = 7; break;
        }
        segs.push_back({w, prio, true});
    }
    const std::string clock = clockText((int64_t)std::time(nullptr)) + " " + dect2::timefmt::headZone();
    const float clockW = textW(clock, mono);
    const bool showClock = R - o.x > 520 * gUi;
    const float rightW = showClock ? clockW + divW : 0.f;
    statusstrip::fit(segs, R - o.x - rightW, divW);
    float x = o.x;
    bool firstSeg = true;
    const auto divider = [&](float at) { dl->AddLine(ImVec2(at + 0.5f, o.y + 4 * gUi), ImVec2(at + 0.5f, o.y + rowH - 4 * gUi), u32(T.edge)); };
    for (size_t i = 0; i < items.size(); i++) {
        if (!segs[i].on) continue;
        const Item& it = items[i];
        if (!firstSeg) { divider(x + pad); x += divW; }
        firstSeg = false;
        const float w = segs[i].w;
        ImGui::SetCursorScreenPos(ImVec2(x, o.y));
        ImGui::PushID((int)i);
        ImGui::InvisibleButton("##seg", ImVec2(std::max(1.f, w), rowH));   // an item under the segment, for its tooltip
        ImGui::PopID();
        const bool hov = ImGui::IsItemHovered();
        float tx = x;
        if (it.k == KState) {
            dl->AddCircleFilled(ImVec2(tx + 3.5f * gUi, o.y + rowH * 0.5f), 3.5f * gUi, u32(stateCol));
            put(tx + lamp, nullptr, it.col, it.value);
            if (hov) ImGui::SetTooltip("%s", run ? tr("The receiver is running; the word follows the mode's lock") : scanning ? tr("A channel scan has the radio") : tr("The receiver is stopped: press Start (Space)"));
        } else if (it.k == KPiiodFast) {
            const float py = o.y + 2.5f * gUi, ph = std::max(1.f, rowH - 5.f * gUi);
            dl->AddRectFilled(ImVec2(tx, py), ImVec2(tx + w, py + ph), IM_COL32(36, 130, 68, 64), 3.f * gUi);
            dl->AddRect(ImVec2(tx, py), ImVec2(tx + w, py + ph), IM_COL32(68, 200, 108, 190), 3.f * gUi);
            dl->AddCircleFilled(ImVec2(tx + 7.f * gUi, o.y + rowH * 0.5f), 2.5f * gUi, u32(pal::okGreen()));
            put(tx + 13.f * gUi, mono, u32(pal::okGreen()), it.value);
            if (hov) {
                ImGui::BeginTooltip();
                ImGui::Text(tr("piiod-fast (%s)  %s:%d"), piiodFast.udp ? "UDP" : "TCP", piiodFast.host.c_str(), piiodFast.port);
                ImGui::Text(tr("%.1f Mbit/s   lost: %llu B   xruns: %llu"), piiodFast.mbitPerSec, (unsigned long long)piiodFast.lostBytes, (unsigned long long)piiodFast.xruns);
                if (piiodFast.lateDatagrams || piiodFast.dmaTimeouts)
                    ImGui::Text(tr("late datagrams: %llu   DMA timeouts: %llu"), (unsigned long long)piiodFast.lateDatagrams, (unsigned long long)piiodFast.dmaTimeouts);
                ImGui::EndTooltip();
            }
        } else if (it.k == KSignal) {
            signalStripCell(a, tx, o.y, rowH);   // the same four steps in every mode, with its own tooltip
        } else {
            if (!it.label.empty()) tx = put(tx, nullptr, u32(T.dim), it.label) + 5 * gUi;
            tx = put(tx, mono, it.col, it.value);
            if (it.k == KCpu) {
                cpuSparkDraw(dl, ImVec2(tx + 5 * gUi, o.y + rowH * 0.3f), ImVec2(sparkW, rowH * 0.4f), u32(cpuLv ? cpuCol : T.dim), u32(T.edge), cores);
                if (hov) {
                    ImGui::BeginTooltip();
                    ImGui::Text(tr("Process CPU: %.0f%% (100%% = one core). The line is the last 30 s; the thin rule is 85%% of the cores."), cpuPct);
                    if (run && sl.live) ImGui::Text(tr("DSP load: %.0f%% of real time on the sample thread (processing time, not lost samples)"), sl.loadPct);
                    if (run && sl.live && sl.deliveredPct >= 0)
                        ImGui::Text(sl.rateLow ? "Samples arriving: %.1f%% of the set rate (below 97%%: the radio or its driver)" : "Samples arriving: %.1f%% of the set rate", sl.deliveredPct);
                    ImGui::TextDisabled(tr("Drawing is slowed when nothing moves and paused while hidden."));
                    ImGui::EndTooltip();
                }
            } else if (it.k == KLoad || it.k == KDrop) lossTooltip(sl);
            else if (it.k == KMem && hov) ImGui::SetTooltip("%s", tr("The memory this program uses now"));
        }
        x += w;
    }
    // the right side: the "too slow" fix, the last log line (as much as fits), the clock at the edge
    const float rightX = R - rightW;
    ImGui::SetCursorScreenPos(ImVec2(x + pad, ty));
    if (cpuReliefStrip(a, rightX)) x = ImGui::GetItemRectMax().x;
    {
        size_t n = 0;
        const std::vector<std::string> lines = a.engine.logSnapshot(n);
        const float room = rightX - x - divW;
        if (!lines.empty() && room > 60 * gUi) {
            divider(x + pad);
            // without the "12.34s " of the log: the line is the newest one
            const std::string& last = lines.back();
            size_t cut = last.find_first_not_of(" 0123456789.");
            cut = cut != std::string::npos && cut > 0 && last.compare(cut, 2, "s ") == 0 ? last.find_first_not_of(' ', cut + 1) : 0;
            const std::string t = ellipsize(last.substr(cut == std::string::npos ? 0 : cut), room, fs);
            dl->AddText(ImGui::GetFont(), fs, ImVec2(x + divW, ty), u32(T.dim), t.c_str());
        }
    }
    if (showClock) {
        divider(rightX);
        ImGui::SetCursorScreenPos(ImVec2(rightX + divW - pad, o.y));
        ImGui::InvisibleButton("##clock", ImVec2(clockW + pad, rowH));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The time, as set in Settings > Time display"));
        put(rightX + divW - pad + pad * 0.5f, mono, u32(T.dim), clock);
    }
}

// one item of the Receive ... Advanced menus
static void toolMenuItem(App& a, const menugroups::ToolItem& it) {
    using T = menugroups::Tool;
    const char* lab = tr(it.label);
    auto tip = [](const char* t) { if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(t)); };   // t is already tr()-ed at the call
    auto group = [&](WinGroup g, const char* key = nullptr) { const bool on = windowGroupOpen(a, g); if (ImGui::MenuItem(lab, key, on)) windowGroupShow(a, g, !on); };
    switch (it.id) {
        case T::Frequencies: group(WinGroup::Frequencies, inputmap::shortcut(inputmap::Action::FreqDbWin).c_str());
            tip(tr("The frequencies you keep, the known frequencies of every mode, and the satellite transmitters")); break;
        case T::Memory: memoryMenu(a); break;   // the quick list of the memories, and Store current
        case T::SharedChannels: if (ImGui::MenuItem(lab, nullptr, false, sharedChannelsAvailable(a))) openSharedChannels(a); break;   // the crowd-sourced OnAir-channels data
        case T::Passes: ImGui::MenuItem(lab, nullptr, &a.passesOpen); break;
        case T::Trunking: ImGui::MenuItem(lab, nullptr, &a.trunkPoolOpen); break;
        case T::Map: ImGui::MenuItem(lab, nullptr, &a.mapOpen);
            tip(tr("A world map: find a position by coordinates or Maidenhead locator, distance and bearing from your location")); break;
        case T::Messages: group(WinGroup::History);
            tip(tr("Every decoded message, and one search for a call sign, ICAO address, MMSI or frequency")); break;
        case T::Transcripts: if (ImGui::MenuItem(lab, nullptr, tx::windowOpen())) tx::windowOpen() = !tx::windowOpen();
            tip(tr("What is said on the airband and other voice channels, as text: live captions, search, export. Off until you turn it on.")); break;
        case T::InView: group(WinGroup::InView);
            tip(tr("Every signal of the capture found and decoded at once, and SSB voice organised into conversations")); break;
        case T::Recordings: group(WinGroup::Recordings);
            tip(tr("Every recording in one list, the timed jobs that make them, and the decoded pictures")); break;
        case T::Alerts: group(WinGroup::Alerts);
            tip(tr("Watchlists, rules and scripts, recording when a decode matches, and what a scan hit does")); break;
        case T::VoiceKeys: ImGui::MenuItem(lab, nullptr, &a.voiceKeysOpen);
            tip(tr("Your own decryption keys for digital voice (P25, NXDN). Nothing is decrypted without a key you add.")); break;
        case T::Data: group(WinGroup::Data);
            tip(tr("Reference data, maps and airports to use without internet, and a backup of everything you set up")); break;
        case T::SignalLab: group(WinGroup::SignalLab);
            tip(tr("Blind analysis of an unknown digital signal: select it on the spectrum (Identify or Shift+drag) or load a recording")); break;
        case T::ModeBuilder: ImGui::MenuItem(lab, nullptr, &a.modeBuilderOpen); break;
        case T::Df: ImGui::MenuItem(lab, nullptr, &a.dfOpen); break;
        case T::PassiveRadar: ImGui::MenuItem(lab, nullptr, &a.passiveRadarOpen); break;
        case T::Rfi: ImGui::MenuItem(lab, nullptr, &a.rfiOpen); break;
        case T::Propagation: ImGui::MenuItem(lab, nullptr, &a.propOpen);
            tip(tr("Where a transmitter can be received: predicted SNR on the map from power, frequency, time and the SNR you need. No terrain.")); break;
        case T::AntDesigner: ImGui::MenuItem(lab, nullptr, &a.antdOpen);
            tip(tr("Design and model wire antennas: templates, impedance and SWR across a band, radiation pattern, optimiser, calculators")); break;
        case T::Rotator: ImGui::MenuItem(lab, nullptr, &a.rotatorOpen); break;
        case T::Calibrate: if (ImGui::MenuItem(lab)) calibrateFrequencyOpen(a);
            tip(tr("Measure this radio's frequency error (ppm) against an FM station, an ATSC pilot, a time-signal carrier, or by typing what you see")); break;
        case T::Feeds: group(WinGroup::Sharing);
            tip(tr("Send what is decoded to websites and other programs, MQTT, a webhook or Wireshark")); break;
        case T::EchoLink: ImGui::MenuItem(lab, nullptr, &a.echolinkOpen); break;
        case T::Swarm: ImGui::MenuItem(lab, nullptr, &a.swarmOpen); break;
        case T::Transmit: ImGui::MenuItem(lab, nullptr, &txViewFlag()); break;
        case T::Generators: group(WinGroup::Generators);
            tip(tr("Make a transmit signal as a file, or an MPEG transport stream from a camera, picture or video. No radio, nothing is transmitted.")); break;
        case T::Esp32: ImGui::MenuItem(lab, nullptr, &a.esp32Open); break;
        case T::Kscope: ImGui::MenuItem(lab, nullptr, &a.kscopeOpen);
            tip(tr("A Quansheng UV-K1 or UV-K5 V3 (F4HWN firmware, KScope app) as a level scanner over its USB cable")); break;
        case T::Plugins: ImGui::MenuItem(lab, nullptr, &a.pluginsOpen); break;
        case T::Count: break;
    }
}

// The Receive, Decode, Analyse and Advanced menus (app/ui/menu_groups.h holds the table; docs/MENUS-5.3.md). The Server menu's items are drawn by
// mapSendServerMenu() through serverToolItems() (map_send.cpp).
static void toolsOfMenu(App& a, menugroups::Menu m) {
    int n = 0;
    const menugroups::ToolItem* items = menugroups::toolItems(n);
    for (int i = 0; i < n; i++) if (items[i].menu == m) toolMenuItem(a, items[i]);
}
static void toolMenu(App& a, menugroups::Menu m) {
    if (ImGui::BeginMenu(tr(menugroups::menuTitle(m)))) { toolsOfMenu(a, m); ImGui::EndMenu(); }
}

// the View menu: the workspace, docking, touch, brightness, text size, time, language
static menugroups::TopMenu gAltMenu = menugroups::TopMenu::None;   // the menu Alt+letter asked for this frame (set in menuBar)

static void viewMenu(App& a) {
    gViewMenuCentre = ImVec2(ImGui::GetCursorScreenPos().x + ImGui::CalcTextSize(tr("View")).x * 0.5f + 6 * gUi, ImGui::GetCursorScreenPos().y + ImGui::GetFrameHeight() * 0.5f);
    menuAccelOpen((int)menugroups::TopMenu::View, tr("View"));
    if (ImGui::BeginMenu(tr("View"))) {
        if (ImGui::BeginMenu(tr("Layout"))) {
            canvas::layoutMenuItem(a);   // Workspace: blocks on a blank canvas (app/canvas)
            if (ImGui::MenuItem(tr("Touch interface"), nullptr, &a.touchUi)) savePrefs(a);   // the same flag as the side panel: big targets, bottom dock (ui/touch.h)
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("For tablets and touch screens: big buttons, an on-screen keypad for the frequency, a full-screen mode picker."));
            if (ImGui::BeginMenu(tr("Touch control size"))) {   // #139: the touch interface's buttons and bars, applied at once
                for (int i = 0; i < touch::kTouchSizes; i++)
                    if (ImGui::MenuItem(tr(touch::touchSizeNames()[i]), nullptr, a.touchSize == i)) { a.touchSize = i; savePrefs(a); }
                ImGui::EndMenu();
            }
            dockMenu(a);   // Docking (ui2_dock.cpp)
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu(tr("Brightness"))) { themeChoice(a, true); ImGui::EndMenu(); }
        if (ImGui::BeginMenu(tr("Text size"))) {
            int pct = (int)std::lround(a.uiTextScale * 100);
            ImGui::SetNextItemWidth(160 * gUi);
            if (ImGui::SliderInt("##txtsz", &pct, 80, 200, "%d%%")) a.uiTextScale = std::max(0.8f, std::min(2.f, pct / 100.f));
            if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
            for (int p : {80, 100, 125, 150, 200}) {
                char l[16]; snprintf(l, sizeof l, "%d%%", p);
                if (ImGui::MenuItem(l, nullptr, pct == p)) { a.uiTextScale = p / 100.f; savePrefs(a); }
            }
            ImGui::TextDisabled("%s", tr("Ctrl + / Ctrl - / Ctrl 0"));
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu(tr("Time"))) { timeDisplayChoice(true); ImGui::EndMenu(); }
        if (ImGui::BeginMenu(tr("Language"))) { languageMenuItems(a); ImGui::EndMenu(); }
        if (ImGui::MenuItem(tr("Controls (keys and mouse) ..."), inputmap::shortcut(inputmap::Action::ControlsWin).c_str(), &inputmap::windowOpen())) {}
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("What the mouse wheel, keys and extra mouse buttons do on the spectrum and waterfall: zoom, tune, pan, step size, shortcuts"));
        ImGui::Separator();
        if (ImGui::BeginMenu(tr("Power and system"))) {
            if (ImGui::MenuItem(tr("Performance overlay"), nullptr, &a.perfOverlay)) savePrefs(a);
            if (ImGui::MenuItem(tr("Verbose logging"), nullptr, &a.verboseLog)) savePrefs(a);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Adds USB transfer counts, bytes per second, stall detections and restarts and frame times to the log. For bug reports: switch it on, reproduce the problem, then Save bug report (Diagnostics)."));
            ImGui::Separator();
            if (ImGui::BeginMenu(tr("Power"))) {   // battery life: dect2/power/power.h (update rates, background work) and app/ui/frame_pace.h (redraws)
                static const char* lp[3] = {N_("Low power mode: off"), N_("Low power mode: automatic (on battery or hot)"), N_("Low power mode: always")};
                for (int i = 0; i < 3; i++) {
                    if (ImGui::MenuItem(tr(lp[i]), nullptr, a.powerLowMode == i)) { a.powerLowMode = i; savePrefs(a); }
                    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("While it applies: the spectrum and telemetry update less often, the window redraws at 30 fps when you type and at 10 fps behind other windows. A playing TV picture keeps its frame rate."));
                }
                ImGui::Separator();
                if (ImGui::MenuItem(tr("Reduce CPU when hidden"), nullptr, &a.reduceCpuHidden)) savePrefs(a);
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("No drawing while the window is minimised or hidden. Decoding goes on."));
                static const char* sh[3] = {N_("Save power when hidden: off"), N_("Save power when hidden: on battery"), N_("Save power when hidden: always")};
                for (int i = 0; i < 3; i++) if (ImGui::MenuItem(tr(sh[i]), nullptr, a.powerHidden == i)) { a.powerHidden = i; savePrefs(a); }
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("While the window is minimised or hidden: the spectrum and telemetry update a few times a second and scans wait. Decoding and audio go on."));
                ImGui::EndMenu();
            }
            rcaps::viewMenuItem();   // Low-power drawing (gfx/render_caps.h)
            ImGui::Separator();
            {   // opt-in Discord Rich Presence
                const bool have = *discord::appId() != 0;
                ImGui::BeginDisabled(!have);
                if (ImGui::MenuItem(tr("Show in Discord"), nullptr, &a.discordOn)) savePrefs(a);
                ImGui::BeginDisabled(!a.discordOn);
                if (ImGui::MenuItem(tr("Show the frequency"), nullptr, &a.discordFreq)) savePrefs(a);
                ImGui::EndDisabled();
                ImGui::EndDisabled();
                ImGui::SameLine();
                ImGui::TextDisabled("(?)");
                if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    ImGui::SetTooltip("%s", tr(have ? "Shows on your Discord profile that you are using OnAir SDR, the mode and the frequency. Needs the Discord desktop app running." : "Discord application ID not set in this build"));
            }
            ImGui::EndMenu();
        }
        if (ImGui::BeginMenu(tr("Reset view"))) {
            if (ImGui::MenuItem(tr("Restore the default view"), inputmap::shortcut(inputmap::Action::RestoreView).c_str())) restoreDefaultView(a);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Back to the default interface: no workspace, no docking, no touch mode"));
            if (ImGui::MenuItem(tr("Reset layout"))) { if (!a.touchUi) layoutReset();   // forgets the saved window positions of every mode
                ownWindowsReset();   // windows on another screen come back into the main window
                a.splitSide = a.splitRight = a.splitBottom = a.splitStage = 0; a.stageOn = true;
                specWaterfallSplit() = 0.5f; generalLayoutReset(); uniLayoutReset(a); savePrefs(a); }   // also the spectrum / waterfall bar, so a waterfall squeezed away comes back
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Forgets the saved window positions of every mode and the sizes of the panels"));
            if (ImGui::MenuItem(tr("Reset spectrum"), inputmap::shortcut(inputmap::Action::SpecReset).c_str())) resetSpectrum(a);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Put the panels back to their automatic sizes (drag the bars between panels to resize them)"));
            ImGui::EndMenu();
        }
        if (ImGui::MenuItem(tr("Full screen"), inputmap::shortcut(inputmap::Action::Fullscreen).c_str(), gWindow && glfwGetWindowMonitor(gWindow))) toggleFullscreen();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", inputmap::tip(tr("Fill the display, hiding the taskbar (F11 or Alt+Enter). The same shortcut leaves it."), inputmap::Action::Fullscreen).c_str());
        ImGui::EndMenu();
    }
}

// the right end of the menu bar: credit, Credits, Support, the update button and Clear all. One row of chips: the same height, border and
// background, one gap between them, centred in the bar. Placed from the width the row had last frame (it follows the update button's label).
static float gBarRestW = 0;
// Discord icon chip for the menu bar; true when clicked
// the Discord invite: the same height as the text buttons beside it (a small button's height, the text line), the icon fitted inside
static bool discordButton() {
    ImGui::PushID("discord_invite");
    const float h = ImGui::GetTextLineHeight();
    const ImVec2 sz(h * 1.5f, h);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool clicked = ImGui::InvisibleButton("##dc", sz);
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (hov) dl->AddRectFilled(p, ImVec2(p.x + sz.x, p.y + sz.y), IM_COL32(88, 101, 242, 255), 2.f * gUi);
    icons::draw(Ic::Discord, ImVec2(p.x + sz.x * 0.5f, p.y + sz.y * 0.5f), h * 0.72f, hov ? IM_COL32(255, 255, 255, 255) : IM_COL32(150, 165, 245, 255), dl);
    if (hov) ImGui::SetTooltip("%s", tr("Join the OnAir SDR Discord"));
    ImGui::PopID();
    return clicked;
}
// The items at the right end of the menu bar (credit, Credits, Support, Discord, version, Clear all). 4.0: flat like the status bar: no frames,
// a faint fill only under the pointer, thin rules between items, every item the height of the text line and centred in the bar, so there is
// a gap above and below whatever the text size and typography (the bar's height comes from the frame padding pushed in menuBar()).
static void menuBarRight(App& a, float rightEdge) {
    const ImGuiStyle& ist = ImGui::GetStyle();
    const float g = 6.f * gUi, margin = 12.f * gUi, W = rightEdge;
    const char* credit = "by Kristijonas Adomaitis";
    const float cw = ImGui::CalcTextSize(credit).x + 2.f * ist.FramePadding.x;
    const float lineH = ImGui::GetTextLineHeight();
    const float y = std::max(1.f * gUi, std::floor((ImGui::GetWindowHeight() - lineH) * 0.5f));   // centred in the bar itself
    const float minX = ImGui::GetCursorPosX() + 20 * gUi;
    const float xRest = gBarRestW > 0 ? W - margin - gBarRestW : W - margin - 400 * gUi;
    const bool showBy = gBarRestW > 0 && xRest - 2 * g - 1 - cw > minX;   // the 'by' text goes first when the menu bar is narrow
    static float leastW = 0;   // the version and Clear all alone
    const bool least = gBarRestW > 0 && xRest < minX;   // no room for all: an update must still be in sight
    if (least && W - margin - leastW < minX) return;
    ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(1, 1, 1, 0));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1, 1, 1, 0.09f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1, 1, 1, 0.14f));
    ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(1, 1, 1, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameBorderSize, 0.f);
    const ImVec4 dimText(0.62f, 0.68f, 0.75f, 1);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImU32 rule = IM_COL32(255, 255, 255, 34);
    // SmallButton lowers itself by the line's text-baseline offset (ImGuiButtonFlags_AlignTextBaseLine): the menu bar line carries the bar's
    // extra frame padding there, so every text button sat that much below the centre and touched the bar's bottom line. No shift: the
    // items are placed at y exactly, the same y as the Discord button and the rules.
    const auto noBaseShift = []() { ImGui::GetCurrentWindow()->DC.CurrLineTextBaseOffset = 0.f; };
    const auto next = [&]() {   // a thin rule in the middle of the gap, then the next item on the same centred line
        const float rx = ImGui::GetItemRectMax().x + g, top = ImGui::GetWindowPos().y + y;
        dl->AddLine(ImVec2(rx + 0.5f, top + 2 * gUi), ImVec2(rx + 0.5f, top + lineH - 2 * gUi), rule);
        ImGui::SameLine(0, 2 * g + 1); ImGui::SetCursorPosY(y); noBaseShift();
    };
    if (showBy) {
        ImGui::SameLine(); ImGui::SetCursorPosX(xRest - 2 * g - 1 - cw); ImGui::SetCursorPosY(y); noBaseShift();   // not SameLine(x): inside a menu bar it counts from after the padding
        ImGui::PushStyleColor(ImGuiCol_Text, dimText);
        if (ImGui::SmallButton(credit)) { a.creditsOpen = true; a.creditsTab = 0; }
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Thank you to everyone who reported bugs, sent recordings and opened pull requests."));
        next();
    } else { ImGui::SameLine(); ImGui::SetCursorPosX(least ? W - margin - leastW : xRest); ImGui::SetCursorPosY(y); noBaseShift(); }
    const float x0 = ImGui::GetCursorScreenPos().x;
    if (!least) {
        if (ext::hasTopBar()) { ext::topBar(); next(); }
        ImGui::PushStyleColor(ImGuiCol_Text, dimText);
        supportButton();
        ImGui::PopStyleColor();
        next();
        if (discordButton()) dect2::openUrl(appcodec::discordInviteUrl());
        next();
    }
    updateButton(a);
    next();
    // Clear all, back in sight (5.4): 5.3 had left it only in the File menu. The question before it clears is clearAllDialog()
    ImGui::PushStyleColor(ImGuiCol_Text, dimText);
    if (ImGui::SmallButton(tr("Clear all##clearall"))) clearAllAsk();
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Clears all previous data: the decoded lists of every mode, on every open receiver (asks first)"));
    (least ? leastW : gBarRestW) = ImGui::GetItemRectMax().x - x0;
    ImGui::PopStyleVar();
    ImGui::PopStyleColor(4);
}

void restoreDefaultView(App& a) {
    a.touchUi = false; a.dockOn = false;
    canvas::setOn(false);   // the Workspace layout off too
    savePrefs(a);
}

// File, View, Tools, Settings, Help. The modes are in the drop-down of the control row (ui/mode_picker.cpp).
static void fullMenus(App& a) {
    const bool running = a.engine.running();
    menuAccelOpen((int)menugroups::TopMenu::File, tr("File"));
    if (ImGui::BeginMenu(tr("File"))) {
        if (ImGui::MenuItem(tr(running ? "Stop receiver" : "Start receiver"), "Space")) { if (running) a.engine.stop(); else startReceiver(a); }
        ImGui::Separator();
        undoMenuItems(a);   // #1000
        ImGui::Separator();
        workspaceMenu(a);
        ImGui::Separator();
        incognitoMenuItem();
        if (ImGui::MenuItem(tr("Streamer mode"), nullptr, streamer::on())) plat::prefs().setB("streamerMode", !streamer::on());   // hides the location and addresses (Settings > Streamer)
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Clear all decoded data..."))) clearAllAsk();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Empties the decoded lists of every mode, on every open receiver. Asks first."));
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Exit program"), "Alt+F4")) { if (gWindow) glfwSetWindowShouldClose(gWindow, GLFW_TRUE); }
        ImGui::EndMenu();
    }
    viewMenu(a);
    menuAccelOpen((int)menugroups::TopMenu::Tools, tr("Tools"));
    const bool tools = ImGui::BeginMenu(tr("Tools"));
    if (tools) {
        toolMenu(a, menugroups::Menu::Receive);
        toolMenu(a, menugroups::Menu::Decode);
        toolMenu(a, menugroups::Menu::Analyse);
    }
    mapSendServerMenu(a, tools);   // its pop-ups are drawn every frame, open menu or not
    if (tools) {
        toolMenu(a, menugroups::Menu::Advanced);
        if (ImGui::MenuItem(tr("Voice monitor"))) voiceui::open();   // a tool, not help (it was under Help)
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Browse all modes..."), "M")) modePickerOpen(a);
        {   // the list under the mode button, or the large window with a card for each mode
            const bool big = plat::prefs().getI("modePickerStyle", 0) == 1;
            if (ImGui::MenuItem(tr("Modes in a large window"), nullptr, big)) plat::prefs().setI("modePickerStyle", big ? 0 : 1);
        }
        if (ImGui::MenuItem(tr("Modes shown..."))) a.modeVisOpen = true;
        ImGui::EndMenu();
    }
    if (gAltMenu == menugroups::TopMenu::Settings) { settingsOpen() = !settingsOpen(); gAltMenu = menugroups::TopMenu::None; }   // Alt+S
    if (ImGui::MenuItem(tr("Settings"), inputmap::shortcut(inputmap::Action::OpenSettings).c_str())) settingsOpen() = !settingsOpen();   // a window of its own, not a submenu (Ctrl+, by default; the menu shows the user's key)
    menuAccelOpen((int)menugroups::TopMenu::Help, tr("Help"));
    if (ImGui::BeginMenu(tr("Help"))) {
        if (ImGui::MenuItem(tr("Run setup again"))) setupWizardOpen(a);
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Documentation"))) dect2::openUrl("https://on-air.dev/docs/");
        if (ImGui::MenuItem(tr("Troubleshooting"))) dect2::openUrl("https://on-air.dev/docs/troubleshooting/");
        if (ImGui::MenuItem(tr("Hardware"))) a.hardwareOpen = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("This computer, the minimum requirements and which video and audio formats work here"));
        if (ImGui::MenuItem(tr("Voice codecs"))) a.voiceCodecsOpen = true;
        if (ImGui::MenuItem(tr("Website"))) dect2::openUrl("https://on-air.dev/");
        if (ImGui::MenuItem(tr("Join the OnAir SDR Discord"))) dect2::openUrl(appcodec::discordInviteUrl());
        if (ImGui::MenuItem(tr("Credits and licences"))) { a.creditsOpen = true; a.creditsTab = 1; }
        ImGui::Separator();
        if (ImGui::MenuItem(tr("Report a problem"), "Ctrl+D")) debugReportRequest();
        if (ImGui::MenuItem(tr("Copy diagnostics"))) { ImGui::SetClipboardText(diagnosticsText(a).c_str()); a.diagCopiedAt = ImGui::GetTime(); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Copies the version, system, radios, messages and radio log lines, for a bug report"));
        ImGui::EndMenu();
    }
}

// one line of the window: the menus, undo and redo, the links, Real | SimTX and Receive | Transmit | Ham | Scan at the right edge
static float gViewSwitchW = 0;   // as wide as it was last frame (SimTX and a running transmitter add to it)
static void menuRow(App& a) {
    fullMenus(a);
    undoBarButtons(a);   // #1000: the two arrows after the menus
    const float right = ImGui::GetWindowWidth() - gViewSwitchW;
    menuBarRight(a, right);
    ImGui::SameLine(); ImGui::SetCursorPos(ImVec2(right, 0));
    gViewSwitchW = txViewSwitch(a, ImGui::GetWindowHeight());
}
static float menuPadY() { return std::floor(std::max(2.f, (26 * gUi - ImGui::GetFontSize()) * 0.5f)); }   // 26 px: the menu titles and the buttons at the right end get room above and below their text

// 5.8: on the Receive view the frequency is large, over the height of both rows, and the menus and the controls share the space beside it.
// A window too narrow for that keeps the menus in a row of their own.
constexpr float kBigDigits = 38.f;
static float gBigFreqW = 0;   // Start / Stop and the large frequency, measured
static bool topJoined(App& a) {
    if (currentView() != View::Rx || canvas::active(a) || a.touchUi) return false;
    const ImGuiStyle& st = ImGui::GetStyle();
    float menus = 0;
    for (const char* t : {"File", "View", "Tools", "Settings", "Help"}) menus += ImGui::CalcTextSize(tr(t)).x + 2 * st.ItemSpacing.x;
    menus += 5 * ImGui::GetFontSize() + gViewSwitchW;
    const float controls = 440 * gUi + (isGeneralFamily(a.family) ? 160 * gUi : 0.f);   // the star, the mode, Memory and the smallest volume
    return ImGui::GetIO().DisplaySize.x >= (gBigFreqW > 0 ? gBigFreqW : 500 * gUi) + std::max(menus, controls) + 24 * gUi;
}

float menuBar(App& a) {
    float menuH = 0;
    // #596: Alt+letter opens the menu (ImGui has no mnemonics); not while typing, not with Ctrl/Shift/Super, not on macOS where Option types characters
    gAltMenu = menugroups::TopMenu::None;
    {
        const ImGuiIO& io = ImGui::GetIO();
        if (io.KeyAlt && !io.KeyCtrl && !io.KeyShift && !io.KeySuper && !io.WantTextInput && !io.ConfigMacOSXBehaviors)
            for (int k = ImGuiKey_A; k <= ImGuiKey_Z; k++)
                if (ImGui::IsKeyPressed((ImGuiKey)k, false)) { gAltMenu = menugroups::menuForAccelerator((char)('a' + (k - ImGuiKey_A))); break; }
    }
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImGui::GetStyle().FramePadding.x, menuPadY()));
    if (topJoined(a)) {   // the menus are in the control row: topBar() draws them
    } else if (ImGui::BeginMainMenuBar()) {
        menuH = ImGui::GetWindowHeight();
        menuRow(a);
        ImGui::EndMainMenuBar();
    }
    ImGui::PopStyleVar();
    workspaceDialogs(a);
    clearAllDialog(a);
    creditsWindow(a);
    appcodec::voiceCodecsWindow(a);
    hardwareWindow(a);
    voiceui::window(a);
    voiceKeysWindow(a);
    inputmap::window();
    tx::windowPanel(a);
    modeVisibilityWindow(a);
    settingsWindow(a);
    badgesui::window(a);   // Server > Badges... and the "Badge earned" toast (app/badges)
    backupWindow(a);
    tx::captionsWindow(a);
    return menuH;
}

// The control row: Start / Stop, the frequency, the bookmark star, the mode, the signal and converter levels; at the right end the sound (mute,
// volume, sound settings) and Record. A narrow window takes width from the volume slider, then from the levels, then hides the levels and the memories.
void topBar(App& a, ImVec2 disp) {
    const bool joined = topJoined(a);
    const float bh = std::floor(30 * gUi), padX = std::floor(8 * gUi), gap = std::floor(12 * gUi);
    const float menuH = joined ? ImGui::GetFontSize() + 2 * menuPadY() : 0.f, rowY = joined ? menuH + std::floor(4 * gUi) : std::floor(8 * gUi);
    const float rowH = rowY + bh + std::floor((joined ? 7 : 8) * gUi);
    ImGui::PushStyleColor(ImGuiCol_ChildBg, kRail);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::BeginChild("##top", ImVec2(0, rowH), ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    tgRect(a, TgToolbar);
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImGui::GetStyle().FramePadding.x, std::floor((bh - ImGui::GetFontSize()) * 0.5f)));   // every control of the row is 30 px high
    {
        const bool running = a.engine.running();
        const ImVec2 w = ImGui::GetWindowPos(), o(w.x + padX, w.y + rowY);
        const float right = w.x + disp.x - padX;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const auto at = [](float x, float y) { ImGui::SetCursorScreenPos(ImVec2(std::floor(x), std::floor(y))); };
        const auto rule = [&](float x, float y0, float y1) { dl->AddLine(ImVec2(std::floor(x) + 0.5f, y0), ImVec2(std::floor(x) + 0.5f, y1), ImGui::GetColorU32(ImGuiCol_Separator), 1.f); };
        const float runH = joined ? std::floor(40 * gUi) : bh, size = joined ? kBigDigits : 27.f, midY = joined ? w.y + rowH * 0.5f : o.y + bh * 0.5f;
        at(o.x, midY - runH * 0.5f);
        if (runButton(running, runH) || (!running && a.wizStart)) { if (running) a.engine.stop(); else startReceiver(a); a.wizStart = false; }
        at(ImGui::GetItemRectMax().x + gap, midY - size * gUi * 0.6f);
        float x = freqDigits(a, size);
        if (joined) {   // the menus above, the controls below, beside the frequency
            x += gap;
            gBigFreqW = x + gap - w.x;
            rule(x, w.y + 6 * gUi, w.y + rowH - 7 * gUi);
            x += gap;
            at(x - 6 * gUi, w.y);
            const ImVec2 usualPad = ImGui::GetStyle().WindowPadding;
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImGui::GetStyle().FramePadding.x, menuPadY()));
            ImGui::PushStyleColor(ImGuiCol_MenuBarBg, kRail);
            ImGui::BeginChild("##menurow", ImVec2(w.x + disp.x - ImGui::GetCursorScreenPos().x, menuH), 0, ImGuiWindowFlags_MenuBar | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, usualPad);   // the row has none, but the menus it opens do (#1155)
            if (ImGui::BeginMenuBar()) { menuRow(a); ImGui::EndMenuBar(); }
            ImGui::PopStyleVar();
            ImGui::EndChild();
            ImGui::PopStyleColor();
            ImGui::PopStyleVar(2);
        } else x += 6 * gUi;
        {   // the star: one press keeps this frequency, mode and filter as a bookmark, the next removes it
            const bool on = memoryQuickStarred(a);
            at(x, o.y);
            if (iconFlat(Ic::Star, tr(on ? "Bookmarked (Memory, group Bookmarks). Click to remove" : "Bookmark this frequency, mode and filter (Memory, group Bookmarks). A favourite mode is the star beside it in the mode list."), on)) memoryStoreQuick(a);
            memoryUndoUnderStar(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y);
            x = ImGui::GetItemRectMax().x + (joined ? 4 * gUi : 2 * gap);
            if (!joined) rule(x - gap, o.y + bh * 0.2f, o.y + bh * 0.8f);   // the frequency and its star are one group, the mode another (#977)
        }
        at(x, o.y);
        // the least the sound needs: the speaker, a short slider, its two buttons and Record
        const float volMin = std::ceil(3 * ImGui::GetFrameHeight() + 18 * gUi + recordButtonWidth(a) + 36 * gUi);
        modePickerButtonSized(a, "##modes_top", std::clamp(right - volMin - gap - x, 90 * gUi, 170 * gUi));
        x = ImGui::GetItemRectMax().x + gap;
        if (isGeneralFamily(a.family)) {   // the General receiver's demodulator and filter (a click: the choices)
            at(x - gap * 0.5f, o.y);
            x = generalDemodChip(a) + gap;
        }
        // a narrow window shrinks before it hides: the volume slider first, then the meters (down to 130 px); the
        // Memory button goes only when even that does not fit, the meters before it. A wide one gives both what is left: no empty strip.
        const float memW = ImGui::CalcTextSize(tr("Memory")).x + 2 * ImGui::GetStyle().FramePadding.x, meterMin = std::floor(130 * gUi);
        const float volW = std::floor(std::clamp((right - x - memW - 2 * gap) * 0.42f, volMin, std::max(volMin, 420.f * gUi)));
        const float room = right - volW - x;
        if (room >= memW + gap) {   // the quick list: favourites and the most recent, Store current..., the Memory panel
            at(x - gap * 0.5f, o.y);
            memoryToolbarButton(a);
            x = ImGui::GetItemRectMax().x + gap;
        }
        const float mw = std::floor(right - volW - gap - x);
        if (mw >= meterMin) signalMeters(a, x, o.y, mw, bh);
        at(right - volW, o.y);
        volumeControl(a, volW);   // mute, volume, the sound settings, record
    }
    ImGui::PopStyleVar();
    ImGui::EndChild();
    ImGui::PopStyleColor();
    const ImVec2 p0 = ImGui::GetItemRectMin(), p1 = ImGui::GetItemRectMax();
    ImGui::GetWindowDrawList()->AddLine(ImVec2(p0.x, p1.y - 1), ImVec2(p1.x, p1.y - 1), u32(kEdge));
}

void bottomBar(App& a, ImVec2 disp) {
    kit::statusBarBegin(disp.x);
    statusLine(a);
    kit::statusBarEnd();
}

void tgRect(App& a, int id) { a.tgMin[id] = ImGui::GetWindowPos(); a.tgMax[id] = ImVec2(a.tgMin[id].x + ImGui::GetWindowSize().x, a.tgMin[id].y + ImGui::GetWindowSize().y); }

void logConsole(App& a, float h) {
    ImGui::BeginChild("##logc", ImVec2(0, h), ImGuiChildFlags_Borders);
    size_t n = 0;
    const std::vector<std::string> lines = a.engine.logSnapshot(n);
    for (const std::string& l : lines) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", tr(l.c_str())); ImGui::PopTextWrapPos(); }
    if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 2) ImGui::SetScrollHereY(1.f);
    ImGui::EndChild();
}

}  // namespace ui2

void serverToolItems(App& a) { ui2::toolsOfMenu(a, menugroups::Menu::Server); }   // the tools at the end of the Server menu (map_send.cpp)

void menuAccelOpen(int menu, const char* popupId) {   // #596: the popup id is the same string BeginMenu gets, in the same ID stack
    if (menu <= 0 || (int)ui2::gAltMenu != menu) return;
    ImGui::OpenPopup(popupId);
    ui2::gAltMenu = menugroups::TopMenu::None;
}
