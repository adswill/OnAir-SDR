// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// spectrum, waterfall, histogram and constellation plots
#include "../app.h"
#include "dect2/chanvoice/chv_plan.h"
#include "imgui_internal.h"   // the drag selftest prints the hovered window and active id on a failure
#include "heat_map.h"
#include "plot_util.h"
#include "plot_split.h"
#include "tune_drag.h"
#include "drag_tune.h"
#include "../ui/touch.h"
#include "../memory/memory_options.h"
#include "../memory/mode_bookmark.h"
#include "file_vfo.h"
#include "spec_axis.h"
#include "spec_paint.h"
#include "../ui/input_map.h"
#include "../ui/kit/kit.h"
#include "../ui/typography.h"
#include "vfo_marker.h"
#include "../drm/drm_filter_logic.h"
#include "../state/tune_worker.h"
#include "../state/listen_freq.h"
#include "view_span.h"
#include "plot_view.h"
#include "../state/receivers.h"
#include "../general/general_panels.h"
#include "../general/general_names.h"
#include "dect2/channels/freq_db.h"
#include "dect2/specan/specan_dsp.h"
#include "../bandplan/band_bars.h"
#include "../simtx/simtx_ui.h"
#include <ctime>

// Click on the spectrum or the waterfall to tune to that frequency. Settings > Radio > Drag on spectrum: Tune (the default, like SDR++) keeps
// tuning while the press is dragged (dragTuneActive below); Pan (the old OnAir) pans on a drag. The grid follows the mode: FM 0.1 MHz, DMR 12.5 kHz, else 1 kHz.
// The Identify tool: with it on (key I, or the "Identify" button), a click on a signal identifies it and a drag across it identifies what is inside;
// Shift+drag does the same without the tool. The selection is a band on the plot; the open card's region is drawn as a fainter one.
static void identifyPlotInput(App& a, int plotId) {
    static int dragPlot = -1;
    static double x0 = 0;
    const ImGuiIO& io = ImGui::GetIO();
    const bool hov = plt::IsPlotHovered();
    const bool select = a.identifyTool || io.KeyShift;
    double rlo = 0, rhi = 0;
    widePlacedPlot(a, plotId);   // the placed decoders' markers, and the middle-click popup
    if (plotId == 0 && a.engine.wideAll()) {   // Everything in view: each signal found, as a band (green decoding, amber identifying, grey off / paused)
        const double rc = radioCenterMhz(a);
        for (const dect2::WsEntry& e : a.engine.wideAllSession().entries()) {
            const double c = rc + e.offsetHz / 1e6, hw = std::max(e.bandwidthHz, 8000.0) * 0.5e-6;
            plt::Spec ws; ws.FillColor = e.state == dect2::WsState::Running ? ImVec4(0.25f, 0.85f, 0.35f, 0.16f) : e.state == dect2::WsState::Identifying ? ImVec4(0.95f, 0.8f, 0.3f, 0.16f) : ImVec4(0.6f, 0.6f, 0.6f, 0.12f);
            char nm[32]; snprintf(nm, sizeof nm, "##wab%d", e.id);
            plt::PlotVBand(nm, c - hw, c + hw, ws);
        }
    }
    if (plotId == 0 && identifyRegionMhz(rlo, rhi)) { plt::Spec rs; rs.FillColor = ImVec4(0.30f, 0.65f, 1.0f, 0.12f); plt::PlotVBand("##idregion", rlo, rhi, rs); }
    if (hov && select && ImGui::IsMouseClicked(0) && a.engine.running()) { dragPlot = plotId; x0 = plt::GetPlotMousePos().x; }
    if (dragPlot == plotId) {
        const double x1 = plt::GetPlotMousePos().x;
        if (ImGui::IsMouseDown(0)) {
            plt::Spec bs; bs.FillColor = ImVec4(0.30f, 0.65f, 1.0f, 0.22f);
            plt::PlotVBand("##idsel", std::min(x0, x1), std::max(x0, x1), bs);
        } else {
            dragPlot = -1;
            const plt::Rect lim = plt::GetPlotLimits();
            const double perPx = (lim.X.Max - lim.X.Min) / std::max(1.f, plt::GetPlotSize().x);
            if (std::fabs(x1 - x0) < 4 * perPx) identifyAt(a, x1);
            else identifyRegion(a, std::min(x0, x1), std::max(x0, x1));
        }
    }
}

// the "Identify" toggle in the corner of the spectrum, beside the other buttons
static float identifyButton(App& a, ImVec2 plotMin, ImVec2 plotSize, float rightUsed) {
    const char* lb = a.identifyTool ? tr("Identify: on###idbtn") : tr("Identify###idbtn");
    const ImVec2 sz = ImGui::CalcTextSize(lb, nullptr, true);
    const float w = sz.x + 2 * ImGui::GetStyle().FramePadding.x, m = 4 * gUi;
    const float x = plotMin.x + plotSize.x - rightUsed - w - m;
    if (x < plotMin.x + 40 * gUi || plotSize.y < sz.y + 2 * m) return 0;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(x, plotMin.y + m));
    ImVec4 bg = a.identifyTool ? pal::accent(0.55f) : ImGui::GetStyleColorVec4(ImGuiCol_FrameBg); if (!a.identifyTool) bg.w = 0.85f;
    ImGui::PushStyleColor(ImGuiCol_Button, bg);
    if (ImGui::SmallButton(lb)) a.identifyTool = !a.identifyTool;
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("What is this? Click a signal, or drag across it, and OnAir SDR says what it is and how sure it is. Key I. Shift+drag does it without the tool."));
    if (a.identifyTool && plotSize.y > 3 * sz.y + 6 * m) {
        const char* hint = tr("Identify: click a signal or drag across it. Esc or I leaves the tool.");
        const ImVec2 hs = ImGui::CalcTextSize(hint);
        const ImVec2 q(plotMin.x + (plotSize.x - hs.x) / 2, plotMin.y + plotSize.y - hs.y - 8 * gUi);
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(q.x - 6 * gUi, q.y - 2 * gUi), ImVec2(q.x + hs.x + 6 * gUi, q.y + hs.y + 2 * gUi), IM_COL32(20, 22, 26, 210), 3.f * gUi);
        ImGui::GetWindowDrawList()->AddText(q, IM_COL32(150, 200, 255, 255), hint);
    }
    restoreCursor(keep);
    return w + m;
}

// The edges of the channel band can be dragged where the width is a free choice (#274): FM's channel filter (the general receiver has its
// own handles, general_ui.cpp). True while the mouse is on an edge or holds one: the click then does not tune.
static bool lookOn(const App& a);   // a spectrum look other than OnAir (below)
static int gEdgeDrag = -1, gEdgePlot = -1;
static bool bandEdgeDragging(int plotId) { return gEdgeDrag >= 0 && gEdgePlot == plotId; }
// A recording: the tune box is dragged across the whole recorded span (only the demodulator offset moves, the spectrum stays: file_vfo.h)
static int gBoxPlot = -1;
static double gBoxGrab = 0;   // MHz from the box centre to where it was grabbed
static bool fileBoxDragging(int plotId) { return gBoxPlot >= 0 && gBoxPlot == plotId; }
static bool fileBoxDrag(App& a, int plotId) {
    if (!fileVfoActive(a) || isGeneralFamily(a.family) || a.second.drawing || a.touchUi || a.identifyTool || ImGui::GetIO().KeyShift) { gBoxPlot = -1; return false; }
    if (fileBoxDragging(plotId)) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
        if (ImGui::IsMouseDown(0)) { fileSetVfo(a, plt::GetPlotMousePos().x - gBoxGrab); return true; }
        gBoxPlot = -1;
        return true;
    }
    if (!plt::IsPlotHovered() || gBoxPlot >= 0 || !ImGui::IsMouseClicked(0)) return false;
    const ChanWidth cw = channelWidth(a);
    const plt::Rect lim = plt::GetPlotLimits();
    const ImVec2 pp = plt::GetPlotPos(), ps = plt::GetPlotSize();
    const double pLo = specaxis::mhzToPx(boxCentre(a, cw) - cw.mhz / 2, pp.x, ps.x, lim.X.Min, lim.X.Max), pHi = specaxis::mhzToPx(boxCentre(a, cw) + cw.mhz / 2, pp.x, ps.x, lim.X.Min, lim.X.Max);
    const double mx = ImGui::GetIO().MousePos.x, mid = (pLo + pHi) / 2, half = std::max((pHi - pLo) / 2, 6.0 * gUi);
    if (std::fabs(mx - mid) > half || (cw.settable && a.fmMode && specaxis::edgeUnder(mx, pLo, pHi, 4 * gUi) >= 0)) return false;   // outside the box (or on an FM filter edge): pan / click as usual
    gBoxPlot = plotId;
    gBoxGrab = plt::GetPlotMousePos().x - a.freqMhz;
    return true;
}
static bool bandEdgeDrag(App& a, int plotId) {
    if (!a.fmMode || a.touchUi || a.identifyTool) return false;
    const ChanWidth cw = channelWidth(a);
    if (cw.mhz <= 0 || !cw.settable) return false;
    const plt::Rect lim = plt::GetPlotLimits();
    const ImVec2 pp = plt::GetPlotPos(), ps = plt::GetPlotSize();
    const double mx = ImGui::GetIO().MousePos.x, mhz = plt::GetPlotMousePos().x;
    if (bandEdgeDragging(plotId)) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if (ImGui::IsMouseDown(0)) {
            const double w = specaxis::widthFromEdge(a.freqMhz, mhz, FmReceiver::kMinChannelWidthHz / 1e6, FmReceiver::kMaxChannelWidthHz / 1e6, 0.01);   // 10 kHz steps
            a.fmChanKhz = (int)std::lround(w * 1e3);
            ImGui::SetTooltip(tr("channel filter %d kHz"), a.fmChanKhz);
        } else { gEdgeDrag = gEdgePlot = -1; savePrefs(a); }
        return true;
    }
    if (!plt::IsPlotHovered() || gEdgeDrag >= 0 || (ImGui::IsMouseDown(0) && !ImGui::IsMouseClicked(0))) return false;
    const double pLo = specaxis::mhzToPx(boxCentre(a, cw) - cw.mhz / 2, pp.x, ps.x, lim.X.Min, lim.X.Max), pHi = specaxis::mhzToPx(boxCentre(a, cw) + cw.mhz / 2, pp.x, ps.x, lim.X.Min, lim.X.Max);
    if (pHi - pLo < 12 * gUi) return false;   // zoomed out so far that the edges touch: the click tunes
    const int e = specaxis::edgeUnder(mx, pLo, pHi, (a.tunerStyle > 0 ? 6.f : 4.f) * gUi);   // Simple: a hit area 12 px wide
    if (e < 0) return false;
    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    if (ImGui::IsMouseClicked(0)) { gEdgeDrag = e; gEdgePlot = plotId; }
    else ImGui::SetTooltip(tr("drag to change the channel filter (%s)"), widthText(cw.mhz).c_str());
    return true;
}

// the mode's own tuning step in MHz (what a click rounds to)
static double ownTuneGridMhz(const App& a) {
    double grid = 0.001;
    if (a.fmMode) grid = 0.1;
    else if (a.family == 9) grid = 0.0125;
    if (a.specSnapHz > 0) grid = a.specSnapHz / 1e6;   // the user's snap step (the Spectrum menu)
    return grid;
}

double clickTuneMhz(const App& a, double mhz, bool snap) {
    double lo = 0.001, hi = dect2::kMaxTuneMhz;
    const double grid = ownTuneGridMhz(a);
    const bool rec = fileSourceSelected(a);   // a recording: any frequency of the recorded span, whatever the mode's own range or raster
    if (!rec && a.family >= 6) if (const ModeTuning* mt = modeTuning(a.family + 2)) { lo = mt->minMhz; hi = mt->maxMhz; }
    if (!rec && (a.family == 4 || a.family == 1 || a.family == 3)) return NAN;   // ATSC and ISDB-T channels sit on a fixed raster: use the frequency field
    const double c = std::min(hi, std::max(lo, mhz));
    return snap ? std::round(c / grid) * grid : c;
}

bool hfdigKbdSpectrumClick(App& a, double& absMhz);   // hfdig_kbd_ui.cpp
static plotview::View& pv() { return plotview::of(plat::gPrefRx); }   // of the receiver being drawn (gfx/plot_view.h)

// ---- drag to tune (drag_tune.h): a left press tunes there and the held drag keeps tuning, snapped; Shift or Ctrl: fine steps
static struct { int plot = -1; bool moved = false, centreDefer = false, touch = false; double lastMhz = NAN, pressMhz = NAN; ImVec2 p0; } gDT;
static int gDTMenu = -1;   // a touch long press let go without a drag: 0 opens the spectrum's menu, -1 none
static struct { ImVec2 mn, sz; int frame = -100; } gSpecRect, gWaterfallRect;   // plot positions for --drag-selftest
bool livePlotShown() { return std::max(gSpecRect.frame, gWaterfallRect.frame) >= ImGui::GetFrameCount() - 1; }
bool specDragTunes(const App& a) { return a.specDrag == dragtune::Tune; }
// the mode's own channel step in Hz (FM, DMR, the user's snap), 0 when the mode has none (the drag then follows the zoom)
static double modeChannelStepHz(const App& a) {
    if (a.specSnapHz > 0) return a.specSnapHz;
    if (a.fmMode) return 1e5;
    if (a.family == 9) return 12500;
    return 0;
}
// One live step of the drag. The target style (click centres the radio) is not applied on every step: the view would run away under the
// pointer. Inside the band the marker moves, past it the radio follows, as a click without the target style does.
static void dragTuneTo(App& a, double mhz) {
    const bool keep = a.centreTuning;
    a.centreTuning = false;
    spectrumTune(a, mhz);
    a.centreTuning = keep;
}
// Capture the scale at the grab so a hardware retune that moves the view does not feed back into the drag.
static struct { int plot = -1; float startX = 0; double startMhz = 0, mhzPerPx = 0, lastMhz = 0, pressMhz = NAN; bool moved = false; } gBandDrag;
// The tuned channel is a box on the spectrum: a press inside it and a drag moves the tuning, and the plot does not pan from that drag (plt::SetupDragBand).
static void setupMainBandDrag(App& a) {
    if (isGeneralFamily(a.family) || fileVfoActive(a) || a.second.drawing || a.touchUi || a.fmScan.running || a.identifyTool ||
        ImGui::GetIO().KeyShift || !std::isfinite(clickTuneMhz(a, a.freqMhz, false))) return;
    const ChanWidth cw = channelWidth(a);
    if (cw.mhz > 0) plt::SetupDragBand(boxCentre(a, cw), cw.mhz / 2, 7 * gUi);
}
// true when the drag took the mouse
static bool mainBandDrag(App& a, int plotId) {
    const plt::Rect limits = plt::GetPlotLimits();
    if (gBandDrag.plot == plotId) {
        if (!ImGui::IsMouseDown(0)) {   // let go: a press that never moved was a click (#750), so it tunes where it landed, as a click beside the box does
            const bool click = !gBandDrag.moved && std::isfinite(gBandDrag.pressMhz);
            const double at = gBandDrag.pressMhz;
            gBandDrag.plot = -1;
            if (click && tunedrag::targetClickActs(at, a.freqMhz, radioCenterMhz(a), a.centreTuning && a.tuningMode != 1 && !a.fmMode)) spectrumTune(a, at);
            return true;
        }
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        const double dx = ImGui::GetIO().MousePos.x - gBandDrag.startX;
        if (!gBandDrag.moved && std::fabs(dx) >= 4) gBandDrag.moved = true;
        if (std::fabs(dx) >= 1 || gBandDrag.lastMhz != gBandDrag.startMhz) {
            const double target = clickTuneMhz(a, gBandDrag.startMhz + dx * gBandDrag.mhzPerPx, false);
            const double stepHz = modeChannelStepHz(a);
            const double snapped = dragtune::snapHz(target * 1e6, stepHz > 0 ? stepHz : 1.0) / 1e6;
            if (std::isfinite(snapped) && dragtune::changed(gBandDrag.lastMhz * 1e6, snapped * 1e6)) { dragTuneTo(a, snapped); gBandDrag.lastMhz = snapped; }
        }
        return true;
    }
    if (gBandDrag.plot >= 0 || !plt::IsDragBandHovered()) return false;
    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    if (ImGui::IsMouseClicked(0)) {
        gBandDrag = {plotId, ImGui::GetIO().MousePos.x, a.freqMhz,
                     (limits.X.Max - limits.X.Min) / plt::GetPlotSize().x, a.freqMhz,
                     clickTuneMhz(a, plt::GetPlotMousePos().x), false};
        return true;
    }
    return false;
}

static void centreClick(App& a, double mhz) {   // the target style's click: the radio centres on it, the view follows
    const double oldC = radioCenterMhz(a);
    spectrumTune(a, mhz);
    const double newC = radioCenterMhz(a);
    if (a.centreTuning && a.tuningMode != 1 && std::fabs(newC - oldC) > 1e-9 && pv().hi > pv().lo) {   // the radio moved to the click: the view follows, the signal in its middle
        const double fs = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6;
        const tunedrag::View v = tunedrag::centreView(pv().lo, pv().hi, mhz, newC - fs / 2, newC + fs / 2);
        pv().lo = v.lo; pv().hi = v.hi;
    }
}
static void dragTuneActive(App& a, int plotId) {
    ImGuiIO& io = ImGui::GetIO();
    if (!ImGui::IsMouseDown(0)) {   // let go
        const bool moved = gDT.moved;
        gDT.plot = -1;
        if (!moved && gDT.touch) {   // a long press without a drag: the spectrum's menu, as the long press always gave; on the waterfall it tunes
            if (plotId == 0) gDTMenu = 0;
            else if (!std::isnan(gDT.pressMhz)) spectrumTune(a, gDT.pressMhz);
        } else if (!moved && gDT.centreDefer && !std::isnan(gDT.pressMhz) &&
                   tunedrag::targetClickActs(gDT.pressMhz, a.freqMhz, radioCenterMhz(a), true)) centreClick(a, gDT.pressMhz);
        return;
    }
    if (!gDT.moved && dragtune::moved(io.MousePos.x - gDT.p0.x, io.MousePos.y - gDT.p0.y)) gDT.moved = true;
    ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
    if (!gDT.moved) return;
    const plt::Rect lim = plt::GetPlotLimits();
    const ImVec2 ps = plt::GetPlotSize();
    const double x = std::min(lim.X.Max, std::max(lim.X.Min, plt::GetPlotMousePos().x));
    const double hzPerPx = (lim.X.Max - lim.X.Min) * 1e6 / std::max(1.f, ps.x);
    const bool fine = io.KeyShift || io.KeyCtrl;
    const double step = dragtune::dragStepHz(modeChannelStepHz(a), ownTuneGridMhz(a) * 1e6, hzPerPx, fine);
    double mhz = clickTuneMhz(a, x, false);
    if (std::isnan(mhz)) return;
    mhz = dragtune::snapHz(mhz * 1e6, step) / 1e6;
    if (dragtune::changed(gDT.lastMhz * 1e6, mhz * 1e6)) { dragTuneTo(a, mhz); gDT.lastMhz = mhz; }
    ImGui::SetTooltip(tr("%.4f MHz  (step %s%s)"), mhz, widthText(step / 1e6).c_str(), fine ? tr(", fine") : "");
}
// A new press on the plot body: true when the drag to tune took it
static bool dragTunePress(App& a, int plotId) {
    if (!specDragTunes(a) || gDT.plot >= 0 || !plt::IsPlotHovered()) return false;
    const bool touchUi = touch::on();
    const bool start = touchUi ? touch::longPressHeld() : ImGui::IsMouseClicked(0) && !plt::PressOnScale();
    if (!start) return false;
    const double mhz = clickTuneMhz(a, plt::GetPlotMousePos().x);
    if (std::isnan(mhz)) return false;
    const bool centreStyle = a.centreTuning && a.tuningMode != 1 && !a.fmMode;
    gDT.plot = plotId; gDT.moved = false; gDT.touch = touchUi; gDT.p0 = ImGui::GetIO().MousePos; gDT.pressMhz = mhz;
    gDT.centreDefer = centreStyle;
    gDT.lastMhz = centreStyle || touchUi ? NAN : mhz;
    if (!centreStyle && !touchUi && tunedrag::targetClickActs(mhz, a.freqMhz, radioCenterMhz(a), false)) spectrumTune(a, mhz);   // the press tunes there (SDR++)
    return true;
}
static void clickToTune(App& a, int plotId) {
    if (gBandDrag.plot == plotId) { mainBandDrag(a, plotId); return; }
    if (gDT.plot == plotId) { dragTuneActive(a, plotId); return; }   // a drag to tune under way: nothing else takes the mouse
    if (specDragTunes(a) && touch::on() && plt::IsPlotHovered() && !isGeneralFamily(a.family)) touch::claimLongPress(plt::GetPlotPos(), ImVec2(plt::GetPlotPos().x + plt::GetPlotSize().x, plt::GetPlotPos().y + plt::GetPlotSize().y));
    if (generalAutoHovered()) return;   // the mouse is on a General / Auto label
    if (autoLabelsHovered()) return;   // the mouse is on a name: it tunes (autolabel.cpp)
    if (vfoPlotMouse(a, plotId)) return;   // multi-VFO: Add channel click, a channel's centre dragged
    if (fileBoxDrag(a, plotId)) return;
    if (isGeneralFamily(a.family)) { generalPlotMouse(a, plotId); return; }   // the general receiver: its channel marker, without retuning the radio
    if (bandEdgeDrag(a, plotId)) return;   // the FM channel filter's edges
    if (mainBandDrag(a, plotId)) return;
    if (!plt::IsPlotHovered() || a.fmScan.running) return;
    if (a.identifyTool || ImGui::GetIO().KeyShift) return;   // the Identify tool and Shift+drag select a signal instead of tuning (identifyPlotInput)
    if (specDragTunes(a) && !touch::on() && ImGui::IsMouseClicked(0) && !plt::PressOnScale()) {   // drag to tune takes the press: in a keyboard mode a click on a signal in the sideband still sets its audio frequency (#225)
        double sig = plt::GetPlotMousePos().x;
        if (hfdigKbdSpectrumClick(a, sig)) return;
    }
    if (dragTunePress(a, plotId)) return;
    double mhz = clickTuneMhz(a, plt::GetPlotMousePos().x);
    if (std::isnan(mhz)) return;
    const ImVec2 d = ImGui::GetMouseDragDelta(0, 0);
    if (ImGui::IsMouseReleased(0) && std::fabs(d.x) < 4 && std::fabs(d.y) < 4) {   // the keyboard modes: a click on a signal is its audio frequency (#225)
        double sig = plt::GetPlotMousePos().x;   // not snapped: the audio frequency is to the hertz
        if (hfdigKbdSpectrumClick(a, sig)) return;
        if (sig != plt::GetPlotMousePos().x) mhz = clickTuneMhz(a, sig, false);   // outside the sideband: the dial that puts the signal on the audio frequency
    }
    // target style: a click acts unless it is on the radio centre already (the marker may be off-centre; comparing with it ignored such clicks)
    const bool acts = tunedrag::targetClickActs(mhz, a.freqMhz, radioCenterMhz(a), a.centreTuning && a.tuningMode != 1 && !a.fmMode);
    // the click on release: Pan, and touch (a tap; a one-finger drag pans there). With Tune on a mouse the press already tuned (dragTunePress),
    // and a click on the frequency scale only pans.
    if (ImGui::IsMouseReleased(0) && std::fabs(d.x) < 4 && std::fabs(d.y) < 4 && acts && (!specDragTunes(a) || touch::on())) { centreClick(a, mhz); return; }
    if (acts) {
        const plt::Rect lim = plt::GetPlotLimits();   // a red line where a click would tune to
        if (!ImGui::IsMouseDown(0)) {   // the ghost of the channel box: where it will sit after the click, so the whole signal can be put inside it
            const ChanWidth cw = channelWidth(a);
            if (cw.mhz > 0 && !cw.marker) {
                const double g0 = mhz + cw.centreMhz - cw.mhz / 2, g1 = mhz + cw.centreMhz + cw.mhz / 2;
                if (plotId == 0) { plt::Spec gb; gb.FillColor = ImVec4(0.7f, 0.7f, 0.7f, 0.10f); plt::PlotVBand("##ghost", g0, g1, gb); }
                const double ge[2] = {g0, g1};
                plt::Spec es; es.LineColor = ImVec4(0.8f, 0.8f, 0.8f, 0.45f); es.LineWeight = 1.f;
                plt::PlotInfLines("##ghostedges", ge, 2, es);
                if (plotId == 0) {
                    char lb[48]; snprintf(lb, sizeof lb, "%.4f MHz  (%s)", mhz, widthText(cw.mhz).c_str());
                    plt::PlotText(lb, mhz, lim.Y.Max, ImVec2(0, bandPlanStripHeight() + 4 * gUi));
                }
            }
        }
        if (lookOn(a)) return;   // a look shows the cursor line and its own readout box
        const double lx[2] = {mhz, mhz}, ly[2] = {lim.Y.Min, lim.Y.Max};
        plt::Spec ls; ls.LineColor = ImVec4(0.95f, 0.25f, 0.25f, 0.9f); ls.LineWeight = 1.2f;
        plt::PlotLine("##tunehere", lx, ly, 2, ls);
        std::string when;   // on the waterfall: how long ago the row under the pointer came (the rows are evenly spaced, rowDt apart)
        if (plotId == 1 && a.wf.filled > 0 && a.wf.rowDt > 0) {
            const bool clock = a.wf.clockLabels || a.wf.back;   // looking back: the row's own time, as the labels
            const double at = a.wf.back ? a.wf.hist.timeAt(std::floor(plt::GetPlotMousePos().y + a.wf.backY0)) : NAN;
            const double secs = std::isfinite(at) ? (double)std::time(nullptr) - at : std::max(0.0, -plt::GetPlotMousePos().y) * a.wf.rowDt;
            char b[40] = "";
            if (a.wf.back && !std::isfinite(at)) {}   // nothing kept there
            else if (clock) { const time_t t = (time_t)std::llround((double)std::time(nullptr) - secs); struct tm tmv {};
#ifdef _WIN32
                localtime_s(&tmv, &t);
#else
                localtime_r(&t, &tmv);
#endif
                strftime(b, sizeof b, "%H:%M:%S", &tmv); }
            else snprintf(b, sizeof b, secs < 10 ? "%.2f s" : "%.1f s", secs);
            if (b[0]) when = std::string("\n") + (clock ? "" : tr("row from ")) + b + (clock ? "" : tr(" ago"));
        }
        const std::string tip = std::string(a.tuningMode == 1 ? tr("click to decode %.4f MHz (radio centre stays)") : a.centreTuning ? tr("click to centre the radio on %.4f MHz") : tr("click to tune to %.4f MHz")) + when +
                                (specDragTunes(a) && !touch::on() ? std::string("\n") + tr("drag to tune, Shift for fine steps; drag the scale or right-drag to pan") : std::string());
        ImGui::SetTooltip(tip.c_str(), mhz);
    }
}
ChanWidth channelWidth(const App& a) {
    ChanWidth w;
    if (a.family == 0) {   // DVB-T / T2: the width the receiver works with (the measured one on automatic), else the one set
        w.mhz = a.engine.running() && a.engine.activeBandwidth() > 0 ? a.engine.activeBandwidth() : kBw[a.bwIdx].mhz;
        w.settable = w.hasAuto = true; w.manual = !a.bwAuto;
    } else if (a.isdbtMode) {   // ISDB-T: the width set, or on automatic the one the receiver works with
        w.settable = w.hasAuto = true; w.manual = a.isdbtBwMhz != 0;
        w.mhz = w.manual ? a.isdbtBwMhz : a.engine.running() && a.rx.standard == 5 ? a.rx.isdbt.bwMhz : 6;
    } else if (a.atscMode) {   // ATSC 1.0 and 3.0 (ISDB-T is above)
        w.mhz = 6;
    } else if (a.dabMode) {
        w.mhz = 1.536;
    } else if (a.fmMode) {
        w.settable = w.hasAuto = true; w.manual = a.fmChanKhz > 0;
        w.mhz = (a.fmChanKhz > 0 ? a.fmChanKhz * 1e3 : FmReceiver::kDefaultChannelWidthHz) / 1e6;
    } else if (a.family == 7) { w.mhz = a.dtmbBwMhz; w.settable = w.manual = true; }
    else if (a.family == 40 && a.engine.running() && a.rx.standard == 41 && a.rx.dvbc.symbolRate > 0) w.mhz = a.rx.dvbc.symbolRate * (1 + a.rx.dvbc.rollOff) / 1e6;
    else if (a.family == 6 && a.engine.running() && a.rx.standard == 7 && a.rx.dvbs.symbolRate > 0) w.mhz = a.rx.dvbs.symbolRate * (1 + a.rx.dvbs.rollOff) / 1e6;
    else if (isGeneralFamily(a.family)) w.mhz = generalChannelWidthMhz(a);
    else if (a.family == 10 && (!a.engine.running() || a.rx.standard == 11)) {   // DRM: the channel filter choice (Receiver panel), else the occupancy found
        const double det = a.engine.running() && a.rx.drm.occupancy >= 0 ? a.rx.drm.bandwidthKhz : 0;
        const int ch = std::max(0, std::min(2, (int)plat::prefs().getI("drmChanFilter", 0)));
        w.mhz = drmfilter::boxWidthMhz(ch, det);
    } else if (const ModeTuning* mt = modeTuning(a.family + 2)) {
        w.mhz = mt->bandwidthMhz;
    }
    if (!w.marker && w.mhz > 0 && dect2::sidebandBoxMode(a.family + 2)) {   // USB / LSB: the audio lies above / below the dial, so the box does too
        const int d = a.family + 2 == 27 ? dect2::hfDemodResolve(a.engine.hfdig().demod(), a.freqMhz) : (int)dect2::HfDemodUsb;
        w.mhz = dect2::boxWidthMhz(a.family + 2, d, w.mhz);
        w.centreMhz = dect2::boxCentreOffsetMhz(a.family + 2, d, w.mhz);
    }
    return w;
}

std::string widthText(double mhz) {
    char b[48];
    if (mhz >= 1) snprintf(b, sizeof b, "%.4g MHz", mhz);
    else snprintf(b, sizeof b, "%.4g kHz", mhz * 1000);
    return b;
}

void channelWidthPopup(App& a) {
    const ChanWidth cw = channelWidth(a);
    ImGui::PushTextWrapPos(330 * gUi);
    ImGui::TextDisabled(tr("Channel width: %s"), widthText(cw.mhz).c_str());
    ImGui::Separator();
    if (a.family == 0) {
        if (ImGui::RadioButton(tr("Automatic"), a.bwAuto) && !a.bwAuto) setDvbBandwidth(a, -1);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The width of the signal is measured in the spectrum and the receiver switches between 1.7, 5, 6, 7 and 8 MHz by itself."));
        ImGui::SameLine();
        if (ImGui::RadioButton(tr("Manual"), !a.bwAuto) && a.bwAuto) setDvbBandwidth(a, a.bwIdx);
        ImGui::Indent(ImGui::GetFrameHeight());
        ImGui::BeginDisabled(a.bwAuto);
        for (int i = 0; i < 5; i++) {
            if (i) ImGui::SameLine();
            if (ImGui::RadioButton(tr(kBw[i].label), a.bwIdx == i) && !a.bwAuto) setDvbBandwidth(a, i);
        }
        ImGui::EndDisabled();
        ImGui::Unindent(ImGui::GetFrameHeight());
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("DVB-T2 and DVB-T channels sit on this raster; a running radio may be opened again at another sample rate."));
    } else if (a.fmMode) {
        if (ImGui::RadioButton(tr("Automatic (220 kHz)"), a.fmChanKhz == 0) && a.fmChanKhz != 0) { a.fmChanKhz = 0; savePrefs(a); }
        ImGui::SameLine();
        if (ImGui::RadioButton(tr("Manual"), a.fmChanKhz > 0) && a.fmChanKhz == 0) { a.fmChanKhz = 180; savePrefs(a); }
        ImGui::BeginDisabled(a.fmChanKhz == 0);
        int k = a.fmChanKhz > 0 ? a.fmChanKhz : 220;
        ImGui::SetNextItemWidth(150 * gUi);
        if (ImGui::SliderInt("##fmchw", &k, 100, (int)(FmReceiver::kMaxChannelWidthHz / 1e3), "%d kHz")) a.fmChanKhz = std::max(10, (k + 5) / 10 * 10);   // 10 kHz steps
        if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
        ImGui::EndDisabled();
        ImGui::TextDisabled("%s", tr("The receiver's channel filter. Narrower keeps a strong neighbour out (150 kHz copes with one 10 dB stronger 150 kHz away); "
                            "below about 180 kHz loud passages distort a little and RDS suffers first."));
    } else if (a.isdbtMode) {
        if (ImGui::RadioButton(tr("Automatic"), a.isdbtBwMhz == 0) && a.isdbtBwMhz != 0) setIsdbtBandwidth(a, 0);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The width is measured in the spectrum, and 6, 8 and 7 MHz are tried in turn while nothing locks."));
        for (int w : {6, 7, 8}) {
            ImGui::SameLine();
            if (ImGui::RadioButton(isdbtWidthLabel(w), a.isdbtBwMhz == w) && a.isdbtBwMhz != w) setIsdbtBandwidth(a, w);
        }
        ImGui::TextDisabled("%s", tr("6 MHz in Japan and the Americas, 8 MHz in the Maldives (ISDB-T International). The signal is the same, scaled in time by the width."));
    } else if (a.family == 7) {
        if (ImGui::RadioButton(tr("Automatic"), a.dtmbAuto) && !a.dtmbAuto) setDtmbBandwidth(a, 0);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The width is measured from the spectrum of the channel (7.56 MHz of signal on an 8 MHz channel, 5.67 MHz on a 6 MHz one)."));
        ImGui::SameLine();
        if (ImGui::RadioButton(tr("8 MHz"), !a.dtmbAuto && a.dtmbBwMhz != 6)) setDtmbBandwidth(a, 8);
        ImGui::SameLine();
        if (ImGui::RadioButton(tr("6 MHz (Cuba)"), !a.dtmbAuto && a.dtmbBwMhz == 6)) setDtmbBandwidth(a, 6);
        if (a.dtmbAuto && a.engine.running() && a.rx.dtmb.autoWidthMhz > 0) ImGui::TextDisabled(tr("Found: %.0f MHz"), a.rx.dtmb.autoWidthMhz);
        else ImGui::TextDisabled("%s", tr("A receiver set to the wrong width finds nothing: leave it on Automatic unless the channel plan says otherwise."));
    } else if (isGeneralFamily(a.family)) {
        ImGui::TextUnformatted(tr("Demodulator"));
        generalDemodPicker();
        ImGui::TextDisabled("%s", "The width follows the filter preset in the receiver controls under the spectrum.");
    } else if (a.family == 6) {
        ImGui::TextUnformatted(tr("Follows the symbol rate: symbol rate x (1 + roll-off)."));
        ImGui::TextDisabled("%s", tr("Choose automatic or a manual symbol rate in the tuner to change it."));
    } else {
        const char* name = tr("This mode");
        for (int i = 0; i < kNumModes; i++) if (modeSelected(a, kModes[i])) name = kModes[i].name;
        ImGui::Text(tr("%s: fixed for this mode."), name);
        ImGui::TextDisabled("%s", tr("The receiver's filters are made for the signal (or for the group of channels it watches), so a manual width would only make reception worse."));
    }
    ImGui::PopTextWrapPos();
}

// ---------------------------------------------------------------- the spectrum looks (gfx/spec_look.h)
static const slook::LookSet& curLook(const App& a) { return slook::lookSet(a.specLook); }
static bool lookOn(const App& a) { return !curLook(a).classic; }
static ImVec4 v4(const slook::Rgba& c, float alphaMul = 1.f) { return ImVec4(c.r, c.g, c.b, c.a * alphaMul); }

// the plot look of the spectrum (with its axis strip) or of the waterfall (the grid carried over the picture); both get the same font,
// size, label mode and reference, so their ticks and grid lines are the same
static plt::Look plotLook(const App& a, bool spectrum) {
    const slook::LookSet& L = curLook(a);
    return spaint::plotLook(L, spectrum, a.specGrid, L.monoLabels && a.mono ? a.mono : nullptr, std::round(ImGui::GetFontSize() * L.labelScale * a.specLabelSize),
                            a.specAxisLabels >= 0 ? a.specAxisLabels : L.labelMode, a.freqMhz);
}

void specLookBand(const App& a, double x0, double x1, double centre, bool spectrum, bool dragging) {
    spaint::band(curLook(a), x0, x1, centre, spectrum, dragging);
}

void specLookSet(App& a, int look, bool save);

static float gSpecTitleW = 0, gSpecCornerW = 0;   // the spectrum's axis title (from its left edge) and its row of corner buttons (from its right edge), last frame

// The channel band behind the trace (spectrum: a light fill and its edges) or on top of the picture (waterfall: the edges only)
// The "Simple" tuner look: the VFO marker (vfo_marker.h), drawn by the ImGui draw list inside the plot
static void tunerDraw(const App& a, bool spectrum) {
    const ChanWidth cw = channelWidth(a);
    if (cw.mhz <= 0 || cw.marker) return;
    static vmark::Anim anim[2];
    static char label[2][40];
    const plt::Rect lim = plt::GetPlotLimits();
    const int plotId = spectrum ? 0 : 1;
    vmark::In I;
    I.pmin = plt::GetPlotPos(); I.psize = plt::GetPlotSize(); I.sc = gUi; I.dt = ImGui::GetIO().DeltaTime; I.spectrum = spectrum;
    const double xLo = specaxis::mhzToPx(boxCentre(a, cw) - cw.mhz / 2, I.pmin.x, I.psize.x, lim.X.Min, lim.X.Max);
    const double xHi = specaxis::mhzToPx(boxCentre(a, cw) + cw.mhz / 2, I.pmin.x, I.psize.x, lim.X.Min, lim.X.Max);
    I.xC = specaxis::mhzToPx(a.freqMhz, I.pmin.x, I.psize.x, lim.X.Min, lim.X.Max);
    I.pxPerUnit = I.psize.x / std::max(1e-9, (lim.X.Max - lim.X.Min) * 1e6);
    I.lo = (cw.centreMhz - cw.mhz / 2) * 1e6; I.hi = (cw.centreMhz + cw.mhz / 2) * 1e6;
    const bool movable = cw.settable && a.fmMode;   // the edges bandEdgeMouse lets the mouse drag
    I.canLo = I.canHi = movable;
    I.accent = pal::accent(); I.tabBg = ImGui::GetStyleColorVec4(ImGuiCol_PopupBg); I.tabText = ImGui::GetStyleColorVec4(ImGuiCol_Text);
    if (gBandDrag.plot == plotId) I.drag = vmark::Body;
    else if (bandEdgeDragging(plotId)) I.drag = gEdgeDrag == 0 ? vmark::EdgeLo : vmark::EdgeHi;
    else if (!movable && plt::IsDragBandHovered()) I.hover = vmark::Body;
    else if (movable && gEdgeDrag < 0 && plt::IsPlotHovered() && xHi - xLo >= 12 * gUi) {
        const int e = specaxis::edgeUnder(ImGui::GetIO().MousePos.x, xLo, xHi, 6 * gUi);
        I.hover = e == 0 ? vmark::EdgeLo : e == 1 ? vmark::EdgeHi : vmark::None;
    }
    snprintf(label[plotId], sizeof label[0], "BW %s", widthText(cw.mhz).c_str());
    I.label = label[plotId];
    static std::string name, width;
    if (spectrum) {   // the header bar: the name of the channel tuned (from the spectrum's names, when they are on) and its width
        name = autoLabelTuned(a, boxCentre(a, cw) - cw.mhz / 2, boxCentre(a, cw) + cw.mhz / 2, a.freqMhz);
        width = widthText(cw.mhz);
        I.name = name.c_str(); I.width = width.c_str();
        I.textL = I.pmin.x + gSpecTitleW; I.textR = I.pmin.x + I.psize.x - gSpecCornerW;   // last frame's: the title and the buttons are drawn after
    }
    vmark::draw(ImGui::GetWindowDrawList(), I, anim[plotId]);
}

static void channelBandMain(const App& a, bool fill) {
    if (isGeneralFamily(a.family)) { generalChannelBand(a, fill); return; }
    const ChanWidth cw = channelWidth(a);
    if (cw.marker) {   // only a thin line: a click anywhere else on the plot stays a plain click
        plt::Spec ln; ln.LineColor = pal::accent(0.75f); ln.LineWeight = 1.f;
        plt::PlotInfLines("dialline", &a.freqMhz, 1, ln);
        return;
    }
    if (a.tunerStyle > 0) { if (!fill) tunerDraw(a, false); return; }   // the spectrum draws it over the trace (below)
    if (lookOn(a)) { specLookBand(a, boxCentre(a, cw) - std::max(0.0, cw.mhz) / 2, boxCentre(a, cw) + std::max(0.0, cw.mhz) / 2, a.freqMhz, fill, bandEdgeDragging(fill ? 0 : 1)); return; }
    if (cw.mhz <= 0) return;
    const double x0 = boxCentre(a, cw) - cw.mhz / 2, x1 = boxCentre(a, cw) + cw.mhz / 2;
    if (fill) { plt::Spec band; band.FillColor = pal::accent(0.14f); plt::PlotVBand("band", x0, x1, band); }
    const double edges[2] = {x0, x1};
    plt::Spec es; es.LineColor = pal::accent(fill ? 0.40f : 0.55f); es.LineWeight = 1.f;
    plt::PlotInfLines("bandedges", edges, 2, es);
}

static void channelBand(const App& a, bool fill) {
    channelBandMain(a, fill);
    vfoBands(a, fill);
}   // + the multi-VFO channels' bands

// "BW 7 MHz auto" in the top right corner of the spectrum: the width the band shows, and a click opens channelWidthPopup().
// Left out when it would cover yLabel, which the plot draws in its top left corner.
float gBwBtnW = 0, gWideBtnW = 0;   // width of the BW button as drawn this frame (0: none), for the switch beside it
void channelWidthButton(App& a, ImVec2 plotMin, ImVec2 plotSize, const char* yLabel) {
    gBwBtnW = 0;
    const ChanWidth cw = channelWidth(a);
    if (cw.mhz <= 0) return;
    char b[64], demodTag[16] = "";
    if (isGeneralFamily(a.family)) snprintf(demodTag, sizeof demodTag, "%s  ", generalDemodLabel());   // the general receiver's demodulator, before the width
    snprintf(b, sizeof b, "%sBW %s%s###bwbtn", demodTag, widthText(cw.mhz).c_str(), cw.hasAuto ? (cw.manual ? " manual" : " auto") : "");
    const ImVec2 sz = ImGui::CalcTextSize(b, nullptr, true);
    const float w = sz.x + 2 * ImGui::GetStyle().FramePadding.x, m = 4 * gUi;
    if (plotSize.x < w + 2 * m + ImGui::CalcTextSize(yLabel).x + 12 * gUi || plotSize.y < sz.y + 2 * m) return;   // no room
    gBwBtnW = w + m;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(plotMin.x + plotSize.x - w - m, plotMin.y + m));
    ImVec4 bg = ImGui::GetStyleColorVec4(ImGuiCol_FrameBg); bg.w = 0.85f;
    ImGui::PushStyleColor(ImGuiCol_Button, bg);
    ImGui::PushStyleColor(ImGuiCol_Text, cw.manual && cw.hasAuto ? pal::warnAmber() : ImGui::GetStyleColorVec4(ImGuiCol_Text));
    if (ImGui::SmallButton(b)) ImGui::OpenPopup("##bwpop");
    ImGui::PopStyleColor(2);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s\n\n%s", isGeneralFamily(a.family) ? "Demodulator (NFM, WFM, AM, USB, LSB, CW) and the width of the light band.\nClick to choose the demodulator."
                                      : tr(cw.settable ? "Channel width: the band the receiver works with (the light band).\nClick to choose automatic or a manual width."
                                      : "Channel width: the band the receiver works with (the light band), set by the standard."),
                          tr("Zoom: mouse wheel (both axes), Ctrl+wheel (frequency), Shift+wheel (level).\nCtrl+PageUp / PageDown: step the view by one screen in frequency. Double click: tune. Home: show the whole band."));
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetItemRectMax().x, ImGui::GetItemRectMax().y + 2 * gUi), ImGuiCond_Appearing, ImVec2(1, 0));   // under the button, right-aligned
    if (ImGui::BeginPopup("##bwpop")) {
        channelWidthPopup(a);
        if (!a.engine.remote() && Engine::onlyTunedSupported(engineStd(a))) {   // #1061 (an OnAir server is not told of the switch)
            ImGui::Separator();
            bool only = a.engine.onlyTuned();
            if (ImGui::Checkbox(tr("Tuned channel only"), &only)) { a.engine.setOnlyTuned(only); savePrefs(a); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Decodes only the channel at the dial and ignores every other signal the radio picks up. Whole span rests while this is on."));
        }
        ImGui::EndPopup();
    }
    restoreCursor(keep);
}

// "Tuned channel only" is on: a lit button in the place of "Whole span", so that it is never forgotten; a click turns it off
static void onlyTunedButton(App& a, ImVec2 plotMin, ImVec2 plotSize) {
    const char* lb = tr("Tuned channel only###onlybtn");
    const ImVec2 sz = ImGui::CalcTextSize(lb, nullptr, true);
    const float w = sz.x + 2 * ImGui::GetStyle().FramePadding.x, m = 4 * gUi;
    const float x = plotMin.x + plotSize.x - gBwBtnW - w - m;
    if (x < plotMin.x + 40 * gUi || plotSize.y < sz.y + 2 * m) return;   // no room
    gWideBtnW = w + m;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(x, plotMin.y + m));
    ImGui::PushStyleColor(ImGuiCol_Button, pal::accent(0.55f));
    if (ImGui::SmallButton(lb)) { a.engine.setOnlyTuned(false); savePrefs(a); }
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Only the channel at the dial is decoded. Click to turn this off."));
    restoreCursor(keep);
}

// "Whole span" switch left of the BW button, for the modes that declare support (modeSupportsWide): decode every signal in the span
void wideSwitch(App& a, ImVec2 plotMin, ImVec2 plotSize) {
    gWideBtnW = 0;
    if (onlyTunedHere(a)) { onlyTunedButton(a, plotMin, plotSize); return; }
    if (!wideHere(a) || a.engine.remote()) return;   // (the switch is not sent to an OnAir server: not offered there)
    const char* lb = a.wideDecode ? tr("Whole span: on###widebtn") : tr("Whole span###widebtn");
    const ImVec2 sz = ImGui::CalcTextSize(lb, nullptr, true);
    const float w = sz.x + 2 * ImGui::GetStyle().FramePadding.x, m = 4 * gUi;
    const float x = plotMin.x + plotSize.x - gBwBtnW - w - m;
    if (x < plotMin.x + 40 * gUi || plotSize.y < sz.y + 2 * m) return;   // no room
    gWideBtnW = w + m;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(x, plotMin.y + m));
    ImVec4 bg = a.wideDecode ? pal::accent(0.55f) : ImGui::GetStyleColorVec4(ImGuiCol_FrameBg); if (!a.wideDecode) bg.w = 0.85f;
    ImGui::PushStyleColor(ImGuiCol_Button, bg);
    if (ImGui::SmallButton(lb)) {
        a.wideDecode = !a.wideDecode;
        setWideFam(a, a.family, a.wideDecode);
        savePrefs(a);
    }
    ImGui::PopStyleColor();
    const bool hovered = ImGui::IsItemHovered();
    if (hovered) ImGui::SetTooltip("%s", tr("decode every signal in the visible span, not just the tuned one"));
    if (wideActive(a)) {   // how many decoders run now (each one costs CPU); orange at the limit, where the weakest carriers are dropped
        const int n = (int)a.rx.wide.size(), cap = WideModes::cfgFor(a.family + 1).maxCarriers;
        char cb[40]; snprintf(cb, sizeof cb, "%d decoders", n);
        const ImVec2 cs = ImGui::CalcTextSize(cb);
        if (plotSize.y > 3 * sz.y + 6 * m) {   // under the row of buttons, at the right edge
            const ImVec2 q(plotMin.x + plotSize.x - cs.x - 10 * gUi, plotMin.y + m + sz.y + 2 * ImGui::GetStyle().FramePadding.y + 4 * gUi);
            ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(q.x - 4 * gUi, q.y - 1 * gUi), ImVec2(q.x + cs.x + 4 * gUi, q.y + cs.y + 1 * gUi), IM_COL32(20, 22, 26, 200), 3.f * gUi);
            ImGui::GetWindowDrawList()->AddText(q, n >= cap ? IM_COL32(240, 120, 80, 255) : IM_COL32(245, 190, 70, 255), cb);
        }
        if (n >= cap && hovered) ImGui::SetTooltip("%s", tr("The limit of decoders is reached: the weakest carriers are not decoded. Each decoder uses CPU."));
    }
    restoreCursor(keep);
}

// "Whole span" switch for the TV standards (DVB-T2 / DVB-T on a channel raster, DVB-S/S2 on transponders found in the spectrum): decode every
// occupied signal of the capture, one receiver each; the selected one plays, the others keep decoding. Same place and name as the "Whole span" of
// the other modes. One helper for all of them: a standard that joins (DVB-C, ISDB-T, ATSC, DTMB) adds a row to wholeSpanTvStd() and an Engine
// stdMode to Engine::multiChannelSupported. The saved setting is still called mtvOn.
struct WholeSpanTv {
    bool offered = false;   // this standard has the switch (shown always)
    bool usable = false;    // the capture is wide enough for it
    bool raster = true;     // signals on a channel raster of the chosen width (false: anywhere in the span)
    int stdMode = 0;
    double needMhz = 0;     // raster: capture width for two channels
    double widthMhz = 0;
};
static WholeSpanTv wholeSpanTvState(const App& a) {
    WholeSpanTv w;
    switch (a.family) {   // family -> the engine's standard code
        case 0: w.offered = true; w.raster = true; w.stdMode = 1; break;    // DVB-T2 / DVB-T (the engine checks which one)
        case 6: w.offered = true; w.raster = false; w.stdMode = 8; break;   // DVB-S / S2
        case 1: w.offered = true; w.stdMode = 3; break;                     // ATSC
        case 3: w.offered = true; w.stdMode = 5; break;                     // ATSC 3.0
        case 4: w.offered = true; w.stdMode = 6; break;                     // ISDB-T
        case 7: w.offered = true; w.stdMode = 9; break;                     // DTMB
        case 40: w.offered = true; w.stdMode = 42; break;                   // DVB-C
        default: return w;
    }
    const double rate = a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate;
    w.widthMhz = channelWidth(a).mhz;
    w.needMhz = 2 * w.widthMhz;
    w.usable = w.raster ? Engine::slotsInSpan(rate, w.widthMhz, 0) >= 2 : Engine::wholeSpanFits(w.stdMode, rate, w.widthMhz, 0);
    return w;
}
bool wholeSpanTvOffered(const App& a) { return wholeSpanTvState(a).offered; }
void multiSwitch(App& a, ImVec2 plotMin, ImVec2 plotSize) {
    const WholeSpanTv ws = wholeSpanTvState(a);
    if (!ws.offered || onlyTunedHere(a)) return;   // (onlyTunedButton has the place)
    const bool run = a.engine.multiChannelActive();
    const char* lb = a.mtvOn && ws.usable ? tr("Whole span: on###mtvbtn") : tr("Whole span###mtvbtn");
    const ImVec2 sz = ImGui::CalcTextSize(lb, nullptr, true);
    const float w = sz.x + 2 * ImGui::GetStyle().FramePadding.x, m = 4 * gUi;
    const float x = plotMin.x + plotSize.x - gBwBtnW - w - m;
    if (x < plotMin.x + 40 * gUi || plotSize.y < sz.y + 2 * m) return;   // no room
    gWideBtnW = w + m;   // the buttons to its left (Spectrum, Identify, labels) make room
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(x, plotMin.y + m));
    const bool on = a.mtvOn && ws.usable;
    ImVec4 bg = on ? pal::accent(0.55f) : ImGui::GetStyleColorVec4(ImGuiCol_FrameBg); if (!on) bg.w = 0.85f;
    ImGui::PushStyleColor(ImGuiCol_Button, bg);
    if (!ws.usable) ImGui::BeginDisabled();   // not hidden: it looks off and the tooltip says what the capture needs
    if (ImGui::SmallButton(lb)) { a.mtvOn = !a.mtvOn; savePrefs(a); }
    if (!ws.usable) ImGui::EndDisabled();
    ImGui::PopStyleColor();
    if (run) {   // how many decoders run now
        int n = 0;
        for (const TvChannelRow& r : a.rx.tvChannels) if (r.running) n++;
        char cb[32]; snprintf(cb, sizeof cb, "%d decoders", n);
        const ImVec2 cs = ImGui::CalcTextSize(cb);
        if (plotSize.y > 3 * sz.y + 6 * m) {   // under the row of buttons, at the right edge
            const ImVec2 q(plotMin.x + plotSize.x - cs.x - 10 * gUi, plotMin.y + m + sz.y + 2 * ImGui::GetStyle().FramePadding.y + 4 * gUi);
            ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(q.x - 4 * gUi, q.y - 1 * gUi), ImVec2(q.x + cs.x + 4 * gUi, q.y + cs.y + 1 * gUi), IM_COL32(20, 22, 26, 200), 3.f * gUi);
            ImGui::GetWindowDrawList()->AddText(q, IM_COL32(245, 190, 70, 255), cb);
        }
    }
    if (ws.usable && ImGui::IsItemClicked(ImGuiMouseButton_Right)) ImGui::OpenPopup("##mtvpop");
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
        if (!ws.usable) {
            char tb[200];
            if (ws.raster) snprintf(tb, sizeof tb, tr("capture at least %g MHz for two %g MHz channels"), ws.needMhz, ws.widthMhz);
            else snprintf(tb, sizeof tb, "%s", tr("capture at least 3 MHz: DVB-S/S2 transponders are found in the spectrum"));
            ImGui::SetTooltip("%s", tr(tb));
        } else {
            const std::string note = a.engine.multiChannelNote();
            ImGui::SetTooltip("%s%s%s", ws.raster ? tr("decode every channel in the span: a receiver for each occupied channel, one plays, the others keep decoding\n(right click: how many at once, where the channels sit)")
                                                  : tr("decode every transponder in the span: the occupied ones are found in the spectrum, with their symbol rate, and each gets a receiver; one plays, the others keep decoding\n(right click: how many at once)"),
                              a.mtvOn && !run && !note.empty() ? "\n\n" : "", a.mtvOn && !run ? note.c_str() : "");
        }
    }
    if (ImGui::BeginPopup("##mtvpop")) {
        int mx = a.mtvMax > 0 ? a.mtvMax : Engine::defaultMaxChannels();
        ImGui::SetNextItemWidth(120 * gUi);
        if (ImGui::SliderInt(tr("Receivers at once"), &mx, 1, 8)) { a.mtvMax = mx; savePrefs(a); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Each receiver uses CPU. The default is 3 on a computer with 8 cores or more, 2 on a smaller one. The strongest signals are decoded first."));
        if (ws.raster) {
            static const char* kGrid[3] = {"find out", "capture centred on a channel", "capture between two channels"};
            ImGui::SetNextItemWidth(220 * gUi);
            if (ImGui::BeginCombo(tr("Channel raster"), tr(kGrid[a.mtvGrid]))) {
                for (int i = 0; i < 3; i++) if (ImGui::Selectable(tr(kGrid[i]), a.mtvGrid == i)) { a.mtvGrid = i; savePrefs(a); }
                ImGui::EndCombo();
            }
        }
        ImGui::EndPopup();
    }
    restoreCursor(keep);
}

// The channels of multi-channel TV: the channel edges and the centre of each on the spectrum (the playing one in the accent colour)
static void multiMarkers(App& a) {
    if (!a.engine.multiChannelActive()) return;
    const double c = radioCenterMhz(a), halfW0 = channelWidth(a).mhz * 0.5;
    int k = 0;
    for (const TvChannelRow& r : a.rx.tvChannels) {
        if (!r.occupied && !r.running) continue;
        const double halfW = r.sat ? r.bwHz * 0.5e-6 : halfW0;
        const double f = c + r.offsetHz / 1e6;
        const ImVec4 col = r.selected ? pal::accent(0.9f) : r.locked ? ImVec4(0.55f, 0.85f, 0.55f, 0.6f) : ImVec4(0.85f, 0.75f, 0.45f, 0.5f);
        for (int e = -1; e <= 1; e += 2) {
            const double xx[2] = {f + e * halfW, f + e * halfW}, yy[2] = {a.yMin, a.yMax};
            plt::Spec s; s.LineColor = col; s.LineWeight = r.selected ? 1.5f : 1.f;
            char id[24]; snprintf(id, sizeof id, "##mc%d", k++);
            plt::PlotLine(id, xx, yy, 2, s);
        }
        char lb[48]; snprintf(lb, sizeof lb, "%.3f", f);
        plt::PlotText(lb, f, a.yMax, ImVec2(0, 10));
    }
}

// The carriers the whole-span decoder follows: a thin line and the frequency on the spectrum
static void wideMarkers(App& a) {
    if (!wideActive(a)) return;
    const double c = radioCenterMhz(a);
    int k = 0;
    for (const WideCarrier& w : a.rx.wide) {
        const double f = c + w.hz / 1e6, xx[2] = {f, f}, yy[2] = {a.yMin, a.yMax};
        plt::Spec s; s.LineColor = w.selected ? pal::accent(0.9f) : ImVec4(0.55f, 0.85f, 0.55f, w.active ? 0.6f : 0.3f); s.LineWeight = w.selected ? 1.5f : 1.f;
        char id[24]; snprintf(id, sizeof id, "##wc%d", k++);
        plt::PlotLine(id, xx, yy, 2, s);
    }
}

// The user's frequency markers: a dashed-looking line on both plots, on the spectrum with its number and frequency at the top
static const std::vector<double>& markers(const App& a) {
    static std::string text = "\x01"; static std::vector<double> v;
    if (text != a.specMarkers) { text = a.specMarkers; v = specaxis::parseMarkers(text); }
    return v;
}
static void markerLayer(const App& a, bool labels) {
    const std::vector<double>& m = markers(a);
    if (m.empty()) return;
    const plt::Rect lim = plt::GetPlotLimits();
    plt::Spec ms; ms.LineColor = ImVec4(1.0f, 0.82f, 0.25f, labels ? 0.75f : 0.45f); ms.LineWeight = 1.f;
    plt::PlotInfLines("##markers", m.data(), (int)m.size(), ms);
    if (!labels) return;
    for (size_t i = 0; i < m.size(); i++) {
        if (m[i] < lim.X.Min || m[i] > lim.X.Max) continue;
        char lb[48]; snprintf(lb, sizeof lb, "M%zu %s", i + 1, plt::formatFreqUnit(m[i]).c_str());
        plt::PlotText(lb, m[i], lim.Y.Max, ImVec2(0, bandPlanStripHeight() * 0.5f + 16 * gUi + (float)(i % 2) * ImGui::GetTextLineHeight()));
    }
}

// Channels other people shared for the saved country and city (Spectrum display > Shared channels): a thin line, and on the spectrum the name
static void sharedLayer(App& a, bool labels) {
    const std::vector<SharedMark>& m = sharedMarks(a);
    if (m.empty()) return;
    const plt::Rect lim = plt::GetPlotLimits();
    std::vector<double> xs;
    for (const auto& k : m) if (k.mhz >= lim.X.Min && k.mhz <= lim.X.Max) xs.push_back(k.mhz);
    if (xs.empty()) return;
    plt::Spec ms; ms.LineColor = ImVec4(0.45f, 0.78f, 0.95f, labels ? 0.5f : 0.3f); ms.LineWeight = 1.f;
    plt::PlotInfLines("##sharedch", xs.data(), (int)xs.size(), ms);
    if (!labels) return;
    size_t i = 0;
    for (const auto& k : m) {
        if (k.mhz < lim.X.Min || k.mhz > lim.X.Max) continue;
        plt::PlotText(k.label.c_str(), k.mhz, lim.Y.Max, ImVec2(0, bandPlanStripHeight() * 0.5f + 16 * gUi + (float)(2 + i++ % 3) * ImGui::GetTextLineHeight()));
    }
}

// The manual notches (app/panels/notch_ui.cpp): a thin dashed line at each one, with a small label on the spectrum; red when on, grey when off.
// The spectrum is measured after the notches, so a notched carrier reads low there (the tooltip says so).
static void notchLayer(const App& a, bool labels) {
    const std::vector<Notch> nl = notchList(a);
    if (nl.empty()) return;
    const plt::Rect lim = plt::GetPlotLimits();
    const ImVec2 pp = plt::GetPlotPos(), ps = plt::GetPlotSize();
    const double span = lim.X.Max - lim.X.Min;
    if (!(span > 0)) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    for (size_t i = 0; i < nl.size(); i++) {
        const double f = notchAxisMhz(a, nl[i]);
        if (f < lim.X.Min || f > lim.X.Max) continue;
        const float x = pp.x + (float)((f - lim.X.Min) / span) * ps.x;
        const ImVec4 c = nl[i].enabled ? pal::badRed() : pal::grey(0.7f);
        const ImU32 col = ImGui::GetColorU32(ImVec4(c.x, c.y, c.z, labels ? 0.85f : 0.55f));
        for (float y = pp.y; y < pp.y + ps.y; y += 8 * gUi) dl->AddLine(ImVec2(x, y), ImVec2(x, std::min(pp.y + ps.y, y + 4 * gUi)), col, 1.f);
        if (!labels) continue;
        char lb[48]; snprintf(lb, sizeof lb, "N%zu %.0f Hz", i + 1, nl[i].widthHz);
        const ImVec2 ts = ImGui::CalcTextSize(lb);
        const float lx = std::min(x + 3 * gUi, pp.x + ps.x - ts.x - 2 * gUi), ly = pp.y + ps.y - ts.y - 3 * gUi - ImGui::GetFontSize() * 2.2f - (float)(i % 2) * ts.y;
        dl->AddRectFilled(ImVec2(lx - 2 * gUi, ly - 1), ImVec2(lx + ts.x + 2 * gUi, ly + ts.y + 1), IM_COL32(0, 0, 0, 120), 2 * gUi);
        dl->AddText(ImVec2(lx, ly), ImGui::GetColorU32(c), lb);
        const ImVec2 mp = ImGui::GetMousePos();
        if (plt::IsPlotHovered() && std::fabs(mp.x - x) < 4 * gUi && mp.y >= pp.y && mp.y <= pp.y + ps.y)
            ImGui::SetTooltip("%s", nl[i].follow ? tr("Notch (follows the tuning). The spectrum shows the signal after the notch, so a carrier under it reads low here.")
                                                 : tr("Notch (stays at this RF frequency). The spectrum shows the signal after the notch, so a carrier under it reads low here."));
    }
}

constexpr double kFreqSpanMinMhz = 0.001;   // 1 kHz at full zoom-in

// The spectrum and the waterfall share one frequency axis: panning or zooming either moves both, and a retune brings both back to the band.
static void setupFreqAxis(const App& a) {
    const double fs = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6;
    const double rc = radioCenterMhz(a);   // the axis shows the radio's real centre, so a signal sits at its true frequency
    const double bLo = rc - fs / 2, bHi = rc + fs / 2;
    plotview::View& w = pv();
    w.followBand(rc, fs, a.freqMhz);
    if (w.pendSpan > 0) {   // a memory's span: put back while the recall retunes and restarts the radio, then left to the user
        if (ImGui::GetTime() > w.pendUntil) { w.pendSpan = 0; w.appliedC = w.appliedFs = 0; }
        else if (w.appliedC != rc || w.appliedFs != fs) {
            const viewspan::View v = viewspan::zoomAround(listenMhz(a), std::min(fs, w.pendSpan), bLo, bHi);
            w.lo = v.lo; w.hi = v.hi; w.appliedC = rc; w.appliedFs = fs;
        }
    }
    plt::SetupAxisLimits(plt::X1, rc - fs / 2, rc + fs / 2, plt::Cond_Once);
    plt::SetupAxisLinks(plt::X1, &pv().lo, &pv().hi);
    plt::SetupAxisFormat(plt::X1, "%freq");
    plt::SetupAxisConstraints(plt::X1, rc - fs / 2, rc + fs / 2);
    plt::SetupAxisSpan(plt::X1, std::min(kFreqSpanMinMhz, fs), fs);   // the wheel stops where the zoom slider does (#425, #442)
}

static double sampleRateMhz(const App& a) {
    return (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6;
}

static double freqSpanFromZoom(const App& a, float zoom) {
    const double maxSpan = std::max(kFreqSpanMinMhz, sampleRateMhz(a));
    const double minSpan = std::min(kFreqSpanMinMhz, maxSpan);
    const double z = std::max(0.0, std::min(1.0, (double)zoom));
    return minSpan * std::pow(maxSpan / minSpan, 1.0 - z);
}

static float freqZoomFromSpan(const App& a, double spanMhz) {
    const double maxSpan = std::max(kFreqSpanMinMhz, sampleRateMhz(a));
    const double minSpan = std::min(kFreqSpanMinMhz, maxSpan);
    spanMhz = std::max(minSpan, std::min(maxSpan, spanMhz));
    const double t = std::log(spanMhz / minSpan) / std::log(maxSpan / minSpan);
    return (float)std::max(0.0, std::min(1.0, 1.0 - t));
}

static void clampFreqViewToBand(const App& a) {
    const double fs = sampleRateMhz(a);
    const double rc = radioCenterMhz(a);
    const double bLo = rc - fs * 0.5, bHi = rc + fs * 0.5;
    if (!(pv().hi > pv().lo)) { pv().lo = bLo; pv().hi = bHi; return; }
    double span = std::min(fs, pv().hi - pv().lo);
    double center = (pv().lo + pv().hi) * 0.5;
    double lo = center - span * 0.5, hi = center + span * 0.5;
    if (lo < bLo) { lo = bLo; hi = lo + span; }
    if (hi > bHi) { hi = bHi; lo = hi - span; }
    if (lo < bLo) lo = bLo;
    if (hi > bHi) hi = bHi;
    pv().lo = lo;
    pv().hi = hi;
}

// The Zoom slider and the zoom keys zoom around the tuned frequency (the VFO), not the middle of the view: it stays in the middle while the
// span narrows, and the radio's centre does not move (gfx/view_span.h; docs/GENERAL-4.0.md). The wheel over the plots zooms around the mouse.
static void zoomViewTo(App& a, double spanMhz) {
    const double fs = sampleRateMhz(a), rc = radioCenterMhz(a);
    const viewspan::View v = viewspan::zoomAround(listenMhz(a), spanMhz, rc - fs * 0.5, rc + fs * 0.5);
    pv().lo = v.lo; pv().hi = v.hi;
    clampFreqViewToBand(a);
}

static void applyFreqZoomSlider(App& a, float zoom) {
    specFreqViewUpdate(a);
    zoomViewTo(a, std::min(sampleRateMhz(a), freqSpanFromZoom(a, zoom)));
    a.specZoom = zoom;
}

static void syncSpecZoomFromFreqView(App& a) {
    specFreqViewUpdate(a);
    if (pv().hi > pv().lo) a.specZoom = freqZoomFromSpan(a, pv().hi - pv().lo);
}

static bool gFreqZoomSliderActive = false;

// Target mode: the view keeps the tuner marker in its middle. Switching to it, or tuning in it, eases the view over (a drag or a pinned view stops it).
static void followTunerMarker(App& a) {
    bool &lastCentre = pv().lastCentre, &follow = pv().follow; double& lastMarker = pv().lastMarker;
    const bool centre = a.centreTuning && a.tuningMode != 1 && !a.fmMode;
    if (centre && (!lastCentre || std::fabs(a.freqMhz - lastMarker) > 1e-9)) follow = true;
    lastCentre = centre; lastMarker = a.freqMhz;
    if (!centre || !follow || !(pv().hi > pv().lo)) { if (!centre) follow = false; return; }
    if (ImGui::IsMouseDown(0)) { follow = false; return; }   // the user took the view
    const double fs = sampleRateMhz(a), rc = radioCenterMhz(a);
    const double k = a.specSmoothZoom ? 1.0 - std::exp(-std::min(0.1, (double)ImGui::GetIO().DeltaTime) * 18.0) : 1.0;
    bool done = false;
    const tunedrag::View v = tunedrag::followMarker(pv().lo, pv().hi, a.freqMhz, rc - fs / 2, rc + fs / 2, k, done);
    pv().lo = v.lo; pv().hi = v.hi;
    if (done) follow = false;
}

static void specFreqZoomBeforePlots(App& a) {
    followTunerMarker(a);
    if (gFreqZoomSliderActive) { applyFreqZoomSlider(a, a.specZoom); gFreqZoomSliderActive = false; }   // the slider says so again while it is held
    else syncSpecZoomFromFreqView(a);
}

namespace {
constexpr float kDbAbsLo = -160.f, kDbAbsHi = 20.f, kDbMinSpan = 10.f;

static void clampDbEndpoints(float& lo, float& hi) {
    lo = std::max(kDbAbsLo, std::min(kDbAbsHi - kDbMinSpan, lo));
    hi = std::max(lo + kDbMinSpan, std::min(kDbAbsHi, hi));
}

static void setLinkedDbRange(App& a, float lo, float hi) {
    clampDbEndpoints(lo, hi);
    a.yMin = lo;
    a.yMax = hi;
    a.wf.autoTrack = a.specAutoDb = false;
    // (specAutoDb is off above) the user set the range: it stays
    a.wf.minDb = lo;
    a.wf.maxDb = hi;
}

// Ctrl+Up / Ctrl+Down move the dB range of the spectrum by 5 dB, Ctrl+Shift+Up / Down widen or narrow it, Ctrl+Home puts it back
// to the default. Only while the spectrum is hovered, like the frequency keys below (#91).
// The key actions of the range (View > Controls rebinds them): the new lo / hi, false when no key fired
static bool dbKeyStep(float& lo, float& hi) {
    using inputmap::Action; using inputmap::pressed;
    auto step = [] { return (float)std::max(1.0, std::min(20.0, plat::prefs().getD("dbKeyStep", 5))); };   // Settings > Spectrum and waterfall > Range keys step
    if (pressed(Action::DbWider, true)) { const float s = step(); lo -= s; hi += s; }
    else if (pressed(Action::DbNarrower, true)) { const float s = step(); lo += s; hi -= s; }
    else if (pressed(Action::DbUp, true)) { const float s = step(); lo += s; hi += s; }
    else if (pressed(Action::DbDown, true)) { const float s = step(); lo -= s; hi -= s; }
    else if (pressed(Action::DbReset)) { lo = specDefaultLo(); hi = specDefaultHi(); }
    else return false;
    lo = std::max(-160.f, std::min(20.f, lo)); hi = std::max(-160.f, std::min(20.f, hi));
    return hi - lo >= 10;
}
static bool dbRangeKeys(App& a) {
    float lo = a.yMin, hi = a.yMax;
    if (!dbKeyStep(lo, hi)) return false;
    setLinkedDbRange(a, lo, hi);
    return true;
}
} // namespace

// The vertical Zoom / Max / Min sliders beside the combined spectrum and waterfall. Their column is as wide as the widest name, and the
// sliders fill it: the rest of the width is the plots'.
static float dbSliderColumn() {
    float w = 28.f * gUi;
    for (const char* t : {"Zoom", "Max", "Min"}) w = std::max(w, ImGui::CalcTextSize(tr(t)).x + 2 * gUi);
    return std::ceil(std::min(w, 52.f * gUi));
}
static void dbRangeSliders(App& a, ImVec2 colMin, float colW, float h) {
    if (colW < 28 * gUi || h < 120 * gUi) return;
    const float sw = colW - 2 * gUi;   // a hairline between the sliders and the plots
    // a thick grab (12 px at 1x) is easy to see and hit; the hover and drag states step up in brightness
    ImGui::PushStyleVar(ImGuiStyleVar_GrabMinSize, 12.f * gUi);
    ImGui::PushStyleColor(ImGuiCol_SliderGrab, ImGui::GetStyleColorVec4(ImGuiCol_Text));
    ImGui::PushStyleColor(ImGuiCol_SliderGrabActive, pal::accent());
    ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, ImGui::GetStyleColorVec4(ImGuiCol_Header));
    struct Pop { ~Pop() { ImGui::PopStyleColor(3); ImGui::PopStyleVar(); } } popStyle;
    const float labelH = ImGui::GetTextLineHeight();
    const float gap = 4 * gUi;
    const float trackH = std::max(32.f * gUi, (h - 3 * (labelH + gap) - 2 * gap) / 3.f);
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    auto centerX = [&](const char* t) {
        const float tw = ImGui::CalcTextSize(t).x;
        return colMin.x + std::max(gUi, (colW - tw) * 0.5f + 0.5f * gUi);
    };
    auto sliderX = [&] { return colMin.x + colW - sw; };
    float y = colMin.y;
    bool save = false;

    ImGui::SetCursorScreenPos(ImVec2(centerX(tr("Zoom")), y));
    ImGui::TextUnformatted(tr("Zoom"));
    y += labelH + gap;
    ImGui::SetCursorScreenPos(ImVec2(sliderX(), y));
    ImGui::PushID("dbz");
    float zoom = a.specZoom;
    const bool zoomChanged = ImGui::VSliderFloat("##specfreqzoom", ImVec2(sw, trackH), &zoom, 0.f, 1.f, "");
    if (zoomChanged) a.specZoom = zoom;
    if (ImGui::IsItemActive()) a.specZoom = zoom;
    if (ImGui::IsItemActive()) gFreqZoomSliderActive = true;
    if (ImGui::IsItemActive() || zoomChanged) applyFreqZoomSlider(a, a.specZoom);   // a drag, or a mouse-wheel notch
    if (zoomChanged && !ImGui::IsItemActive()) save = true;
    if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Frequency zoom (top = narrowest view, down to about 1 kHz)"));
    ImGui::PopID();
    y += trackH + gap;

    ImGui::SetCursorScreenPos(ImVec2(centerX(tr("Max")), y));
    ImGui::TextUnformatted(tr("Max"));
    y += labelH + gap;
    float hiKnob = kDbAbsHi + kDbAbsLo - a.yMax;   // vertical slider: up = lower ceiling
    ImGui::SetCursorScreenPos(ImVec2(sliderX(), y));
    ImGui::PushID("dbmax");
    const bool maxDrag = ImGui::VSliderFloat("##mx", ImVec2(sw, trackH), &hiKnob, kDbAbsLo, kDbAbsHi, "");
    if (maxDrag || ImGui::IsItemActive()) {
        float hi = kDbAbsHi + kDbAbsLo - hiKnob;
        hi = std::max(hi, a.yMin + kDbMinSpan);
        a.yMax = hi;
        a.wf.maxDb = hi;
        a.wf.autoTrack = a.specAutoDb = false;
        if (!ImGui::IsItemActive()) save = true;   // a mouse-wheel notch
    }
    if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Top of the dB range (higher = more vertical stretch)"));
    ImGui::PopID();
    y += trackH + gap;

    ImGui::SetCursorScreenPos(ImVec2(centerX(tr("Min")), y));
    ImGui::TextUnformatted(tr("Min"));
    y += labelH + gap;
    float loKnob = kDbAbsHi + kDbAbsLo - a.yMin;   // up = lower floor
    ImGui::SetCursorScreenPos(ImVec2(sliderX(), y));
    ImGui::PushID("dbmin");
    const bool minDrag = ImGui::VSliderFloat("##mn", ImVec2(sw, trackH), &loKnob, kDbAbsLo, kDbAbsHi, "");
    if (minDrag || ImGui::IsItemActive()) {
        float lo = kDbAbsHi + kDbAbsLo - loKnob;
        lo = std::min(lo, a.yMax - kDbMinSpan);
        a.yMin = lo;
        a.wf.minDb = lo;
        a.wf.autoTrack = a.specAutoDb = false;
        if (!ImGui::IsItemActive()) save = true;   // a mouse-wheel notch
    }
    if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Bottom of the dB range (raises or lowers the trace on screen)"));
    ImGui::PopID();

    restoreCursor(keep);
    if (save) savePrefs(a);
}

// The frequency zoom of the Display section: 0 the whole capture, 1 the narrowest view. The text is the span in view.
void freqZoomSlider(App& a) {
    float zoom = a.specZoom;
    const std::string span = plt::formatFreqUnit(std::max(0.0, pv().hi - pv().lo));
    const bool changed = ImGui::SliderFloat("##specfreqzoom", &zoom, 0.f, 1.f, span.c_str(), ImGuiSliderFlags_NoRoundToFormat | ImGuiSliderFlags_NoInput);
    if (changed) a.specZoom = zoom;
    if (ImGui::IsItemActive()) gFreqZoomSliderActive = true;
    if (ImGui::IsItemActive() || changed) applyFreqZoomSlider(a, a.specZoom);
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
}

// Ctrl+PageUp / Ctrl+PageDown: the view steps up or down in frequency by its own width
static void freqPageKeys() {
    if (!(pv().hi > pv().lo)) return;
    const double span = pv().hi - pv().lo;
    if (inputmap::pressed(inputmap::Action::PageUp, true)) { pv().lo += span; pv().hi += span; }
    if (inputmap::pressed(inputmap::Action::PageDown, true)) { pv().lo -= span; pv().hi -= span; }
}

// A small button in a corner of a plot that opens a popup (body draws it). rightUsed: the width of the buttons already at the right edge.
// Returns the width it took (0: no room, nothing drawn).
static float cornerPopup(App& a, const char* label, const char* popId, ImVec2 plotMin, ImVec2 plotSize, float rightUsed, float reserveLeft, float dropY, bool on, const char* tip, void (*body)(App&)) {
    const ImVec2 sz = ImGui::CalcTextSize(label, nullptr, true);
    const float w = sz.x + 2 * ImGui::GetStyle().FramePadding.x, m = 4 * gUi;
    const float x = plotMin.x + plotSize.x - rightUsed - w - m;
    if (x < plotMin.x + reserveLeft || plotSize.y < sz.y + 2 * m + dropY) return 0;   // no room
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(ImVec2(x, plotMin.y + m + dropY));
    ImVec4 bg = on ? pal::accent(0.55f) : ImGui::GetStyleColorVec4(ImGuiCol_FrameBg); if (!on) bg.w = 0.85f;
    ImGui::PushStyleColor(ImGuiCol_Button, bg);
    if (ImGui::SmallButton(label)) ImGui::OpenPopup(popId);
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip));
    ImGui::SetNextWindowPos(ImVec2(ImGui::GetItemRectMax().x, ImGui::GetItemRectMax().y + 2 * gUi), ImGuiCond_Appearing, ImVec2(1, 0));
    // a long menu ends at the bottom of the window and scrolls: its last rows were below the edge, out of reach
    const float below = ImGui::GetMainViewport()->WorkPos.y + ImGui::GetMainViewport()->WorkSize.y - (ImGui::GetItemRectMax().y + 2 * gUi) - m;
    ImGui::SetNextWindowSizeConstraints(ImVec2(0, 0), ImVec2(FLT_MAX, std::max(160 * gUi, below)));
    if (ImGui::BeginPopup(popId)) { body(a); ImGui::EndPopup(); }
    restoreCursor(keep);
    return w + m;
}

void specFreqViewUpdate(const App& a) {
    const double fs = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6;
    double &lastC = pv().updC, &lastFs = pv().updFs;
    const double rc = radioCenterMhz(a);
    if (lastC != rc || lastFs != fs || !(pv().hi > pv().lo)) { const auto v = tunedrag::viewAfterRetune(pv().lo, pv().hi, rc, fs, pv().hi > pv().lo && lastFs == fs); pv().lo = v.lo; pv().hi = v.hi; }
    const double bLo = rc - fs / 2, bHi = rc + fs / 2;
    if (pv().lo < bLo) { const double s = pv().hi - pv().lo; pv().lo = bLo; pv().hi = pv().lo + s; }
    if (pv().hi > bHi) { const double s = pv().hi - pv().lo; pv().hi = bHi; pv().lo = pv().hi - s; }
    lastC = rc;
    lastFs = fs;
}

void specFreqViewRequestSpan(App& a, double spanMhz) {
    if (!(spanMhz > 0) || !std::isfinite(spanMhz)) return;
    plotview::View& v = plotview::of(a.rxId);   // a memory can be recalled for another receiver than the one being drawn
    v.pendSpan = spanMhz;
    v.pendUntil = ImGui::GetTime() + 3.0;
}

void specFreqViewGet(const App& a, double& loMhz, double& hiMhz) {
    const plotview::View& v = plotview::of(a.rxId);
    loMhz = v.lo;
    hiMhz = v.hi;
}

float specCornerPopup(App& a, const char* label, const char* popId, ImVec2 plotMin, ImVec2 plotSize, float rightUsed, float reserveLeft, float dropY, bool on, const char* tip, void (*body)(App&)) {
    return cornerPopup(a, label, popId, plotMin, plotSize, rightUsed, reserveLeft, dropY, on, tip, body);
}

float& specWaterfallSplit() {
    static float g = 0.5f;
    return g;
}

static bool wfLookBack(App& a);   // below, with the wheel
void resetSpectrum(App& a) {
    a.yMin = specDefaultLo();
    a.yMax = specDefaultHi();
    a.specZoom = 0.f;
    a.wf.autoTrack = true;
    a.specAutoDb = true;
    if (!a.smooth.empty()) {
        a.wf.fitRange(a.smooth, true);
        a.peak = a.smooth;
    } else {
        a.wf.minDb = specDefaultLo();
        a.wf.maxDb = specDefaultHi();
    }
    a.wf.paused = false;
    a.wf.goLive();
    a.wf.nextRowT = 0;
    specWaterfallSplit() = 0.5f;
    savePrefs(a);
}

void wfAutoButton(App& a) {
    const bool on = a.wf.autoTrack;
    if (on) ImGui::PushStyleColor(ImGuiCol_Button, pal::accent(0.55f));
    if (ImGui::SmallButton(tr("Auto"))) { a.wf.autoTrack = a.specAutoDb = !on; if (a.wf.autoTrack) a.wf.fitRange(a.smooth, true); savePrefs(a); }
    if (on) ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Keep the spectrum and waterfall ranges on the noise floor of the view (click again to stop following; moving Min or Max stops it too)"));
}

// The waterfall colours that live outside the Waterfall: the custom gradient (the setting wfCustom) and, with "each mode its own colours"
// on, the map the mode used last (wfMapMode<family>). Called every frame before the waterfall is drawn.
static void waterfallColourSync(App& a) {
    static std::string applied = "\x01";
    if (a.wfCustom != applied) {
        applied = a.wfCustom;
        if (!a.wfCustom.empty() && cmap::custom().parse(a.wfCustom)) Waterfall::customGen()++;
    }
    if (!a.wfPerMode) { a.wfMapFamily = -1; return; }
    if (a.family == a.wfMapFamily) return;
    a.wfMapFamily = a.family;
    char k[32]; snprintf(k, sizeof k, "wfMapMode%d", a.family);
    const int m = (int)plat::prefs().getD(k, -2);
    if (m >= -1 && m < Waterfall::NumMaps && m != a.wf.map) { a.wf.map = m; a.wf.palette(); }
}

static void setWaterfallMap(App& a, int m) {
    a.wf.map = m; a.wf.palette();
    if (a.wfPerMode) { char k[32]; snprintf(k, sizeof k, "wfMapMode%d", a.family); plat::prefs().setI(k, m); a.wfMapFamily = a.family; }
    savePrefs(a);
}

// A look sets its trace colour, weight, fill and colour map with it (each can be changed afterwards); OnAir puts back the defaults.
void specLookSet(App& a, int look, bool save) {
    a.specLook = std::max(0, std::min(slook::NumLooks - 1, look));
    const slook::LookSet& L = curLook(a);
    if (L.classic) { a.traceColor = 0; a.specLine = 1.2f; a.specFill = true; a.wf.map = -1; }
    else { a.traceColor = L.tracePreset; a.specLine = L.traceWeight; a.specFill = L.fill; if (L.wfMap >= 0) a.wf.map = L.wfMap; }
    a.wf.autoBelow = L.wfBelow; a.wf.autoSpan = L.wfSpan;   // where the look puts the noise floor in its map
    if (a.wf.autoTrack && !a.smooth.empty()) a.wf.fitRange(a.smooth, true);
    a.wf.palette();
    if (save) { if (a.wfPerMode) setWaterfallMap(a, a.wf.map); else savePrefs(a); }
}

// The waterfall palette (OnAir has one look; the palette is the choice that matters): each palette also puts the noise floor where it reads
// best (slook::floorPlace).
void specLookCombo(App& a, float width) {
    ImGui::SetNextItemWidth(width);
    if (ImGui::BeginCombo("##specpalette", tr(Waterfall::mapName(a.wf.effMap())))) {
        for (int i = 0; i < Waterfall::NumMaps; i++) {
            if (ImGui::Selectable(tr(Waterfall::mapName(i)), a.wf.effMap() == i)) setWaterfallMap(a, i);
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The waterfall's colours. Navy heat (the default) and Blue green keep the noise floor dark with its texture; the auto range puts the floor where each palette reads best."));
}

// a strip of a map's colours
static void mapStrip(ImDrawList* dl, int m, float x0, float y0, float w, float y1) {
    const int seg = 24;
    for (int s = 0; s < seg; s++)
        dl->AddRectFilledMultiColor(ImVec2(x0 + w * s / seg, y0), ImVec2(x0 + w * (s + 1) / seg, y1),
                                    Waterfall::color(m, (float)s / seg), Waterfall::color(m, (float)(s + 1) / seg), Waterfall::color(m, (float)(s + 1) / seg), Waterfall::color(m, (float)s / seg));
}

// the colour maps in two columns, each with a strip of its colours; "CB" marks the ones that read the same with colour blindness
static void colourMapList(App& a) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float h = ImGui::GetFrameHeight(), nameW = 96 * gUi, w = 96 * gUi;
    for (int i = 0; i < Waterfall::NumMaps; i++) {
        ImGui::PushID(i);
        if (i % 2) ImGui::SameLine(0, 8 * gUi);
        const bool sel = a.wf.effMap() == i;
        const ImVec2 p = ImGui::GetCursorScreenPos();
        if (ImGui::Selectable("##map", sel, 0, ImVec2(nameW + w + 4 * gUi, h))) setWaterfallMap(a, i);
        dl->AddText(ImVec2(p.x + 4 * gUi, p.y + (h - ImGui::GetTextLineHeight()) * 0.5f), ImGui::GetColorU32(ImGuiCol_Text), tr(Waterfall::mapName(i)));
        mapStrip(dl, i, p.x + nameW, p.y + 3 * gUi, w, p.y + h - 3 * gUi);
        if (cmap::colourBlindSafe(i)) {
            const float fs = ImGui::GetFontSize() * 0.7f;
            dl->AddText(ImGui::GetFont(), fs, ImVec2(p.x + nameW + w - fs * 1.6f, p.y + 1 * gUi), IM_COL32(255, 255, 255, 200), "CB");
        }
        ImGui::PopID();
    }
}

// the custom gradient: presets to start from, then each stop's colour and place (a stop stays between its neighbours), add and remove
static void customGradientEditor(App& a) {
    cmap::Gradient& g = cmap::custom();
    bool changed = false, done = false;
    ImGui::TextDisabled("%s", tr("Start from"));
    for (int i = 0; i < (int)(sizeof cmap::kGradientPresets / sizeof *cmap::kGradientPresets); i++) {
        if (i % 3) ImGui::SameLine(0, 4 * gUi);
        if (ImGui::SmallButton(tr(cmap::kGradientPresets[i].name))) { g.parse(cmap::kGradientPresets[i].stops); changed = done = true; }
    }
    {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float w = 200 * gUi, hh = 12 * gUi;
        ImGui::Dummy(ImVec2(w, hh));
        mapStrip(ImGui::GetWindowDrawList(), cmap::Custom, p.x, p.y, w, p.y + hh);
    }
    int remove = -1;
    for (int i = 0; i < g.n; i++) {
        ImGui::PushID(i);
        float c[3] = {g.rgb[i][0] / 255.f, g.rgb[i][1] / 255.f, g.rgb[i][2] / 255.f};
        if (ImGui::ColorEdit3("##c", c, ImGuiColorEditFlags_NoInputs)) { for (int k = 0; k < 3; k++) g.rgb[i][k] = std::round(c[k] * 255.f); changed = true; }
        if (ImGui::IsItemDeactivatedAfterEdit()) done = true;
        ImGui::SameLine(0, 6 * gUi);
        ImGui::SetNextItemWidth(120 * gUi);
        const float lo = i > 0 ? g.pos[i - 1] : 0.f, hi = i + 1 < g.n ? g.pos[i + 1] : 1.f;
        if (ImGui::SliderFloat("##p", &g.pos[i], 0.f, 1.f, "%.2f", ImGuiSliderFlags_AlwaysClamp)) { g.pos[i] = std::min(hi, std::max(lo, g.pos[i])); changed = true; }
        if (ImGui::IsItemDeactivatedAfterEdit()) done = true;
        if (g.n > 2) { ImGui::SameLine(0, 4 * gUi); if (ImGui::SmallButton("x")) remove = i; }
        ImGui::PopID();
    }
    if (remove >= 0) {
        for (int i = remove; i + 1 < g.n; i++) { g.pos[i] = g.pos[i + 1]; for (int k = 0; k < 3; k++) g.rgb[i][k] = g.rgb[i + 1][k]; }
        g.n--; changed = done = true;
    }
    if (g.n < cmap::Gradient::Max && g.n >= 2 && ImGui::SmallButton(tr("Add a stop"))) {   // in the middle of the widest gap, in the colour there
        int gi = 0;
        for (int i = 1; i + 1 < g.n; i++) if (g.pos[i + 1] - g.pos[i] > g.pos[gi + 1] - g.pos[gi]) gi = i;
        const float at = (g.pos[gi] + g.pos[gi + 1]) * 0.5f;
        const uint32_t col = g.at(at);
        for (int i = g.n; i > gi + 1; i--) { g.pos[i] = g.pos[i - 1]; for (int k = 0; k < 3; k++) g.rgb[i][k] = g.rgb[i - 1][k]; }
        g.pos[gi + 1] = at; g.rgb[gi + 1][0] = (float)(col & 255); g.rgb[gi + 1][1] = (float)((col >> 8) & 255); g.rgb[gi + 1][2] = (float)((col >> 16) & 255);
        g.n++; changed = done = true;
    }
    if (changed) {
        a.wfCustom = g.text(); Waterfall::customGen()++;
        if (a.wf.map != Waterfall::Custom) a.wf.map = Waterfall::Custom;
        a.wf.palette();
    }
    if (done) setWaterfallMap(a, Waterfall::Custom);
}

bool dbRangeDrag(const App& a, const char* id, float& lo, float& hi) {
    const float off = a.specDbm ? dbmOffset(a) : 0.f;   // shown as the colour scale shows it, kept in dBFS
    float l = lo + off, h = hi + off;
    const char* fmt = a.specDbm ? "%.0f dBm" : "%.0f";
    if (!ImGui::DragFloatRange2(id, &l, &h, 1, -160 + off, 20 + off, fmt, fmt)) return false;
    lo = l - off; hi = h - off;
    return true;
}

// a slider with a double click back to its default
static bool levelSlider(App& a, const char* id, float* v, float lo, float hi, const char* fmt, float def, const char* tip, int flags = 0) {
    ImGui::SetNextItemWidth(150 * gUi);
    bool ch = ImGui::SliderFloat(id, v, lo, hi, fmt, flags | ImGuiSliderFlags_AlwaysClamp);
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("%s", tr(tip));
        // let go of the slider, or it writes the value under the mouse back on the next frame; saved here, as no edit ends
        if (ImGui::IsMouseDoubleClicked(0)) { *v = def; ch = true; ImGui::ClearActiveID(); savePrefsSoon(a); }
    }
    return ch;
}

void wfDisplayPopup(App& a) {
    vfoPopupSection(a);   // multi-VFO: Add channel, the channel list
    if (ImGui::Button(tr("Reset spectrum"))) resetSpectrum(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Restore the default spectrum and waterfall levels and the usual half-and-half split (does not change panel layout)"));
    ImGui::Separator();
    waterfall3dPopup(a);   // 3D view on or off, and its settings while on (wf3d_plot.cpp)
    ImGui::Separator();
    // the levels first: they are what is changed most
    ImGui::TextDisabled("%s", tr("Intensity (dB)"));
    ImGui::SetNextItemWidth(170 * gUi);
    if (dbRangeDrag(a, "##wfdbp", a.wf.minDb, a.wf.maxDb)) a.wf.autoTrack = a.specAutoDb = false;
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    ImGui::SameLine(0, 6 * gUi);
    wfAutoButton(a);
    bool lv = false;
    lv |= levelSlider(a, tr("Brightness"), &a.wf.brightness, -0.5f, 0.5f, "%+.2f", 0.f, tr("Moves every level up or down the colour scale (double click: 0)"));
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    lv |= levelSlider(a, tr("Contrast"), &a.wf.contrast, 0.25f, 4.f, "%.2fx", 1.f, tr("Spreads the levels apart (above 1) or together (below 1) around the middle (double click: 1)"), ImGuiSliderFlags_Logarithmic);
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    lv |= levelSlider(a, tr("Gamma"), &a.wf.gamma, 0.4f, 2.5f, "%.2f", 1.f, tr("Below 1 lifts the weak signals, above 1 darkens the noise (double click: 1)"));
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    {   // shown as a percentage, stored as 0..2
        float pct = a.wf.sat * 100.f;
        if (levelSlider(a, tr("Colour intensity"), &pct, 0.f, 200.f, "%.0f%%", 100.f, tr("How vivid the colours are, apart from the level range: 0 is grey, 100% the map as it is, 200% twice as saturated (double click: 100%)"))) { a.wf.sat = pct / 100.f; lv = true; }
    }
    if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    if (lv) a.wf.palette();
    if (a.wf.brightness != 0.f || a.wf.contrast != 1.f || a.wf.gamma != 1.f || a.wf.sat != 1.f) {
        if (ImGui::SmallButton(tr("Reset levels"))) { a.wf.brightness = 0; a.wf.contrast = 1; a.wf.gamma = 1; a.wf.sat = 1; a.wf.palette(); savePrefs(a); }
    }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Colour map"));
    colourMapList(a);
    if (ImGui::Checkbox(tr("Band plan bar along the top"), &a.wfBandBar)) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A thin strip in the colours of the band plan's bars over the spectrum: each band of the active plan in its service's colour (or the colour the plan file gives it). Point at it for the band's name."));
    if (ImGui::Checkbox(tr("Smooth noise (2D low-pass)"), &a.wfLowPass)) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Softens the speckle of the noise: each point is averaged with its neighbours across and in time. Off by default: it also softens the weakest narrow signals."));
    if (a.wf.autoTrack) {
        const slook::LookSet& L = curLook(a);
        if (levelSlider(a, tr("Auto: under the floor"), &a.wf.autoBelow, 0.f, 40.f, "%.0f dB", L.wfBelow, tr("How far under the noise floor the colours start: more lifts the noise into brighter colours (the floor is followed over about 2 s; double click: the look's value)"))) a.wf.fitRange(a.smooth, true);
        if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
        if (levelSlider(a, tr("Auto: range"), &a.wf.autoSpan, 20.f, 120.f, "%.0f dB", L.wfSpan, tr("How many dB the colours span from their start: a signal this far over the start is at the hot end (double click: the look's value)"))) a.wf.fitRange(a.smooth, true);
        if (ImGui::IsItemDeactivatedAfterEdit()) savePrefs(a);
    }
    if (ImGui::Checkbox(tr("Each mode keeps its own colours"), &a.wfPerMode)) {
        if (a.wfPerMode) setWaterfallMap(a, a.wf.map); else savePrefs(a);
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The colour map chosen in a mode comes back the next time that mode is chosen"));
    if (ImGui::TreeNode(trw("Custom gradient"))) { customGradientEditor(a); ImGui::TreePop(); }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Detail (columns across the band)"));
    {
        static const int det[] = {-1, 0, 16384, 32768, Waterfall::kMaxCols};
        for (int i = 0; i < 5; i++) {
            if (i) ImGui::SameLine(0, 4 * gUi);
            char lb[24];
            if (det[i] < 0) snprintf(lb, sizeof lb, "%s", tr("Auto")); else if (det[i] == 0) snprintf(lb, sizeof lb, "%s", tr("Standard")); else snprintf(lb, sizeof lb, "%dk", det[i] / 1024);
            if (ImGui::RadioButton(lb, a.wf.detail == det[i])) { a.wf.detail = det[i]; savePrefs(a); }
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Finer columns keep narrow signals sharp when zoomed in (NFM, SSB, DMR, TETRA). Up to 64k columns (32 MB); never more than the FFT has bins."));
        const int want = specaxis::historyCols(a.wf.detail, (size_t)Waterfall::kMaxCols, Waterfall::kMaxCols);
        if (a.wf.detail > 0 && a.wf.cols < want)
            ImGui::TextDisabled(tr("Now %d columns: the FFT has %zu bins. A bigger FFT size (Spectrum menu) gives more."), a.wf.cols, a.spec.dbfs.size());
    }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Speed (rows a second)"));
    static const float rates[] = {0, 15, 10, 5, 2, 1, 0.5f, 0.2f, 0.1f, 1.f / 30, 1.f / 60};
    for (int i = 0; i < 11; i++) {
        if (i == 6) ImGui::NewLine();
        if (i && i != 6) ImGui::SameLine(0, 4 * gUi);
        char lb[32];
        if (rates[i] == 0) snprintf(lb, sizeof lb, "%s", tr("max"));
        else if (rates[i] < 0.05f) snprintf(lb, sizeof lb, "%s", rates[i] < 0.02f ? tr("1/min") : tr("1/30 s"));
        else snprintf(lb, sizeof lb, "%g", rates[i]);
        if (ImGui::RadioButton(lb, std::fabs(a.wf.rowsPerSec - rates[i]) < 1e-4f)) { a.wf.setRate(rates[i]); savePrefs(a); }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Slow rows for long watches: one row a minute keeps about 8.5 hours in the picture"));
    {   // fast rows: more rows a second than the 30 frames, for Morse (CW) and other short signals
        ImGui::TextDisabled("%s", tr("Fast (Morse / CW)"));
        static const float fr[] = {50, 100, 200, 500};
        for (int i = 0; i < 4; i++) {
            if (i) ImGui::SameLine(0, 4 * gUi);
            char lb[16]; snprintf(lb, sizeof lb, "%g##fast", fr[i]);
            if (ImGui::RadioButton(lb, std::fabs(a.wf.rowsPerSec - fr[i]) < 1e-4f)) { a.wf.setRate(fr[i]); savePrefs(a); }
        }
        ImGui::SameLine(0, 8 * gUi);
        if (ImGui::Button(tr("CW / fast"))) { a.wf.setRate(100); savePrefs(a); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("100 rows a second, each from a short transform (about 20 ms of signal), whatever the frame rate: dots and dashes of Morse get several rows each. The picture then holds about 5 seconds. Costs a little CPU for the extra transforms."));
        if (a.wf.fast()) ImGui::TextDisabled(tr("%g rows a second: a row every %.1f ms."), a.wf.rowsPerSec, 1e3 / a.wf.rowsPerSec);
    }
    {
        const double secs = a.wf.shownRows() * (a.wf.timeKnown() || a.wf.nStamps > 8 ? a.wf.rowDt : 1.0 / 30);
        if (secs >= 2 * 3600) ImGui::TextDisabled(tr("The picture holds the last %.1f hours."), secs / 3600);
        else if (secs >= 120) ImGui::TextDisabled(tr("The picture holds the last %.0f minutes."), secs / 60);
        else ImGui::TextDisabled(tr("The picture holds the last %.0f s."), secs);
    }
    ImGui::BeginDisabled(!a.wf.slow());
    if (ImGui::Checkbox(tr("Average the rows"), &a.wf.rowAverage)) { a.wf.accEmpty = true; savePrefs(a); }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", tr("At a set speed each row is the highest level of the frames in between, so a short burst is never missed.\n"
                                   "Average: the mean level instead, which calms the noise and shows steady weak signals better."));
    if (ImGui::Checkbox(tr("Clock time on the time scale"), &a.wf.clockLabels)) savePrefs(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The waterfall's time scale shows the time of day of each row instead of seconds ago"));
    ImGui::Separator();
    if (ImGui::Checkbox(tr("Pause"), &a.wf.paused)) { if (!a.wf.paused) a.wf.nextRowT = 0; }
    const bool flat = !a.wf.s3d.on;   // the 3D view has no looking back
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", flat ? tr("Stop adding rows: the picture stays, and drag or the wheel on the waterfall scroll and zoom back through it")
                                                            : tr("Stop adding rows: the picture stays"));
    if (a.wf.back) { if (ImGui::Button(tr("Live##wfback"))) a.wf.goLive(); }
    else {
        ImGui::BeginDisabled(!flat || !a.wf.hist.on() || a.wf.rows == 0);
        if (ImGui::Button(tr("Look back"))) wfLookBack(a);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", flat ? tr("Stop the picture and scroll through minutes and hours of the waterfall (Shift and the wheel do the same). New rows are still recorded. The memory for it: Settings > Display > Waterfall history.")
                                         : tr("Looking back works in the flat view: turn 3D view off."));
    }
    wfExportPopup(a);
}

// the unit, the offset of the radio and the other choices of the spectrum line
void specDisplayPopup(App& a) {
    if (ImGui::Button(tr("Reset spectrum"))) resetSpectrum(a);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Restore the default spectrum and waterfall levels and the usual half-and-half split (does not change panel layout)"));
    ImGui::Separator();
    bool save = false;
    ImGui::TextDisabled("%s", tr("Palette"));
    specLookCombo(a, 170 * gUi);
    {
        const char* ts[] = {N_("Classic"), N_("Simple")};
        ImGui::SetNextItemWidth(170 * gUi);
        if (ImGui::BeginCombo(tr("Tuner style"), tr(ts[std::max(0, std::min(1, a.tunerStyle))]))) {
            for (int i = 0; i < 2; i++) {
                if (ImGui::Selectable(tr(ts[i]), a.tunerStyle == i)) { a.tunerStyle = i; savePrefs(a); }
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How the tuned band is drawn over the spectrum and the waterfall."));
    }
    if (lookOn(a)) {
        const char* lm[] = {tr("As the look has them"), tr("Frequencies"), tr("Offsets from the tuned frequency")};
        ImGui::SetNextItemWidth(170 * gUi);
        if (ImGui::BeginCombo(tr("Axis labels"), lm[a.specAxisLabels + 1])) {
            for (int i = -1; i <= 1; i++) if (ImGui::Selectable(lm[i + 1], a.specAxisLabels == i)) { a.specAxisLabels = i; save = true; }
            ImGui::EndCombo();
        }
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::SliderFloat(tr("Label size"), &a.specLabelSize, 0.7f, 1.6f, "%.2fx", ImGuiSliderFlags_AlwaysClamp)) {}
        if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
        int sm = a.specSmoothTrace;
        ImGui::SetNextItemWidth(110 * gUi);
        const int lookSm = curLook(a).smoothPasses;
        char smf[32]; snprintf(smf, sizeof smf, sm < 0 ? tr("look (%d)") : "%d", sm < 0 ? lookSm : sm);
        if (ImGui::SliderInt(tr("Smoothing"), &sm, -1, 4, smf, ImGuiSliderFlags_AlwaysClamp)) { a.specSmoothTrace = sm; }
        if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Mild smoothing of the trace across (after a peak-keeping reduction to one point a pixel). Far left: as the look has it."));
    }
    if (ImGui::Checkbox(tr("Noise floor line"), &a.specNfMarker)) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A line at the noise floor of the view (the 20th percentile of the trace) with its level"));
    ImGui::SameLine(0, 8 * gUi);
    if (ImGui::SmallButton(tr("Fit dB range"))) {   // one go: the range from the noise floor to the strongest signal in view
        if (a.smooth.size() > 16) {
            const double fs = sampleRateMhz(a), left = radioCenterMhz(a) - fs / 2;
            const std::vector<float> v = pv().hi > pv().lo ? slook::inView(a.smooth, (pv().lo - left) / fs, (pv().hi - left) / fs) : a.smooth;
            const float fl = slook::percentile(v, 0.2), top = *std::max_element(v.begin(), v.end());
            float lo = 0, hi = 0;
            slook::autoRange(fl, top, 12.f, 10.f, 100.f, 30.f, lo, hi);
            setLinkedDbRange(a, lo, hi); save = true;   // by hand now: the automatic range would move it again
        }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Set the dB range once: 12 dB under the noise floor to 10 dB over the strongest signal (the sliders on the right set it by hand)"));
    if (ImGui::Checkbox(tr("Smooth zoom"), &a.specSmoothZoom)) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The wheel zoom (around the mouse) eases in over a few frames"));
    {
        static const int snaps[] = {0, 100, 500, 1000, 5000, 6250, 10000, 12500, 25000, 100000};
        char cur[32];
        auto lab = [&](int hz, char* b, size_t n) { if (hz == 0) snprintf(b, n, "%s", tr("Mode step")); else if (hz < 1000) snprintf(b, n, "%d Hz", hz); else snprintf(b, n, "%g kHz", hz / 1000.0); };
        lab(a.specSnapHz, cur, sizeof cur);
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::BeginCombo(tr("Click snap"), cur)) {
            for (int v : snaps) { char b[32]; lab(v, b, sizeof b); if (ImGui::Selectable(b, a.specSnapHz == v)) { a.specSnapHz = v; save = true; } }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A click on the spectrum or the waterfall tunes to a multiple of this step (Mode step: 100 kHz for FM, 12.5 kHz for PMR, else 1 kHz)"));
    }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Trace"));
    ImGui::SetNextItemWidth(150 * gUi);
    ImGui::SliderFloat(tr("Average"), &a.specAvgSec, 0.f, 2.f, a.specAvgSec <= 0.001f ? tr("off") : "%.2f s", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
    if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Time constant of the averaged line: longer is calmer"));
    if (a.specAvgSec > 0.001f) {
        ImGui::SameLine(0, 8 * gUi);
        if (ImGui::Checkbox(tr("Live line too"), &a.showLive)) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The unaveraged spectrum, faint, under the averaged line"));
    }
    if (ImGui::Checkbox(tr("Max hold"), &a.peakHold)) save = true;
    if (ImGui::Checkbox(tr("Min hold"), &a.minHold)) { a.minPk.clear(); save = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The lowest level of each bin: the noise floor under the signals (it rises back at the max-hold fall rate)"));
    if (a.peakHold || a.minHold) {   // the fall rate and Reset work on both lines
        ImGui::SameLine(0, 8 * gUi);
        ImGui::SetNextItemWidth(110 * gUi);
        ImGui::SliderFloat("##hd", &a.holdDecay, 0.f, 30.f, a.holdDecay <= 0.01f ? tr("holds") : "%.1f dB/s", ImGuiSliderFlags_AlwaysClamp);
        if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How fast the max-hold line falls; 0: it stays until reset"));
        ImGui::SameLine(0, 8 * gUi);
        if (ImGui::SmallButton(tr("Reset"))) { a.peak = a.smooth; a.minPk.clear(); a.zd.peak = a.zd.smooth; }
        ImGui::SameLine(0, 8 * gUi);
        ImGui::SetNextItemWidth(130 * gUi);
        const char* cur = a.holdColor < 0 ? tr("Grey") : tr(cmap::kTracePresets[a.holdColor].name);
        if (ImGui::BeginCombo("##holdcol", cur)) {
            if (ImGui::Selectable(tr("Grey"), a.holdColor < 0)) { a.holdColor = -1; save = true; }
            for (int i = 1; i < cmap::kNumTracePresets; i++) if (ImGui::Selectable(tr(cmap::kTracePresets[i].name), a.holdColor == i)) { a.holdColor = i; save = true; }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Colour of the hold lines"));
    }
    ghostMenu(a, save);
    if (ImGui::Checkbox(tr("Peak markers"), &a.specPeaks)) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Frequency and level of the strongest peaks in view"));
    if (ImGui::Checkbox(tr("Signal density"), &a.specDensity)) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Colour behind the spectrum line shows how often each level was there over the last moments: short bursts, hopping signals and a weak signal under a strong one stand out."));
    if (a.specDensity) {
        ImGui::SameLine(0, 8 * gUi);
        ImGui::SetNextItemWidth(130 * gUi);
        ImGui::SliderFloat("##denssec", &a.specDensitySec, 0.2f, 10.f, "%.1f s", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
        if (ImGui::IsItemDeactivatedAfterEdit()) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How long a single hit stays in the signal density."));
    }
    {
        bool sc = plat::prefs().getB("scanDbOverlay", false);
        if (ImGui::Checkbox(tr("Shared channels"), &sc)) plat::prefs().setB("scanDbOverlay", sc);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Names of the channels other people shared for your country and city (Scan > Shared channels). Turning it on downloads that list from github.com/adswill/OnAir-channels."));
    }
    if (ImGui::Checkbox(tr("Level at the cursor"), &a.specReadout)) save = true;
    if (ImGui::Checkbox(tr("Fill under the line"), &a.specFill)) save = true;
    ImGui::SetNextItemWidth(110 * gUi);
    if (ImGui::SliderFloat(tr("Line thickness"), &a.specLine, 0.6f, 3.f, "%.1f", ImGuiSliderFlags_AlwaysClamp)) save = true;
    {   // the trace colour: presets that read on the dark and the light theme alike
        const bool light = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg).x > 0.6f;
        ImGui::SetNextItemWidth(150 * gUi);
        if (ImGui::BeginCombo(tr("Trace colour"), tr(cmap::kTracePresets[std::max(0, std::min(cmap::kNumTracePresets - 1, a.traceColor))].name))) {
            for (int i = 0; i < cmap::kNumTracePresets; i++) {
                const float* c = cmap::traceRgb(i, light);
                ImGui::ColorButton("##tc", ImVec4(c[0], c[1], c[2], 1), ImGuiColorEditFlags_NoTooltip, ImVec2(ImGui::GetTextLineHeight(), ImGui::GetTextLineHeight()));
                ImGui::SameLine(0, 6 * gUi);
                ImGui::PushID(i);
                if (ImGui::Selectable(tr(cmap::kTracePresets[i].name), a.traceColor == i)) { a.traceColor = i; save = true; }
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
    }
    {
        static const int kFft[] = {0, 4096, 8192, 16384, 32768, 65536, 131072, 262144, 524288, 1048576};   // 1M: the cap (SpectrumAnalyzer::kMaxFft, 4.0)
        char cur[24]; if (a.specFft == 0) snprintf(cur, sizeof cur, "%s (%zu)", tr("Auto"), a.spec.dbfs.size()); else snprintf(cur, sizeof cur, "%d", a.specFft);
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::BeginCombo(tr("FFT size"), cur)) {
            for (int v : kFft) {
                char lb[16]; if (v == 0) snprintf(lb, sizeof lb, "%s", tr("Auto")); else snprintf(lb, sizeof lb, "%d", v);
                if (ImGui::Selectable(lb, a.specFft == v)) { a.specFft = v; a.engine.setSpectrumFft(v); save = true; }
            }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s\n%s", tr("Bins in the spectrum: more is finer but costs more CPU. Auto follows the sample rate. 128k and 256k are for zooming into narrow signals; they update slower and cost the most."),
                                                      tr("512k and 1M update a few times a second. With the zoom FFT on (Resolution below) a zoomed-in view gets a bin per pixel anyway, at far less CPU."));
    }
    if (ImGui::TreeNode(trw("Resolution (advanced)"))) {   // 4.0: docs/WATERFALL-4.0.md
        if (ImGui::Checkbox(tr("Zoom FFT"), &a.specZoomFft)) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Zoomed in, the visible part of the band gets its own transform (mixed down and decimated), so the spectrum and the waterfall have at least one real bin per screen pixel. On by default; it runs only while the full-band bins are coarser than the pixels."));
        if (a.specZoomFft) {
            static const int kZb[] = {4096, 16384, 65536, 262144, 1048576};
            char cur[24]; snprintf(cur, sizeof cur, "%d", a.specZoomMaxBins);
            ImGui::SetNextItemWidth(110 * gUi);
            if (ImGui::BeginCombo(tr("Zoom FFT bins at most"), cur)) {
                for (int v : kZb) { char lb[16]; snprintf(lb, sizeof lb, "%d", v); if (ImGui::Selectable(lb, a.specZoomMaxBins == v)) { a.specZoomMaxBins = v; save = true; } }
                ImGui::EndCombo();
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The zoom transform asks for about four bins per pixel of the view at most this many. Lower saves CPU on very wide windows."));
            const zoomfft::Plan zp = a.engine.spectrumZoomPlan();
            if (zp.on) ImGui::TextDisabled(tr("Zoom FFT: decimated by %d to %.4g kHz, %zu bins of %.3g Hz"), zp.decim, zp.rateHz / 1e3, zp.bins, zp.binHz);
            else ImGui::TextDisabled("%s", tr("Zoom FFT: idle (the full-band bins are fine enough for this view)"));
        }
        ImGui::SetNextItemWidth(150 * gUi);
        if (ImGui::BeginCombo(tr("Window"), tr(specwin::name(a.specWindow)))) {
            for (int t = 0; t < specwin::NumTypes; t++) if (ImGui::Selectable(tr(specwin::name(t)), a.specWindow == t)) { a.specWindow = t; save = true; }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The window of the display transforms. Hann: the usual. Blackman-Harris and Nuttall: less leakage beside strong signals, slightly wider bins. Flat top: true levels of tones, wide bins. Rectangular: the narrowest bins, the most leakage."));
        {
            static const float kOv[] = {-1.f, 0.f, 0.5f, 0.75f, 0.875f};
            static const char* kOvN[] = {N_("Auto"), "0 %", "50 %", "75 %", "87.5 %"};
            int cur = 0; for (int i = 0; i < 5; i++) if (std::fabs(a.specOverlap - kOv[i]) < 1e-4f) cur = i;
            ImGui::SetNextItemWidth(110 * gUi);
            if (ImGui::BeginCombo(tr("Overlap"), cur == 0 ? tr(kOvN[0]) : kOvN[cur])) {
                for (int i = 0; i < 5; i++) if (ImGui::Selectable(i == 0 ? tr(kOvN[i]) : kOvN[i], cur == i)) { a.specOverlap = kOv[i]; save = true; }
                ImGui::EndCombo();
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How much long transforms share with the one before. Auto keeps about 30 rows a second and limits 512k and 1M to 3/4. Less overlap: fewer rows a second and less CPU."));
        }
        if (ImGui::Checkbox(tr("Resolution readout"), &a.specResReadout)) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Hz per bin of the lines drawn and Hz per pixel of the view, at the bottom right of the spectrum"));
        if (ImGui::Checkbox(tr("Soft zoom (the look before 4.0)"), &a.wfSoft)) save = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Zoomed in, the waterfall is stretched and its levels blended between bins, and the trace curves between bins. Off: sharp steps, a texel per pixel."));
        ImGui::TreePop();
    }
    if (ImGui::Checkbox(tr("Grid"), &a.specGrid)) save = true;
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Noise blanker"));
    {
        bool nb = false;
        if (ImGui::Checkbox(tr("Blank impulse noise"), &a.nbOn)) nb = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Removes short strong clicks (ignition, power lines, switching supplies) from the samples before the spectrum and the decoder. Off by default: it can hurt strong wideband signals."));
        if (a.nbOn) {
            if (a.engine.running()) { ImGui::SameLine(0, 8 * gUi); ImGui::TextDisabled(tr("%.2f%% blanked"), a.engine.nbBlankedPct()); }
            ImGui::SetNextItemWidth(130 * gUi);
            ImGui::SliderFloat(tr("Threshold"), &a.nbThr, 2.f, 40.f, "%.1fx", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
            if (ImGui::IsItemDeactivatedAfterEdit()) nb = true;
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A sample this many times the mean level starts a blank: lower catches weaker clicks but may cut signal peaks"));
            ImGui::SetNextItemWidth(130 * gUi);
            ImGui::SliderFloat(tr("Width"), &a.nbWidthUs, 2.f, 2000.f, "%.0f us", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp);
            if (ImGui::IsItemDeactivatedAfterEdit()) nb = true;
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("How long each blank lasts after a click: as short as removes the click"));
        }
        if (nb) save = true;
    }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Drag on spectrum"));
    if (ImGui::RadioButton(tr("Tune (like SDR++)"), a.specDrag == dragtune::Tune)) { a.specDrag = dragtune::Tune; save = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Press to tune there and drag to keep tuning (Shift or Ctrl: fine steps). Drag the frequency scale, right- or middle-drag, or turn the wheel over the scale to pan."));
    ImGui::SameLine();
    if (ImGui::RadioButton(tr("Pan (old OnAir SDR)"), a.specDrag == dragtune::Pan)) { a.specDrag = dragtune::Pan; save = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A drag moves the view, a click tunes"));
    ImGui::TextDisabled("%s", tr("Spectrum click (a pan past the band retunes the radio)"));
    if (ImGui::RadioButton(tr("Retune radio"), a.tuningMode == 0)) { a.tuningMode = 0; save = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Move the radio to the clicked frequency (the usual behaviour)"));
    if (ImGui::RadioButton(tr("Decode offset only"), a.tuningMode == 1)) { a.tuningMode = 1; save = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Keep the radio centre fixed and shift the decoder to the clicked frequency (avoid moving the LO / DC spike)"));
    if (ImGui::Checkbox(tr("Dragging moves the tuned frequency instead"), &a.dragMovesTuned)) save = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Off: dragging past the band moves the radio and the view, the tuned frequency stays. On: the tuned frequency travels with the radio."));
    if (a.engine.running() && std::fabs(a.engine.decodeShiftHz()) > 1) {
        ImGui::TextDisabled(tr("Decode shift %+.1f kHz"), a.engine.decodeShiftHz() / 1e3);
        if (ImGui::SmallButton(tr("Centre decode"))) { a.engine.setDecodeShiftHz(0); savePrefs(a); }
    }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Unit"));
    if (ImGui::RadioButton("dBFS", !a.specDbm)) { a.specDbm = false; save = true; }
    ImGui::SameLine(0, 8 * gUi);
    if (ImGui::RadioButton("dBm", a.specDbm)) { a.specDbm = true; save = true; }
    if (ImGui::Checkbox(tr("Per Hz (the noise floor stays put when the FFT size changes)"), &a.specPerHz)) { a.smooth.clear(); save = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Levels as power per hertz: a bigger FFT splits the noise into narrower bins, which per bin reads lower; per Hz the floor stays where it is. Off: per FFT bin, as before."));
    if (a.specDbm) {
        float off = dbmOffset(a);
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::InputFloat(tr("dBm offset"), &off, 0.5f, 5.f, "%+.1f dB")) setDbmOffset(a, std::max(-200.f, std::min(200.f, off)));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("What to add to a level in dBFS to get dBm for this radio (its calibration: a known signal into the antenna port shows it). Also in the radio's settings."));
    }
    if (save) savePrefs(a);
}

static float gSpecBtnW = 0;

float bandPlanStripHeight() {
    const float lh = ImGui::GetTextLineHeight();
    const float pad = std::max(2.f * gUi, ImGui::GetStyle().FramePadding.y);
    return std::ceil(lh + 2.f * pad);
}

static ImU32 barColour(unsigned rgb, int alpha) { return pal::remap(IM_COL32((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255, alpha)); }

// #969: the tooltip of the band under the mouse: its name, service, edges and note
static void bandBarTip(const std::vector<bandbars::Src>& src, double mhz) {
    const int i = bandbars::at(src, mhz);
    if (i < 0) return;
    const bandbars::Src& b = src[(size_t)i];
    std::string svc = b.service;
    if (svc == "tv") svc = tr("TV"); else if (svc == "fm") svc = tr("FM broadcast"); else if (svc == "dab") svc = "DAB"; else if (svc == "am") svc = tr("AM broadcast");
    else if (svc == "air") svc = tr("Aviation"); else if (svc == "pmr") svc = "PMR"; else if (svc == "marine") svc = tr("Marine"); else if (svc == "ham") svc = tr("Amateur");
    else if (svc == "ism") svc = "ISM"; else svc = tr("Other");
    ImGui::BeginTooltip();
    ImGui::ColorButton("##bandcol", ImGui::ColorConvertU32ToFloat4(barColour(bandbars::colourOf(b), 255)), ImGuiColorEditFlags_NoTooltip, ImVec2(ImGui::GetFontSize(), ImGui::GetFontSize()));
    ImGui::SameLine();
    ImGui::Text("%s  (%s)", b.name.c_str(), svc.c_str());
    ImGui::TextDisabled(tr("%.4f - %.4f MHz"), b.loHz / 1e6, b.hiHz / 1e6);
    if (!b.note.empty()) { ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28); ImGui::TextUnformatted(b.note.c_str()); ImGui::PopTextWrapPos(); }
    ImGui::TextDisabled("%s", tr("From the active band plan. A plan file can set the colour of each band."));
    ImGui::EndTooltip();
}

void drawBandPlanStrip(ImDrawList* dl, float x0, float x1, float y, float h, double loMhz, double hiMhz) {
    if (!dl || x1 <= x0 || h < 1 || !(hiMhz > loMhz)) return;
    dl->PushClipRect(ImVec2(x0, y), ImVec2(x1, y + h), true);
    dl->AddRectFilled(ImVec2(x0, y), ImVec2(x1, y + h), IM_COL32(14, 16, 18, 255));
    auto X = [&](double mhz) { return (float)(x0 + (mhz - loMhz) / (hiMhz - loMhz) * (x1 - x0)); };
    const float lh = ImGui::GetTextLineHeight();
    const float ty = y + std::max(0.f, (h - lh) * 0.5f);
    // the names drawn so far: a band inside another (Marine in VHF mobile) puts its name after them, or none when it no longer fits
    std::vector<std::pair<float, float>> names;
    auto name = [&](const char* nm, float a, float b, ImU32 col) {
        const ImVec2 ts = ImGui::CalcTextSize(nm);
        if (ts.y > h + 0.5f) return;
        float tx = a + 2;
        for (bool moved = true; moved;) {
            moved = false;
            for (const auto& [l, r] : names)
                if (tx < r && tx + ts.x > l) { tx = r + 6 * gUi; moved = true; }
        }
        if (tx + ts.x + 2 > b) return;
        dl->AddText(ImVec2(tx, ty), col, nm);
        names.push_back({tx, tx + ts.x});
    };
    const std::vector<bandbars::Src>* src = bandPlanBarSources();
    if (src) {   // the active band plan: every band, in its colour, the narrow ones over the wide ones
        for (const bandbars::Bar& bar : bandbars::inView(*src, loMhz, hiMhz)) {
            const float a = X(bar.loMhz), b = X(bar.hiMhz);
            dl->AddRectFilled(ImVec2(a, y + 1), ImVec2(std::max(a + 1.f, b), y + h - 1), barColour(bar.rgb, 170));
            if (b - a >= 3) dl->AddLine(ImVec2(a + 0.5f, y + 1), ImVec2(a + 0.5f, y + h - 1), barColour(bar.rgb, 255));   // the start edge, so neighbours of one colour stay apart
            name((*src)[(size_t)bar.src].name.c_str(), a, b, IM_COL32(236, 238, 240, 240));
        }
    } else {     // no plan (None): the built-in European allocations as before
        int nb = 0;
        const dect2::SaBand* bd = dect2::saAllocations(nb);
        for (int i = 0; i < nb; i++) {
            if (bd[i].hiMhz < loMhz || bd[i].loMhz > hiMhz) continue;
            const float a = std::max(x0, X(bd[i].loMhz)), b = std::min(x1, X(bd[i].hiMhz));
            const ImU32 fill = pal::remap((i % 2) ? IM_COL32(70, 110, 160, 150) : IM_COL32(150, 110, 60, 150));
            dl->AddRectFilled(ImVec2(a, y + 1), ImVec2(std::max(a + 1.f, b), y + h - 1), fill);
            name(bd[i].name, a, b, IM_COL32(220, 222, 224, 230));
        }
    }
    dl->PopClipRect();
    if (ImGui::IsMouseHoveringRect(ImVec2(x0, y), ImVec2(x1, y + h), false)) {
        const float mx = ImGui::GetIO().MousePos.x;
        const double mhz = loMhz + (mx - x0) / (x1 - x0) * (hiMhz - loMhz);
        if (src) bandBarTip(*src, mhz);
        else if (const dect2::SaBand* at = dect2::saAllocationAt(mhz)) ImGui::SetTooltip("%s — %s", at->name, at->use);
    }
}

void drawBandPlanWfBar(ImDrawList* dl, float x0, float x1, float y, float h, double loMhz, double hiMhz) {
    const std::vector<bandbars::Src>* src = bandPlanBarSources();
    if (!dl || !src || x1 <= x0 || h < 1 || !(hiMhz > loMhz)) return;
    auto X = [&](double mhz) { return (float)(x0 + (mhz - loMhz) / (hiMhz - loMhz) * (x1 - x0)); };
    dl->PushClipRect(ImVec2(x0, y), ImVec2(x1, y + h), true);
    for (const bandbars::Bar& bar : bandbars::inView(*src, loMhz, hiMhz)) {
        const float a = X(bar.loMhz), b = X(bar.hiMhz);
        dl->AddRectFilled(ImVec2(a, y), ImVec2(std::max(a + 1.f, b), y + h), barColour(bar.rgb, 210));
    }
    dl->PopClipRect();
    if (ImGui::IsMouseHoveringRect(ImVec2(x0, y), ImVec2(x1, y + h), false))
        bandBarTip(*src, loMhz + (ImGui::GetIO().MousePos.x - x0) / (x1 - x0) * (hiMhz - loMhz));
}

// One toggle by the spectrum controls (shared by all modes): normal tuning (a click moves the marker inside the captured band, the radio
// centre stays; a two-way arrow) or centre tuning (a click puts the clicked frequency in the middle by retuning the radio; a target). The icon
// shows the style in use and a press switches to the other one. It has the height and top of the other header buttons (SmallButton: the font
// size tall, at plotMin.y + 4), crisp vector icons on whole pixels with one stroke width; centre tuning is filled in the accent colour.
static float tuneStyleButtons(App& a, ImVec2 plotMin, ImVec2 plotSize, float rightUsed) {
    if (fileSourceSelected(a)) return 0;   // a recording is never retuned: the tune box always moves alone
    const float h = std::round(ImGui::GetFontSize()), w = std::round(h * 1.55f), m = 4 * gUi;
    const float x = std::round(plotMin.x + plotSize.x - rightUsed - w - m), y = std::round(plotMin.y + m);
    if (x < plotMin.x + 40 * gUi || plotSize.y < h + 2 * m) return 0;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float rr = std::round(3 * gUi), t = std::max(1.f, std::round(1.25f * gUi));
    const bool centre = a.centreTuning;
    const ImVec2 p0(x, y), p1(x + w, y + h);
    ImGui::SetCursorScreenPos(p0);
    const bool click = ImGui::InvisibleButton("##tunestyle", ImVec2(w, h));
    const bool hov = ImGui::IsItemHovered();
    ImVec4 frame = ImGui::GetStyleColorVec4(ImGuiCol_FrameBg); frame.w = 0.85f;
    dl->AddRectFilled(p0, p1, centre ? ImGui::ColorConvertFloat4ToU32(pal::accent(hov ? 0.75f : 0.62f)) : ImGui::ColorConvertFloat4ToU32(frame), rr);
    if (hov && !centre) dl->AddRectFilled(p0, p1, IM_COL32(255, 255, 255, 26), rr);
    const ImU32 fg = centre ? IM_COL32(255, 255, 255, 255) : ImGui::GetColorU32(ImGuiCol_Text, 0.85f);
    const float cx = std::floor((p0.x + p1.x) * 0.5f) + 0.5f, cy = std::floor((p0.y + p1.y) * 0.5f) + 0.5f;   // pixel centres: crisp 1 px strokes
    const float r = std::floor(h * 0.30f);
    if (centre) {   // target: a ring, four ticks outside it, a dot in the middle (all inside the button: no clipping)
        dl->AddCircle(ImVec2(cx, cy), r, fg, 24, t);
        const float g0 = r + 1, g1 = std::min(r + std::max(2.f, std::floor(h * 0.16f)), h * 0.5f - 1);
        dl->AddLine(ImVec2(cx - g1, cy), ImVec2(cx - g0, cy), fg, t); dl->AddLine(ImVec2(cx + g0, cy), ImVec2(cx + g1, cy), fg, t);
        dl->AddLine(ImVec2(cx, cy - g1), ImVec2(cx, cy - g0), fg, t); dl->AddLine(ImVec2(cx, cy + g0), ImVec2(cx, cy + g1), fg, t);
        dl->AddCircleFilled(ImVec2(cx, cy), std::max(1.f, t), fg, 12);
    } else {        // a two-way arrow: one shaft, two open chevron heads, the same stroke
        const float L = std::floor(w * 0.32f), k = std::floor(h * 0.22f);
        dl->AddLine(ImVec2(cx - L, cy), ImVec2(cx + L, cy), fg, t);
        const ImVec2 lh[3] = {ImVec2(cx - L + k, cy - k), ImVec2(cx - L, cy), ImVec2(cx - L + k, cy + k)};
        const ImVec2 rh[3] = {ImVec2(cx + L - k, cy - k), ImVec2(cx + L, cy), ImVec2(cx + L - k, cy + k)};
        dl->AddPolyline(lh, 3, fg, 0, t); dl->AddPolyline(rh, 3, fg, 0, t);
    }
    if (click) { a.centreTuning = !centre; savePrefs(a); }
    if (hov) ImGui::SetTooltip("%s", centre ? tr("Now: a click centres the spectrum (the radio retunes so the clicked signal is in the middle).\nPress for: a click moves the tuned signal, the radio stays.")
                                            : tr("Now: a click moves the tuned signal (inside the band the tuning marker moves and the radio stays; the default).\nPress for: a click centres the spectrum by retuning the radio."));
    dl->AddRect(p0, p1, IM_COL32(255, 255, 255, 40), rr, 0, 1.f);
    restoreCursor(keep);
    return w + m;
}

// Dragging the spectrum or waterfall pans the view (plot.cpp). A drag that runs past the band the radio captures retunes the radio centre by
// the overflow, at most about 14 times a second and coalesced; a file or a stopped radio only pans within its band.
static void dragRetune(App& a) {
    if (gBandDrag.plot >= 0 || plt::IsDragBandHovered()) return;
    static tunedrag::Pacer pacer;
    const double ov = plt::PanOverflowX();
    static bool dragSaved = true;
    const bool held = ImGui::IsMouseDown(0) || ImGui::IsMouseDown(1) || ImGui::IsMouseDown(2);   // drag to tune: a right or middle drag pans
    if (plt::IsPlotHeld() && ImGui::IsMouseDragging(0, 4) && !specDragTunes(a)) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);   // grabbing
    else if (plt::IsPlotHovered() && !held && !a.identifyTool && !ImGui::GetIO().KeyShift) ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
    if (!held) { pacer.pending = 0; if (!dragSaved) { dragSaved = true; savePrefs(a); } return; }
    if (a.touchUi || ov == 0 || !a.engine.running() || a.second.drawing) return;
    const bool file = !a.devices.empty() && a.devIdx >= 0 && a.devIdx < (int)a.devices.size() && (a.devices[a.devIdx].kind == DeviceInfo::File || a.devices[a.devIdx].isAudio());
    if (file) return;
    const double d = pacer.step(ov, glfwGetTime(), 0.033);   // every frame or so: the tuning thread coalesces what the radio cannot keep up with
    if (d == 0) return;
    double lo = 0.001, hi = dect2::kMaxTuneMhz;
    if (a.family >= 6) if (const ModeTuning* mt = modeTuning(a.family + 2)) { lo = mt->minMhz; hi = mt->maxMhz; }
    const double shiftMhz = a.engine.decodeShiftHz() / 1e6;
    const double centre = a.freqMhz - shiftMhz;   // the radio's dial; the tuned (demodulated) dial is freqMhz, so mode tune offsets cancel
    const double fs = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6;
    const tunedrag::DragResult r = tunedrag::dragWithMarker(centre, a.freqMhz, d, lo, hi, fs, a.dragMovesTuned);
    if (std::fabs(r.centre - centre) < 1e-9) return;
    a.tune.centerHz = r.centre * 1e6;
    a.freqMhz = r.tuned;
    { tunestat::RetuneTimer rtm(tuneStats()); tunework::post(a.engine, a.tune, false); }   // the driver call on the tuning thread
    a.engine.setDecodeShiftHz((r.tuned - r.centre) * 1e6);
    a.peak.clear(); a.minPk.clear();
    dragSaved = false;
}

// A recording: the DC spike / LO leakage sits at its centre (a faint amber line, the spectrum never moves), the faint dotted lines are the edges of
// the band the receivers keep, and a note says when the passband touches an edge or the tune box was held back
static void fileSpikeAndEdges(const App& a, int plotId, ImVec2 plotMin, ImVec2 plotSize) {
    if (!fileVfoActive(a)) return;
    const double c = a.engine.fileCentreHz() / 1e6, half = filevfo::usableHalfSpanHz(a.engine.sampleRate()) / 1e6;
    if (half <= 0) return;
    const double xs3[3] = {c, c - half, c + half};
    plt::Spec dc; dc.LineColor = ImVec4(0.95f, 0.65f, 0.2f, 0.28f); dc.LineWeight = 1.f;
    plt::PlotInfLines("##filedc", xs3, 1, dc);
    plt::Spec ed; ed.LineColor = ImVec4(0.8f, 0.8f, 0.8f, 0.14f); ed.LineWeight = 1.f;
    plt::PlotInfLines("##fileedge", xs3 + 1, 2, ed);
    if (plotId != 0 || a.fileEdgeCode == 0) return;
    const char* t = a.fileEdgeCode == 3 ? tr("The demodulator bandwidth is wider than the recording: no room to move the tune box.")
                  : a.fileEdgeCode == 2 ? tr("The tune box stops at the edge of the recorded band (the passband must stay inside it).")
                  : tr("The passband touches the edge of the recorded band.");
    ImGui::GetWindowDrawList()->AddText(ImVec2(plotMin.x + 8 * gUi, plotMin.y + plotSize.y - ImGui::GetFontSize() - 6 * gUi), ImGui::ColorConvertFloat4ToU32(ImVec4(0.95f, 0.7f, 0.3f, 0.95f)), t);
}

// The looks' cursor: a faint line through both plots at the frequency under the mouse (whichever plot has it), and the floating readout box
// with the frequency (as many decimals as a pixel needs) and the level.
static struct { double mhz = 0; int frame = -10; } gLookHover;
static void specLookCursor(const App& a, int plotId, ImVec2 pos, ImVec2 size) {
    (void)plotId;
    if (plt::IsPlotHovered()) { gLookHover.mhz = plt::GetPlotMousePos().x; gLookHover.frame = ImGui::GetFrameCount(); }
    if (gLookHover.frame < ImGui::GetFrameCount() - 1 || ImGui::IsMouseDown(0)) return;
    const plt::Rect r = plt::GetPlotLimits();
    if (!(r.X.Max > r.X.Min)) return;
    const float x = std::floor((float)(pos.x + (gLookHover.mhz - r.X.Min) / (r.X.Max - r.X.Min) * size.x)) + 0.5f;
    if (x < pos.x || x > pos.x + size.x) return;
    const slook::Rgba& c = curLook(a).label;
    ImGui::GetWindowDrawList()->AddLine(ImVec2(x, pos.y), ImVec2(x, pos.y + size.y), ImGui::ColorConvertFloat4ToU32(ImVec4(c.r, c.g, c.b, 0.28f)), 1.f);
}
// The name of the memory or known frequency within 3 kHz of mhz, for the waterfall readout (empty when none)
static std::string specLookName(double mhz) {
    std::vector<gennames::NamedMhz> list;
    for (const auto& m : memoryBank().all()) list.push_back({m.freqHz / 1e6, m.name});
    for (const auto& e : dect2::builtinFrequencies()) list.push_back({e.hz / 1e6, e.name});
    return gennames::nearestName(list, mhz, 0.003);
}
static void specLookTip(const App& a, double mhz, double db, bool dbm, ImVec2 pos, ImVec2 size, bool approx = false, const std::string& name = std::string()) {
    const slook::LookSet& L = curLook(a);
    const plt::Rect r = plt::GetPlotLimits();
    const double perPx = (r.X.Max - r.X.Min) / std::max(1.f, size.x);
    const int dec = std::max(3, std::min(6, (int)std::ceil(-std::log10(std::max(1e-9, perPx)))));
    char lb[64];
    if (std::isfinite(db)) snprintf(lb, sizeof lb, "%.*f MHz  %s%.1f %s", dec, mhz, approx ? "~" : "", db, dbm ? "dBm" : "dB");
    else snprintf(lb, sizeof lb, "%.*f MHz", dec, mhz);
    std::string text = lb;
    if (!name.empty()) text += "\n" + name;   // the memory or known frequency's name on its own line
    ImFont* font = L.monoLabels && a.mono ? a.mono : ImGui::GetFont();
    const float fs = ImGui::GetFontSize();
    const ImVec2 ts = font->CalcTextSizeA(fs, FLT_MAX, 0, text.c_str());
    const ImVec2 m = ImGui::GetIO().MousePos;
    const float pad = 5 * gUi;
    float bx = m.x + 14 * gUi, by = m.y - ts.y - 2 * pad - 10 * gUi;
    if (bx + ts.x + 2 * pad > pos.x + size.x - 2) bx = m.x - 14 * gUi - ts.x - 2 * pad;   // left of the cursor near the right edge
    if (by < pos.y + 2) by = m.y + 16 * gUi;
    bx = std::max(pos.x + 2, bx); by = std::min(by, pos.y + size.y - ts.y - 2 * pad - 2);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0(std::round(bx), std::round(by)), p1(std::round(bx + ts.x + 2 * pad), std::round(by + ts.y + 2 * pad));
    dl->AddRectFilled(p0, p1, ImGui::ColorConvertFloat4ToU32(v4(L.tipBg)), 2 * gUi);
    dl->AddRect(p0, p1, ImGui::ColorConvertFloat4ToU32(v4(L.tipBorder)), 2 * gUi);
    dl->AddText(font, fs, ImVec2(p0.x + pad, p0.y + pad), ImGui::ColorConvertFloat4ToU32(v4(L.tipText)), text.c_str());
}

// ---- View > Controls: the wheel and the extra key actions over the spectrum and waterfall (ui/input_map.h) ----
static bool mouseOnScaleBar();   // the colour scale of the waterfall has its own wheel (wfScaleBarInput)
static struct { std::string text; double until = 0; } gToast;   // a short note in the corner (the tuning step)

// Look back through the long history (gfx/wf_history.h): the picture stops as it stands. False when nothing is kept.
static bool wfLookBack(App& a) {
    if (a.wf.back) return true;
    if (!a.wf.lookBack(pv().wfFrac)) return false;
    if (!(pv().wfHi > pv().wfLo)) { pv().wfLo = -a.wf.shownRows(); pv().wfHi = 0; }
    pv().wfPending = true;
    return true;
}
// The time view moved by d rows (up: older), inside what is kept. Past the newest row the look back ends.
static void wfScrollBy(App& a, double d, bool mayEnd) {
    const double oldest = a.wf.back ? a.wf.backOldest() : -Waterfall::H, newest = a.wf.back ? a.wf.backNewest() : 0;
    double lo = pv().wfHi > pv().wfLo ? pv().wfLo : -a.wf.shownRows(), hi = pv().wfHi > pv().wfLo ? pv().wfHi : 0;
    lo -= d; hi -= d;
    if (hi > newest) { if (a.wf.back && mayEnd) { a.wf.goLive(); return; } lo -= hi - newest; hi = newest; }
    if (lo < oldest) { hi += oldest - lo; lo = oldest; }
    pv().wfLo = lo; pv().wfHi = hi; pv().wfPending = true;
}

// The tuning step in Hz: the setting, or the mode's own
static double wheelStepHz(const App& a) { return inputmap::stepHzFor(inputmap::settings(), ownTuneGridMhz(a) * 1e6); }

double currentTuneStepHz(const App& a) {   // for the "step" text beside the readout
    if (isGeneralFamily(a.family)) return generalStepHz(a);
    return wheelStepHz(a);
}

// cfgHz: the step setting to use (0: the mode's own); -1: the tuning step of Settings > Keyboard and mouse
static void tuneBySteps(App& a, int n, int cfgHz = -1) {
    if (!n || a.fmScan.running) return;
    if (cfgHz < 0) cfgHz = inputmap::settings().stepHz;
    if (isGeneralFamily(a.family)) { generalWheelTune(a, n, cfgHz > 0 ? cfgHz : 0); return; }
    const double step = (cfgHz > 0 ? cfgHz : ownTuneGridMhz(a) * 1e6) * 1e-6;
    const double mhz = clickTuneMhz(a, a.freqMhz + n * step, cfgHz == 0);
    if (!std::isnan(mhz) && std::fabs(mhz - a.freqMhz) > 1e-9) spectrumTune(a, mhz);
}

void tuneOneStep(App& a, int n) { tuneBySteps(a, n); }

static void toast(const std::string& t) { gToast.text = t; gToast.until = glfwGetTime() + 1.4; }

static std::string stepText(int hz) {
    char b[48];
    if (hz <= 0) snprintf(b, sizeof b, "%s", tr("the mode's own step"));
    else if (hz >= 1000000) snprintf(b, sizeof b, "%g MHz", hz / 1e6);
    else if (hz >= 1000) snprintf(b, sizeof b, "%g kHz", hz / 1e3);
    else snprintf(b, sizeof b, "%d Hz", hz);
    return b;
}

// Before BeginPlot of the spectrum or the waterfall: what the wheel does there. The zoom kinds tell the plot which axes to move; the
// others (tune, pan, scroll, nothing) are done here and take the wheel away from the plot. With the default settings: nothing is changed.
static void wheelPolicy(App& a, inputmap::Area area, ImVec2 size) {
    // Spectrum zoom and pan remain available while Voice scout is open.
    const inputmap::Settings& st = inputmap::settings();
    ImGuiIO& io = ImGui::GetIO();
    // This simple, unmodified-wheel preference takes precedence over the advanced Controls mappings.
    // Modified-wheel shortcuts (Ctrl/Shift/Alt) still follow their existing mappings.
    if (!io.KeyCtrl && !io.KeyShift && !io.KeyAlt && !io.KeySuper) {
        // always zoom, including on the VFO; the waterfall zooms frequency only, its rows are time
        if (a.specWheelAction == 2) { plt::SetNextWheelAxes(area == inputmap::Area::Waterfall ? 1 : 3); return; }
        if (a.specWheelAction == 1) {
            plt::SetNextWheelAxes(0); // never let BeginPlot zoom with a tuning notch
            if (io.MouseWheel == 0) return;
            const ImVec2 p0 = ImGui::GetCursorScreenPos();
            if (!ImGui::IsMouseHoveringRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), false)
                || !ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem)
                || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId) || ImGui::IsAnyItemActive()
                || mouseOnScaleBar()) return;
            static float acc[2] = {};
            tuneBySteps(a, inputmap::wheelSteps(acc[(int)area], io.MouseWheel, st.wheelNotch));
            io.MouseWheel = 0; // consume even fractional notches so they cannot also zoom
            return;
        }
    }
    const inputmap::Wheel w = st.wheelFor(area, inputmap::comboOf(io.KeyShift, io.KeyCtrl, io.KeyAlt));
    if (st.wheelIsDefault() && w != inputmap::Wheel::ScrollTime) return;
    plt::SetNextWheelAxes(inputmap::zoomAxes(w));
    const float wheel = io.MouseWheel != 0 ? io.MouseWheel : (io.KeyShift ? io.MouseWheelH : 0.f);
    if (wheel == 0 || inputmap::zoomAxes(w) != 0) return;
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    if (!ImGui::IsMouseHoveringRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), false) || !ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem)
        || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId) || ImGui::IsAnyItemActive() || mouseOnScaleBar()) return;
    using inputmap::Wheel;
    switch (w) {
        case Wheel::Tune: case Wheel::Tune10: {
            static float acc = 0;
            tuneBySteps(a, inputmap::wheelSteps(acc, wheel, st.wheelNotch) * inputmap::tuneMult(w));
            break;
        }
        case Wheel::PanFreq:
            if (pv().hi > pv().lo) {
                const double d = (pv().hi - pv().lo) * 0.1 * wheel;
                pv().lo += d; pv().hi += d;
                clampFreqViewToBand(a);
            }
            break;
        case Wheel::ScrollTime:
            if (area == inputmap::Area::Waterfall) {
                if (a.wf.hist.on()) { if (!a.wf.back && (wheel < 0 || !wfLookBack(a))) break; }   // the long history: rows are still written
                else if (!a.wf.paused) { a.wf.paused = true; toast(tr("Waterfall paused: scroll back through the rows")); }
                wfScrollBy(a, (pv().wfHi > pv().wfLo ? pv().wfHi - pv().wfLo : Waterfall::H) * 0.12 * wheel, true);   // wheel up: look back (older rows are further down)
            }
            break;
        default: break;
    }
    io.MouseWheel = 0; io.MouseWheelH = 0;
}

namespace ui2 { extern bool gFreqHovered; }   // ui2_widgets.cpp: the mouse (or the keyboard digit) is on a frequency readout

// The key and button actions that are not tied to one place in the code. hov: the mouse is over the plots (the plot-only ones need it).
static void extraInputActions(App& a, bool hov) {
    using namespace inputmap;
    Settings& st = settings();
    // tuning and the step work anywhere in the window (not only over the plots), except while typing in a text box (pressed() checks that)
    // On a frequency readout the arrow keys belong to the digits (freqDigitsFor: up/down change the digit, left/right pick another), so the
    // arrow-bound tune and step actions stand aside, or one press would change the frequency twice (#547).
    const bool onDigits = ui2::gFreqHovered && (ImGui::IsKeyDown(ImGuiKey_UpArrow) || ImGui::IsKeyDown(ImGuiKey_DownArrow) || ImGui::IsKeyDown(ImGuiKey_LeftArrow) || ImGui::IsKeyDown(ImGuiKey_RightArrow));
    if (!onDigits) {
    if (pressed(Action::TuneUp, true)) tuneBySteps(a, 1);
    if (pressed(Action::TuneDown, true)) tuneBySteps(a, -1);
    {   // the knob keys (#806): own step, same action wherever the mouse is
        const int k = knobStepSetting(st);
        if (pressed(Action::KnobUp, true)) tuneBySteps(a, 1, k);
        if (pressed(Action::KnobDown, true)) tuneBySteps(a, -1, k);
        if (pressed(Action::KnobStepNext)) { st.knobStepHz = stepShift(k, 1); save(); toast(std::string(tr("Knob step")) + ": " + stepText(st.knobStepHz)); }
        if (pressed(Action::KnobStepPrev)) { st.knobStepHz = stepShift(k, -1); save(); toast(std::string(tr("Knob step")) + ": " + stepText(st.knobStepHz)); }
    }
    if (pressed(Action::StepNext)) { st.stepHz = stepShift(st.stepHz, 1); save(); toast(std::string(tr("Tuning step")) + ": " + stepText(st.stepHz)); }
    if (pressed(Action::StepPrev)) { st.stepHz = stepShift(st.stepHz, -1); save(); toast(std::string(tr("Tuning step")) + ": " + stepText(st.stepHz)); }
    }
    if (hov) {
        if (pv().hi > pv().lo) {
            const double sp = pv().hi - pv().lo;
            if (pressed(Action::ZoomIn, true)) zoomViewTo(a, sp * 0.8);    // around the tuned frequency (view_span.h)
            if (pressed(Action::ZoomOut, true)) zoomViewTo(a, sp * 1.25);
            if (pressed(Action::PanLeft, true)) { pv().lo -= sp * 0.25; pv().hi -= sp * 0.25; clampFreqViewToBand(a); }
            if (pressed(Action::PanRight, true)) { pv().lo += sp * 0.25; pv().hi += sp * 0.25; clampFreqViewToBand(a); }
        }
        if (pressed(Action::ZoomReset)) { const double fs = sampleRateMhz(a), rc = radioCenterMhz(a); pv().lo = rc - fs / 2; pv().hi = rc + fs / 2; }
        if (pressed(Action::WfPause)) a.wf.paused = !a.wf.paused;
    }
}

static void drawToast(ImVec2 p) {
    if (gToast.text.empty() || glfwGetTime() > gToast.until) return;
    ImDrawList* dl = ImGui::GetForegroundDrawList();
    const ImVec2 ts = ImGui::CalcTextSize(gToast.text.c_str());
    const float pad = 6 * gUi;
    const ImVec2 q(p.x + 12 * gUi, p.y + 12 * gUi);
    dl->AddRectFilled(q, ImVec2(q.x + ts.x + 2 * pad, q.y + ts.y + 2 * pad), IM_COL32(15, 17, 20, 220), 4 * gUi);
    dl->AddText(ImVec2(q.x + pad, q.y + pad), IM_COL32(230, 232, 236, 255), gToast.text.c_str());
}

static double gBinsPerPx = 1;   // FFT bins per pixel column of the spectrum as last drawn
double specBinsPerPixel() { return gBinsPerPx; }

// The signal density (gfx/density.h) behind the trace: the view asked for, and the picture of the frames so far where its own cells are, so it
// stays under its frequencies and levels also on the frame the view moves and while paused. Row by row, as the texture sampling would blur the rows.
static void densityDraw(App& a, const plt::Rect& vis, int px) {
    static gfx::Image* img = nullptr;
    static int maxCols = 0;
    if (!a.specDensity || !gGfx) { if (img) { delete img; img = nullptr; } return; }
    density::Density& d = a.dens;
    if (img && !img->texture()) { delete img; img = nullptr; }   // lost with its GL context
    if (!img) { maxCols = std::min(density::kMaxCols, gGfx->maxImageSize()); img = gGfx->createImage(maxCols, density::kRows, 0); d.allDirty = d.stale = true; }
    d.request(vis.X.Min, vis.X.Max, std::min(px, maxCols - 1), vis.Y.Min, vis.Y.Max, glfwGetTime());
    int y0, y1;
    if (d.render(a.wf.lut, a.wf.lutGen, y0, y1)) img->update(0, y0, d.cols, y1 - y0, d.px.data() + (size_t)y0 * d.cols);
    if (d.cols <= 0) return;
    const ImVec2 pp = plt::GetPlotPos(), ps = plt::GetPlotSize();
    const float fb = std::max(1.f, ImGui::GetIO().DisplayFramebufferScale.x);
    auto snap = [fb](double v) { return (float)(std::round(v * fb) / fb); };   // whole screen pixels: a column is a pixel and stays sharp
    const double pxMhz = ps.x / (vis.X.Max - vis.X.Min), pxDb = ps.y / (vis.Y.Max - vis.Y.Min);
    const float x0 = snap(pp.x + (d.loMhz() - vis.X.Min) * pxMhz), x1 = snap(pp.x + (d.hiMhz() - vis.X.Min) * pxMhz), u1 = (float)d.cols / (float)maxCols;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(pp, ImVec2(pp.x + ps.x, pp.y + ps.y), true);
    for (int r = 0; r < density::kRows; r++) {
        const float yb = snap(pp.y + ps.y - (d.rowLoDb(r) - vis.Y.Min) * pxDb), yt = snap(pp.y + ps.y - (d.rowLoDb(r + 1) - vis.Y.Min) * pxDb);
        if (yb <= pp.y || yt >= pp.y + ps.y || yb <= yt || d.rowEmpty(r)) continue;
        const float v = ((float)r + 0.5f) / density::kRows;
        dl->AddImage(img->texture(), ImVec2(x0, yt), ImVec2(x1, yb), ImVec2(0, v), ImVec2(u1, v));
    }
    dl->PopClipRect();
}

static void spectrumPlot(App& a, ImVec2 size, int extraFlags) {
    const bool dbm = a.specDbm;
    const float dbmOff = dbm ? dbmOffset(a) : 0.f;
    const char* const kYLabel = dbm ? (a.specPerHz ? tr("power (dBm/Hz)") : tr("power (dBm/bin)")) : (a.specPerHz ? tr("power (dBFS/Hz)") : tr("power (dBFS/bin)"));
    const char* const kUnit = dbm ? (a.specPerHz ? "dBm/Hz" : "dBm") : (a.specPerHz ? "dBFS/Hz" : "dBFS");   // the readouts name the unit too
    ImVec2 plotMin, plotSize;
    bool drawn = false, openCtx = false;
    double visLo = 0, visHi = 0;
    static double ctxMhz = 0;
    static uint64_t ctxMark = 0;
    const bool look = lookOn(a);
    const slook::LookSet& L = curLook(a);
    plt::SetNextPlotLook(plotLook(a, true));
    wheelPolicy(a, inputmap::Area::Spectrum, size);
    if (a.specWheelAction == 0 && isGeneralFamily(a.family)) generalVfoWheel(a, ImGui::GetCursorScreenPos(), size, pv().lo, pv().hi);   // default: wheel over VFO tunes
    plt::SetNextZoomMarker(a.freqMhz, 10 * gUi);
    plt::SetNextDragTune(specDragTunes(a), std::round(ImGui::GetFontSize() * 1.5f));   // the frequency labels along the bottom edge are the scale that pans
    if (plt::BeginPlot("##spec", size, plt::Flags_NoLegend | plt::Flags_NoTitle | plt::Flags_Overlay | plt::Flags_NoDoubleReset | (a.specSmoothZoom ? plt::Flags_SmoothZoom : 0) | extraFlags | (((isGeneralFamily(a.family) && generalDragging(0)) || bandEdgeDragging(0) || fileBoxDragging(0)) ? plt::Flags_NoPan : 0) | (a.identifyTool ? plt::Flags_NoPan : 0) | (ImGui::GetIO().KeyShift ? plt::Flags_NoDrag : 0))) {
        drawn = true;
        plt::SetupAxes(nullptr, kYLabel, (a.specGrid ? 0 : plt::AxisFlags_NoGridLines), plt::AxisFlags_Inside | (a.specGrid ? 0 : plt::AxisFlags_NoGridLines));   // the frequencies along the bottom edge, inside, as in SDR++
        setupFreqAxis(a);
        setupMainBandDrag(a);
        // The dB range follows the spectrum dB fields and the keys: a change there sets the axis at once (the plot otherwise keeps the
        // range the mouse dragged or zoomed to, and that range is written back into the fields, so the two never disagree) (#91)
        float &setMin = pv().setMin, &setMax = pv().setMax;
        // not drawn last frame: the plot may still hold another receiver's range
        const bool rangeEdited = a.yMin != setMin || a.yMax != setMax || pv().specFrame < ImGui::GetFrameCount() - 1;
        pv().specFrame = ImGui::GetFrameCount();
        plt::SetupAxisLimits(plt::Y1, a.yMin, a.yMax, rangeEdited ? plt::Cond_Always : plt::Cond_Once);
        if (rangeEdited) { setMin = a.yMin; setMax = a.yMax; }
        plt::SetupAxisConstraints(plt::Y1, kDbAbsLo, kDbAbsHi);   // the wheel stops at the range of the dB sliders, however far it turns (#425, #442)
        plt::SetupAxisSpan(plt::Y1, kDbMinSpan, kDbAbsHi - kDbAbsLo);
        if (dbm) {   // the axis stays in dBFS (the fields and the keys too); its labels are dBm: marks every 1, 2, 5 ... dB
            static double tp[24]; static char tb[24][12]; static const char* tl[24];
            const double span = std::max(1.0, (double)a.yMax - a.yMin);
            double step = 50;
            for (double s : {1., 2., 5., 10., 20., 25., 50.}) if (span / s <= 8) { step = s; break; }
            int nt = 0;
            for (double v = std::ceil((a.yMin + dbmOff) / step) * step; v <= a.yMax + dbmOff && nt < 24; v += step, nt++) {
                tp[nt] = v - dbmOff; snprintf(tb[nt], sizeof tb[nt], "%.0f", v); tl[nt] = tb[nt];
            }
            plt::SetupAxisTicks(plt::Y1, tp, nt, tl);
        }
        channelBand(a, true);
        plotMin = plt::GetPlotPos(); plotSize = plt::GetPlotSize();
        gSpecRect.mn = plotMin; gSpecRect.sz = plotSize; gSpecRect.frame = ImGui::GetFrameCount();   // for --drag-selftest
        if (!rangeEdited) {
            const plt::Rect lim = plt::GetPlotLimits();
            if (std::fabs(lim.Y.Min - a.yMin) > 0.01 || std::fabs(lim.Y.Max - a.yMax) > 0.01) {
                a.yMin = setMin = (float)lim.Y.Min; a.yMax = setMax = (float)lim.Y.Max; a.specAutoDb = false;
                if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) && !a.smooth.empty()) {   // a wheel zoom does not lose the trace (#425); a drag is deliberate. a.yMin moved away from setMin: the next frame applies it
                    const double fsM = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6, x0M = radioCenterMhz(a) - fsM / 2, dxM = fsM / (double)a.smooth.size();
                    const size_t i0 = (size_t)std::max(0.0, std::floor((lim.X.Min - x0M) / dxM)), i1 = (size_t)std::min((double)a.smooth.size(), std::ceil((lim.X.Max - x0M) / dxM));
                    float tLo = 1e9f, tHi = -1e9f;
                    for (size_t i = i0; i < i1; i++) if (std::isfinite(a.smooth[i])) { tLo = std::min(tLo, a.smooth[i]); tHi = std::max(tHi, a.smooth[i]); }
                    plt::keepTraceInView(a.yMin, a.yMax, tLo, tHi, kDbAbsLo, kDbAbsHi);
                }
            }
        }
        if (plt::IsPlotHovered() && dbRangeKeys(a)) savePrefs(a);
        if (!a.smooth.empty()) {
            const size_t nb = a.smooth.size();
            const plt::Rect vis = plt::GetPlotLimits();
            const int wpx = std::max(1, (int)plotSize.x);
            const double fsMhz = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6, rc = radioCenterMhz(a);
            const double x0 = rc - fsMhz / 2, dx = fsMhz / (double)nb;   // bin i sits at x0 + i * dx (the same positions xs() lists)
            const bool lightBg = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg).x > 0.6f;
            const float* tc = cmap::traceRgb(a.traceColor, lightBg);   // the preset: soft white (dark grey on a light background) unless chosen
            const ImVec4 trc(tc[0], tc[1], tc[2], 1.f);
            static std::vector<double> ex, ey;   // kept between frames: no allocation per frame
            // a look draws one point per pixel column (framebuffer pixels on a high-DPI screen): the highest bin of the column, so no peak
            // is lost, interpolated between bins when zoomed in, and mildly smoothed; OnAir keeps its min/max envelope
            const int lookPx = std::max(1, std::min(4096, (int)(plotSize.x * std::max(1.f, std::min(2.f, ImGui::GetIO().DisplayFramebufferScale.x)))));
            gBinsPerPx = std::max(1.0, (double)nb * ((vis.X.Max - vis.X.Min) / std::max(1e-9, fsMhz)) / lookPx);   // for the trace average (ingestSpectrum)
            const int passes = a.specSmoothTrace >= 0 ? a.specSmoothTrace : L.smoothPasses;
            // 4.0 (docs/WATERFALL-4.0.md): the view asks for the zoom spectrum; where it covers the view, the lines come from its real bins
            // (a bin per pixel or finer). Between bins sparser than pixels the line is straight (the old soft look: a cubic curve)
            a.zd.request(vis.X.Min, vis.X.Max, rc, lookPx, glfwGetTime());
            densityDraw(a, vis, lookPx);
            const bool useZ = a.specZoomFft && a.zd.fresh(glfwGetTime()) && a.zd.covers(vis.X.Min, vis.X.Max);
            const int interp = a.wfSoft ? L.interp : slook::InterpLinear;
            auto traceAt = [&](const std::vector<float>& y, double tx0, double tdx, bool useMin, int smooth) {
                if (!look) { plt::envelope(y, tx0, tdx, vis.X.Min, vis.X.Max, wpx, ex, ey); return; }
                spaint::traceXY(y.data(), y.size(), tx0, tdx, vis, lookPx, interp, useMin, smooth, ex, ey);
            };
            auto traceLine = [&](const std::vector<float>& y, bool useMin, int smooth) {
                if (useZ && (&y == &a.smooth || &y == &a.peak || &y == &a.spec.dbfs)) {   // the zoom lines in place of the full-band ones
                    const std::vector<float>& z = &y == &a.smooth ? a.zd.smooth : &y == &a.peak ? a.zd.peak : a.zd.view;
                    if (z.size() == a.zd.plan.bins) { traceAt(z, a.zd.x0Mhz(), a.zd.dxMhz(), useMin, smooth); return; }
                }
                traceAt(y, x0, dx, useMin, smooth);
            };
            ImVec4 holdC = lightBg ? ImVec4(0.45f, 0.46f, 0.48f, 0.8f) : ImVec4(0.55f, 0.56f, 0.58f, 0.8f);   // grey hold lines
            if (a.holdColor >= 0) { const float* hc = cmap::traceRgb(a.holdColor, lightBg); holdC = ImVec4(hc[0], hc[1], hc[2], 0.75f); }
            if (a.peakHold && a.peak.size() == nb) {
                plt::Spec ps; ps.LineColor = holdC; ps.LineWeight = 1.0f;
                traceLine(a.peak, false, 0);
                plt::PlotLine("peak", ex.data(), ey.data(), (int)ex.size(), ps);
            }
            if (a.minHold && a.minPk.size() == nb) {
                plt::Spec ps; ps.LineColor = ImVec4(holdC.x, holdC.y, holdC.z, holdC.w * 0.7f); ps.LineWeight = 1.0f;
                traceLine(a.minPk, true, passes);
                plt::PlotLine("minhold", ex.data(), ey.data(), (int)ex.size(), ps);
            }
            if (a.showLive && a.specAvgSec > 0.001f && a.spec.dbfs.size() == nb) {   // the live frame, faint, under the average
                plt::Spec ls; ls.LineColor = ImVec4(trc.x, trc.y, trc.z, 0.28f); ls.LineWeight = 1.0f;
                traceLine(a.spec.dbfs, false, passes);
                plt::PlotLine("live", ex.data(), ey.data(), (int)ex.size(), ls);
            }
            ghostDraw(a, a.smooth, x0, x0 + fsMhz, vis.X.Min, vis.X.Max, wpx);
            // between two spectra the drawn line moves from the one to the other; ex and ey stay the newest spectrum for the markers and readouts
            const bool zTrace = useZ && a.zd.smooth.size() == a.zd.plan.bins;
            const wfscroll::TraceBlend::Key tk{zTrace ? a.zd.x0Mhz() : x0, zTrace ? a.zd.dxMhz() : dx, (double)(zTrace ? a.zd.smooth.size() : nb), vis.X.Min, vis.X.Max,
                                               (double)lookPx, (double)wpx, (double)interp, (double)passes, look ? 1.0 : 0.0, a.specPerHz ? 1.0 : 0.0};
            const uint64_t tseq = zTrace ? a.zd.lastSeq : a.lastSeq;
            const double tnow = glfwGetTime();
            if (a.trace.holds(tk, tseq)) { ex = a.trace.x; ey = a.trace.to; }
            else { traceLine(a.smooth, false, passes); a.trace.take(ex, ey, tk, tseq, tnow); }
            const std::vector<double>& ty = a.trace.shown(tnow);
            if (look) spaint::trace(ex, ty, trc, a.specLine, a.specFill, L.fill ? L.fillTop : 0.30f, L.fill ? L.fillBottom : 0.06f, vis.Y.Min);
            else {
                if (a.specFill && !ex.empty()) {
                    plt::Spec fs; fs.FillColor = ImVec4(trc.x, trc.y, trc.z, 0.18f); fs.FillFade = 0.85f; fs.LineColor = ImVec4(0, 0, 0, 0);
                    plt::PlotShaded("fill", ex.data(), ty.data(), (int)ex.size(), vis.Y.Min, fs);
                }
                plt::Spec ss; ss.LineColor = trc; ss.LineWeight = a.specLine;
                plt::PlotLine("spectrum", ex.data(), ty.data(), (int)ex.size(), ss);
            }
            if (a.specNfMarker && ey.size() >= 16) {   // the noise floor of the view: a dashed line with its level at the left
                static std::vector<float> nf; nf.assign(ey.begin(), ey.end());
                const float fl = slook::percentile(nf, 0.2);
                const ImVec2 pp = plt::GetPlotPos(), ps = plt::GetPlotSize();
                const plt::Rect r = plt::GetPlotLimits();
                const float y = (float)(pp.y + ps.y - (fl - r.Y.Min) / std::max(1e-6, r.Y.Max - r.Y.Min) * ps.y);
                if (y > pp.y && y < pp.y + ps.y) {
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    const ImU32 c = IM_COL32(120, 230, 160, 170);
                    for (float x = pp.x; x < pp.x + ps.x; x += 9 * gUi) dl->AddLine(ImVec2(x, y), ImVec2(std::min(pp.x + ps.x, x + 5 * gUi), y), c, 1.f);
                    char lb[32]; snprintf(lb, sizeof lb, "NF %.1f", fl + dbmOff);
                    const ImVec2 ts = ImGui::CalcTextSize(lb);
                    const float lx = pp.x + ps.x - ts.x - 8 * gUi;
                    dl->AddRectFilled(ImVec2(lx - 3 * gUi, y - ts.y - 3 * gUi), ImVec2(lx + ts.x + 3 * gUi, y - 1), IM_COL32(0, 0, 0, 140), 2 * gUi);
                    dl->AddText(ImVec2(lx, y - ts.y - 2 * gUi), c, lb);
                }
            }
            if (a.specResReadout && !gSpectrumInShell) {   // (the line above the spectrum says it in the main window) the resolution: Hz per bin of the lines drawn (and Hz per pixel), bottom right above the frequency labels
                const double binHz = useZ ? a.zd.plan.binHz : fsMhz * 1e6 / (double)nb, pxHz = (vis.X.Max - vis.X.Min) * 1e6 / std::max(1, lookPx);
                auto hz = [](double v, char* b, size_t n) { if (v >= 1e3) snprintf(b, n, "%.3g kHz", v / 1e3); else snprintf(b, n, "%.3g Hz", v); };
                char hb[24], pb[24], lb[96];
                hz(binHz, hb, sizeof hb); hz(pxHz, pb, sizeof pb);
                snprintf(lb, sizeof lb, "%s %s/%s  %s/px%s", tr("RBW"), hb, tr("bin"), pb, useZ ? tr("  zoom FFT") : "");
                const ImVec2 pp = plt::GetPlotPos(), ps = plt::GetPlotSize(), ts = ImGui::CalcTextSize(lb);
                const float lx = pp.x + ps.x - ts.x - 8 * gUi, ly = pp.y + ps.y - ts.y - ImGui::GetFontSize() * 1.9f;
                if (ly > pp.y + ImGui::GetFontSize() * 2.5f) {
                    ImDrawList* dl = ImGui::GetWindowDrawList();
                    dl->AddRectFilled(ImVec2(lx - 3 * gUi, ly - 1), ImVec2(lx + ts.x + 3 * gUi, ly + ts.y + 1), IM_COL32(0, 0, 0, 110), 2 * gUi);
                    dl->AddText(ImVec2(lx, ly), ImGui::GetColorU32(ImGuiCol_Text, 0.62f), lb);
                }
            }
            if (a.specPeaks && ex.size() >= 8) {   // the strongest peaks in view, at least 6% of the view apart, and 12 dB over the mean level
                double mean = 0;
                for (double v : ey) mean += v;
                mean /= (double)ey.size();
                const double minSep = (vis.X.Max - vis.X.Min) * 0.06;
                double px[4]; int np = 0;
                for (int pass = 0; pass < 4; pass++) {
                    int best = -1; double bv = mean + 12;
                    for (size_t i = 0; i < ex.size(); i++) {
                        if (ey[i] <= bv) continue;
                        bool tooClose = false;
                        for (int k = 0; k < np; k++) if (std::fabs(ex[i] - px[k]) < minSep) tooClose = true;
                        if (!tooClose) { best = (int)i; bv = ey[i]; }
                    }
                    if (best < 0) break;
                    px[np++] = ex[best];
                    const double mx = ex[best], my = ey[best];
                    plt::Spec ms; ms.Marker = plt::Marker_Circle; ms.MarkerSize = 3.f; ms.MarkerFillColor = ms.MarkerLineColor = ms.LineColor = pal::accent();
                    plt::PlotScatter("##pk", &mx, &my, 1, ms);
                    char lb[48]; snprintf(lb, sizeof lb, "%.4f  %.1f %s", mx, my + dbmOff, kUnit);
                    plt::PlotText(lb, mx, my, ImVec2(0, -11 * gUi));
                }
            }
            if (a.specReadout && plt::IsPlotHovered() && !ImGui::IsMouseDown(0) && nb > 1 && look && L.tooltipBox) {   // a floating box by the cursor
                const plt::Point mp = plt::GetPlotMousePos();
                const double bi = (mp.x - x0) / dx;
                if (bi >= 0 && bi < (double)nb - 1) {
                    const size_t i = (size_t)bi;
                    const double f = bi - (double)i, lv = a.smooth[i] * (1 - f) + a.smooth[i + 1] * f;
                    specLookTip(a, mp.x, lv + dbmOff, dbm, plotMin, plotSize);
                }
            } else if (a.specReadout && plt::IsPlotHovered() && !ImGui::IsMouseDown(0) && nb > 1) {   // the frequency and level under the mouse
                const plt::Point mp = plt::GetPlotMousePos();
                const double bi = (mp.x - x0) / dx;
                if (bi >= 0 && bi < (double)nb - 1) {
                    const size_t i = (size_t)bi;
                    const double f = bi - (double)i, lv = a.smooth[i] * (1 - f) + a.smooth[i + 1] * f;
                    const double mx = mp.x, my = lv;
                    plt::Spec ms; ms.Marker = plt::Marker_Circle; ms.MarkerSize = 3.5f; ms.MarkerFillColor = ms.MarkerLineColor = ms.LineColor = ImVec4(1, 1, 1, 0.9f);
                    plt::PlotScatter("##rd", &mx, &my, 1, ms);
                    char lb[64]; snprintf(lb, sizeof lb, "%s  %.1f %s", plt::formatFreqUnit(mx).c_str(), lv + dbmOff, kUnit);
                    const float tw = ImGui::CalcTextSize(lb).x;
                    const bool right = ImGui::GetMousePos().x + tw + 24 * gUi > plotMin.x + plotSize.x;   // beside the point, left of it near the right edge
                    plt::PlotText(lb, mx, my, ImVec2(right ? -tw * 0.5f - 8 * gUi : tw * 0.5f + 8 * gUi, 14 * gUi));
                }
            }
            if (!look && a.tunerStyle == 0) {   // a look draws the centre with its passband (so does a tuner style)
                double cx[2] = {a.freqMhz, a.freqMhz}, cy[2] = {a.yMin, a.yMax};
                plt::Spec cs; cs.LineColor = pal::grey(0.35f);
                plt::PlotLine("centre", cx, cy, 2, cs);
            }
        }
        if (look) specLookCursor(a, 0, plotMin, plotSize);
        if (a.tunerStyle > 0 && !isGeneralFamily(a.family)) tunerDraw(a, true);   // the lines over the trace
        wideMarkers(a);
        fileSpikeAndEdges(a, 0, plotMin, plotSize);
        multiMarkers(a);
        markerLayer(a, true);
        sharedLayer(a, true);
        simtxLayer(a, true);   // SimTX mode: who transmits in the game
        notchLayer(a, true);
        autoLabelsDraw(a, 0, plotMin, plotSize, plt::GetPlotLimits().X.Min, plt::GetPlotLimits().X.Max);
        generalAutoPlot(a, 0, plotMin, plotSize, plt::GetPlotLimits().X.Min, plt::GetPlotLimits().X.Max);
        clickToTune(a, 0);
        identifyPlotInput(a, 0);
        visLo = plt::GetPlotLimits().X.Min; visHi = plt::GetPlotLimits().X.Max;
        specxDrawBookmarks(ImGui::GetWindowDrawList(), visLo * 1e6, visHi * 1e6,
                           plotMin.x, plotMin.x + plotSize.x, plotMin.y, plotMin.y + plotSize.y);
        if (plt::IsPlotHovered() && !generalVfoMenuTaken() && dragtune::menuOpens(specDragTunes(a) ? dragtune::Tune : dragtune::Pan, ImGui::IsMouseClicked(ImGuiMouseButton_Right),
                                                        ImGui::IsMouseReleased(ImGuiMouseButton_Right), std::sqrt(ImGui::GetIO().MouseDragMaxDistanceSqr[ImGuiMouseButton_Right]))) {
            ctxMhz = plt::GetPlotMousePos().x; openCtx = true; ctxMark = autoLabelBookmark();   // Tune: a right drag pans, so the menu opens on a release that did not move
        }
        if (gDTMenu == 0) { ctxMhz = gDT.pressMhz; openCtx = true; ctxMark = autoLabelBookmark(); gDTMenu = -1; }   // a touch long press let go without a drag
        plt::EndPlot();
    }
    if (drawn) {
        const float sh = bandPlanStripHeight();
        drawBandPlanStrip(ImGui::GetWindowDrawList(), plotMin.x, plotMin.x + plotSize.x, plotMin.y - sh, sh, visLo, visHi);
        channelWidthButton(a, plotMin, plotSize, kYLabel); wideSwitch(a, plotMin, plotSize); multiSwitch(a, plotMin, plotSize);
        gSpecBtnW = cornerPopup(a, tr("Spectrum###specbtn"), "##specpop", plotMin, plotSize, gBwBtnW + gWideBtnW, ImGui::CalcTextSize(kYLabel).x + 24 * gUi, 0, false,
                                tr("Spectrum: averaging, max hold, peak markers, fill, grid and the unit (dBFS or dBm)"), specDisplayPopup);
        const float idW = identifyButton(a, plotMin, plotSize, gBwBtnW + gWideBtnW + gSpecBtnW);
        const float alW = autoLabelsButton(a, plotMin, plotSize, gBwBtnW + gWideBtnW + gSpecBtnW + idW);
        const float gaW = generalAutoButton(a, plotMin, plotSize, gBwBtnW + gWideBtnW + gSpecBtnW + idW + alW);
        const float tsW = tuneStyleButtons(a, plotMin, plotSize, gBwBtnW + gWideBtnW + gSpecBtnW + idW + alW + gaW);
        gSpecTitleW = ImGui::CalcTextSize(kYLabel).x + 16 * gUi;
        gSpecCornerW = gBwBtnW + gWideBtnW + gSpecBtnW + idW + alW + gaW + tsW + 4 * gUi;
    }
    dragRetune(a);
    // right-click: what is this signal?
    if (openCtx) ImGui::OpenPopup("##specctx");
    if (ImGui::BeginPopup("##specctx")) {
        if (ctxMark && memoryBank().find(ctxMark)) { bookmarkMenu(a, ctxMark); ImGui::Separator(); }   // the right click was on a bookmark's name
        if (ImGui::MenuItem(tr("Add a bookmark here..."))) bookmarkAddAt(a, ctxMhz);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("A name on the spectrum that opens this mode, or another one, with its settings: one click on it later."));
        ImGui::Separator();
        if (ImGui::MenuItem(trw("Identify this signal"), nullptr, false, a.engine.running())) identifyAt(a, ctxMhz);
        if (!a.engine.running() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Start the receiver first"));
        if (ImGui::MenuItem(trw("Identify all signals"), nullptr, false, a.engine.running())) identifyAll(a);
        if (ImGui::MenuItem(trw("Share this channel..."), nullptr, false, shareChannelAt(a, ctxMhz, false))) shareChannelAt(a, ctxMhz, true);
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Adds this channel from your last scan to the public list. You see exactly what is sent first."));
        ImGui::Separator();
        {   // the marker layer
            std::vector<double> m = markers(a);
            const double perPx = (pv().hi - pv().lo) / std::max(1.0, (double)ImGui::GetMainViewport()->Size.x);
            const int nearIdx = specaxis::markerNear(m, ctxMhz, perPx * 8 * gUi);
            if (ImGui::MenuItem(tr("Add a marker here"), nullptr, false, (int)m.size() < specaxis::kMaxMarkers)) { m.push_back(ctxMhz); a.specMarkers = specaxis::markersText(m); savePrefs(a); }
            if (nearIdx >= 0 && ImGui::MenuItem(tr("Remove this marker"))) { m.erase(m.begin() + nearIdx); a.specMarkers = specaxis::markersText(m); savePrefs(a); }
            if (!m.empty() && ImGui::MenuItem(tr("Clear all markers"))) { a.specMarkers.clear(); savePrefs(a); }
        }
        ImGui::Separator();
        {   // a notch at the right-click place: cuts the carrier before the spectrum and the decoders (core dsp/notch_bank.h)
            const bool room = (int)notchList(a).size() < NotchBank::kMax;
            if (ImGui::MenuItem(tr("Add notch here"), nullptr, false, room)) notchAdd(a, ctxMhz * 1e6);
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", room ? tr("A narrow band-stop at this frequency, in front of the spectrum and the decoders: a birdie is removed. The spectrum shows the signal after the notch, so it reads low there. Edit or remove it in the Auto gain options (Notches).")
                                                                                                          : tr("The notch list is full (8). Delete one in the Auto gain options (Notches)."));
        }
        ImGui::EndPopup();
    }
}

// A small colour scale at the right edge of the waterfall: the colour map from the strongest level (top) to the weakest, with the dB limits.
// It sits under the "Waterfall" button with its own margin (the button: cornerPopup at plotMin.y + 4 + dropY, a font size tall), so the two
// never overlap at any size or interface scale. It is also the range control: drag it up or down to move the colours, the wheel over it to
// widen or narrow them, a double click puts the automatic range back (wfScaleBarInput, after the plot).
static struct { ImVec2 p0, p1; bool shown = false; } gScale;
static bool mouseOnScaleBar() { return gScale.shown && ImGui::IsMouseHoveringRect(gScale.p0, gScale.p1, false); }
static float wfButtonBottom(ImVec2 plotMin) { return plotMin.y + 4 * gUi + (ImGui::GetTextLineHeight() + 6 * gUi) + ImGui::GetFrameHeight(); }
static void wfScaleBar(const App& a, ImVec2 plotMin, ImVec2 plotSize) {
    const float u = gUi;
    gScale.shown = false;
    const float fs = ImGui::GetFontSize() * 0.8f, top = wfButtonBottom(plotMin) + 8 * u;   // the box starts a margin under the button
    const float y0 = top + fs + 4 * u;                                                        // the bar under the "dB" / top label row
    const float bh = std::min(plotSize.y - (y0 - plotMin.y) - fs - 14 * u, 110 * u);
    if (bh < 40 * u || plotSize.x < 200 * u) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const float bw = 7 * u;
    const float off = a.specDbm ? dbmOffset(a) : 0.f;
    char hi[16], lo[16];
    snprintf(hi, sizeof hi, "%.0f", a.wf.maxDb + off); snprintf(lo, sizeof lo, "%.0f", a.wf.minDb + off);
    const float tw = std::max(ImGui::GetFont()->CalcTextSizeA(fs, FLT_MAX, 0, hi).x, ImGui::GetFont()->CalcTextSizeA(fs, FLT_MAX, 0, lo).x);
    const float x1 = plotMin.x + plotSize.x - 6 * u, x0 = x1 - bw, y1 = y0 + bh;
    gScale.p0 = ImVec2(x0 - tw - 8 * u, top); gScale.p1 = ImVec2(x1 + 3 * u, y1 + fs + 4 * u); gScale.shown = true;
    const bool hov = ImGui::IsMouseHoveringRect(gScale.p0, gScale.p1, false);
    dl->AddRectFilled(gScale.p0, gScale.p1, hov ? IM_COL32(20, 22, 26, 200) : IM_COL32(5, 6, 8, 150), 3 * u);
    if (hov) dl->AddRect(gScale.p0, gScale.p1, IM_COL32(200, 205, 210, 90), 3 * u);
    const int seg = 24;
    for (int i = 0; i < seg; i++) {
        const float f0 = 1.f - (float)i / seg, f1 = 1.f - (float)(i + 1) / seg;
        const ImU32 c0 = a.wf.lut[(int)(f0 * 255)], c1 = a.wf.lut[(int)(f1 * 255)];
        dl->AddRectFilledMultiColor(ImVec2(x0, y0 + bh * i / seg), ImVec2(x1, y0 + bh * (i + 1) / seg), c0, c0, c1, c1);
    }
    dl->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), IM_COL32(150, 155, 160, 90));
    const ImU32 tc = IM_COL32(200, 205, 210, 190);
    ImFont* font = ImGui::GetFont();
    dl->AddText(font, fs, ImVec2(x0 - 4 * u - font->CalcTextSizeA(fs, FLT_MAX, 0, hi).x, y0), tc, hi);   // under the unit, beside the hot end
    dl->AddText(font, fs, ImVec2(x0 - 4 * u - font->CalcTextSizeA(fs, FLT_MAX, 0, lo).x, y1 - fs), tc, lo);
    dl->AddText(font, fs, ImVec2(x0 - tw - 4 * u, y0 - fs - 2 * u), tc, a.specDbm ? "dBm" : "dB");
}

// The colour scale as the waterfall's range control (drawn by wfScaleBar inside the plot; the mouse is taken here, after EndPlot, so the
// plot's own drag does not get it): drag = move the range, wheel = widen / narrow it, double click = automatic again.
static void wfScaleBarInput(App& a) {
    if (!gScale.shown) return;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    ImGui::SetCursorScreenPos(gScale.p0);
    ImGui::InvisibleButton("##wfscale", ImVec2(gScale.p1.x - gScale.p0.x, gScale.p1.y - gScale.p0.y));
    const float span = std::max(10.f, a.wf.maxDb - a.wf.minDb), h = std::max(20.f, gScale.p1.y - gScale.p0.y);
    if (ImGui::IsItemActive() && ImGui::GetIO().MouseDelta.y != 0) {
        const float d = ImGui::GetIO().MouseDelta.y / h * span;   // drag down: the colours move down (weaker signals get brighter)
        a.wf.autoTrack = a.specAutoDb = false; a.wf.minDb += d; a.wf.maxDb += d;
    }
    if (ImGui::IsItemHovered()) {
        ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        const float wh = ImGui::GetIO().MouseWheel;
        if (wh != 0) { a.wf.autoTrack = a.specAutoDb = false; const float c = (a.wf.minDb + a.wf.maxDb) / 2, ns = std::max(10.f, std::min(150.f, span * (wh > 0 ? 0.9f : 1.1f))); a.wf.minDb = c - ns / 2; a.wf.maxDb = c + ns / 2; ImGui::GetIO().MouseWheel = 0; }
        if (ImGui::IsMouseDoubleClicked(0)) { a.wf.autoTrack = a.specAutoDb = true; a.wf.fitRange(a.smooth, true); ImGui::ClearActiveID(); savePrefs(a); }   // both, as the Auto button
        ImGui::SetTooltip("%s", a.wf.autoTrack ? tr("Waterfall colour range (automatic, on the noise floor). Drag to move it, scroll to widen or narrow it.")
                                               : tr("Waterfall colour range. Drag to move it, scroll to widen or narrow it, double click for automatic."));
    }
    if (ImGui::IsItemDeactivated()) savePrefs(a);
    restoreCursor(keep);
}

// The rows older than the live ring from the long history, in their own texture (finishSetup has run: vis is this frame's view)
static void wfBackImage(App& a, const plt::Rect& vis, double pxH, int texW, int pxCols) {
    if (!gGfx) return;
    Waterfall& w = a.wf;
    const int maxH = std::max(256, gGfx->maxImageSize());
    long long q = plt::WfView::groupRows(vis.Y.Max - vis.Y.Min, std::max(1.0, pxH), 1 << 30);
    while ((vis.Y.Max - vis.Y.Min) / (double)q + 2 > maxH) q *= 2;
    const long long r0 = std::max(w.hist.oldest(), (long long)std::floor(vis.Y.Min + w.backY0));
    const long long r1 = std::min(w.hist.join(w.rows - w.filled, q), (long long)std::ceil(vis.Y.Max + w.backY0));
    if (r1 <= r0) return;
    wfhist::View& v = w.histView;
    v.steadyNoise = true; v.lowPass = a.wfLowPass;
    bool changed = v.build(w.hist, r0, r1, q, vis.X.Min, vis.X.Max, pxCols, w.lut, w.lutGen);
    if (w.histImg && (!w.histImg->texture() || w.histImgH < v.rows)) { delete w.histImg; w.histImg = nullptr; }   // lost with its GL context, or too small
    if (!w.histImg) { w.histImgH = std::min(maxH, (v.rows + 319) / 256 * 256); w.histImg = gGfx->createImage(texW, w.histImgH, 0xFF000000u); changed = true; }
    if (!w.histImg || v.rows > w.histImgH) return;
    if (changed) w.histImg->update(0, 0, v.cols, v.rows, v.px.data());
    plt::PlotImage("back", w.histImg->texture(), plt::Point(vis.X.Min, (double)((v.top + 1 - v.rows) * q) - w.backY0), plt::Point(vis.X.Max, (double)((v.top + 1) * q) - w.backY0),
                   ImVec2(0, 0), ImVec2((float)v.cols / texW, (float)v.rows / w.histImgH));
}
// The time labels while looking back: the clock time of the rows (they stand still, "seconds ago" would not)
static void wfBackTicks(const App& a, float height) {
    static std::vector<double> pos; static std::vector<std::string> lab; static std::vector<const char*> cstr;
    pos.clear(); lab.clear(); cstr.clear();
    const double half = (pv().wfHi - pv().wfLo) / 2;   // from the view of the last frame, with room for a scroll
    const int want = std::max(4, (int)(2 * height / (ImGui::GetTextLineHeight() * 3)));
    for (const auto& [row, t] : wfhist::timeTicks(a.wf.hist, pv().wfLo - half + a.wf.backY0, pv().wfHi + half + a.wf.backY0, want)) {
        const time_t tt = (time_t)std::llround(t);
        struct tm tmv {};
#ifdef _WIN32
        localtime_s(&tmv, &tt);
#else
        localtime_r(&tt, &tmv);
#endif
        char b[32]; strftime(b, sizeof b, "%H:%M:%S", &tmv);
        pos.push_back(row - a.wf.backY0); lab.push_back(b);
    }
    for (const auto& s : lab) cstr.push_back(s.c_str());
    plt::SetupAxisTicks(plt::Y1, pos.data(), (int)pos.size(), cstr.data());
}
// While looking back: a bar at the left edge shows which part of the history is in view (drag it), and a button goes back to live
static void wfBackControls(App& a, ImVec2 plotMin, ImVec2 plotSize, float rightUsed) {
    if (!a.wf.back) return;
    const ImVec2 keep = ImGui::GetCursorScreenPos();
    const double oldest = a.wf.backOldest(), total = a.wf.backNewest() - oldest, span = std::min(total, pv().wfHi - pv().wfLo);
    const float h = plotSize.y;
    if (total > 0 && span > 0 && h > 40 * gUi) {
        const float len = std::max(16 * gUi, (float)(span / total) * h), room = std::max(1.f, h - len);
        const double free = std::max(1e-9, total - span);
        const float y = plotMin.y + (float)std::clamp((a.wf.backNewest() - pv().wfHi) / free, 0.0, 1.0) * room;
        static float grab = 0;
        ImGui::SetCursorScreenPos(plotMin);
        ImGui::InvisibleButton("##wfpos", ImVec2(8 * gUi, h));
        const bool on = ImGui::IsItemHovered() || ImGui::IsItemActive();
        const float my = ImGui::GetIO().MousePos.y;
        if (ImGui::IsItemActivated()) grab = my >= y && my <= y + len ? my - y : len / 2;
        if (ImGui::IsItemActive()) wfScrollBy(a, pv().wfHi - (a.wf.backNewest() - std::clamp((my - grab - plotMin.y) / room, 0.f, 1.f) * free), false);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(plotMin, ImVec2(plotMin.x + 3 * gUi, plotMin.y + h), IM_COL32(5, 6, 8, 150));
        dl->AddRectFilled(ImVec2(plotMin.x, y), ImVec2(plotMin.x + 3 * gUi, y + len), on ? IM_COL32(235, 238, 242, 255) : IM_COL32(170, 175, 182, 230));
    }
    const char* label = tr("Live##wfback");
    const float m = 4 * gUi, bw = ImGui::CalcTextSize(label, nullptr, true).x + 2 * ImGui::GetStyle().FramePadding.x;
    ImGui::SetCursorScreenPos(ImVec2(std::max(plotMin.x + m, plotMin.x + plotSize.x - rightUsed - bw - m), plotMin.y + m + ImGui::GetTextLineHeight() + 6 * gUi));   // beside the Waterfall button
    ImGui::PushStyleColor(ImGuiCol_Button, pal::accent(0.55f));
    if (ImGui::SmallButton(label)) a.wf.goLive();
    ImGui::PopStyleColor();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Back to the newest rows"));
    restoreCursor(keep);
}

static void waterfallPlot(App& a, ImVec2 size, int extraFlags, bool movingView) {
    const int H = Waterfall::H;
    waterfallColourSync(a);
    if (a.wf.s3d.on) { a.wf.goLive(); waterfall3dPlot(a, size); return; }   // the 3D view (wf3d_plot.cpp) in its place, from the same history and colours
    // The time scale is worked out once and kept until the plot changes size (or the first real measure of the row time is in),
    // so the labels never move while the picture scrolls under them.
    struct Scale { ImVec2 avail{-1, -1}; bool measured = false, clock = false; double dt = 0; long long clockSec = 0; std::vector<double> pos; std::vector<std::string> lab; std::vector<const char*> cstr; };
    Scale& sc = perReceiver<Scale, 4>(a.rxId);
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const bool measured = a.wf.timeKnown();
    // clock labels (#237): the positions stay, the texts are the time of day of those rows, made again when the newest row moves on a second
    const long long clockSec = a.wf.clockLabels ? (long long)std::time(nullptr) : 0;
    if (avail.x != sc.avail.x || avail.y != sc.avail.y || measured != sc.measured || ((a.wf.slow() || a.wf.fast()) && std::fabs(a.wf.rowDt - sc.dt) > 1e-9) ||
        a.wf.clockLabels != sc.clock || clockSec != sc.clockSec) {
        sc.clock = a.wf.clockLabels; sc.clockSec = clockSec;
        sc.avail = avail; sc.measured = measured; sc.dt = a.wf.rowDt > 0 ? a.wf.rowDt : 1.0 / 30;   // a zero would make the label step zero: an endless loop
        // a 1-2-5 step that gives a label about every three text lines
        const double secs = H * sc.dt, want = std::max(2.0, (double)avail.y / (ImGui::GetTextLineHeight() * 3));
        const double raw = secs / want, mag = std::pow(10.0, std::floor(std::log10(raw))), n = raw / mag;
        const double step = (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * mag;
        const int dec = std::max(0, (int)std::ceil(-std::log10(step) - 1e-9));
        sc.pos.clear(); sc.lab.clear(); sc.cstr.clear();
        for (double s = 0; s <= secs + 1e-9; s += step) {
            char b[32]; snprintf(b, sizeof b, "%.*f s", dec, s > 0 ? -s : 0.0);
            if (sc.clock) {
                const time_t t = (time_t)(clockSec - (long long)std::llround(s));
                struct tm tmv {};
#ifdef _WIN32
                localtime_s(&tmv, &t);
#else
                localtime_r(&t, &tmv);
#endif
                strftime(b, sizeof b, step >= 60 ? "%H:%M" : "%H:%M:%S", &tmv);
            }
            sc.pos.push_back(-s / sc.dt); sc.lab.push_back(b);
        }
        for (auto& s : sc.lab) sc.cstr.push_back(s.c_str());
    }
    ImVec2 plotMin, plotSize;
    bool drawn = false;
    const bool look = lookOn(a);
    plt::SetNextPlotLook(plotLook(a, false));
    wheelPolicy(a, inputmap::Area::Waterfall, size);
    if (a.specWheelAction == 0 && isGeneralFamily(a.family)) generalVfoWheel(a, ImGui::GetCursorScreenPos(), size, pv().lo, pv().hi);
    const int covered = a.wf.viewImg && a.wf.view.cols > 0 && a.wf.rows > 0 && !a.wf.back ? plt::Flags_NoBackground : 0;   // the picture hides it
    plt::SetNextZoomMarker(a.freqMhz, 10 * gUi);
    plt::SetNextDragTune(specDragTunes(a), 0);   // no frequency labels of its own: right or middle drag pans
    if (plt::BeginPlot("##wf", size, covered | plt::Flags_NoLegend | plt::Flags_NoTitle | plt::Flags_Overlay | plt::Flags_NoDoubleReset | (a.specSmoothZoom ? plt::Flags_SmoothZoom : 0) | extraFlags | (((isGeneralFamily(a.family) && generalDragging(1)) || bandEdgeDragging(1) || fileBoxDragging(1)) ? plt::Flags_NoPan : 0) | (a.identifyTool ? plt::Flags_NoPan : 0) | (ImGui::GetIO().KeyShift ? plt::Flags_NoDrag : 0))) {
        drawn = true;
        plt::SetupAxes(nullptr, nullptr, plt::AxisFlags_NoTickLabels | (a.specGrid ? 0 : plt::AxisFlags_NoGridLines), plt::AxisFlags_Inside | (a.specGrid ? 0 : plt::AxisFlags_NoGridLines));   // the spectrum above shows the frequencies
        double fs = (a.engine.sampleRate() > 0 ? a.engine.sampleRate() : a.tune.sampleRate) / 1e6;
        const double rc = radioCenterMhz(a);
        // the picture starts half a bin left of the band edge, so each bin's colour sits under the trace point of that bin (#270)
        const double x0 = specaxis::imageLo(rc, fs, a.wf.fast() && a.wf.fastBins ? a.wf.fastBins : a.smooth.empty() ? (size_t)a.wf.cols : a.smooth.size()), x1 = x0 + fs;
        setupFreqAxis(a);
        setupMainBandDrag(a);
        // y is in rows, so the picture keeps its size while the measured row time wanders; the labels are the fixed scale above.
        // Paused, the view is free to scroll and zoom back through the rows (but not past the oldest or the newest), with ordinary tick labels.
        // Looking back it is the same with the rows of the long history, down to the oldest one kept.
        const bool still = a.wf.paused || a.wf.back;
        bool& wasBack = pv().wasBack;
        if (pv().wfFrame < ImGui::GetFrameCount() - 1 && still && pv().wfHi > pv().wfLo) pv().wfPending = true;   // back from another receiver: its own place
        pv().wfFrame = ImGui::GetFrameCount();
        if (wasBack && !a.wf.back) { pv().wfLo = -a.wf.shownRows(); pv().wfHi = 0; pv().wfPending = a.wf.paused; }   // live again (or the paused picture from its top)
        wasBack = a.wf.back;
        const double yOld = a.wf.back ? a.wf.backOldest() : -H, yNew = a.wf.back ? a.wf.backNewest() : 0;
        if (pv().wfPending && still) { plt::SetupAxisLimits(plt::Y1, pv().wfLo, pv().wfHi, plt::Cond_Always); pv().wfPending = false; }   // the wheel scrolled the rows (View > Controls)
        else plt::SetupAxisLimits(plt::Y1, -a.wf.shownRows(), 0, still ? plt::Cond_Once : plt::Cond_Always);
        if (still) { plt::SetupAxisConstraints(plt::Y1, yOld, yNew); plt::SetupAxisSpan(plt::Y1, std::min(8.0, (double)H), yNew - yOld); }   // at least a few rows stay in view
        plt::SetupAxisUnit(plt::Y1, sc.dt);
        if (a.wf.back) wfBackTicks(a, avail.y);
        else if (!a.wf.paused) plt::SetupAxisTicks(plt::Y1, sc.pos.data(), (int)sc.pos.size(), sc.cstr.data());
        // rows arrive at the engine's ~30 Hz, the screen draws faster: slide down by the part of a row that is due since the last one,
        // so the picture moves at an even speed instead of jumping a row at a time (wf_scroll.h: also when the rows come unevenly)
        const double frac = a.wf.slidNow(glfwGetTime());
        pv().wfFrac = frac;
        const double slide = a.wf.slide(frac);   // looking back: the picture stands still while new rows come in above it
        // Drawn from the history made to the size of the plot (wf_view.h): the visible columns onto the pixel columns, the rows in groups
        // at least a pixel tall, so nothing is skipped by the texture sampling and the picture does not blink as it slides.
        const ImVec2 psz = plt::GetPlotSize();   // first: it finishes the setup, after which the limits are this frame's
        const plt::Rect vis = plt::GetPlotLimits();
        const ImVec2 fbs = ImGui::GetIO().DisplayFramebufferScale;
        if (still) { pv().wfLo = vis.Y.Min; pv().wfHi = vis.Y.Max; } else { pv().wfLo = pv().wfHi = 0; }
        // the history (8192 or finer) and the view texture (at most a pixel a column; no wider than the GPU takes: 4096 on a Pi, #284)
        const int W = a.wf.cols, texW = gGfx ? std::min(Waterfall::W, gGfx->maxImageSize()) : Waterfall::W;
        int c0 = 0, c1 = W;
        // While dragging, crop a stable full-band texture on the GPU. Moving the visible
        // span then leaves the cached history intact and only new rows need an upload.
        if (a.wfSoft && !movingView) specaxis::visibleCols(vis.X.Min, vis.X.Max, x0, fs, W, c0, c1);
        const int k = plt::WfView::groupRows(vis.Y.Max - vis.Y.Min, psz.y * std::max(1.f, fbs.y), H);
        if (a.wf.viewImg && !a.wf.viewImg->texture()) { delete a.wf.viewImg; a.wf.viewImg = nullptr; a.wf.view.exact = false; a.wf.view.newest = -1; }   // a texture that did not survive (a lost GL context): made again, the view rebuilt
        if (!a.wf.viewImg && gGfx) { a.wf.viewImg = gGfx->createImage(texW, H, 0xFF000000u); a.wf.view.exact = false; a.wf.view.newest = -1; }
        bool full = false;
        static std::vector<int> dirty;
        plt::WfView& v = a.wf.view;
        v.steadyNoise = true;   // the noise keeps its colour when the window is resized or zoomed
        v.mode = (a.wfSoft && look && curLook(a).wfSmooth ? plt::WfView::Smooth : 0) | (a.wfLowPass ? plt::WfView::LowPass : 0);
        const int pxCols = std::max(1, std::min(texW - 1, (int)std::lround(psz.x * std::max(1.f, fbs.x))));
        bool changed;
        if (movingView || a.wfSoft) {
            changed = a.wf.viewImg && a.wf.lv.size() == (size_t)W * H &&
                      v.update(a.wf.lv.data(), W, H, a.wf.writeRow, a.wf.rows - 1, a.wf.filled,
                               a.wf.lut, a.wf.lutGen, c0, c1, pxCols, k, full, dirty);
        }
        else {   // 4.0: a texel per framebuffer pixel over exactly the view, rows from the zoom history where it has them (wf_view.h, zoom_detail.h)
            plt::WfSrc mainSrc; mainSrc.lv = a.wf.lv.data(); mainSrc.W = W; mainSrc.lo = x0; mainSrc.hi = x1;
            const plt::WfSrc det = a.zd.src();
            changed = a.wf.viewImg && a.wf.lv.size() == (size_t)W * H &&
                      v.updateExact(mainSrc, a.specZoomFft && det.lv ? &det : nullptr, H, a.wf.writeRow, a.wf.rows - 1, a.wf.filled, a.wf.lut, a.wf.lutGen,
                                    vis.X.Min, vis.X.Max, pxCols, k, full, dirty);
        }
        if (changed) {
            if (full) a.wf.viewImg->update(0, 0, v.stride, v.rowsAlloc, v.px.data());
            else for (int r : dirty) a.wf.viewImg->update(0, r, v.stride, 1, v.px.data() + (size_t)r * v.stride);
        }
        if (a.wf.viewImg) spaint::wfImage(v, a.wf.viewImg->texture(), texW, H, x0, x1, W, a.wf.rows, slide);
        if (a.wf.back) wfBackImage(a, vis, psz.y * std::max(1.f, fbs.y), texW, pxCols);
        channelBand(a, false);
        markerLayer(a, false);
        sharedLayer(a, false);
        simtxLayer(a, false);
        notchLayer(a, false);
        plotMin = plt::GetPlotPos(); plotSize = plt::GetPlotSize();
        gWaterfallRect = {plotMin, plotSize, ImGui::GetFrameCount()};
        if (look) {
            specLookCursor(a, 1, plotMin, plotSize);
            if (a.specReadout && curLook(a).tooltipBox && plt::IsPlotHovered() && !ImGui::IsMouseDown(0) && a.wf.rows > 0) {
                // the level under the cursor from the history: the row (rows ago) and the column of that frequency
                const plt::Point mp = plt::GetPlotMousePos();
                const long long ago = (long long)std::floor(-mp.y - slide);   // the row as it is drawn
                const int col = (int)std::floor((mp.x - x0) / fs * a.wf.cols);
                double db = NAN;
                if (ago >= 0 && ago < a.wf.filled && col >= 0 && col < a.wf.cols && a.wf.lv.size() == (size_t)a.wf.cols * H) {
                    const uint8_t l = a.wf.lv[(size_t)((a.wf.writeRow + ago) % H) * a.wf.cols + col];
                    db = a.wf.minDb + l / 255.0 * (a.wf.maxDb - a.wf.minDb) + (a.specDbm ? dbmOffset(a) : 0.f);
                }
                else if (a.wf.back && ago >= a.wf.filled)
                    if (const int l = a.wf.hist.levelAt(a.wf.rows - 1 - ago, mp.x); l >= 0) db = a.wf.minDb + l / 255.0 * (a.wf.maxDb - a.wf.minDb) + (a.specDbm ? dbmOffset(a) : 0.f);
                specLookTip(a, mp.x, db, a.specDbm, plotMin, plotSize, true, specLookName(mp.x));
            }
        }
        wfScaleBar(a, plotMin, plotSize);
        autoLabelsDraw(a, 1, plotMin, plotSize, plt::GetPlotLimits().X.Min, plt::GetPlotLimits().X.Max);
        if (a.wfBandBar) drawBandPlanWfBar(ImGui::GetWindowDrawList(), plotMin.x, plotMin.x + plotSize.x, plotMin.y, std::max(3.f, std::round(4 * gUi)), plt::GetPlotLimits().X.Min, plt::GetPlotLimits().X.Max);
        generalAutoPlot(a, 1, plotMin, plotSize, plt::GetPlotLimits().X.Min, plt::GetPlotLimits().X.Max);
        clickToTune(a, 1);
        identifyPlotInput(a, 1);
        plt::EndPlot();
    }
    if (drawn) wfScaleBarInput(a); else gScale.shown = false;
    const float wfBtnW = !drawn ? 0 : cornerPopup(a, a.wf.paused ? tr("Paused###wfbtn") : tr("Waterfall###wfbtn"), "##wfpop", plotMin, plotSize, 0, 40 * gUi, ImGui::GetTextLineHeight() + 6 * gUi, a.wf.paused,
                           tr("Waterfall: colour map, intensity range, speed and pause (then drag or use the wheel to look back)"), wfDisplayPopup);
    if (drawn) wfBackControls(a, plotMin, plotSize, wfBtnW);
}

// The spectrum on top of the waterfall as one panel (as in SDR++): no gap, the same edges and frequency axis.
// frac: the spectrum's share of the height; with drag set, the boundary line is a handle that changes it.
void spectrumWaterfall(App& a, float& frac, bool drag) {
    const double tPlot0 = glfwGetTime();
    panoramaStrip(a);   // #658: only when the panorama is on
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float sliderCol = std::min(dbSliderColumn(), std::max(0.f, avail.x - 60.f));   // Zoom / Max / Min beside the plots
    const float w = std::max(60.f, avail.x - sliderCol), h = avail.y;
    const float stripH = bandPlanStripHeight();
    const float hs = plotsplit::spectrumHeight(h, frac, stripH);   // gfx/plot_split.h: the waterfall stays inside a short panel
    const float y = p.y + hs;
    bool hot = false;
    if (drag) {   // first, so the handle takes the mouse before the plots under it
        ImGui::SetCursorScreenPos(ImVec2(p.x, y - 3 * gUi));
        ImGui::InvisibleButton("##split", ImVec2(w, 6 * gUi));
        hot = ImGui::IsItemHovered() || ImGui::IsItemActive();
        if (hot) ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
        if (ImGui::IsItemActive()) frac = plotsplit::safeFrac(plotsplit::safeFrac(frac) + ImGui::GetIO().MouseDelta.y / std::max(1.f, h));
        if (ImGui::IsItemDeactivated() && &frac == &specWaterfallSplit()) if (App* first = receiverById(1)) { ReceiverScope rs(*first); savePrefs(*first); }   // shared by all receivers: receiver 1 saves it
        ImGui::SetCursorScreenPos(p);
    }
    freqPageKeys();
    extraInputActions(a, ImGui::IsMouseHoveringRect(p, ImVec2(p.x + w, p.y + h), false) && ImGui::IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem));
    specFreqZoomBeforePlots(a);
    {   // the ranges are kept when the mouse has let go of them (a drag or a wheel zoom changes them all the time)
        float &sMin = pv().sMin, &sMax = pv().sMax, &wMin = pv().wMin, &wMax = pv().wMax; double& sT = pv().savedAt;
        if (sMin == 1e9f) { sMin = a.yMin; sMax = a.yMax; wMin = a.wf.minDb; wMax = a.wf.maxDb; }
        const bool wfMoved = !a.wf.autoTrack && (a.wf.minDb != wMin || a.wf.maxDb != wMax);
        if ((a.yMin != sMin || a.yMax != sMax || wfMoved) && !ImGui::IsMouseDown(0) && glfwGetTime() - sT > 1.0) {
            sMin = a.yMin; sMax = a.yMax; wMin = a.wf.minDb; wMax = a.wf.maxDb; sT = glfwGetTime();
            savePrefs(a);
        }
    }
    // The plot under the mouse goes first: its pan or zoom is on the shared axis before the other one draws, so both show the same range in
    // the same frame (#270: the spectrum ran a frame behind a waterfall drag or wheel). The order is kept while a button is held.
    static bool wfFirst = false;
    if (!ImGui::IsMouseDown(0) && !ImGui::IsMouseDown(1) && !ImGui::IsMouseDown(2)) {   // (a middle drag pans too: drag_tune.h)
        const ImVec2 mp = ImGui::GetIO().MousePos;
        wfFirst = mp.y >= y && mp.y < p.y + h && mp.x >= p.x && mp.x < p.x + w;
    }
    auto specPart = [&] {
        ImGui::SetCursorScreenPos(ImVec2(p.x, p.y + stripH));
        spectrumPlot(a, ImVec2(w, std::max(8.f, hs - stripH)), plt::Flags_Flush | plt::Flags_OpenBottom);
    };
    bool movingView = false;
    for (int button = 0; button < 3; ++button) {
        const ImVec2 origin = ImGui::GetIO().MouseClickedPos[button];
        if (ImGui::IsMouseDragging(button, 1.f) && origin.x >= p.x && origin.x < p.x + w &&
            origin.y >= p.y + stripH && origin.y < p.y + h) {
            movingView = true;
            break;
        }
    }
    auto wfPart = [&] {
        ImGui::SetCursorScreenPos(ImVec2(p.x, y));
        waterfallPlot(a, ImVec2(w, std::max(8.f, h - hs)), plt::Flags_Flush | plt::Flags_OpenTop, movingView);
        dragRetune(a);   // a drag on the waterfall that runs past the band retunes too (its overflow is gone once the next plot begins)
    };
    if (wfFirst) { wfPart(); specPart(); } else { specPart(); wfPart(); }
    if (a.engine.running() && a.engine.tvChipActive()) {   // the stick decodes the channel itself and sends no samples: say why the plots are empty
        const char* t = tr("No spectrum in this mode: the RTL-SDR decodes DVB-T itself and sends the finished TV stream.\nTo see the spectrum, switch off \"DVB-T by the stick itself\" in the radio settings.");
        const float wrap = std::max(80.f, std::min(w - 24 * gUi, 520 * gUi));
        const ImVec2 ts = ImGui::CalcTextSize(t, nullptr, false, wrap);
        const ImVec2 at(p.x + (w - ts.x) * 0.5f, p.y + stripH + std::max(8 * gUi, (hs - stripH - ts.y) * 0.5f));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(p, ImVec2(p.x + w, p.y + h), true);
        dl->AddRectFilled(ImVec2(at.x - 10 * gUi, at.y - 8 * gUi), ImVec2(at.x + ts.x + 10 * gUi, at.y + ts.y + 8 * gUi), ImGui::GetColorU32(ImGuiCol_PopupBg));
        dl->AddText(ImGui::GetFont(), ImGui::GetFontSize(), at, ImGui::GetColorU32(ImGuiCol_Text), t, nullptr, wrap);
        dl->PopClipRect();
    }
    if (isGeneralFamily(a.family)) generalVfoMenu(a);   // a right click on the VFO band: the demodulators and the filter presets
    {   // the part of the band in view: the auto ranges follow its noise floor (a zoom onto a crowded part keeps its own floor dark)
        const double fsM = sampleRateMhz(a), lo = radioCenterMhz(a) - fsM / 2;
        if (fsM > 0 && pv().hi > pv().lo) { a.wf.viewU0 = (pv().lo - lo) / fsM; a.wf.viewU1 = (pv().hi - lo) / fsM; }
    }
    ImGui::GetWindowDrawList()->AddLine(ImVec2(p.x, y), ImVec2(p.x + w, y), hot ? IM_COL32(200, 200, 200, 160) : IM_COL32(110, 110, 110, 110), hot ? 2.f : 1.f);
    if (sliderCol > 0) dbRangeSliders(a, ImVec2(p.x + w, p.y + stripH), sliderCol, std::max(40.f, h - stripH));
    drawToast(p);
    panoramaButton(a, p, w);   // #658
    // DECT2_WHEELTEST=1 (dev): scripted wheel events over the spectrum, to check the View > Controls rules in a hidden run; prints what changed on stderr
    static const bool wheelTest = getenv("DECT2_WHEELTEST") != nullptr;
    if (wheelTest) {
        static int fr = 0; static double f0 = 0, lo0 = 0, hi0 = 0, y0 = 0, y1 = 0;
        ImGuiIO& io = ImGui::GetIO();
#ifdef __APPLE__
        const ImGuiKey kCtrlMod = ImGuiMod_Super;   // (ImGui swaps Command and Control on a Mac: this arrives as Ctrl)
#else
        const ImGuiKey kCtrlMod = ImGuiMod_Ctrl;
#endif
        const ImVec2 mid(p.x + w * 0.5f, p.y + hs * 0.5f);
        auto snap = [&] { f0 = a.freqMhz; lo0 = pv().lo; hi0 = pv().hi; y0 = a.yMin; y1 = a.yMax; };
        auto report = [&](const char* what) { fprintf(stderr, "wheeltest %s: freq %+.4f MHz, view span x%.3f, centre %+.4f MHz, dB range %+.1f / %+.1f\n", what, a.freqMhz - f0, (pv().hi - pv().lo) / std::max(1e-9, hi0 - lo0), (pv().lo + pv().hi) / 2 - (lo0 + hi0) / 2, a.yMin - y0, a.yMax - y1); };
        fr++;
        if (fr == 30) { io.AddMousePosEvent(mid.x, mid.y); snap(); }
        if (fr == 40 || fr == 42 || fr == 44) io.AddMouseWheelEvent(0, 1.f);
        if (fr == 60) { report("wheel x3"); io.AddKeyEvent(ImGuiMod_Shift, true); snap(); }
        if (fr == 70 || fr == 72 || fr == 74) io.AddMouseWheelEvent(0, 1.f);
        if (fr == 90) { report("shift+wheel x3"); io.AddKeyEvent(ImGuiMod_Shift, false); io.AddKeyEvent(kCtrlMod, true); snap(); }
        if (fr == 100 || fr == 102 || fr == 104) io.AddMouseWheelEvent(0, 1.f);
        if (fr == 130) { io.AddMousePosEvent(mid.x + w * 0.2f, mid.y); snap(); }
        if (fr == 135) io.AddMouseButtonEvent(0, true);
        if (fr == 137) io.AddMouseButtonEvent(0, false);
        if (fr == 160) report("click at +20% of the width");
        if (fr == 120) { report("ctrl+wheel x3"); io.AddKeyEvent(kCtrlMod, false); }
    }
    // DECT2_FPS=1: what the spectrum and the waterfall cost on the CPU per frame (building their draw lists), every 2 seconds on stderr
    static const bool perf = getenv("DECT2_FPS") != nullptr;
    if (perf) {
        static double acc = 0, mx = 0, t0 = glfwGetTime(); static int n = 0;
        const double d = glfwGetTime() - tPlot0;
        acc += d; mx = std::max(mx, d); n++;
        if (glfwGetTime() - t0 > 2.0) { fprintf(stderr, "plots: %.3f ms avg / %.2f ms max per frame (%d frames, %.0fx%.0f px)\n", 1e3 * acc / n, 1e3 * mx, n, (double)w, (double)h); acc = mx = 0; n = 0; t0 = glfwGetTime(); }
    }
}

// Decoded-cell views of the data constellation: density heat map and per-point clusters
void constDensityPlot(App& a, ImVec2 sz) {
    const App::ConstStats& c = a.cst;
    if (plt::BeginPlot("##c2d", sz, plt::Flags_NoLegend | plt::Flags_NoTitle | plt::Flags_Equal | plt::Flags_NoMouseText)) {
        plt::SetupAxes(nullptr, nullptr, plt::AxisFlags_NoTickLabels, plt::AxisFlags_NoTickLabels);
        plt::SetupAxisLimits(plt::X1, -1.4, 1.4, plt::Cond_Always);
        plt::SetupAxisLimits(plt::Y1, -1.4, 1.4, plt::Cond_Always);
        const int G = App::ConstStats::G;
        if ((int)c.grid.size() == G * G) {
            std::vector<float> v(c.grid.size());
            float mx = 0;
            for (size_t i = 0; i < v.size(); i++) { v[i] = std::sqrt(c.grid[i]); mx = std::max(mx, v[i]); }   // square root: faint areas stay visible
            const plt::HeatColours colours;
            plt::PlotHeatmap("density", v.data(), G, G, 0, std::max(1.f, mx * 0.85f), nullptr, plt::Point(-1.4, -1.4), plt::Point(1.4, 1.4));
        }
        const int M = 2 * (a.rx.plpFec.mod + 1);
        std::vector<cf32> grid;
        for (unsigned l = 0; l < (1u << M); l++) grid.push_back(qamPoint(a.rx.plpFec.mod, false, l));
        plt::Spec gs; gs.Marker = plt::Marker_Cross; gs.MarkerSize = 4.f; gs.Stride = sizeof(cf32);
        gs.MarkerFillColor = gs.MarkerLineColor = gs.LineColor = ImVec4(1, 1, 1, 0.55f);
        const float* g = reinterpret_cast<const float*>(grid.data());
        plt::PlotScatter("ideal", g, g + 1, (int)grid.size(), gs);
        plt::EndPlot();
    }
}

void constClusterPlot(App& a, ImVec2 sz) {
    const App::ConstStats& c = a.cst;
    const int mod = a.rx.plpFec.mod;
    static const float kDmin[4] = {1.4142f, 0.6325f, 0.3086f, 0.1534f};
    const float half = 0.5f * kDmin[mod];
    if (plt::BeginPlot("##c2k", sz, plt::Flags_NoLegend | plt::Flags_NoTitle | plt::Flags_Equal | plt::Flags_NoMouseText)) {
        plt::SetupAxes(nullptr, nullptr, plt::AxisFlags_NoTickLabels, plt::AxisFlags_NoTickLabels);
        plt::SetupAxisLimits(plt::X1, -1.4, 1.4, plt::Cond_Always);
        plt::SetupAxisLimits(plt::Y1, -1.4, 1.4, plt::Cond_Always);
        int hover = -1;
        double meanRatio = 0; int nr = 0;
        for (auto& p : c.pts) if (p.n >= 4) { meanRatio += std::sqrt(p.e2 / (2 * p.n)); nr++; }
        meanRatio = nr ? meanRatio / nr : 1;
        const plt::Point mp = plt::GetPlotMousePos();
        double bestD = 1e9;
        for (size_t l = 0; l < c.pts.size(); l++) {
            const App::ConstStats::Pt& p = c.pts[l];
            const cf32 tx = qamPoint(mod, false, (unsigned)l);
            const double d = std::hypot(mp.x - tx.real(), mp.y - tx.imag());
            if (plt::IsPlotHovered() && d < bestD && d < half * 1.2) { bestD = d; hover = (int)l; }
            if (p.n < 4) continue;
            const double sg = std::sqrt(p.e2 / (2 * p.n));        // standard deviation per axis
            // colour relative to the average ring: green = tighter than average, red = looser (a coded signal is decoded at
            // noise levels where all rings overlap, so an absolute scale would show everything red)
            const float t = (float)std::min(1.0, std::max(0.0, 0.5 + (sg / meanRatio - 1.0) * 4.0));
            const ImVec4 col(0.25f + 0.7f * t, 0.85f - 0.5f * t, 0.45f - 0.15f * t, 0.9f);
            const double cx = tx.real() + p.ei / p.n, cy = tx.imag() + p.eq / p.n;
            float xs[25], ys[25];
            for (int k = 0; k < 25; k++) { const double th = k * 2 * M_PI / 24; xs[k] = (float)(cx + sg * std::cos(th)); ys[k] = (float)(cy + sg * std::sin(th)); }
            plt::Spec ls; ls.LineColor = col; ls.LineWeight = (int)l == hover ? 2.5f : 1.3f;
            plt::PlotLine("##ring", xs, ys, 25, ls);
            plt::Spec ds; ds.Marker = plt::Marker_Circle; ds.MarkerSize = 2.f; ds.MarkerFillColor = ds.MarkerLineColor = ds.LineColor = col;
            const float px = (float)cx, py = (float)cy;
            plt::PlotScatter("##centre", &px, &py, 1, ds);
        }
        {
            const int M = 2 * (mod + 1);
            std::vector<cf32> grid;
            for (unsigned l = 0; l < (1u << M); l++) grid.push_back(qamPoint(mod, false, l));
            plt::Spec gs; gs.Marker = plt::Marker_Cross; gs.MarkerSize = 4.f; gs.Stride = sizeof(cf32);
            gs.MarkerFillColor = gs.MarkerLineColor = gs.LineColor = ImVec4(1, 1, 1, 0.8f);
            const float* g = reinterpret_cast<const float*>(grid.data());
            plt::PlotScatter("ideal", g, g + 1, (int)grid.size(), gs);
        }
        if (hover >= 0 && c.pts[hover].n >= 4) {
            const App::ConstStats::Pt& p = c.pts[hover];
            const int M = 2 * (mod + 1);
            char bits[16];
            for (int b = 0; b < M; b++) bits[b] = ((hover >> (M - 1 - b)) & 1) ? '1' : '0';
            bits[M] = 0;
            ImGui::BeginTooltip();
            ImGui::Text(tr("point %s"), bits);
            ImGui::Text(tr("sigma %.3f per axis (%.0f%% of the half-distance to a neighbour)"), std::sqrt(p.e2 / (2 * p.n)), 100 * std::sqrt(p.e2 / (2 * p.n)) / half);
            ImGui::Text(tr("offset %+.3f %+.3f"), p.ei / p.n, p.eq / p.n);
            ImGui::Text(tr("EVM %.1f dB"), 10 * std::log10(std::max(1e-9, p.e2 / p.n)));
            ImGui::EndTooltip();
        }
        plt::EndPlot();
    }
}


// ---- --drag-selftest (tests/app/run_drag_tune_gui.cmake): mouse gestures injected into a hidden run, the tuned frequency and the view checked.
// No radio runs: a click or a drag tunes through spectrumTune() -> tuneFreq() (the radio stays stopped), a pan moves the shared view.
int dragTuneSelfTest(App& a) {
    struct G { int button; float fx0, fy0, fx1, fy1; bool shiftAfterPress; };
    static int phase = 0, t = 0, fails = 0, gi = 0;
    static double lo0 = 0, hi0 = 0, f0 = 0, fPress = 0;
    ImGuiIO& io = ImGui::GetIO();
    auto check = [&](bool ok, const char* what) { printf("%s: %s\n", ok ? "ok" : "FAIL", what); if (!ok) fails++; };
    auto span = [] { return pv().hi - pv().lo; };
    t++;
    if (phase == 0) {   // a pager receiver at 150 MHz, drag to tune on, the plain click style; the view zoomed to a quarter of the band
        const ModeDef* pager = nullptr;
        for (const auto& m : allModes()) if (m.family == 23) { pager = &m; break; }
        if (!pager) { printf("FAIL: the pager mode is not in this build\n"); return 1; }
        dect2::Memory m; m.name = pager->name; m.freqHz = 150000000; m.mode = memoryModeKey(*pager); m.family = pager->family; m.subId = pager->subId ? pager->subId : "";
        std::string note;
        memoryRecallApp(a, m, true, note);
        a.specDrag = dragtune::Tune; a.centreTuning = false; a.tuningMode = 0; a.identifyTool = false; a.vfoArm = false;
        phase = 1; t = 0;
        return -1;
    }
    const bool drawn = gSpecRect.frame >= ImGui::GetFrameCount() - 2 && gSpecRect.sz.x > 100 && gSpecRect.sz.y > 60;
    if (phase == 1) {
        if (drawn && pv().hi > pv().lo && t > 20) {
            const double c = (pv().lo + pv().hi) / 2, s = span() / 4;
            pv().lo = c - s / 2; pv().hi = c + s / 2;
            phase = 2; t = 0; gi = 0;
        } else if (t > 600) { printf("SKIP: the spectrum is not on screen in this layout\n"); return 0; }
        return -1;
    }
    if (!drawn) { printf("FAIL: the spectrum left the screen\n"); return fails + 1; }
    const plt::Look L = plotLook(a, true);
    const bool below = L.on && L.strip;
    const float scaleFy = below ? 1.f + plt::LookStripHeight(L) * 0.5f / gSpecRect.sz.y : 1.f - 4.f / gSpecRect.sz.y;   // on the frequency scale
    static const G gs[] = {
        {0, 0.25f, 0.5f, 0.75f, 0.5f, false},   // 0 Tune: the press tunes, the drag keeps tuning, the view stays
        {0, 0.5f, -1, 0.3f, -1, false},         // 1 Tune: a drag on the frequency scale pans (fy -1: the scale), the frequency stays
        {1, 0.6f, 0.5f, 0.4f, 0.5f, false},     // 2 Tune: a right drag pans
        {2, 0.4f, 0.5f, 0.6f, 0.5f, false},     // 3 Tune: a middle drag pans
        {0, 0.3f, 0.5f, 0.57f, 0.5f, true},     // 4 Tune: Shift during the drag: fine steps
        {0, 0.6f, 0.5f, 0.4f, 0.5f, false},     // 5 Pan (old OnAir): a left drag pans
        {0, 0.3f, 0.5f, 0.3f, 0.5f, false},     // 6 Pan: a click tunes on release
        {0, 0.0f, 0.5f, 0.12f, 0.5f, false},    // 7 Pan: grabbing the tuned band moves it by 12% of the view
    };
    constexpr int nG = (int)(sizeof gs / sizeof gs[0]);
    if (gi >= nG) {
        // the "zoom only" wheel setting: a plain wheel over the waterfall zooms the frequency range
        static int wheelAction = 0;
        if (gWaterfallRect.frame >= ImGui::GetFrameCount() - 2 && gWaterfallRect.sz.y > 60) {
            if (t == 1) {
                wheelAction = a.specWheelAction; a.specWheelAction = 2;
                lo0 = pv().lo; hi0 = pv().hi; f0 = a.freqMhz;
                io.AddMousePosEvent(gWaterfallRect.mn.x + gWaterfallRect.sz.x * 0.5f,
                                    gWaterfallRect.mn.y + gWaterfallRect.sz.y * 0.5f);
            }
            if (t == 3) io.AddMouseWheelEvent(0, 1);
            if (t == 20) {
                check(span() < (hi0 - lo0) * 0.98 && a.freqMhz == f0, "waterfall, zoom only: wheel up zoomed in without tuning");
                hi0 = span();
                io.AddMouseWheelEvent(0, -1);
            }
            if (t < 40) return -1;
            check(span() > hi0 * 1.02 && a.freqMhz == f0, "waterfall, zoom only: wheel down zoomed out without tuning");
            a.specWheelAction = wheelAction;
        }
        a.specDrag = dragtune::Tune;
        // a click moved only the decode, then Stop and Start: the radio opens on the clicked frequency, so the shift must not be added again
        for (int i = 0; i < (int)a.devices.size(); i++) if (a.devices[i].kind == DeviceInfo::Synthetic) {
            const int was = a.devIdx;
            a.devIdx = i;
            a.engine.setDecodeShiftHz(200e3);
            startReceiver(a);
            check(a.engine.running() && a.engine.decodeShiftHz() == 0, "start: the radio is on the clicked frequency, without the click's shift");
            // the same for a retune on the running radio (a live mode switch, the scanner and the other lists that tune)
            a.engine.setDecodeShiftHz(200e3);
            modeSwitchRetune(a);
            check(a.engine.decodeShiftHz() == 0, "live mode switch: the radio is on the clicked frequency, without the click's shift");
            a.engine.stop();
            a.devIdx = was;
            break;
        }
        printf("drag selftest: %d failed\n", fails);
        return fails;
    }
    const G& g = gs[gi];
    if (gi == 5 && t == 1) a.specDrag = dragtune::Pan;
    auto px = [&](float fx) {
        if (gi == 7) fx += static_cast<float>((f0 - lo0) / (hi0 - lo0));
        return gSpecRect.mn.x + fx * gSpecRect.sz.x;
    };
    auto py = [&](float fy) { return gSpecRect.mn.y + (fy < 0 ? scaleFy : fy) * gSpecRect.sz.y; };
    const int moveFrames = 12;
    if (t == 1) { lo0 = pv().lo; hi0 = pv().hi; f0 = a.freqMhz; io.AddMousePosEvent(px(g.fx0), py(g.fy0)); return -1; }
    if (t == 2) { io.AddMouseButtonEvent(g.button, true); return -1; }
    if (t == 5) fPress = a.freqMhz;
    if (t >= 4 && t < 4 + moveFrames) {
        if (g.shiftAfterPress && t == 4) io.AddKeyEvent(ImGuiMod_Shift, true);
        const float k = (float)(t - 3) / moveFrames;
        io.AddMousePosEvent(px(g.fx0 + (g.fx1 - g.fx0) * k), py(g.fy0 + (g.fy1 - g.fy0) * k));
        return -1;
    }
    if (t == 4 + moveFrames + 2) { io.AddMouseButtonEvent(g.button, false); if (g.shiftAfterPress) io.AddKeyEvent(ImGuiMod_Shift, false); return -1; }
    if (t < 4 + moveFrames + 6) return -1;
    // the gesture is over: check it
    const double s0 = hi0 - lo0, hzPerPx = s0 * 1e6 / gSpecRect.sz.x;
    const double coarse = dragtune::dragStepHz(0, 1000, hzPerPx, false) / 1e6, fine = dragtune::dragStepHz(0, 1000, hzPerPx, true) / 1e6;
    const double want0 = lo0 + g.fx0 * s0, want1 = lo0 + g.fx1 * s0;
    const bool viewStill = std::fabs(pv().lo - lo0) < s0 * 1e-6 && std::fabs(pv().hi - hi0) < s0 * 1e-6;
    const bool viewPanned = std::fabs((pv().lo - lo0) - (g.fx0 - g.fx1) * s0) < s0 * 0.03;   // dragged left by a fifth: the view went up by a fifth
    char b[200];
    const int failsBefore = fails;
    switch (gi) {
        case 0:
            snprintf(b, sizeof b, "tune: the press tuned to the pointer (%.5f, want %.5f)", fPress, want0); check(std::fabs(fPress - want0) <= std::max(0.001, 2 * hzPerPx / 1e6), b);
            snprintf(b, sizeof b, "tune: the drag kept tuning (%.5f, want %.5f, step %.4g kHz)", a.freqMhz, want1, coarse * 1e3); check(std::fabs(a.freqMhz - want1) <= coarse, b);
            check(viewStill, "tune: the view did not pan");
            break;
        case 1: check(std::fabs(a.freqMhz - f0) < 1e-9, "scale: the frequency stayed"); check(viewPanned, "scale: the drag on the scale panned"); break;
        case 2: check(std::fabs(a.freqMhz - f0) < 1e-9, "right drag: the frequency stayed"); check(viewPanned, "right drag panned"); break;
        case 3: check(std::fabs(a.freqMhz - f0) < 1e-9, "middle drag: the frequency stayed"); check(viewPanned, "middle drag panned"); break;
        case 4:
            snprintf(b, sizeof b, "fine: Shift gave fine steps (%.6f, want %.6f, fine %.4g kHz, coarse %.4g kHz)", a.freqMhz, want1, fine * 1e3, coarse * 1e3);
            check(fine < coarse && std::fabs(a.freqMhz - want1) <= fine + 2 * hzPerPx / 1e6, b);
            check(viewStill, "fine: the view did not pan");
            break;
        case 5: check(std::fabs(a.freqMhz - f0) < 1e-9, "pan setting: the frequency stayed"); check(viewPanned, "pan setting: a left drag panned"); break;
        case 6: snprintf(b, sizeof b, "pan setting: a click tuned (%.5f, want %.5f)", a.freqMhz, want0); check(std::fabs(a.freqMhz - want0) <= std::max(0.001, 2 * hzPerPx / 1e6), b); break;
        case 7:
            check(std::fabs(a.freqMhz - (f0 + g.fx1 * s0)) <= std::max(0.001, 2 * hzPerPx / 1e6),
                  "pan setting: dragging the band moved its frequency");
            check(viewStill, "pan setting: dragging the band did not pan the view");
            break;
    }
    if (fails != failsBefore) {   // what the input looked like, for a failure seen only on a CI runner
        const ImGuiContext& gc = *ImGui::GetCurrentContext();
        printf("  state: down %d%d%d, popup %d, hovered window '%s', active id %u, view %.6f..%.6f (was %.6f..%.6f), mouse %.0f,%.0f, spectrum %.0f,%.0f %.0fx%.0f\n",
               io.MouseDown[0], io.MouseDown[1], io.MouseDown[2], ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel),
               gc.HoveredWindow ? gc.HoveredWindow->Name : "-", (unsigned)gc.ActiveId, pv().lo, pv().hi, lo0, hi0, io.MousePos.x, io.MousePos.y,
               gSpecRect.mn.x, gSpecRect.mn.y, gSpecRect.sz.x, gSpecRect.sz.y);
    }
    gi++; t = 0;
    return -1;
}

// the line over the spectrum: the span in view, the width of one bin, the strongest signal in view and what is under the mouse
void plotInfoLine(App& a, float foldW) {
    const kit::Tokens& k = kit::tokens();
    const float h = std::floor(kit::px(k.headerH)), w = ImGui::GetContentRegionAvail().x;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), kit::u32(k.bg1));
    dl->AddLine(ImVec2(p.x, p.y + h - 1), ImVec2(p.x + w, p.y + h - 1), kit::u32(k.border), 1.f);
    ImFont* mono = typo::fonts().mono ? typo::fonts().mono : a.mono;
    const float fs = ImGui::GetFontSize(), y = p.y + (h - fs) * 0.5f, right = p.x + w - foldW - 8 * gUi;
    const auto width = [&](const char* t) { return mono->CalcTextSizeA(fs, FLT_MAX, 0.f, t).x; };
    char t[4][64] = {};
    const double fsM = sampleRateMhz(a), lo = radioCenterMhz(a) - fsM / 2;
    const std::vector<float>& db = a.spec.dbfs;
    const double span = pv().hi > pv().lo ? pv().hi - pv().lo : fsM;
    if (span >= 1) snprintf(t[0], sizeof t[0], "span %.3f MHz", span); else snprintf(t[0], sizeof t[0], "span %.2f kHz", span * 1e3);
    if (fsM > 0 && !db.empty()) {
        const double hz = fsM * 1e6 / (double)db.size();
        if (hz >= 1000) snprintf(t[1], sizeof t[1], "RBW %.2f kHz", hz / 1e3); else snprintf(t[1], sizeof t[1], "RBW %.0f Hz", hz);
        // the strongest bin in view, looked up four times a second (a long FFT has a quarter of a million bins)
        static double at = -1, peakMhz = 0; static float peakDb = 0; static const void* owner = nullptr;
        if (owner != &a || ImGui::GetTime() - at > 0.25) {
            owner = &a; at = ImGui::GetTime();
            const double n = (double)db.size();
            const size_t i0 = (size_t)std::clamp((pv().lo - lo) / fsM * n, 0.0, n - 1), i1 = (size_t)std::clamp((pv().hi - lo) / fsM * n, (double)i0 + 1, n);
            const size_t best = (size_t)(std::max_element(db.begin() + (long)i0, db.begin() + (long)i1) - db.begin());
            peakDb = db[best]; peakMhz = lo + ((double)best + 0.5) / n * fsM;
        }
        if (a.engine.running()) snprintf(t[2], sizeof t[2], "peak %.4f MHz %.1f dBFS", peakMhz, peakDb);
        const ImVec2 m = ImGui::GetIO().MousePos;   // the plots fill the pane under this line
        const float plotW = w;
        if (span > 0 && plotW > 60 && m.x >= p.x && m.x < p.x + plotW && m.y > p.y + h && ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows | ImGuiHoveredFlags_AllowWhenBlockedByActiveItem)) {
            const double f = pv().lo + (m.x - p.x) / plotW * span;
            const long i = (long)std::floor((f - lo) / fsM * (double)db.size());
            if (i >= 0 && i < (long)db.size()) snprintf(t[3], sizeof t[3], "cursor %.4f MHz %.1f dBFS", f, db[(size_t)i]);
        }
    }
    float x = p.x + 8 * gUi;
    for (int i = 0; i < 3; i++) {
        if (!t[i][0] || x + width(t[i]) > right) break;
        dl->AddText(mono, fs, ImVec2(x, y), kit::u32(k.textDim), t[i]);
        x += width(t[i]) + 18 * gUi;
    }
    if (t[3][0] && right - width(t[3]) > x) dl->AddText(mono, fs, ImVec2(right - width(t[3]), y), kit::u32(k.text), t[3]);
    ImGui::Dummy(ImVec2(w, h));
}
