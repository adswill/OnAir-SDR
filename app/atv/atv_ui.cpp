// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Analog TV screens: the picture with a line scope, the status lamps, the vertical-interval and level panels, the receiver readouts and the options
// of the test signal. The receiver (AtvReceiver) makes the pictures; the telemetry carries the waveforms and the numbers.
#include "app.h"
#include "ui/ui_common.h"
#include "dect2/atv/atv_aspect.h"
#include "dect2/atv/atv_enhance.h"
#include "dect2/atv/atv_nbtv.h"
#include "dect2/atv/atv_nbtv_sound.h"
#include "dect2/atv/atv_ghost.h"
#include "panels/enhance_ui.h"
#include "ui/video_adjust.h"
#include "dect2/atv/atv_std.h"
#include "dect2/atv/atv_synth_follow.h"
#include "state/per_rx.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <vector>

namespace {

struct VEnhResult { std::vector<uint8_t> rgba; int w = 0, h = 0; std::shared_ptr<const AtvFrame> src; };

struct State {
    bool loaded = false; PerRx<bool> wasRunning{false};
    gfx::Image* img = nullptr;                  // the picture as a texture
    vadj::Control adjust;                       // display brightness and contrast (#239)
    enhui::LiveTex enh;                         // the Enhance control on the frame grab (worked on the newest frame when the last is done)
    int imgW = 0, imgH = 0;
    uint64_t frameSeq = 0;
    std::shared_ptr<const AtvFrame> frame;      // the last picture (for the caption)
    int deint = 0;                              // 0 weave, 1 bob
    int letterbox = 0;                          // 0 automatic (16:9 fills the window, 4:3 keeps bars), 1 on, 2 off (atvPictureRect)
    int aspect[4] = {0, 0, 0, 0};               // picture format per modulation (AM, FM video, NBTV on AM, NBTV on FM): 0 Auto, 1 4:3, 2 16:9 (atv_aspect.h)
    int sysHint = -1, colHint = -1;             // -1 automatic
    bool colourOn = true;
    bool comb3d = false; PerRx<bool> pushedComb3d{false};
    bool palplus = true; PerRx<bool> pushedPalplus{false};
    float saturation = 1.f, hue = 0.f;
    int detector = 0;                           // 0 automatic, 1 envelope only
    bool snow = false;                          // show the noise of an empty channel instead of nothing (kept in the settings)
    int soundSys = 0;                           // 0 automatic (NICAM, A2), 1 FM / AM sound carrier only
    int dualCh = 0;                             // two-language sound: 0 first, 1 second
    bool sndGate = false;                       // FM sound noise gate (off: it can mute speech at weak signals)
    PerRx<int> pushedSndGate{-1};
    bool sndPll = false;                        // FM sound: phase-locked loop demodulator (off: the discriminator)
    PerRx<int> pushedSndPll{-1};
    int fmSnd = -1; PerRx<int> pushedFmSnd{-9};           // FM video: the sound subcarrier in kHz, -1 found by itself, 0 off
    int fmEmph = 0; PerRx<int> pushedFmEmph{-1};          // FM video: pre-emphasis 0 automatic, 1 625 lines, 2 525 lines, 3 none
    int denoise = -1;                           // temporal noise reduction: -1 automatic (slows the drawing of a still picture), 0 off, 1 light, 2 medium, 3 strong
    PerRx<int> pushedDenoise{-9};
    PerRx<int> pushedSnow{-1}, pushedSoundSys{-1}, pushedDualCh{-1};
    PerRx<std::string> pushedRasterSnd;                // its sound carrier
    PerRx<std::string> pushedRaster;                   // any raster: the settings last sent (atvRasterFormat / Opts / Manual as text)
    bool rasterPopup = false;
    PerRx<int> pushedDeint{-1}, pushedSys{-2}, pushedCol{-2}, pushedDet{-1}, pushedMod{-1}, pushedLines{-1};
    PerRx<float> pushedFps{-1.f};
    PerRx<bool> pushedColourOn{true};
    PerRx<float> pushedSat{-1.f}, pushedHue{-999.f};
    PerRx<float> pushedVol{-1.f};
    PerRx<bool> pushedMute{false};
    // the video enhancer (atv_enhance.h): runs on a worker so the picture thread never waits for it
    int vLevel = 1;                             // 0 off, 1 light, 2 full
    int vSize = 0;                              // 0 as received, 1 720p, 2 1080p
    float vTemporal = 1.f, vSpatial = 1.f, vChroma = 1.f, vSharpen = 1.f;   // Advanced
    bool vAdvanced = false, vSquare = false, vReset = false;
    bool vDeint = false;                        // Advanced: adaptive deinterlace of the enhancer (atv_deint.h)
    bool vMc = true;                            // Advanced: motion-compensated denoise on weak signals (atv_enhance_mc.h)
    float vNoiseSharp = 1.f;                    // Advanced: noise-aware sharpening (atv_sharpen.h), fades out with the noise
    dect2::AtvEnhancer venh;                   // used by the worker only while vJob is running
    std::future<VEnhResult> vJob;
    std::atomic<double> vMs{0};                             // the last picture's time on the worker
    int lastSys = 0;
};
State S;

// engine standard 9 is analog TV
bool live(const App& a) { return a.rx.standard == 9; }

void loadState() {
    modeset::Load once(S.loaded);
    if (!once) return;
    S.deint = (int)plat::prefs().getI("atvDeint", 0) == 1 ? 1 : 0;
    S.sysHint = (int)std::clamp(plat::prefs().getI("atvSys", -1), -1L, (long)kAtvSysCount - 1);
    S.colHint = (int)std::clamp(plat::prefs().getI("atvColSys", -1), -1L, 3L);
    S.colourOn = plat::prefs().getB("atvColour", true);
    S.comb3d = plat::prefs().getB("atvComb3d", false);
    S.detector = plat::prefs().getB("atvEnvelope", false) ? 1 : 0;
    S.saturation = (float)std::clamp(plat::prefs().getD("atvSat", 1.0), 0.0, 2.0);
    S.hue = (float)std::clamp(plat::prefs().getD("atvTint", 0.0), -30.0, 30.0);
    S.soundSys = (int)std::clamp(plat::prefs().getI("atvSoundSys", 0), 0L, 1L);
    S.snow = plat::prefs().getI("atvSnow", 0) != 0;
    S.palplus = plat::prefs().getI("atvPalPlus", 1) != 0;
    S.vLevel = (int)std::clamp(plat::prefs().getI("atvVEnh", 1), 0L, 2L);
    S.vSize = (int)std::clamp(plat::prefs().getI("atvVEnhSize", 0), 0L, 2L);
    S.vTemporal = (float)std::clamp(plat::prefs().getI("atvVEnhT", 100), 0L, 200L) / 100.f;
    S.vSpatial = (float)std::clamp(plat::prefs().getI("atvVEnhS", 100), 0L, 200L) / 100.f;
    S.vChroma = (float)std::clamp(plat::prefs().getI("atvVEnhC", 100), 0L, 200L) / 100.f;
    S.vSharpen = (float)std::clamp(plat::prefs().getI("atvVEnhH", 100), 0L, 200L) / 100.f;
    S.vDeint = plat::prefs().getI("atvVEnhD", 0) != 0;
    S.vMc = plat::prefs().getI("atvVEnhM", 1) != 0;
    S.vNoiseSharp = (float)std::clamp(plat::prefs().getI("atvVEnhN", 100), 0L, 200L) / 100.f;
    S.denoise = (int)std::clamp(plat::prefs().getI("atvDenoise", -1), -1L, 3L);
    S.letterbox = (int)std::clamp(plat::prefs().getI("atvLetterbox", 0), 0L, 2L);
    S.aspect[0] = (int)std::clamp(plat::prefs().getI("atvAspect0", 0), 0L, 2L);
    S.aspect[1] = (int)std::clamp(plat::prefs().getI("atvAspect1", 0), 0L, 2L);
    S.aspect[2] = (int)std::clamp(plat::prefs().getI("atvAspect2", 0), 0L, 2L);
    S.aspect[3] = (int)std::clamp(plat::prefs().getI("atvAspect3", 0), 0L, 2L);
    S.dualCh = (int)plat::prefs().getI("atvDualCh", 0) == 1 ? 1 : 0;
    S.sndGate = plat::prefs().getI("atvSndGate", 0) != 0;
    S.sndPll = plat::prefs().getI("atvSndPll", 0) != 0;
    S.fmSnd = (int)std::clamp(plat::prefs().getI("atvFmSnd", -1), -1L, 10000L);
    S.fmEmph = (int)std::clamp(plat::prefs().getI("atvFmEmph", 0), 0L, 3L);
}

const ImVec4 kDim(0.62f, 0.65f, 0.68f, 1);

// name and colour system hints, in the order of AtvSys and AtvColourKind
const char* const kSysNames[] = {"B (7 MHz)", "G (8 MHz)", "I", "D/K", "M", "N", "A (405 lines)", "C", "E (819 lines)", "H", "K'", "L", "L' (band I)",
                                 "525 lines, PAL-60 / NTSC 4.43", "441 lines, Germany", "441 lines, France", "455 lines, France", "375 lines, Germany",
                                 "441 lines, USA", "343 lines, USA", "343 lines, Moscow", "567 lines, Philips"};
static_assert(sizeof(kSysNames) / sizeof(kSysNames[0]) == kAtvSysCount, "a name for every system");
const char* const kColNames[] = {"mono", "PAL", "NTSC", "SECAM"};

void pushControls(App& a) {
    AtvReceiver& rx = a.engine.atv();
    if (S.pushedDeint != S.deint) { rx.setDeinterlace(S.deint); S.pushedDeint = S.deint; }
    if (S.pushedSys != S.sysHint || S.pushedCol != S.colHint) { rx.setStandard(S.sysHint, S.colHint); S.pushedSys = S.sysHint; S.pushedCol = S.colHint; }
    if (S.pushedColourOn != S.colourOn) { rx.setColour(S.colourOn); S.pushedColourOn = S.colourOn; }
    if (S.pushedPalplus != S.palplus) { rx.setPalPlus(S.palplus); S.pushedPalplus = S.palplus; }
    if (S.pushedComb3d != S.comb3d) { rx.setComb3d(S.comb3d); S.pushedComb3d = S.comb3d; }
    if (S.pushedSat != S.saturation) { rx.setSaturation(S.saturation); S.pushedSat = S.saturation; }
    if (S.pushedHue != S.hue) { rx.setHue(S.hue); S.pushedHue = S.hue; }
    if (S.pushedDet != S.detector) { rx.setDetector(S.detector); S.pushedDet = S.detector; }
    if (S.pushedDenoise != S.denoise) { rx.setNoiseReduction(S.denoise); S.pushedDenoise = S.denoise; }
    if (S.pushedSnow != (int)S.snow) { rx.setShowSnow(S.snow); S.pushedSnow = (int)S.snow; }
    if (S.pushedSoundSys != S.soundSys) { rx.setSoundSystem(S.soundSys); S.pushedSoundSys = S.soundSys; }
    if (S.pushedSndGate != (int)S.sndGate) { rx.setSoundGate(S.sndGate); S.pushedSndGate = (int)S.sndGate; }
    if (S.pushedSndPll != (int)S.sndPll) { rx.setSoundPll(S.sndPll); S.pushedSndPll = (int)S.sndPll; }
    if (S.pushedFmSnd != S.fmSnd) { rx.setFmSound(S.fmSnd); S.pushedFmSnd = S.fmSnd; }
    if (S.pushedFmEmph != S.fmEmph) { rx.setFmEmphasis(S.fmEmph); S.pushedFmEmph = S.fmEmph; }
    if (S.pushedDualCh != S.dualCh) { rx.setDualSound(S.dualCh); S.pushedDualCh = S.dualCh; }
    {   // NBTV and any raster: the format, the radio and the settings by hand, sent when one of them changes
        const NbtvFormat f = atvRasterFormat(a);
        const NbtvRadioOpts o = atvRasterOpts(a);
        const NbtvManual m = atvRasterManual(a);
        const NbtvSoundRxOpts sn = atvRasterSound(a);
        char ks[96];
        snprintf(ks, sizeof ks, "%d %.1f %.1f %.1f", sn.mode, sn.offsetHz, sn.audioBwHz, sn.devHz);
        if (S.pushedRasterSnd != ks) { rx.setNbtvSound(sn); S.pushedRasterSnd = ks; }
        char k[320];
        snprintf(k, sizeof k, "%d %.4f %d %.4f %.4f %.4f|%d %.1f %.1f %.1f %.1f|%d %d %d %.3f %.1f %d %d %d", f.lines, f.frameHz, (int)f.vertical, f.aspect, f.syncFrac, f.blackLevel,
                 o.mod, o.devHz, o.bfoHz, o.inBandHz, o.oppBandHz, (int)m.hSync, (int)m.vSync, m.polarity, m.syncLevel, m.lineTrimPpm, (int)m.halfFrames, m.colour, (int)o.follow);
        if (S.pushedRaster != k) {
            rx.setRaster(f.syncFrac * 100, f.blackLevel * 100, f.aspect);
            rx.setNbtv(f.lines, f.frameHz, o.devHz / 1e3, f.vertical);
            rx.setNbtvRadio(o);
            rx.setNbtvManual(m);
            S.pushedRaster = k; S.pushedLines = f.lines; S.pushedFps = (float)f.frameHz;
        }
    }
    const int mod = a.atvNbtv ? 1 + a.atvNbtv : a.atvFm ? 1 : 0;
    if (S.pushedMod != mod) { rx.setModulation(mod); S.pushedMod = mod; }
}

// the sound controls are shared with the other modes: push them to the receiver when they change or it starts
void tick(App& a) {
    loadState();
    const bool run = a.engine.running();
    if (run) {
        if (!S.wasRunning) {   // a new run: send everything again
            S.pushedDeint = -1; S.pushedSys = -2; S.pushedCol = -2; S.pushedDet = -1; S.pushedMod = -1; S.pushedSat = -1.f; S.pushedHue = -999.f; S.pushedVol = -1.f;
            S.pushedLines = -1; S.pushedFps = -1.f; S.pushedRaster = ""; S.pushedRasterSnd = ""; S.pushedSnow = S.pushedSoundSys = S.pushedDualCh = S.pushedSndGate = S.pushedSndPll = S.pushedFmEmph = -1; S.pushedDenoise = S.pushedFmSnd = -9;
            S.pushedColourOn = !S.colourOn;
            S.pushedComb3d = !S.comb3d; S.pushedPalplus = !S.palplus;
        }
        pushControls(a);
        if (a.volume != S.pushedVol || a.muted != S.pushedMute) {
            a.engine.atv().setVolume(a.volume);
            a.engine.atv().setMuted(a.muted);
            S.pushedVol = a.volume; S.pushedMute = a.muted;
        }
    }
    S.wasRunning = run;
}

// ---------------------------------------------------------------- drawing helpers

std::string num(bool has, const char* fmt, double v) { if (!has) return "-"; char b[40]; snprintf(b, sizeof b, fmt, v); return b; }

void kv(const App& a, const char* k, const std::string& v, float col = 130) {
    ImGui::TextDisabled("%s", tr(k)); kvColumn(col * gUi);   // a narrow pane: the column moves left and the value wraps
    ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(tr(v.c_str())); ImGui::PopTextWrapPos(); ImGui::PopFont();
}

struct Grid { float v; const char* label; };

// A trace on a dark plate with level lines. xTicks: labels along the bottom at the given fractions of the width.
void scope(const char* id, ImVec2 size, const std::vector<float>& w, float lo, float hi, std::initializer_list<Grid> hLines,
           std::initializer_list<Grid> xTicks, ImU32 col) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton(id, size);
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->AddRectFilled(p0, p1, IM_COL32(8, 9, 10, 255));
    float labW = 34 * gUi;   // room for the widest level label
    for (const Grid& g : hLines) labW = std::max(labW, ImGui::CalcTextSize(g.label).x + 6 * gUi);
    const float labH = ImGui::GetTextLineHeight() + 2;
    const ImVec2 a0(p0.x + labW, p0.y + 4 * gUi), a1(p1.x - 6 * gUi, p1.y - labH);   // the area of the trace
    if (a1.x - a0.x < 20 || a1.y - a0.y < 20) return;
    auto Y = [&](float v) { return a1.y - (v - lo) / (hi - lo) * (a1.y - a0.y); };
    const ImU32 grid = IM_COL32(48, 52, 54, 255), txt = IM_COL32(120, 124, 128, 255);
    float lastY = -FLT_MAX;   // a small scope: a label that would touch the one before it is left out (the grid line stays)
    for (const Grid& g : hLines) {
        const float y = Y(g.v);
        dl->AddLine(ImVec2(a0.x, y), ImVec2(a1.x, y), grid);
        if (std::fabs(y - lastY) < ImGui::GetTextLineHeight()) continue;
        dl->AddText(ImVec2(p0.x + 3 * gUi, y - ImGui::GetTextLineHeight() * 0.5f), txt, g.label);
        lastY = y;
    }
    float lastX = -FLT_MAX;
    for (const Grid& g : xTicks) {
        const float x = a0.x + g.v * (a1.x - a0.x);
        dl->AddLine(ImVec2(x, a0.y), ImVec2(x, a1.y), grid);
        const float tw = ImGui::CalcTextSize(g.label).x, lx = std::min(x - tw * 0.5f, a1.x - tw);
        if (lx < lastX + 4 * gUi) continue;
        dl->AddText(ImVec2(lx, a1.y + 1), txt, g.label);
        lastX = lx + tw;
    }
    if (w.size() < 2) return;
    dl->PushClipRect(a0, a1, true);
    std::vector<ImVec2> pts(w.size());
    for (size_t i = 0; i < w.size(); i++) pts[i] = ImVec2(a0.x + (float)i / (float)(w.size() - 1) * (a1.x - a0.x), Y(std::max(lo, std::min(hi, w[i]))));
    dl->AddPolyline(pts.data(), (int)pts.size(), col, 0, 1.4f);
    dl->PopClipRect();
}

const ImU32 kTrace = IM_COL32(140, 230, 160, 255);

void lineScope(const App& a, ImVec2 size, bool on) {
    const AtvTelemetry& t = a.rx.atv;
    const double us = on && t.lineHz > 1000 ? 1e6 / t.lineHz : 64.0;
    char b1[16], b2[16], b3[16], b4[16];
    snprintf(b1, sizeof b1, "%.0f us", us * 0.25); snprintf(b2, sizeof b2, "%.0f us", us * 0.5); snprintf(b3, sizeof b3, "%.0f us", us * 0.75); snprintf(b4, sizeof b4, "%.0f us", us);
    static const std::vector<float> none;
    scope("##line", size, on ? t.lineWave : none, -0.55f, 1.2f, {{1.f, "white"}, {0.f, "black"}, {-0.43f, "sync"}}, {{0.25f, b1}, {0.5f, b2}, {0.75f, b3}, {1.f, b4}}, kTrace);
}

void vbiScope(const App& a, ImVec2 size, bool on) {
    static const std::vector<float> none;
    scope("##vbi", size, on ? a.rx.atv.vbiWave : none, -0.55f, 1.2f, {{1.f, "white"}, {0.f, "black"}, {-0.43f, "sync"}},
          {{0.f, "0"}, {1.f / 3, "5 lines"}, {2.f / 3, "10 lines"}, {1.f, "15"}}, kTrace);
}

// the spectrum around the vision carrier, dB relative to the strongest part
void spectrumScope(const App& a, ImVec2 size, bool on) {
    const AtvTelemetry& t = a.rx.atv;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##aspec", size);
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->AddRectFilled(p0, p1, IM_COL32(8, 9, 10, 255));
    const float labW = 34 * gUi, labH = ImGui::GetTextLineHeight() + 2;
    const ImVec2 a0(p0.x + labW, p0.y + 4 * gUi), a1(p1.x - 6 * gUi, p1.y - labH);
    if (a1.x - a0.x < 20 || a1.y - a0.y < 20) return;
    const float f0 = t.specLoMhz, f1 = t.specHiMhz;
    const ImU32 grid = IM_COL32(48, 52, 54, 255), txt = IM_COL32(120, 124, 128, 255);
    float top = -10, bot = -80;
    if (on && !t.specDb.empty()) { float mx = -200; for (float v : t.specDb) mx = std::max(mx, v); top = std::ceil(mx / 10.f) * 10.f; bot = top - 70.f; }
    auto X = [&](double mhz) { return a0.x + (float)((mhz - f0) / (f1 - f0)) * (a1.x - a0.x); };
    auto Y = [&](float v) { return a1.y - (v - bot) / (top - bot) * (a1.y - a0.y); };
    float lastY = FLT_MAX, lastX = -FLT_MAX;   // a small plot: labels that would touch the one before are left out (the grid lines stay)
    for (float d = bot; d <= top + 0.1f; d += 10.f) {
        dl->AddLine(ImVec2(a0.x, Y(d)), ImVec2(a1.x, Y(d)), grid);
        if (lastY - Y(d) < ImGui::GetTextLineHeight()) continue;
        char b[16]; snprintf(b, sizeof b, "%.0f", d);
        dl->AddText(ImVec2(p0.x + 3 * gUi, Y(d) - ImGui::GetTextLineHeight() * 0.5f), txt, b);
        lastY = Y(d);
    }
    for (int m = (int)std::ceil(f0); m <= (int)std::floor(f1); m++) {
        const float x = X(m);
        dl->AddLine(ImVec2(x, a0.y), ImVec2(x, a1.y), grid);
        char b[16]; snprintf(b, sizeof b, "%+d", m);
        const float tw = ImGui::CalcTextSize(b).x;
        if (x - tw * 0.5f < lastX + 4 * gUi) continue;
        dl->AddText(ImVec2(x - tw * 0.5f, a1.y + 1), txt, b);
        lastX = x + tw * 0.5f;
    }
    if (!on || t.specDb.size() < 2) return;
    dl->PushClipRect(a0, a1, true);
    if (t.state > 0) {
        dl->AddLine(ImVec2(X(0), a0.y), ImVec2(X(0), a1.y), IM_COL32(200, 160, 70, 140));   // the vision carrier
        if (t.soundHz != 0 && t.soundSpacingMhz > 0) dl->AddLine(ImVec2(X(t.soundSpacingMhz), a0.y), ImVec2(X(t.soundSpacingMhz), a1.y), IM_COL32(110, 170, 220, 140));
    }
    std::vector<ImVec2> pts(t.specDb.size());
    for (size_t i = 0; i < pts.size(); i++) pts[i] = ImVec2(a0.x + (float)i / (float)(pts.size() - 1) * (a1.x - a0.x), Y(std::max(bot, std::min(top, t.specDb[i]))));
    dl->AddPolyline(pts.data(), (int)pts.size(), kTrace, 0, 1.4f);
    dl->PopClipRect();
}

// ---------------------------------------------------------------- the picture

// the picture goes to the texture (at its own size, or the enhanced size); the enhancer works on a worker thread on the newest picture
void showPixels(std::vector<uint32_t>& px, int w, int h, const std::shared_ptr<const AtvFrame>& f) {
    if (!S.img || S.imgW != w || S.imgH != h) {
        delete S.img;
        S.img = gGfx->createImage(w, h, 0xFF000000u);
        S.imgW = w; S.imgH = h;
    }
    S.adjust.load("atv");
    dect2::video::apply(px.data(), px.size(), S.adjust.adj);   // display only: the frame itself is not changed
    S.img->update(0, 0, w, h, px.data());
    S.enh.e.setSource("Analog TV frame");
    if (S.enh.e.on()) S.enh.feed(px.data(), w, h, false);
    S.frame = f;
}

void uploadFrame(App& a) {
    if (!live(a) || !gGfx) return;
    const bool venh = S.vLevel > 0;
    if (S.vJob.valid()) {   // a finished enhancement is shown; nothing is waited for
        if (S.vJob.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
        VEnhResult r = S.vJob.get();
        if (venh && r.src && r.rgba.size() >= (size_t)r.w * r.h * 4 && r.w > 0 && r.h > 0) {
            std::vector<uint32_t> px((size_t)r.w * r.h);
            memcpy(px.data(), r.rgba.data(), px.size() * 4);
            S.vSquare = r.w != r.src->width || r.h != r.src->height;
            showPixels(px, r.w, r.h, r.src);
        }
    }
    auto f = a.engine.atv().frame(S.frameSeq);
    if (!f || f->width <= 0 || f->height <= 0 || f->rgba.size() < (size_t)f->width * f->height * 4) return;
    if (!venh || f->untuned) {   // off (or the snow of an empty channel): the picture as it is
        S.vSquare = false; S.vReset = true;
        std::vector<uint32_t> px((size_t)f->width * f->height);
        memcpy(px.data(), f->rgba.data(), px.size() * 4);
        showPixels(px, f->width, f->height, f);
        return;
    }
    dect2::AtvEnhParams p;
    p.level = S.vLevel == 2 ? dect2::AtvEnhLevel::Full : dect2::AtvEnhLevel::Light;
    p.outHeight = S.vSize == 1 ? 720 : S.vSize == 2 ? 1080 : 0;
    const int mod = a.rx.atv.modulation;
    p.displayAspect = (mod >= 0 && mod <= 1) ? dect2::atvDisplayAspect(S.aspect[mod], a.rx.atv.wssText) : (double)f->width / f->height;
    p.temporal = S.vTemporal; p.spatial = S.vSpatial; p.chroma = S.vChroma; p.sharpen = S.vSharpen;
    p.deint = S.vDeint ? 1 : 0;
    p.mcDenoise = S.vMc ? 1 : 0;
    p.noiseSharpen = S.vNoiseSharp;
    p.keepParity = f->field & 1;
    if (S.vReset) { S.venh.reset(); S.vReset = false; }
    S.vJob = std::async(std::launch::async, [f, p]() {
        VEnhResult r;
        const auto t0 = std::chrono::steady_clock::now();
        if (!S.venh.process(f->rgba.data(), f->width, f->height, p, r.rgba, r.w, r.h)) { r.rgba = f->rgba; r.w = f->width; r.h = f->height; }
        S.vMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        r.src = f;
        return r;
    });
}

// The aspect the picture is shown with: the setting of the modulation, Auto from the WSS of line 23 (anamorphic 16:9). The NBTV pictures have their own shape.
float pictureAspect(const App& a) {
    const float own = S.img && S.imgH > 0 ? (float)S.imgW / S.imgH : 4.f / 3.f;
    if (S.vSquare) return own;   // the video enhancer made square pixels at the right shape (atv_enhance.h)
    const int mod = a.rx.atv.modulation;
    if (mod < 0 || mod > 1 || !live(a)) return own;
    return (float)dect2::atvDisplayAspect(S.aspect[mod], a.rx.atv.wssText);
}

void picture(App& a, ImVec2 box) {
    const bool on = live(a);
    const AtvTelemetry& t = a.rx.atv;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##atvpic", box);
    dl->AddRectFilled(p0, ImVec2(p0.x + box.x, p0.y + box.y), IM_COL32(0, 0, 0, 255));
    const float ar = pictureAspect(a);
    const dect2::AtvRect pr = dect2::atvPictureRect(ar, box.x, box.y, S.letterbox);
    const ImVec2 q0(p0.x + (float)pr.x, p0.y + (float)pr.y), q1(q0.x + (float)pr.w, q0.y + (float)pr.h);
    if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0) && S.img && S.frame) { a.videoOnly = true; if (!glfwGetWindowMonitor(gWindow)) toggleFullscreen(); }   // double-click: full screen (#326)
    if (ImGui::IsItemHovered() && S.img && S.frame) ImGui::SetTooltip("%s", tr("Double-click (or press F) for full screen, Esc to leave"));
    if (S.img && S.frame) {
        dl->AddImage(S.enh.texture(S.img)->texture(), q0, q1);
        if ((!on || t.state != 2) && !S.frame->untuned) dl->AddRectFilled(q0, q1, IM_COL32(0, 0, 0, 150));   // an old picture
    }
    const char* msg = nullptr;
    if (!a.engine.running()) msg = "stopped";
    else if (!on) msg = "starting";
    else if (t.state == 0) msg = "no signal";
    else if (t.state == 1) msg = "carrier found, waiting for sync";
    else if (!S.frame) msg = "waiting for a picture";
    if (msg && S.img && S.frame && S.frame->untuned && on && t.state != 2) {   // the snow is on show: the words go small in a corner
        dl->AddText(ImVec2(q0.x + 6 * gUi, q1.y - ImGui::GetTextLineHeight() - 4 * gUi), IM_COL32(230, 232, 235, 255), msg);
    } else if (msg) {
        const ImVec2 ts = ImGui::CalcTextSize(msg);
        dl->AddText(ImVec2(p0.x + (box.x - ts.x) * 0.5f, p0.y + (box.y - ts.y) * 0.5f), IM_COL32(170, 174, 178, 255), msg);
    }
}

std::string caption(const App& a) {
    const AtvTelemetry& t = a.rx.atv;
    if (!live(a) || t.system.empty()) return a.engine.running() ? "no standard found yet" : "stopped";
    char b[200];
    const double fr = S.frame ? S.frame->fieldRate : t.fieldHz;
    snprintf(b, sizeof b, "%s   %s   %.2f fields/s   %s", t.system.c_str(), t.colour ? (t.colourSystem.empty() ? "colour" : t.colourSystem.c_str()) : t.colourKiller ? "colour killed" : "monochrome", fr,
             S.deint == 1 ? "bob" : "weave");
    return b;
}

void tab(App& a) {
    loadState();
    uploadFrame(a);
    const bool on = live(a);
    const AtvTelemetry& t = a.rx.atv;
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    // caption row: what it is, and the field mode
    ImGui::AlignTextToFramePadding();
    {   // the caption gives way to the two buttons on the right: cut short with "..." in a narrow tab (whole on hover)
        const float pillsX = W - 150 * gUi, x0 = ImGui::GetCursorPosX();
        ImGui::PushFont(a.mono, 0);
        const std::string cap = caption(a), shown = ellipsize(cap, std::max(40 * gUi, pillsX - x0 - 12 * gUi));
        ImGui::TextUnformatted(tr(shown.c_str()));
        ImGui::PopFont();
        if (shown != cap && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(cap.c_str()));
    }
    ImGui::SameLine(std::max(ImGui::GetCursorPosX() + 20 * gUi, W - 150 * gUi));
    if (pillButton("Weave", S.deint == 0)) { S.deint = 0; plat::prefs().setI("atvDeint", 0); savePrefs(a); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Both fields woven into one picture: sharp, but moving edges show combing."));
    ImGui::SameLine(0, 4 * gUi);
    if (pillButton("Bob", S.deint == 1)) { S.deint = 1; plat::prefs().setI("atvDeint", 1); savePrefs(a); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("One field at a time, lines doubled: no combing, half the vertical detail."));
    {   // the video enhancer: one switch with a level and an output size; the sliders only under Advanced
        static const char* kLv[] = {"Off", "Light", "Full"};
        static const char* kSz[] = {"As received", "720p", "1080p"};
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(tr("Enhance video"));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(90 * gUi);
        if (ImGui::BeginCombo("##atvvlv", kLv[S.vLevel])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(kLv[i], S.vLevel == i)) { S.vLevel = i; plat::prefs().setI("atvVEnh", i); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Light: less noise, cheap. Full: also repairs combing, cleans colour edges, sharpens. Works live and on recordings."));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(110 * gUi);
        if (ImGui::BeginCombo("##atvvsz", kSz[S.vSize])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(kSz[i], S.vSize == i)) { S.vSize = i; plat::prefs().setI("atvVEnhSize", i); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Picture size: square pixels at 720 or 1080 lines, in the shape the picture has (4:3 or 16:9)."));
        if (S.vLevel > 0 && S.vMs > 0) { ImGui::SameLine(); ImGui::TextDisabled("%.0f ms", (double)S.vMs); }
        sameLineIf(ImGui::CalcTextSize(S.vAdvanced ? "Advanced <" : "Advanced >").x + 2 * ImGui::GetStyle().FramePadding.x);
        if (ImGui::SmallButton(S.vAdvanced ? "Advanced <" : "Advanced >")) S.vAdvanced = !S.vAdvanced;
        if (S.vAdvanced && S.vLevel > 0) {
            auto sl = [](const char* label, const char* key, float& v, const char* tip) {
                ImGui::SetNextItemWidth(120 * gUi);
                if (ImGui::SliderFloat(label, &v, 0.f, 2.f, "%.2f")) plat::prefs().setI(key, (long)std::lround(v * 100));
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip));
            };
            sl("noise (time)##vt", "atvVEnhT", S.vTemporal, "How much earlier pictures are blended in where nothing moves. 1 = the level's setting, 0 = off.");
            sl("noise (space)##vs", "atvVEnhS", S.vSpatial, "Edge-preserving smoothing inside one picture (Full). 0 = off.");
            sl("colour edges##vc", "atvVEnhC", S.vChroma, "Pulls the colour back to the brightness edges (Full). 0 = off.");
            sl("sharpness##vh", "atvVEnhH", S.vSharpen, "Sharpening with noise coring and no ringing (Full). 0 = off.");
            sl("quiet sharpen##vn", "atvVEnhN", S.vNoiseSharp, tr("Extra sharpening that fades out as the noise rises and stops above a limit, so noise is not sharpened (Full). 0 = off."));
            if (ImGui::Checkbox(tr("Adaptive deinterlace##vdeint"), &S.vDeint)) plat::prefs().setI("atvVEnhD", S.vDeint ? 1 : 0);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Still parts keep the full picture; moving parts get their missing lines interpolated, so no combing."));
            if (ImGui::Checkbox(tr("Motion denoise##vmc"), &S.vMc)) plat::prefs().setI("atvVEnhM", S.vMc ? 1 : 0);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Less noise on weak signals: earlier pictures are blended in along the motion, so moving edges stay sharp. Off for strong signals."));
        }
    }
    S.enh.e.setSource("Analog TV frame");
    S.enh.controls("atvenh");
    stageSwitch(a);
    const float rest = ImGui::GetContentRegionAvail().y;
    const bool above = stageActive();                     // the picture is above the spectrum: the whole tab is for the scope and the values
    const bool side = above || W - rest * 4.f / 3.f > 300 * gUi;   // wide window: the scope goes beside the picture
    if (side) {
        const float sw = above ? W : std::min(W * 0.4f, std::max(300.f * gUi, W - rest * 4.f / 3.f - 8 * gUi));
        if (!above) { picture(a, ImVec2(W - sw - 8 * gUi, rest)); ImGui::SameLine(0, 8 * gUi); }
        ImGui::BeginGroup();
        ImGui::TextDisabled(tr("Line (composite)"));
        lineScope(a, ImVec2(sw, std::min(190.f * gUi, rest * 0.4f)), on);
        ImGui::Spacing();
        kv(a, "video SNR", on ? num(true, "%.1f dB", t.snrDb) : "-", 96);
        kv(a, "sync", on ? num(true, "%.0f %%", t.syncQuality * 100) : "-", 96);
        kv(a, "burst", on && t.colour ? num(true, "%.0f %%", t.burstLevel * 100) : "-", 96);
        kv(a, "sound", on && t.soundPresent ? num(true, "%.0f dBFS", t.soundLevelDb) : "-", 96);
        kv(a, "detector", on ? (t.syncDetector ? "synchronous" : "envelope") : "-", 96);
        if (!t.wssText.empty()) kv(a, N_("picture format"), t.wssText, 96);
        for (const auto& d : {std::make_pair(N_("station"), &t.station), std::make_pair(N_("signal flags"), &t.flags), std::make_pair(N_("time code"), &t.timecode),
                              std::make_pair(N_("recorder data"), &t.vps), std::make_pair(N_("programme"), &t.xds)})
            if (!d.second->empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s: %s", tr(d.first), d.second->c_str()); ImGui::PopTextWrapPos(); }
        if (!t.captions.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s: %s", tr("captions"), t.captions.c_str()); ImGui::PopTextWrapPos(); }
        if (t.ttx && t.ttxPackets > 0 && ImGui::TreeNode(trw("Teletext"))) {
            static int page = 100;
            ImGui::SetNextItemWidth(90 * gUi); ImGui::InputInt("##atvttx", &page, 1, 10);
            const auto pages = t.ttx->pages();
            ImGui::SameLine(); ImGui::TextDisabled("%zu %s", pages.size(), tr("pages"));
            TtxPage pg; TtxGrid grid;
            if (t.ttx->page(page, pg)) { ttxRender(pg, grid); for (int r = 0; r < 25; r++) if (pg.rowMask & (1u << r)) ImGui::TextUnformatted(ttxRowText(grid, r).c_str()); }
            ImGui::TreePop();
        }
        { dect2::AtvGhost gh; gh.found = t.ghostFound; gh.delayUs = t.ghostDelayUs; gh.levelDb = t.ghostDb; kv(a, "ghost", on ? dect2::atvGhostText(gh) : "-", 96); }
        ImGui::EndGroup();
    } else {
        const float scopeH = std::min(150.f * gUi, rest * 0.3f);
        picture(a, ImVec2(W, rest - scopeH - 4 * gUi));
        lineScope(a, ImVec2(W, scopeH), on);
    }
}

// ---------------------------------------------------------------- the other hooks

void status(App& a) {
    const bool run = a.engine.running(), on = live(a);
    const AtvTelemetry& t = a.rx.atv;
    StatusPanel panel;   // a tinted panel behind the status lines (they wrap in a narrow window)
    statusIqLamp(a);
    lamp("Vision carrier", !on ? 0 : t.state >= 1 ? 1 : 0); flowNext(12 * gUi);
    lamp("Line sync", !on ? 0 : (t.state >= 1 && t.syncQuality > 0.8f) ? 1 : (t.state >= 1 && t.syncQuality > 0.2f) ? 2 : 0); flowNext(12 * gUi);
    lamp("Field sync", !on ? 0 : t.state == 2 ? 1 : t.state == 1 ? 2 : 0); flowNext(12 * gUi);
    lamp("Colour", !on ? 0 : t.colour ? 1 : t.colourKiller ? 2 : 0); flowNext(12 * gUi);
    lamp("Sound", !on ? 0 : t.soundPresent ? 1 : t.state >= 1 ? 2 : 0); flowNext(10 * gUi);
    ImGui::TextDisabled("|"); flowNext(10 * gUi);
    auto ro = [&](const char* label, const std::string& val) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr(label)); ImGui::SameLine(0, 5 * gUi);
        ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(tr(val.c_str())); ImGui::PopFont();
        flowNext(15 * gUi);
    };
    char b[96];
    if (!on) { ro("State", run ? "starting" : "stopped"); return; }
    ro("System", t.system.empty() ? (t.state == 0 ? "searching" : "carrier found") : t.system);
    snprintf(b, sizeof b, "%.1f dB", t.snrDb); ro("Video SNR", b);
    snprintf(b, sizeof b, "%.0f %%", t.syncQuality * 100); ro("Sync", b);
    if (t.colour) { snprintf(b, sizeof b, "%.0f %%", t.burstLevel * 100); ro("Burst", b); }
    snprintf(b, sizeof b, "%llu / %llu", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad); ro("Fields ok / bad", b);
}

void summary(const App& a, std::string& l1, std::string& l2) {
    const AtvTelemetry& t = a.rx.atv;
    l1 = "Analog TV";
    if (!live(a)) return;
    char b[120];
    if (t.system.empty()) { l2 = t.state == 0 ? "searching" : "carrier found"; return; }
    l1 = t.system;
    snprintf(b, sizeof b, "%s  video SNR %.0f dB  %s", t.state == 2 ? "locked" : "not locked", t.snrDb, t.colour ? t.colourSystem.c_str() : "no colour");
    l2 = b;
}

void panels(App& a) {
    const bool on = live(a);
    const AtvTelemetry& t = a.rx.atv;
    const float W = ImGui::GetContentRegionAvail().x, H = ImGui::GetContentRegionAvail().y;
    const float gap = 12 * gUi, plotH = std::max(60.f, H - ImGui::GetTextLineHeightWithSpacing() - 4);
    const float colW = std::max(120.f, (W - 3 * gap) / 3.f);
    ImGui::SetCursorPosX(ImGui::GetCursorPosX() + gap * 0.5f);
    ImGui::BeginGroup();
    captionFit(colW, "Line (composite)");
    lineScope(a, ImVec2(colW, plotH), on);
    ImGui::EndGroup();
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "Vertical interval (field sync)");
    vbiScope(a, ImVec2(colW, plotH), on);
    ImGui::EndGroup();
    ImGui::SameLine(0, gap);
    ImGui::BeginGroup();
    captionFit(colW, "Levels");
    kv(a, N_("sync depth"), on ? num(true, "%.0f %%", t.syncDepthPct) : "-", 130);
    kv(a, N_("compression"), on ? num(true, "%.0f %%", t.syncCompressionPct) : "-", 130);
    kv(a, N_("white peak"), on ? num(true, "%.2f", t.whitePeak) : "-", 130);
    kv(a, "burst", on && t.colour ? num(true, "%.0f %%", t.burstLevel * 100) : "-", 130);
    kv(a, N_("burst phase"), on && t.colour ? num(true, "%+.1f deg", t.chromaPhaseErrDeg) : "-", 130);
    kv(a, "carrier", on ? num(true, "%.1f dBFS", t.carrierDbfs) : "-", 130);
    kv(a, "C/N", on ? num(true, "%.1f dB", t.carrierToNoiseDb) : "-", 130);
    ImGui::EndGroup();
}

void receiver(App& a) {
    const bool on = live(a);
    if (!on) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    const AtvTelemetry& t = a.rx.atv;
    const float W = ImGui::GetContentRegionAvail().x;
    const bool fmv = t.modulation == 1;   // FM video: no vision carrier; the whole input is the signal
    { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(fmv ? "Spectrum of the input (dB, MHz from the centre)" : "Spectrum around the vision carrier (dB, MHz from the carrier)"); ImGui::PopTextWrapPos(); }
    spectrumScope(a, ImVec2(W, std::min(170.f * gUi, ImGui::GetContentRegionAvail().y * 0.35f)), on);
    ImGui::Spacing();
    char b[160];
    ImGui::BeginChild("##atv_kv", ImVec2(0, 0));
    if (ImGui::BeginTable("##atvkv", 2, ImGuiTableFlags_SizingStretchSame)) {
        ImGui::TableNextColumn();
        ImGui::TextDisabled(tr("Standard"));
        kv(a, "state", t.state == 2 ? "locked, decoding" : t.state == 1 ? (fmv ? "line sync" : "carrier and line sync") : (fmv ? "looking for lines" : "searching"));
        kv(a, "system", t.system.empty() ? "-" : t.system);
        kv(a, N_("colour system"), t.colourSystem.empty() ? "-" : t.colourSystem + (t.colour ? "" : t.colourKiller ? " (burst too weak)" : ""));
        snprintf(b, sizeof b, "%d lines, %.3f fields/s", t.lines, t.fieldHz); kv(a, N_("raster"), t.lines ? b : "-");
        if (fmv) {
            kv(a, "detector", "FM discriminator");
            ImGui::Spacing();
            ImGui::TextDisabled(tr("FM video"));
            kv(a, N_("sync tip"), t.state == 0 ? "trying" : t.fmSyncLow ? "lowest frequency" : "highest frequency");
            snprintf(b, sizeof b, "%.1f dB", t.snrDb); kv(a, "video SNR", b);
            ImGui::Spacing();
            ImGui::TextDisabled(tr("Sound"));
            kv(a, "audio", "not decoded");
        } else {
        kv(a, "detector", t.syncDetector ? "synchronous" : "envelope");
        ImGui::Spacing();
        ImGui::TextDisabled(tr("Carriers"));
        snprintf(b, sizeof b, "%+.3f MHz", t.visionHz / 1e6); kv(a, N_("vision"), b);
        if (t.soundHz != 0) snprintf(b, sizeof b, std::fabs(t.soundSpacingMhz) < 1 ? "%+.4f MHz (spacing %.4f MHz)" : "%+.3f MHz (spacing %.2f MHz)", t.soundHz / 1e6, t.soundSpacingMhz); else snprintf(b, sizeof b, "not found");
        kv(a, "sound", b);
        snprintf(b, sizeof b, "%+.1f kHz", t.cfoHz / 1e3); kv(a, "offset", b);
        snprintf(b, sizeof b, "%.1f dBFS", t.carrierDbfs); kv(a, N_("carrier level"), b);
        snprintf(b, sizeof b, "%.1f dB", t.carrierToNoiseDb); kv(a, N_("carrier / noise"), b);
        snprintf(b, sizeof b, "%.1f dB", t.snrDb); kv(a, "video SNR", b);
        ImGui::Spacing();
        ImGui::TextDisabled(tr("Sound"));
        kv(a, "carrier", t.soundPresent ? "present" : "none");
        snprintf(b, sizeof b, "%.1f kHz", t.soundDevKhz); kv(a, "deviation", b);
        snprintf(b, sizeof b, "%.1f dBFS", t.soundLevelDb); kv(a, N_("audio level"), b);
        }

        ImGui::TableNextColumn();
        { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(tr("Line and field sync")); ImGui::PopTextWrapPos(); }
        snprintf(b, sizeof b, "%.2f Hz  (%+.1f ppm)", t.lineHz, t.lineErrPpm); kv(a, N_("line rate"), t.lineHz > 0 ? b : "-");
        snprintf(b, sizeof b, "%.0f %%", t.syncQuality * 100); kv(a, N_("sync found"), b);
        snprintf(b, sizeof b, "%llu", (unsigned long long)t.lineCount); kv(a, "lines", b);
        snprintf(b, sizeof b, "%llu", (unsigned long long)t.fieldCount); kv(a, "fields", b);
        snprintf(b, sizeof b, "%llu", (unsigned long long)t.frameCount); kv(a, "pictures", b);
        snprintf(b, sizeof b, "%llu ok, %llu damaged", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad); kv(a, N_("fields decoded"), b);
        snprintf(b, sizeof b, "%d", t.fieldNo + 1); kv(a, N_("last field"), b);
        ImGui::Spacing();
        ImGui::TextDisabled(tr("Levels"));
        snprintf(b, sizeof b, "%.1f %%", t.syncDepthPct); kv(a, "sync depth", b);
        snprintf(b, sizeof b, "%.1f %%", t.syncCompressionPct); kv(a, "sync compression", b);
        snprintf(b, sizeof b, "%.2f", t.whitePeak); kv(a, "white peak", b);
        snprintf(b, sizeof b, "%.0f %%", t.burstLevel * 100); kv(a, "burst", t.colour || t.colourKiller ? b : "-");
        snprintf(b, sizeof b, "%+.1f deg", t.chromaPhaseErrDeg); kv(a, N_("burst phase error"), t.colour ? b : "-");
        ImGui::EndTable();
    }
    ImGui::EndChild();
    smart5AtvCard(a);   // round-5 smart checks (app/smart5, docs/SMART5-UI-3.9.md)
}

// Put the next control on the same line if it fits (the toolbar), else on the next one (the sidebar).
void nextIf(float w) { sameLineIf(w * gUi, 8 * gUi); }   // (it tested the room on the next line, so it never wrapped)
// the width of a control that follows a label: wanted, but never wider than what is left
float fit(float want) { return std::max(40.f * gUi, std::min(want * gUi, ImGui::GetContentRegionAvail().x - 6 * gUi)); }

// Raster and sync: the settings of the any-raster receiver that are not in the row (atv_nbtv.h NbtvFormat, NbtvRadioOpts, NbtvManual)
void rasterWindow(App& a) {
    if (!S.rasterPopup) return;
    ImGui::SetNextWindowSize(ImVec2(380 * gUi, 0), ImGuiCond_Appearing);
    if (!ImGui::Begin(trw("Raster and sync"), &S.rasterPopup, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_AlwaysAutoResize)) { ImGui::End(); return; }
    bool ch = false;
    auto label = [](const char* t, const char* tip) { ImGui::TextUnformatted(tr(t)); if (tip && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(tip)); ImGui::SameLine(150 * gUi); ImGui::SetNextItemWidth(200 * gUi); };
    const bool fm = a.atvNbtv == 2;
    ImGui::SeparatorText(tr("Lines"));
    label(tr("Sync pulse"), tr("The line sync pulse as a share of the line"));
    ch |= ImGui::SliderFloat("##rsync", &a.atvRasterSyncPct, 1.f, 30.f, "%.1f %%");
    label(tr("Black level"), tr("Black, as a share of the way from the sync tip to white"));
    ch |= ImGui::SliderFloat("##rblack", &a.atvRasterBlackPct, 5.f, 60.f, "%.0f %%");
    label(tr("Picture shape"), tr("Width / height of the picture; Automatic: 2:3 for lines down, 4:3 across"));
    ch |= ImGui::SliderFloat("##raspect", &a.atvRasterAspect, 0.f, 4.f, a.atvRasterAspect <= 0.f ? tr("Automatic") : "%.2f");
    ImGui::SeparatorText(tr("Radio"));
    if (fm) {
        label(tr("FM deviation"), tr("The transmitter's peak deviation"));
        ch |= ImGui::SliderFloat("##rdev", &a.atvRasterDevKhz, 1.f, 5000.f, "%.1f kHz", ImGuiSliderFlags_Logarithmic);
    } else {
        label(tr("Carrier"), tr("Automatic: found within 50 kHz of the centre and followed, also when it drifts. By hand: you tune to it"));
        const char* fol[] = {tr("Automatic"), tr("By hand")};
        int fi = a.atvRasterFollow ? 0 : 1;
        if (ImGui::Combo("##rfollow", &fi, fol, 2)) { a.atvRasterFollow = fi == 0; ch = true; }
        if (!a.atvRasterFollow) {
            label(tr("Fine tune (BFO)"), tr("Moves the receiver's carrier to the transmitter's: tune until the lock reads near 1"));
            ch |= ImGui::SliderFloat("##rbfo", &a.atvRasterBfoHz, -2000.f, 2000.f, "%+.0f Hz");
        }
        const float lk = a.rx.atv.bfoLock;
        const bool held = lk >= 0.5f;
        char lb[64];
        if (held && a.atvRasterFollow) snprintf(lb, sizeof lb, "%s, %+.2f kHz", tr("locked"), a.rx.atv.visionHz / 1e3);
        ImGui::TextDisabled("%s", tr("Carrier lock")); ImGui::SameLine(150 * gUi);
        ImGui::ProgressBar(lk < 0 ? 0.f : lk, ImVec2(200 * gUi, 0), lk < 0 ? tr("not running") : held ? (a.atvRasterFollow ? lb : tr("locked")) : a.atvRasterFollow ? tr("searching") : tr("tune the BFO"));
        label(tr("Kept sideband"), tr("The filter on the sideband the picture is on; Automatic: the picture's bandwidth"));
        ch |= ImGui::SliderFloat("##rin", &a.atvRasterInKhz, 0.f, 10000.f, a.atvRasterInKhz <= 0.f ? tr("Automatic") : "%.1f kHz", ImGuiSliderFlags_Logarithmic);
        label(tr("Other sideband"), tr("The filter on the other side of the carrier: narrower than the kept side cuts it (the asymmetric filter); Automatic by the modulation"));
        ch |= ImGui::SliderFloat("##ropp", &a.atvRasterOppKhz, -1.f, 10000.f, a.atvRasterOppKhz < 0.f ? tr("Automatic") : "%.1f kHz", ImGuiSliderFlags_Logarithmic);
    }
    if (a.atvRasterSnd != dect2::kNbtvSoundRxOff) {
        ImGui::SeparatorText(tr("Sound carrier"));
        label(tr("Offset"), tr("How far the sound carrier is from the picture carrier; Automatic: just above the picture, where OnAir sends it, else the nearest carrier there"));
        ch |= ImGui::SliderFloat("##rsndat", &a.atvRasterSndKhz, -5000.f, 5000.f, a.atvRasterSndKhz == 0.f ? tr("Automatic") : "%+.1f kHz", ImGuiSliderFlags_Logarithmic);
        label(tr("Audio bandwidth"), tr("As the transmitter sends it: it also says how wide the sound carrier is"));
        ch |= ImGui::SliderFloat("##rsndbw", &a.atvRasterSndBwKhz, 0.5f, 15.f, "%.1f kHz");
        if (a.atvRasterSnd != dect2::kNbtvSoundRxAm) {
            label(tr("Sound deviation"), tr("WFM: the transmitter's peak deviation of the sound; too low here is too loud"));
            ch |= ImGui::SliderFloat("##rsnddev", &a.atvRasterSndDevKhz, 1.f, 100.f, "%.0f kHz", ImGuiSliderFlags_Logarithmic);
        }
    }
    ImGui::SeparatorText(tr("Sync by hand"));
    ch |= ImGui::Checkbox(tr("Line sync"), &a.atvManHSync);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Off: the lines run free at the set rate (use the line length to stop the picture drifting)"));
    ImGui::SameLine(150 * gUi);
    ch |= ImGui::Checkbox(tr("Picture sync"), &a.atvManVSync);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Off: the picture starts again after every full set of lines"));
    label(tr("Video"), nullptr);
    const char* pol[] = {tr("Automatic"), tr("Normal"), tr("Inverted")};
    int pi = a.atvManPol == 0 ? 0 : a.atvManPol > 0 ? 1 : 2;
    if (ImGui::Combo("##rpol", &pi, pol, 3)) { a.atvManPol = pi == 0 ? 0 : pi == 1 ? 1 : -1; ch = true; }
    label(tr("Colour"), tr("Automatic: the picture sync pulse says whether the picture is in colour"));
    const char* cols[] = {tr("Automatic"), tr("On"), tr("Off")};
    int ci = a.atvManColour == 0 ? 0 : a.atvManColour > 0 ? 1 : 2;
    if (ImGui::Combo("##rcol", &ci, cols, 3)) { a.atvManColour = ci == 0 ? 0 : ci == 1 ? 1 : -1; ch = true; }
    label(tr("Sync level"), tr("Where the sync pulses are cut from the picture, from the sync tip up; Automatic: 15 %"));
    ch |= ImGui::SliderFloat("##rlevel", &a.atvManSyncLevel, -1.f, 90.f, a.atvManSyncLevel < 0.f ? tr("Automatic") : "%.0f %%");
    label(tr("Line length"), tr("Makes each line this much longer or shorter than the set rate gives"));
    ch |= ImGui::SliderFloat("##rtrim", &a.atvManTrimPpm, -50000.f, 50000.f, "%+.0f ppm");
    ch |= ImGui::Checkbox(tr("Half frames"), &a.atvManHalf);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Show every other picture: less work for a slow computer or phone"));
    if (ImGui::Button(tr("Back to automatic"))) {
        a.atvRasterSyncPct = 6.f; a.atvRasterBlackPct = 30.f; a.atvRasterAspect = 0.f; a.atvRasterFollow = true; a.atvRasterBfoHz = 0.f; a.atvRasterSndKhz = 0.f; a.atvRasterSndBwKhz = 5.f; a.atvRasterSndDevKhz = 25.f; a.atvRasterInKhz = 0.f; a.atvRasterOppKhz = -1.f;
        a.atvManHSync = a.atvManVSync = true; a.atvManHalf = false; a.atvManPol = 0; a.atvManColour = 0; a.atvManSyncLevel = -1.f; a.atvManTrimPpm = 0.f; ch = true;
    }
    if (ch) savePrefs(a);
    ImGui::End();
}

void tuner(App& a, bool& retune) {
    loadState();
    ImGui::TextDisabled(tr("Modulation")); ImGui::SameLine(0, 5 * gUi);
    ImGui::SetNextItemWidth(fit(130));
    static const char* const kModNames[] = {"AM (broadcast)", "FM video (FM-ATV, FPV)", "NBTV / any raster, AM", "NBTV / any raster, FM",
                                            "Any raster, USB", "Any raster, LSB", "Any raster, VSB"};
    const int curMod = a.atvNbtv == 2 ? 3 : a.atvNbtv == 1 ? (a.atvRasterMod >= 2 && a.atvRasterMod <= 4 ? a.atvRasterMod + 2 : 2) : a.atvFm ? 1 : 0;
    if (ImGui::BeginCombo("##atvmod", kModNames[curMod])) {
        bool chg = false;
        for (int m = 0; m < 7; m++)
            if (ImGui::Selectable(kModNames[m], curMod == m) && curMod != m) {
                a.atvFm = m == 1; a.atvNbtv = m == 3 ? 2 : m >= 2 ? 1 : 0; chg = true;
                if (m == 2 || m >= 4) a.atvRasterMod = m >= 4 ? m - 2 : 0;
                if (a.devices[a.devIdx].kind == DeviceInfo::Synthetic) {   // on the test signal the signal and the receiver stay together
                    int& so = a.tune.synth.modeOpt[0];
                    so = m == 1 ? 15 : m == 3 ? 14 : m == 2 || m >= 4 ? 13 : (so >= 13 ? 0 : so);
                    a.tune.synth.modeOpt[8] = m >= 4 ? m - 2 : 0;
                    a.tune.synth.modeOpt[9] = a.atvRasterAcross ? 1 : 0;
                }
            }
        ImGui::EndCombo();
        if (chg) {   // the radio runs at another rate: open it again
            savePrefs(a);
            if (a.engine.running()) startReceiver(a); else applyBandwidth(a);
        }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("AM: broadcast TV, a vision carrier with a sound carrier (PAL, SECAM, NTSC), negative or positive modulation.\nFM video: amateur TV (23 cm and above), analog FPV and video links (5.8 GHz, 1.2 GHz): the picture is the frequency of the carrier.\nNeeds 20 Msps, 17 MHz of the radio's band; the polarity is found by itself.\nNBTV / mechanical: Narrow Bandwidth Television (32 lines, 12.5 pictures a second) or another mechanical line count,\nsent as the audio of an AM or narrow FM transmitter: tune the transmitter to the centre (within 50 kHz).\nNBTV / any raster: any line count (24 to 1000) and rate (1 to 30 a second) on AM, FM, USB, LSB or VSB; Raster and sync has the settings by hand."));
    if (!a.atvFm && !a.atvNbtv) { nextIf(150); if (tvChannelCombo(a)) retune = true; }   // the analog channels of the region (the centre of the channel is tuned)
    if (a.atvNbtv) {
        nextIf(240);
        // one picker: the named systems. Lines and pictures a second are Advanced (they show when "Custom" is chosen)
        int nsys = 0; const NbtvSystem* sys = nbtvSystems(nsys);
        int curSys = -1;
        for (int i = 0; i < nsys; i++) if (sys[i].lines == a.atvNbtvLines && std::fabs(sys[i].frameHz - a.atvNbtvFps) < 1e-3) curSys = i;
        ImGui::TextDisabled(tr("System")); ImGui::SameLine(0, 5 * gUi);
        ImGui::SetNextItemWidth(fit(170));
        if (ImGui::BeginCombo("##nbtvsys", curSys >= 0 ? sys[curSys].name : tr("Custom"))) {
            for (int i = 0; i < nsys; i++)
                if (ImGui::Selectable(sys[i].name, curSys == i)) { a.atvNbtvLines = sys[i].lines; a.atvNbtvFps = (float)sys[i].frameHz; savePrefs(a); }
            if (ImGui::Selectable(tr("Custom"), curSys < 0)) { a.atvNbtvLines = 32 + (a.atvNbtvLines == 32); savePrefs(a); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The mechanical or narrow-bandwidth system: each has its own line count. Custom lets you set the lines and the pictures a second."));
        if (curSys < 0) {   // Advanced
            nextIf(240);
            ImGui::TextDisabled(tr("Lines")); ImGui::SameLine(0, 5 * gUi);
            ImGui::SetNextItemWidth(fit(90));
            int ln = a.atvNbtvLines;
            if (ImGui::SliderInt("##nbtvlines", &ln, 24, dect2::kNbtvMaxLines)) { a.atvNbtvLines = ln; savePrefs(a); }
            nextIf(200);
            ImGui::TextDisabled(tr("Pictures/s")); ImGui::SameLine(0, 5 * gUi);
            ImGui::SetNextItemWidth(fit(90));
            float fp = a.atvNbtvFps;
            if (ImGui::SliderFloat("##nbtvfps", &fp, 1.f, 30.f, "%.2f")) { a.atvNbtvFps = fp; savePrefs(a); }
            nextIf(200);
            ImGui::TextDisabled(tr("Scan")); ImGui::SameLine(0, 5 * gUi);
            ImGui::SetNextItemWidth(fit(110));
            int sc = a.atvRasterAcross ? 1 : 0;
            const char* scn[] = {tr("Down (NBTV)"), tr("Across (TV)")};
            if (ImGui::Combo("##nbtvscan", &sc, scn, 2)) {
                a.atvRasterAcross = sc == 1; a.atvRasterAspect = 0; savePrefs(a);
                if (a.devices[a.devIdx].kind == DeviceInfo::Synthetic) a.tune.synth.modeOpt[9] = sc;
            }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Down: the lines run top to bottom, side by side, as mechanical television scanned. Across: left to right, one under the other, as television does."));
        }
        nextIf(190);
        ImGui::TextDisabled(tr("Sound")); ImGui::SameLine(0, 5 * gUi);
        ImGui::SetNextItemWidth(fit(110));
        const char* sndn[] = {tr("Automatic"), tr("Off"), "WFM", "AM"};
        if (ImGui::Combo("##nbtvsnd", &a.atvRasterSnd, sndn, 4)) savePrefs(a);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The sound carrier beside the picture. Automatic finds it and tells WFM from AM; its settings are under Raster and sync."));
        if (live(a) && a.rx.atv.soundSystem == "outside the capture") ImGui::TextDisabled("%s", tr("The sound carrier is outside the capture: choose a higher sample rate."));
        nextIf(150);
        if (ImGui::Button(tr("Raster and sync..."))) S.rasterPopup = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The shape of the lines, the filters, the fine tune of USB / LSB / VSB, and the sync by hand for a signal the automatic sync cannot hold."));
        rasterWindow(a);
        return;
    }
    if (a.atvFm) {
        static const int kSub[] = {-1, 6500, 6000, 5500, 4500, 7020, 7200, 0};
        auto subName = [](int k) -> std::string {
            if (k < 0) return tr("Automatic");
            if (k == 0) return tr("Off");
            char b[24]; snprintf(b, sizeof b, "%.4g MHz", k / 1e3); return b;
        };
        nextIf(260);
        ImGui::TextDisabled("%s", tr("Sound subcarrier")); ImGui::SameLine(0, 5 * gUi);
        ImGui::SetNextItemWidth(fit(110));
        if (ImGui::BeginCombo("##atvfmsnd", subName(S.fmSnd).c_str())) {
            for (int k : kSub) if (ImGui::Selectable(subName(k).c_str(), S.fmSnd == k)) { S.fmSnd = k; plat::prefs().setI("atvFmSnd", k); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Where the sound sits above the picture. Automatic finds it."));
        nextIf(260);
        const char* emn[] = {tr("Automatic"), tr("625 lines"), tr("525 lines"), tr("None")};
        ImGui::TextDisabled("%s", tr("Pre-emphasis")); ImGui::SameLine(0, 5 * gUi);
        ImGui::SetNextItemWidth(fit(110));
        if (ImGui::BeginCombo("##atvfmem", emn[S.fmEmph])) {
            for (int i : {0, 3, 1, 2}) if (ImGui::Selectable(emn[i], S.fmEmph == i)) { S.fmEmph = i; plat::prefs().setI("atvFmEmph", i); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Most amateur TV transmitters use CCIR 405 pre-emphasis, FPV links do not. Choose the line count when the picture shows hard white and black edges."));
    }
    nextIf(240);
    ImGui::TextDisabled(tr("System")); ImGui::SameLine(0, 5 * gUi);
    ImGui::SetNextItemWidth(fit(84));
    if (ImGui::BeginCombo("##atvsys", S.sysHint < 0 ? "automatic" : kSysNames[S.sysHint])) {
        if (ImGui::Selectable(tr("automatic"), S.sysHint < 0)) { S.sysHint = -1; plat::prefs().setI("atvSys", -1); }
        for (int i = 0; i < kAtvSysCount; i++) if (ImGui::Selectable(kSysNames[i], S.sysHint == i)) { S.sysHint = i; plat::prefs().setI("atvSys", i); }
        ImGui::EndCombo();
        const bool wide = S.sysHint == kAtvE;
        if (wide != a.atvWide) {   // system E: 20 Msps for its 14 MHz channel
            a.atvWide = wide;
            if (a.engine.running()) startReceiver(a); else applyBandwidth(a);
        }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("The television system: it sets the line count, the polarity, the sound spacing and the channel layout.\nAutomatic finds it from the line rate, the polarity (negative, or positive as in A, C, E and L) and the sound carrier.\nH and K' (wider vestigial sideband than B/G and D/K) are found only when chosen. E needs 20 Msps."));
    nextIf(240);
    ImGui::TextDisabled(tr("Colour")); ImGui::SameLine(0, 5 * gUi);
    ImGui::SetNextItemWidth(fit(84));
    if (ImGui::BeginCombo("##atvcol", S.colHint < 0 ? "automatic" : kColNames[S.colHint])) {
        if (ImGui::Selectable(tr("automatic"), S.colHint < 0)) { S.colHint = -1; plat::prefs().setI("atvColSys", -1); }
        for (int i = 0; i < 4; i++) if (ImGui::Selectable(kColNames[i], S.colHint == i)) { S.colHint = i; plat::prefs().setI("atvColSys", i); }
        ImGui::EndCombo();
    }
}

void decoder(App& a, bool&) {
    loadState();
    if (ImGui::Checkbox(tr("Colour"), &S.colourOn)) plat::prefs().setB("atvColour", S.colourOn);
    if (ImGui::Checkbox(tr("3-D comb (still pictures)"), &S.comb3d)) plat::prefs().setB("atvComb3d", S.comb3d);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Takes colour from the frame before where the picture is still, so it is cut cleanly. Moving parts keep the normal comb. Off by default."));
    nextIf(120);
    if (ImGui::Checkbox(tr("PALplus"), &S.palplus)) plat::prefs().setI("atvPalPlus", S.palplus ? 1 : 0);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Widescreen PAL: the picture's missing lines are taken from the black bars, so a PALplus station shows in 16:9 with all its lines. Off: the letterbox an ordinary set shows."));
    nextIf(120);
    bool env = S.detector == 1;
    if (ImGui::Checkbox(tr("Envelope detector"), &env)) { S.detector = env ? 1 : 0; plat::prefs().setB("atvEnvelope", env); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Always use the envelope detector. The default locks to the carrier (synchronous detection), which\nsurvives ghosts and overmodulation better, and falls back to the envelope detector by itself."));
    ImGui::TextDisabled(tr("Saturation")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(90));
    ImGui::SliderFloat("##atvsat", &S.saturation, 0.f, 2.f, "%.2f");
    if (ImGui::IsItemDeactivatedAfterEdit()) plat::prefs().setD("atvSat", S.saturation);
    nextIf(240);
    if (S.adjust.controls("atv", fit(90))) S.frameSeq = 0;   // the newest frame again, so a still picture changes at once
    {
        static const char* const kDn[5] = {"Automatic", "Off", "Light", "Medium", "Strong"};
        ImGui::TextDisabled(tr("Noise reduction")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(110));
        if (ImGui::BeginCombo("##atvdn", kDn[S.denoise + 1])) {
            for (int i = -1; i <= 3; i++) if (ImGui::Selectable(kDn[i + 1], S.denoise == i)) { S.denoise = i; plat::prefs().setI("atvDenoise", i); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", "Averages the pictures to hide noise. Automatic does it when the signal is weak: a still picture then builds up slowly, while moving parts are drawn at once.\nOff draws every picture as it arrives, at the same speed whatever the content.");
        nextIf(240);
    }
    if (ImGui::Checkbox(tr("Show snow when there is no picture"), &S.snow)) { plat::prefs().setI("atvSnow", S.snow ? 1 : 0); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Without a picture signal, draw the noise of the channel as a TV does with no station (snow) instead of nothing.\nA weak carrier shows up in it before the picture locks. Off by default."));
    if (a.rx.atv.modulation == 0 || a.rx.atv.modulation == 1) {   // not the NBTV pictures, which have their own shape
        static const char* const kAspects[3] = {"Auto", "4:3", "16:9"};
        int& asp = S.aspect[a.rx.atv.modulation];
        static const char* const kAspectKeys[2] = {"atvAspect0", "atvAspect1"};
        ImGui::TextDisabled(tr("Aspect")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(90));
        if (ImGui::BeginCombo("##atvasp", kAspects[std::clamp(asp, 0, 2)])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(kAspects[i], asp == i)) { asp = i; plat::prefs().setI(kAspectKeys[a.rx.atv.modulation], i); savePrefs(a); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("The shape of the picture on screen, saved for this kind of signal (AM or FM video). 16:9 stretches an anamorphic picture, as an Icom IC-905 sends it,\nback to its width. Auto follows the wide screen signalling (line 23, 625 lines) when the transmitter sends it, else 4:3."));
    }
    {
        static const char* const kLb[3] = {"Automatic", "On", "Off"};
        ImGui::TextDisabled(tr("Letterbox")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(90));
        if (ImGui::BeginCombo("##atvlb", kLb[std::clamp(S.letterbox, 0, 2)])) {
            for (int i = 0; i < 3; i++) if (ImGui::Selectable(kLb[i], S.letterbox == i)) { S.letterbox = i; plat::prefs().setI("atvLetterbox", i); savePrefs(a); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", "Black bars around the picture in the window. On keeps the picture's shape, with bars where the window is another shape. Off fills the window.\nAutomatic: a 16:9 picture fills the window, a 4:3 picture keeps its shape with bars at the sides.");
    }
    ImGui::TextDisabled(tr("Sound")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(130));
    if (ImGui::BeginCombo("##atvsnd", S.soundSys == 0 ? "Automatic" : "FM / AM carrier only")) {
        if (ImGui::Selectable(tr("Automatic"), S.soundSys == 0)) { S.soundSys = 0; plat::prefs().setI("atvSoundSys", 0); }
        if (ImGui::Selectable(tr("FM / AM carrier only"), S.soundSys == 1)) { S.soundSys = 1; plat::prefs().setI("atvSoundSys", 1); }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Automatic: NICAM-728 digital sound or A2 two-carrier sound (stereo, two languages) when the channel has it, else the FM or AM sound."));
    {   // FM sound noise gate: off by default, it also mutes speech at weak signals; the click suppressor always runs
        // beside the Sound list only when they fit: on the same line they ran past the panel's edge (5.4, "Weak FM sound" out of sight)
        auto boxW = [](const char* t) { return ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(t).x; };
        bool g = S.sndGate;
        sameLineIf(boxW(tr("Sound noise gate")), 8 * gUi);
        if (ImGui::Checkbox(tr("Sound noise gate"), &g)) { S.sndGate = g; plat::prefs().setI("atvSndGate", g ? 1 : 0); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Mutes the FM sound between words, where only noise is left. Off keeps all sound. At weak signals it can also mute speech."));
        bool p = S.sndPll;
        sameLineIf(boxW(tr("Weak FM sound")), 8 * gUi);
        if (ImGui::Checkbox(tr("Weak FM sound"), &p)) { S.sndPll = p; plat::prefs().setI("atvSndPll", p ? 1 : 0); }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Demodulates the FM sound with a phase-locked loop instead of the discriminator, which can keep the sound at weaker signals. Off keeps the classic demodulator."));
    }
    nextIf(280);
    ImGui::TextDisabled(tr("Two languages")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(90));
    if (ImGui::BeginCombo("##atvdual", S.dualCh == 0 ? "First" : "Second")) {
        if (ImGui::Selectable(tr("First"), S.dualCh == 0)) { S.dualCh = 0; plat::prefs().setI("atvDualCh", 0); }
        if (ImGui::Selectable(tr("Second"), S.dualCh == 1)) { S.dualCh = 1; plat::prefs().setI("atvDualCh", 1); }
        ImGui::EndCombo();
    }
    nextIf(240);
    ImGui::TextDisabled(tr("Tint")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(fit(90));
    ImGui::SliderFloat("##atvhue", &S.hue, -30.f, 30.f, "%.0f deg");
    if (ImGui::IsItemDeactivatedAfterEdit()) plat::prefs().setD("atvTint", S.hue);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Hue adjustment, used by NTSC only (PAL and SECAM correct themselves)."));
}

// The test signal: see atv_gen.h for what each option means. The first row has what is changed most; the rest is in a pop-up.
void synth(App& a, bool& changed) {
    SynthConfig& sc = a.tune.synth;
    auto combo = [&](const char* id, int& v, std::initializer_list<const char*> names, float w) {
        ImGui::SetNextItemWidth(w * gUi);
        int i = 0; const char* cur = "";
        for (const char* n : names) { if (i == v) cur = n; i++; }
        if (ImGui::BeginCombo(id, cur)) {
            i = 0;
            for (const char* n : names) { if (ImGui::Selectable(n, v == i)) { v = i; changed = true; } i++; }
            ImGui::EndCombo();
        }
    };
    ImGui::TextDisabled(tr("system")); ImGui::SameLine(0, 5 * gUi);
    const int sysBefore = sc.modeOpt[0];
    combo("##tsys", sc.modeOpt[0], {"B/G", "B (7 MHz)", "I", "D/K", "M", "N", "A (405)", "C", "E (819)", "H", "K'", "L", "L'", "NBTV, AM", "NBTV, FM", "FM-ATV (23 cm, 625)",
                                    "525, PAL-60", "441 Germany", "441 France", "455 France", "375 Germany", "441 USA", "343 USA", "343 Moscow", "567 Philips"}, 90);
    if (sc.modeOpt[0] != sysBefore) {   // the receiver follows the signal: FM, NBTV and system E need another modulation and rate
        SynthConfig prev = sc; prev.modeOpt[0] = sysBefore;
        const int rcBefore = atvRxForSynth(prev).rateClass();
        atvFollowSynth(a);
        if (atvRxForSynth(sc).rateClass() != rcBefore && a.devices[a.devIdx].kind == DeviceInfo::Synthetic) {   // another radio rate: open it again (this also sends the new tuning)
            if (a.engine.running()) startReceiver(a); else applyBandwidth(a);
            changed = false;
        } else changed = true;
    }
    if (sc.modeOpt[0] == 13 || sc.modeOpt[0] == 14) {   // NBTV: the line count of the test signal (0 = 32) instead of the colour
        nextIf(180);
        ImGui::TextDisabled(tr("lines")); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(90 * gUi);
        int ln = sc.modeOpt[1] > 0 ? sc.modeOpt[1] : 32;
        if (ImGui::SliderInt("##tnl", &ln, 24, 240)) { sc.modeOpt[1] = ln == 32 ? 0 : ln; atvFollowSynth(a); changed = true; }
    } else {
    nextIf(180);
    ImGui::TextDisabled(tr("colour")); ImGui::SameLine(0, 5 * gUi);
    combo("##tcol", sc.modeOpt[1], {"by system", "PAL", "NTSC", "SECAM", "none"}, 90);
    }
    nextIf(190);
    ImGui::TextDisabled("C/N"); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(100 * gUi);
    float cn = (float)std::min(sc.snrDb, 60.0);
    if (ImGui::SliderFloat("##tcn", &cn, 8, 60, cn >= 60 ? "no noise" : "%.0f dB")) { sc.snrDb = cn >= 60 ? 100 : cn; changed = true; }
    nextIf(200);
    ImGui::TextDisabled("CFO"); ImGui::SameLine(0, 5 * gUi); ImGui::SetNextItemWidth(100 * gUi);
    float cfo = (float)(sc.cfoHz / 1e3);
    if (ImGui::SliderFloat("##tcfo", &cfo, -100, 100, "%.0f kHz")) { sc.cfoHz = cfo * 1e3; changed = true; }
    nextIf(90);
    if (ImGui::Button(tr("More..."))) ImGui::OpenPopup("##atvmore");
    if (ImGui::BeginPopup("##atvmore")) {
        ImGui::TextDisabled(tr("picture")); ImGui::SameLine(110 * gUi);
        combo("##tpic", sc.modeOpt[2], {"test card", "colour bars", "grey ramp"}, 120);
        ImGui::TextDisabled(tr("sound")); ImGui::SameLine(110 * gUi);
        int snd = sc.modeOpt[3] & 7, snd2 = sc.modeOpt[3] >> 3;
        combo("##tsnd", snd, {"tone, with gaps", "melody", "carrier only", "no carrier", "steady tone"}, 120);
        ImGui::TextDisabled(tr("second sound")); ImGui::SameLine(110 * gUi);
        combo("##tsnd2", snd2, {"none", "A2 stereo", "A2 two languages", "A2 mono (pilot)", "NICAM stereo", "NICAM two languages", "BTSC stereo", "BTSC second programme", "EIAJ stereo", "EIAJ two languages",
                                "A2 stereo (Korea)", "A2 two languages (Korea)", "A2 stereo, D/K1", "A2 stereo, D/K3"}, 120);
        sc.modeOpt[3] = snd | (snd2 << 3);
        ImGui::TextDisabled(tr("hum")); ImGui::SameLine(110 * gUi);
        combo("##thum", sc.modeOpt[4], {"off", "50 Hz", "60 Hz"}, 120);
        bool ghost = sc.echoDb != 0;
        if (ImGui::Checkbox(tr("ghost"), &ghost)) { sc.echoDb = ghost ? 18 : 0; changed = true; }
        if (ghost) {
            ImGui::TextDisabled(tr("strength")); ImGui::SameLine(110 * gUi); ImGui::SetNextItemWidth(120 * gUi);
            float e = (float)sc.echoDb;
            if (ImGui::SliderFloat("##techo", &e, 6, 40, "-%.0f dB")) { sc.echoDb = e; changed = true; }
            ImGui::TextDisabled(tr("delay")); ImGui::SameLine(110 * gUi); ImGui::SetNextItemWidth(120 * gUi);
            float d = sc.modeVal[2] > 0 ? (float)sc.modeVal[2] : 1.5f;
            if (ImGui::SliderFloat("##tedl", &d, 0.2f, 8.f, "%.1f us")) { sc.modeVal[2] = d; changed = true; }
        }
        ImGui::TextDisabled(tr("sync compression")); ImGui::SameLine(110 * gUi); ImGui::SetNextItemWidth(120 * gUi);
        float sc1 = (float)sc.modeVal[1];
        if (ImGui::SliderFloat("##tcomp", &sc1, 0, 80, "%.0f %%")) { sc.modeVal[1] = sc1; changed = true; }
        ImGui::EndPopup();
    }
}

// the right-hand list: there is one channel
void list(App& a) {
    const AtvTelemetry& t = a.rx.atv;
    if (!live(a)) { { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(a.engine.running() ? "starting" : "start the receiver to see the channel"); ImGui::PopTextWrapPos(); } return; }
    if (t.system.empty()) { { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(t.state == 0 ? "searching for a vision carrier" : "carrier found, identifying the system"); ImGui::PopTextWrapPos(); } return; }
    kv(a, "system", t.system, 90);
    kv(a, "colour", t.colour ? t.colourSystem : t.colourKiller ? "burst too weak" : "none", 90);
    char b[96];
    snprintf(b, sizeof b, "%.1f dB", t.snrDb); kv(a, "video SNR", b, 90);
    if (t.modulation >= 2) {   // narrow band TV: the sound carrier beside the picture, WFM or AM
        if (t.soundPresent) snprintf(b, sizeof b, "%s, %+.1f kHz", t.soundSystem.c_str(), t.soundSpacingMhz * 1e3);
        kv(a, "sound", t.soundPresent ? b : t.soundSystem.empty() ? "none found" : t.soundSystem.c_str(), 90);
    } else if (!t.soundSystem.empty() && t.soundSystem != "FM" && t.soundSystem.compare(0, 2, "FM") != 0) kv(a, "sound", t.soundSystem, 90);
    else if (t.soundHz != 0 && t.soundDevKhz <= 0.01f && t.soundPresent) kv(a, "sound", "AM", 90);
    else if (t.soundHz != 0) { snprintf(b, sizeof b, "FM, %.1f kHz dev.", t.soundDevKhz); kv(a, "sound", t.soundPresent ? b : "carrier only", 90); }
    else kv(a, "sound", "none found", 90);
    ImGui::Spacing();
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled(tr("Tune the centre of the channel (or the vision carrier itself); the vision carrier is found by itself. NICAM-728 and A2 sound are decoded when the channel has them."));
    ImGui::PopTextWrapPos();
}

void meters(const App& a, std::vector<ModeMeter>& out) {
    const bool on = live(a);
    const AtvTelemetry& t = a.rx.atv;
    out.push_back({"VIDEO SNR  dB", "%.1f", on ? t.snrDb : 0, 0, 50, !on ? 0 : t.snrDb >= 35 ? 1 : t.snrDb >= 25 ? 2 : 3});
    out.push_back({"CARRIER  dBFS", "%.1f", on ? t.carrierDbfs : -100, -80, 0, !on ? 0 : t.carrierDbfs > -3 ? 3 : t.carrierDbfs > -50 ? 1 : 2});
    out.push_back({"SYNC FOUND  %", "%.0f", on ? t.syncQuality * 100 : 0, 0, 100, !on ? 0 : t.syncQuality > 0.9f ? 1 : t.syncQuality > 0.5f ? 2 : 3});
    out.push_back({"BURST  %", "%.0f", on && t.colour ? t.burstLevel * 100 : 0, 0, 150, !on ? 0 : t.colour ? (t.burstLevel > 0.5f ? 1 : 2) : 0});
    out.push_back({"SYNC DEPTH  %", "%.0f", on ? t.syncDepthPct : 0, 0, 40, !on ? 0 : t.syncDepthPct > 20 ? 1 : 2});
    out.push_back({"SOUND  dBFS", "%.1f", on ? t.soundLevelDb : -100, -80, 0, !on ? 0 : t.soundPresent ? 1 : 2});
}

} // namespace

dect2::NbtvFormat atvRasterFormat(const App& a) {
    const bool std32 = a.atvNbtvLines == 32 && std::fabs(a.atvNbtvFps - 12.5f) < 1e-4f && !a.atvRasterAcross;
    dect2::NbtvFormat f = std32 ? dect2::nbtvStandard() : dect2::nbtvMechanical(a.atvNbtvLines, a.atvNbtvFps);
    f.vertical = !a.atvRasterAcross;
    f.aspect = a.atvRasterAspect > 0 ? a.atvRasterAspect : a.atvRasterAcross ? 4.0 / 3 : f.aspect;
    f.syncFrac = std::min(30.f, std::max(1.f, a.atvRasterSyncPct)) / 100.0;
    f.blackLevel = std::min(60.f, std::max(5.f, a.atvRasterBlackPct)) / 100.0;
    return f;
}
dect2::NbtvRadioOpts atvRasterOpts(const App& a) {
    dect2::NbtvRadioOpts o;
    o.mod = a.atvNbtv == 2 ? dect2::kNbtvFm : a.atvRasterMod >= 2 && a.atvRasterMod <= 4 ? a.atvRasterMod : dect2::kNbtvAm;
    o.devHz = std::max(1.f, a.atvRasterDevKhz) * 1e3;
    o.follow = a.atvRasterFollow; o.bfoHz = a.atvRasterBfoHz;
    o.inBandHz = a.atvRasterInKhz > 0 ? a.atvRasterInKhz * 1e3 : 0;
    o.oppBandHz = a.atvRasterOppKhz >= 0 ? a.atvRasterOppKhz * 1e3 : -1;
    return o;
}
dect2::NbtvSoundRxOpts atvRasterSound(const App& a) {
    dect2::NbtvSoundRxOpts o;
    o.mode = std::max(0, std::min(3, a.atvRasterSnd));
    o.offsetHz = a.atvRasterSndKhz * 1e3; o.audioBwHz = a.atvRasterSndBwKhz * 1e3; o.devHz = a.atvRasterSndDevKhz * 1e3;
    return o;
}
dect2::NbtvManual atvRasterManual(const App& a) {
    dect2::NbtvManual m;
    m.hSync = a.atvManHSync; m.vSync = a.atvManVSync; m.halfFrames = a.atvManHalf;
    m.polarity = a.atvManPol; m.colour = a.atvManColour;
    m.syncLevel = a.atvManSyncLevel < 0 ? -1.f : a.atvManSyncLevel / 100.f;
    m.lineTrimPpm = a.atvManTrimPpm;
    return m;
}

void atvFollowSynth(App& a) {
    if (a.devices.empty() || a.devIdx < 0 || a.devIdx >= (int)a.devices.size() || a.devices[a.devIdx].kind != DeviceInfo::Synthetic) return;   // only the test signal
    const AtvSynthRx r = atvRxForSynth(a.tune.synth);
    a.atvFm = r.fm; a.atvNbtv = r.nbtv; a.atvWide = r.wide;
    if (r.nbtv) { a.atvNbtvLines = r.lines; a.atvNbtvFps = r.fps; a.atvRasterMod = r.rasterMod; a.atvRasterAcross = r.across; if (r.across) a.atvRasterAspect = 0; }
}

// The video-only view (double-click, F) draws instead of the tab, so it takes the new frames itself: without this the picture, and the
// snow of an empty channel, stood still in full screen (#239)
bool atvFullPicture(App& a, ImVec2 disp) {
    loadState();
    uploadFrame(a);
    if (!S.img || !S.frame) return false;
    const float ar = pictureAspect(a);
    const dect2::AtvRect pr = dect2::atvPictureRect(ar, disp.x, disp.y, S.letterbox);
    const ImVec2 sz((float)pr.w, (float)pr.h), q0((float)pr.x, (float)pr.y);
    ImGui::SetCursorPos(q0);
    ImGui::Image(S.enh.texture(S.img)->texture(), sz);
    return true;
}
bool atvHasPicture() { return S.img && S.frame; }
void atvStage(App& a, ImVec2 box) { loadState(); uploadFrame(a); picture(a, box); }   // above the spectrum: it takes the new frames itself, whatever tab is open
float atvAspect(const App& a) { return pictureAspect(a); }

extern const ModeUi kAtvUi;
const ModeUi kAtvUi = {
    .sideTitle = "CHANNEL",
    .tabName = "Video",
    .tabIcon = Ic::Tv,
    .tab = tab,
    .receiver = receiver,
    .stream = false,
    .list = list,
    .panels = panels,
    .status = status,
    .summary = summary,
    .tuner = tuner,
    .decoder = decoder,
    .synth = synth,
    .tick = tick,
    .meters = meters,
};
