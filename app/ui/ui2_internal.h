// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The shared declarations of the main window (ui2*.cpp): the theme, the small widgets, the shell (menu row, control
// row, status line, side panel) and the body. Everything lives in namespace ui2 except the entry points in app.h.
// Included by ui2.cpp, ui2_theme.cpp, ui2_widgets.cpp, ui2_shell.cpp, ui2_dock.cpp and app/general/general_screen.cpp (the 4.0 General screen).
#pragma once
#include "touch.h"
#include "kit/kit.h"
#include "../app.h"
#include "typography.h"
#include "imgui_internal.h"   // RenderArrow for the folding mode groups

void modePickerButtonSized(App& a, const char* id, float w);   // ui/mode_picker.cpp: the mode button, narrower in a small window

namespace ui2 {

struct UiTheme { ImVec4 bg, rail, head, edge, ctlEdge, text, dim, bright, accent, select, frame, button, plotBg, series[8]; };   // palette_data.h
extern UiTheme T;
extern ImVec2 gViewMenuCentre;
}  // namespace ui2
bool signalSnr(const App& a, float& db);   // meter_ui.cpp: the mode's signal to noise ratio, false when it measures none
#define kBg T.bg
#define kRail T.rail
#define kEdge T.edge
#define kText T.text
#define kDim T.dim
#define kBright T.bright
#define kAccent T.accent

namespace ui2 {

// ui2_theme.cpp
void themeChoice(App& a, bool menu);
void dataFolderChoice();
void timeDisplayChoice(bool menu);

// ui2_widgets.cpp
void autoRange(App& a);
ImU32 u32(ImVec4 c);
void beginPane(const char* id, ImVec2 size, bool autoH = false);
void endPane();
extern bool gFreqHovered;
float freqDigits(App& a, float fontSize = 30.f);
float freqDigitsFor(App& a, double& mhz, const std::function<void(double)>& tune, float fontSize = 30.f);   // the readout for another frequency (TX)
bool runButton(bool running, float size, const char* tip = nullptr, bool rxWord = false);   // rxWord: "Receive" instead of "Start"
bool section(const char* title, bool openByDefault = true);
void signalMeters(App& a, float x, float y, float w, float h);   // the SNR and ADC bars of the control row
void volumeControl(App& a, float w, bool record = true);   // mute, volume, the sound settings and the record button
bool splitter(const char* id, bool vertical, float thick, float len, float& val, float curPx, float minPx, float maxPx, float sign, App& a);
float clampPx(float v, float lo, float hi);
void chip(const char* label, bool sel, bool& clicked);

// ui2_shell.cpp
float statusStripBlockHeight();
void summaryText(App& a, std::string& l1, std::string& l2);   // what is being received in two lines: the station, the state with its numbers
void sidebar(App& a);
void dataPanel(App& a, bool specShow = false);   // the mode's name and status lines, at the top of the right column; specShow: the button that
                                                 // brings the folded spectrum back, at the start of the title bar
void sideDisplayBody(App& a);        // the bodies of sidebar()'s sections, also in the General screen's sidebar (general_screen.cpp)
bool sideDecoderShown(const App& a);
void sideLogBody(App& a);
float menuBar(App& a);
void restoreDefaultView(App& a);   // desktop (not touch), no workspace, no docking: always reachable (Ctrl+Shift+M, View, Settings)
void topBar(App& a, ImVec2 disp);
void bottomBar(App& a, ImVec2 disp);
void tgRect(App& a, int id);
void logConsole(App& a, float h);

// ui2_dock.cpp (View > Docking)
void dockBody(App& a, float bodyH);   // the body with docking on: the status line and the dock space
void dockPanes(App& a);               // the built-in panels as windows, after the root window
void dockMenu(App& a);                // View > Docking

}  // namespace ui2
