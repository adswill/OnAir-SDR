// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OnAir UI kit: small components on top of Dear ImGui (ImGui stays). Rules (docs/UI-KIT.md): toolbars are FlowRow, never SameLine chains;
// no literal colours or sizes in panels (theme_tokens.h); one component per job so a fix lands everywhere.
#pragma once
#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <cmath>
#include "theme_tokens.h"
#include "../theme.h"
#include "../icons.h"
#include <string>
#include <map>
#include <type_traits>
struct App;

#include "input_done.h"   // kit::inputIntDone
namespace kit {

// ---- tabs: a flat strip, the selected tab filled with the accent tint, a thin rule under the strip
bool beginTabs(const char* id);               // closes with endTabs() only when it returned true
bool tab(const char* label, bool forceSelect = false);   // closes with endTab() only when it returned true
void endTab();
void endTabs();

// ---- buttons and switches
bool button(const char* label, bool primary = false);
bool toggleButton(const char* label, bool* on);          // looks pressed (accent tint) while on
bool checkbox(const char* label, bool* on);
bool sw(const char* label, bool* on);                    // a switch: track and knob, label on the right
bool iconButton(const char* id, Ic icon, const char* tip, bool active);   // a square icon button for rails and bars
bool sliderValue(const char* label, float* v, float lo, float hi, const char* fmt = "%.1f", float width = 0);   // the value is written on the track
bool combo(const char* label, int* cur, const char* const* items, int n, float width = 0);

// ---- containers
// a tool-window header: title, fold arrow, optional right-side actions drawn between beginHeaderRight() and endHeaderRight()
bool panelHeader(const char* title, bool* open, const char* rightText = nullptr);   // returns true when the arrow / bar was clicked
void sectionHeader(const char* title);                   // a small heading with a 1 px rule; no gap above the first one
// counts by type as rows, the most common first: the whole name, a bar of a fixed thickness, the number. For "frames by type" and the like:
// upright bars stretched to the panel's height and cut their names to one letter on a narrow panel. dimType: a type drawn paler (-1: none)
void countRows(const char* id, ImVec2 size, const uint64_t* counts, int n, const char* (*label)(int), int dimType = -1, bool live = true);
bool collapsingSection(const char* title, bool openByDefault = true);

// a row that wraps: items go on one line while they fit, then continue on the next. Nothing is ever clipped.
void beginFlow(float rightReserve = 0);                  // rightReserve: width kept at the end for a right-aligned group
void flowItem(float width);                              // call before each item with its width; wraps when it does not fit
void flowRight(float width);                             // the next item goes to the right edge of the first line (if there is room)
void endFlow();

bool beginTable(const char* id, int columns, const char* const* headers = nullptr);   // thin row separators, rowH rows
void endTable();

void statusBarBegin(float width);                        // a 1 px rule on top, bg1 fill, monospace text
void statusBarEnd();

void tooltip(const char* text, const char* keyHint = nullptr);   // after an item: shown on hover with an optional "[F6]" hint

void gallery(App& a, ImVec2 disp);                // kit_gallery.cpp: every component on one page (--kitgallery)

// a flow row of composite items (each item may draw several widgets): the width of every item is remembered from the last frame, so an
// item that would pass the right edge starts the next line. Nothing is clipped at any width.
class FlowAuto {
public:
    FlowAuto(float x0, float rightEdge, float gap) : x0_(x0), right_(rightEdge), gap_(gap) {}
    template <class F> void item(const char* id, F&& draw) {
        float& w = widths()[ImGui::GetID(id)];
        if (!first_) {
            if (lastRight_ + gap_ + w > right_) { ImGui::SetCursorScreenPos(ImVec2(x0_, lineBottom_ + gap_)); lineBottom_ = 0; }
            else ImGui::SameLine(0, gap_);
        }
        const float sx = ImGui::GetCursorScreenPos().x;
        draw();
        lastRight_ = ImGui::GetItemRectMax().x;
        lineBottom_ = std::max(lineBottom_, ImGui::GetItemRectMax().y);
        w = lastRight_ - sx;
        first_ = false;
    }
private:
    static std::map<ImGuiID, float>& widths() { static std::map<ImGuiID, float> m; return m; }
    float x0_, right_, gap_, lastRight_ = 0, lineBottom_ = 0;
    bool first_ = true;
};

// ---- notices (Rare catch, a badge earned, the software drawing hint): one row each in a strip the shell keeps free above the status line,
// so a notice never covers a plot, a list or a control. Call noticeSlot() just before the notice's Begin() and pass the flags it returns:
// it places the window in its row (one line, the strip's width). `id` is the window's name, the one given to Begin(). Where no strip is laid out (touch, the workspace canvas) the notice sits at
// the bottom right as before.
ImGuiWindowFlags noticeSlot(const char* id);
float noticeStripHeight();                    // the shell: the room to keep free this frame (the rows the notices of the last frame asked for)
void noticeStripAt(ImVec2 min, float width);  // the shell: where that room is

// a panel over the right side of a map or radar (#970: the selected aircraft or ship): the map keeps the whole area, the panel starts under
// the map's top row of buttons. Call it inside the map's window right after drawing the map, with the map's rectangle.
void overlayPanel(const char* id, ImVec2 mapMin, ImVec2 mapMax, float width, void (*body)(void*), void* user);
template <class F> void overlayPanel(const char* id, ImVec2 mapMin, ImVec2 mapMax, float width, F&& body) {
    using B = std::remove_reference_t<F>;
    overlayPanel(id, mapMin, mapMax, width, [](void* u) { (*static_cast<B*>(u))(); }, (void*)&body);
}

// ---- status and empty states
enum class Status { Ok, Warn, Error, Off };
void statusText(Status st, const char* text);   // a status is never colour alone: a drawn glyph (check, warning, cross, dot) plus the word, in the status colour
// a panel shows at most one warning line: warnLine queues it during the frame, warnFlush draws the highest-priority one and drops the rest
// (until the next frame). Call warnFlush once at the end of the panel. The text is copied.
void warnLine(int prio, const char* text, bool error = false);
void warnFlush();
// what an empty plot, table or pane says: the message centred in the room that is left, dim, wrapped; with `action` a primary button under it (true when clicked)
bool emptyState(const char* message, const char* action = nullptr);
// a collapsible section for advanced settings: an arrow and the label (tr'd), closed by default; `open` is the caller's state, flipped by a click
// on the arrow or the label. Returns the state after the click.
bool advancedSection(const char* label, bool& open);

// ---- meters
void meter(float frac, float width, float warnAt = 0.8f, float errorAt = 0.95f);   // a level bar: ok colour, then warn, then error (an analogue dial when Settings > Appearance > Meters says so)
// Meters: Bars (the default) or Analogue dials (Settings > Appearance > Meters, pref "meterStyle"; settingsFrame copies it here). Every level / gain / S-meter bar
// asks dialsOn() first and, when it is true, draws dial() in the room the bar had, so one setting switches them all.
bool& dialsOn();
// The level bar (kit/level.cpp, rules in level_logic.h): one solid bar on a quiet track, in the colour of the zone its value is in. It rises at once
// and falls slower, a thin line holds the highest value for a second, and the warning and error zones show faintly before they are reached. Every level, SNR and S-meter
// bar draws this one; the number stands beside it, exact.
struct LevelSpec {
    float warnAt = 1, errorAt = 1;          // zone edges as fractions of the scale; 1: no such zone
    float lowAt = 0;                        // below it the lit part stays grey: too weak to be of use
    float noiseAt = 0;                      // the noise's place on the scale: grey up to it, colour above, so the coloured part is the signal
    float peak = -1;                        // the measured peak on the same scale; < 0: the highest value of the bar itself
    bool hold = true;                       // show the held peak; false for what is no level (progress, a score)
    float mark = -1;                        // a set level (squelch, target), a line across the bar; < 0 none
    ImVec4 colour = ImVec4(0, 0, 0, 0);     // the lit part below the zones; alpha 0: the ok colour
    ImVec4 markColour = ImVec4(0, 0, 0, 0); // alpha 0: the warning colour
    int ticks = 0;                          // steps of the scale drawn under the bar (3 px below it); 0 none
    float rowH = 0;                         // levelItem: the row the bar is centred in
    bool dim = false;                       // not live: empty
    bool clip = false;                      // clipping now: the end of the bar stays red for two seconds
};
void levelBar(ImDrawList* dl, ImGuiID id, ImVec2 p, ImVec2 size, float frac, const LevelSpec& spec = {});   // drawn at a place, takes no room
void levelItem(const char* id, float frac, ImVec2 size, const LevelSpec& spec = {});                       // as an item. size.x <= 0: the width left less that much; size.y <= 0: 9 px
void levelText(const char* id, float frac, ImVec2 size, const char* text, const LevelSpec& spec = {});     // a value with its bar under it, in one box
struct DialSpec {
    float warnAt = 0.8f, errorAt = 0.95f;   // zone edges as fractions of the scale: ok colour up to warnAt, warn up to errorAt, error above
    bool big = false;                       // the large version (S-meter): tick labels, bigger needle
    bool dim = false;                       // not live: grey zones, needle at rest
    float mark = -1;                        // a marker on the scale (squelch, target), fraction; < 0 none
    float peak = -1;                        // an own peak-hold fraction; < 0 the dial keeps its own
    const char* text = nullptr;             // the value as text, drawn next to the dial when there is room
    const char* loLabel = nullptr; const char* hiLabel = nullptr;   // the scale's end labels (big only)
};
// frac 0..1 along the scale (dial_logic.h maps values; log scales are the caller's to apply with dial::fraction). size.x < 0: the width left; size.y <= 0: compact height
void dial(const char* id, float frac, ImVec2 size, const DialSpec& spec = {});
void labelValue(const char* label, const char* fmt, ...);        // a dim label and a value, same line

}  // namespace kit
