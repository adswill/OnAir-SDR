// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The click-through test (docs/UI-DRIVE.md). It sees the widgets through the hooks the screen reader support added to ImGui
// (app/ui/a11y_tree.h), and works them with mouse and key events, so the app runs the same code as for a user.
// The script is ordinary straight-line code on a thread of its own, but it never runs at the same time as the app: the frame
// loop hands over after each frame (frameEnd) and waits until the script asks for the next one (wait()).
//
// Environment: DECT2_UIDRIVE = search | modes | buttons      what to do
//              DECT2_UIDRIVE_UI = new | classic | touch     in which interface
//              DECT2_UIDRIVE_SHARD = k/n                    modes and buttons: every n-th one starting at k (1-based)
#include "dect2/common/incognito.h"
#include "ui_drive.h"
#include "../app.h"
#include "../i18n/i18n.h"
#include "../scan/fast_scan_ui.h"
#include "imgui_internal.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <set>
#include <functional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#ifndef _WIN32
#include <pthread.h>
#endif

namespace uidrive {
namespace {

struct Item {
    ImGuiID id = 0, win = 0, root = 0;
    std::string label, value;
    int status = 0, kind = 0, mode = -1;
    ImRect rect, clip;
    bool disabled = false;
};

struct Event { int type = 0; float x = 0, y = 0; int key = 0; bool down = false; std::string text; };   // 1 mouse, 2 button, 3 key, 4 text

struct Sync {
    std::mutex mu;
    std::condition_variable cv;
    bool scriptTurn = false;
};

bool gOn = false;
std::atomic<bool> gDone{false};
int gExit = 0;
App* gApp = nullptr;
ImGuiContext* gCtx = nullptr;
Sync* gSync = nullptr;                      // never freed: the script thread may still be waiting at exit
std::vector<Item> gNow, gLast;
std::unordered_map<ImGuiID, size_t> gNowAt;
std::vector<Event> gEvents;
std::atomic<long> gFrames{0};
std::atomic<long long> gWorkUs{0};          // microseconds the frames took to build their windows and draw (addWorkTime)
std::string gStep = "start";
std::mutex gStepMu;
#ifndef _WIN32
pthread_t gMain;                            // the frame loop's thread: a hang is reported with its stack
#endif

// ---- counters and failures
long gClicks = 0, gActivated = 0, gQueries = 0, gModesOpened = 0, gModesStarted = 0;
std::set<std::string> gBoxes;               // the text boxes typed into, by window and label
std::vector<std::string> gFailures;
bool gCutShort = false;                     // a part of the buttons crawl ran out of time

// DECT2_UIDRIVE_LOG: a file of its own (a Windows program has no console), else standard output
FILE* out() {
    static FILE* f = [] {
        const char* p = std::getenv("DECT2_UIDRIVE_LOG");
        FILE* x = p && *p ? dect2::saveFopen(p, "w") : nullptr;
        return x ? x : stdout;
    }();
    return f;
}
void note(const std::string& s) { std::fprintf(out(), "ui-drive: %s\n", s.c_str()); std::fflush(out()); }
struct StepTime { double s; long frames; std::string step; };
std::vector<StepTime> gStepTimes;           // the steps of the current part of a scenario and their time (lap() names the slowest)
double now();
void say(const std::string& s) {
    static double t0 = 0;
    static long f0 = 0;
    std::string prev;
    { std::lock_guard<std::mutex> lk(gStepMu); prev = gStep; gStep = s; }
    const double t = now();
    const long f = gFrames.load();
    if (t0 > 0) gStepTimes.push_back({t - t0, f - f0, prev});
    t0 = t;
    f0 = f;
    note(s);
}
void fail(const std::string& s) {
    gFailures.push_back(s);
    say("FAIL: " + s);
}

// ---------------------------------------------------------------------------------------------------- what the frame drew
void (*sItemHook)(ImGuiID, float, float, float, float) = nullptr;
void (*sInfoHook)(ImGuiID, const char*, int) = nullptr;
void (*sValueHook)(ImGuiID, int, const char*, const char*) = nullptr;

bool mine() {
    if (GImGui != gCtx) return false;
    ImGuiWindow* w = GImGui->CurrentWindow;
    return w && !((w->RootWindow ? w->RootWindow : w)->Flags & ImGuiWindowFlags_Tooltip);
}
// a popup or sub-menu is a window of its own; a scrolling area belongs to the window around it
ImGuiWindow* owner(ImGuiWindow* w) {
    while ((w->Flags & ImGuiWindowFlags_ChildWindow) && !(w->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_ChildMenu)) && w->ParentWindow) w = w->ParentWindow;
    return w;
}
Item* itemFor(ImGuiID id) {
    auto f = gNowAt.find(id);
    if (f != gNowAt.end()) return &gNow[f->second];
    ImGuiWindow* w = GImGui->CurrentWindow;
    gNowAt[id] = gNow.size();
    gNow.emplace_back();
    Item& it = gNow.back();
    it.id = id;
    it.win = w->ID;
    it.root = owner(w)->ID;
    it.clip = w->ClipRect;
    return &it;
}
void hookItem(ImGuiID id, float x0, float y0, float x1, float y1) {
    if (sItemHook) sItemHook(id, x0, y0, x1, y1);
    if (!mine()) return;
    Item* it = itemFor(id);
    it->rect = ImRect(x0, y0, x1, y1);
    it->clip = GImGui->CurrentWindow->ClipRect;
    it->disabled = (GImGui->LastItemData.ItemFlags & ImGuiItemFlags_Disabled) != 0;
}
void hookInfo(ImGuiID id, const char* label, int flags) {
    if (sInfoHook) sInfoHook(id, label, flags);
    if (!mine()) return;
    Item* it = itemFor(id);
    it->label = label ? label : "";
    it->status = flags;
}
void hookValue(ImGuiID id, int kind, const char* t, const char* e) {
    if (sValueHook) sValueHook(id, kind, t, e);
    if (!mine()) return;
    Item* it = itemFor(id);
    it->kind = kind;
    if (t) it->value.assign(t, e ? e : t + std::strlen(t));
}
void hooksOn() {   // the screen reader support sets or clears its hooks every frame: ours go on top and pass everything on
    if (ImGuiA11yItemHook != hookItem) { sItemHook = ImGuiA11yItemHook; ImGuiA11yItemHook = hookItem; }
    if (ImGuiA11yInfoHook != hookInfo) { sInfoHook = ImGuiA11yInfoHook; ImGuiA11yInfoHook = hookInfo; }
    if (ImGuiA11yValueHook != hookValue) { sValueHook = ImGuiA11yValueHook; ImGuiA11yValueHook = hookValue; }
}

// ---------------------------------------------------------------------------------------------------- script side: waiting and input
void wait(int frames = 1) {
    std::unique_lock<std::mutex> lk(gSync->mu);
    for (int i = 0; i < frames; i++) {
        gSync->scriptTurn = false;
        gSync->cv.notify_all();
        gSync->cv.wait(lk, [] { return gSync->scriptTurn; });
    }
}
double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

void mouseTo(ImVec2 p) { gEvents.push_back({1, p.x, p.y, 0, false, {}}); }
void button(bool down) { gEvents.push_back({2, 0, 0, 0, down, {}}); }
void keyEvent(int key, bool down) { gEvents.push_back({3, 0, 0, key, down, {}}); }
void chars(const std::string& s) { gEvents.push_back({4, 0, 0, 0, false, s}); }
void press(ImGuiKey k) { keyEvent(k, true); wait(); keyEvent(k, false); wait(); }
void chord(ImGuiKey mod, ImGuiKey k) { keyEvent(mod, true); keyEvent(k, true); wait(); keyEvent(k, false); keyEvent(mod, false); wait(); }

// ---------------------------------------------------------------------------------------------------- finding things
const Item* byId(ImGuiID id) {
    for (const Item& it : gLast) if (it.id == id) return &it;
    return nullptr;
}
// the label as the user reads it: without the "##..." part
std::string shown(const std::string& label) {
    const size_t p = label.find("##");
    return p == std::string::npos ? label : label.substr(0, p);
}
std::string windowName(ImGuiID root) {
    ImGuiWindow* w = ImGui::FindWindowByID(root);
    return w ? std::string(w->Name) : std::string("?");
}
std::string keyOf(const Item& it) {
    std::string w = windowName(it.root);
    const size_t p = w.find("###");
    if (p != std::string::npos) w = w.substr(p);
    return w + " / " + it.label;
}
ImGuiID findLabel(const std::string& label) {
    for (const Item& it : gLast) if (!it.disabled && it.label == label) return it.id;
    return 0;
}
ImGuiID findModeRow(int mode, ImGuiID notThis = 0) {
    for (const Item& it : gLast) if (it.mode == mode && it.id != notThis) return it.id;
    return 0;
}
bool onScreen(const Item& it) {
    const ImVec2 c = it.rect.GetCenter(), d = ImGui::GetIO().DisplaySize;
    return it.clip.Contains(c) && c.x >= 0 && c.y >= 0 && c.x < d.x && c.y < d.y;
}

// ---------------------------------------------------------------------------------------------------- working things
// Clicks the item with the mouse; scrolls it into view first. Where something else covers it, it is activated the way
// keyboard navigation does it. false: the item is not in the frame.
bool click(ImGuiID id) {
    for (int attempt = 0; attempt < 3; attempt++) {
        const Item* it = byId(id);
        if (!it) return false;
        if (!onScreen(*it)) {
            if (ImGuiWindow* w = ImGui::FindWindowByID(it->win)) ImGui::ScrollToRectEx(w, it->rect, ImGuiScrollFlags_KeepVisibleCenterX | ImGuiScrollFlags_KeepVisibleCenterY);
            wait(2);
            continue;
        }
        mouseTo(it->rect.GetCenter());
        wait(2);   // hovering draws the tooltip, which is code too
        if (GImGui->HoveredIdPreviousFrame == id || GImGui->HoveredId == id) {
            button(true); wait(); button(false); wait(2);
            gClicks++;
            return true;
        }
        break;
    }
    if (!byId(id)) return false;
    ImGui::ActivateItemByID(id);
    wait(3);
    gClicks++;
    gActivated++;
    return true;
}

std::vector<std::string> utf8Chars(const std::string& s) {
    std::vector<std::string> out;
    for (size_t i = 0; i < s.size();) {
        size_t n = 1;
        while (i + n < s.size() && ((unsigned char)s[i + n] & 0xC0) == 0x80) n++;
        out.push_back(s.substr(i, n));
        i += n;
    }
    return out;
}
// ImGui swaps Cmd and Ctrl in key events on a Mac: "select all" there has to be sent as Super, or nothing is cleared
void clearBox() { chord(ImGui::GetIO().ConfigMacOSXBehaviors ? ImGuiMod_Super : ImGuiMod_Ctrl, ImGuiKey_A); press(ImGuiKey_Delete); }
// into the box that has the keyboard: one character a frame, as typed, for the first 12 (the states a parser sees on the way: "-", "-1.",
// "-1.5e"); the rest of a longer text in one frame, which ImGui adds character by character in that frame (the same text in the box).
// 5.4: the 118-character text alone took 118 frames a box, about half of a buttons part's frames (20 min on Linux)
void typeText(const std::string& text) {
    const std::vector<std::string> cs = utf8Chars(text);
    std::string rest;
    for (size_t i = 0; i < cs.size(); i++) {
        if (i < 12) { chars(cs[i]); wait(); } else rest += cs[i];
    }
    if (!rest.empty()) { chars(rest); wait(); }
    wait();
    gQueries++;
}
bool focusBox(ImGuiID id) {
    const Item* it = byId(id);
    if (!it) return false;
    if (GImGui->ActiveId == id) return true;
    gBoxes.insert(keyOf(*it));
    return click(id);
}
bool replaceText(ImGuiID id, const std::string& text) {
    if (!focusBox(id)) return false;
    clearBox();
    typeText(text);
    return true;
}

// The box holds what was just typed, or its start in a short box. Without this a box that is never cleared passes unnoticed.
// (Characters beyond 16 bits are not kept as typed, so they are not compared.)
bool holds(ImGuiID id, const std::string& text) {
    for (const unsigned char c : text) if (c >= 0xF0) return true;
    const ImGuiInputTextState& st = GImGui->InputTextState;
    if (st.ID != id || !st.TextA.Data) return true;
    return text.compare(0, std::strlen(st.TextA.Data), st.TextA.Data) == 0;
}

// what people type, and what breaks string code
std::vector<std::string> queries(bool bigrams) {
    std::vector<std::string> q;
    for (char c = 'a'; c <= 'z'; c++) q.push_back(std::string(1, c));
    for (char c = '0'; c <= '9'; c++) q.push_back(std::string(1, c));
    for (const char* p : {" ", "  ", "-", "--", "+", ".", "/", "\\", "(", ")", "[", "]", "*", "?", "\"", "'", ",", ";", ":", "#", "##", "###", "%", "%s", "%s%s%s%n", "{}", "<>", "|", "&", "=",
                          "ADS-B", "ads b", "LoRa", "ANT+", "DECT", "Amazon", "Crossfire", "ft8", "1090", "433", "868.3", "dvb t2", "  dab  ",
                          "\xc4\x85\xc4\x8d\xc4\x99", "\xc3\x9f\xc3\x89\xc3\x91", "\xd0\xa0\xd0\xb0\xd0\xb4\xd0\xb8\xd0\xbe", "\xe5\xb9\xbf\xe6\x92\xad", "\xf0\x9f\x93\xbb",
                          "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa", "the quick brown fox jumps over the lazy dog and keeps typing"})
        q.push_back(p);
    if (bigrams) for (char a = 'a'; a <= 'z'; a++) for (char b = 'a'; b <= 'z'; b++) q.push_back(std::string{a, b});
    return q;
}

// ---------------------------------------------------------------------------------------------------- windows and dialogs
std::vector<ImGuiWindow*> openWindows() {
    std::vector<ImGuiWindow*> out;
    for (ImGuiWindow* w : GImGui->Windows)
        if (w->WasActive && !w->Hidden && owner(w) == w && !(w->Flags & ImGuiWindowFlags_Tooltip)) out.push_back(w);
    return out;
}
// what is on screen, for the log of a failure
std::string screenState() {
    std::string s = "state: popups [";
    for (const ImGuiPopupData& p : GImGui->OpenPopupStack) s += std::string(p.Window ? p.Window->Name : "(not drawn yet)") + "; ";
    s += "] windows [";
    for (ImGuiWindow* w : openWindows()) s += std::string(w->Name) + "; ";
    s += std::string("] focused window ") + (GImGui->NavWindow ? GImGui->NavWindow->Name : "none");
    if (const Item* it = GImGui->ActiveId ? byId(GImGui->ActiveId) : nullptr) s += ", active item " + keyOf(*it);
    return s;
}
std::set<ImGuiID> windowIds() {
    std::set<ImGuiID> s;
    for (ImGuiWindow* w : openWindows()) s.insert(w->ID);
    return s;
}
// a popup or drop-down that was not open in `base`
bool extraPopup(const std::set<ImGuiID>& base) {
    for (const ImGuiPopupData& p : GImGui->OpenPopupStack) if (p.Window && !base.count(p.Window->ID)) return true;
    return false;
}
// closes what was opened since `base`: Escape for popups and drop-downs, the close button for windows
void closeExtras(const std::set<ImGuiID>& base) {
    for (int round = 0; round < 8; round++) {
        if (extraPopup(base)) { press(ImGuiKey_Escape); wait(); }
        bool any = false;
        for (ImGuiWindow* w : openWindows()) {
            if (base.count(w->ID) || !w->HasCloseButton) continue;
            const ImGuiID x = ImHashStr("#CLOSE", 0, w->ID);
            if (byId(x) && click(x)) { any = true; break; }
        }
        if (!any && !extraPopup(base)) return;
    }
    if (extraPopup(base)) {   // a popup that ignores Escape: close it from outside, so the rest of the test is not stuck behind it
        say(N_("closing a popup that Escape does not close"));
        ImGui::ClosePopupToLevel(0, false);
        wait(2);
    }
}

// The first-start screens, walked to the end so their code runs: the setup (every page, then "Skip setup", which changes
// nothing; the test script opens it with DECT2_SETUP), and any question.
// "Nothing to press" has to hold for a few seconds before it counts.
void firstStart() {
    say(N_("first start: through the opening screens"));
    const char* const answers[] = {"Not now", "Maybe later", "Next", "Skip setup", "Finish", "Skip", "Cancel", "Dismiss", "OK", "Close"};
    std::unordered_map<ImGuiID, int> tries;
    const double t0 = now();
    double quiet = t0;
    for (int step = 0; step < 80 && now() - t0 < 180;) {
        wait();
        ImGuiID found = 0;
        std::string what;
        for (const char* a : answers) {
            for (const Item& it : gLast) if (!it.disabled && shown(it.label) == tr(a) && tries[it.id] < 40) { found = it.id; what = a; break; }
            if (found) break;
        }
        if (!found) {
            if (now() - quiet > 4.0 && now() - t0 > 8.0) break;   // the public map question comes after a while
            continue;
        }
        tries[found]++;
        step++;
        say("first start: " + what);
        click(found);
        wait(10);
        quiet = now();
    }
    if (gApp->setupOpen) fail("first start: the setup stays open");
    if (ImGui::GetTopMostPopupModal()) fail("first start: a dialog stays open: " + std::string(ImGui::GetTopMostPopupModal()->Name));
}

// ---------------------------------------------------------------------------------------------------- the interfaces' mode lists
enum class Ui { New, Touch };
Ui gUi_ = Ui::New;
const char* uiName() { return gUi_ == Ui::New ? "new" : "touch"; }

void scrollTops() {
    for (ImGuiWindow* w : GImGui->Windows) if (w->WasActive && !w->Hidden && w->ScrollMax.y > 0) ImGui::SetScrollY(w, 0);
    wait(2);
}
// Start without a radio: the app picks the first radio it finds, and a runner has a network transmitter entry that never starts
void useTestSignal() { if (!gApp->engine.running()) gApp->devIdx = 0; }
// Starts or stops with the run button of whatever is on screen: the one of the control row ("##run"), or
// a "Start"/"Stop" button elsewhere; the Space key where neither is drawn.
void setRunning(bool want) {
    if (gApp->engine.running() == want) return;
    if (want) useTestSignal();
    const std::string word = tr(want ? "Start" : "Stop");
    ImGuiID id = 0;
    for (const Item& it : gLast) {
        const bool icon = it.label.size() >= 5 && it.label.compare(it.label.size() - 5, 5, "##run") == 0;
        if (!it.disabled && (icon || shown(it.label) == word)) { id = it.id; break; }
    }
    if (id) click(id);
    else if (gUi_ == Ui::New) press(ImGuiKey_Space);
    const double t0 = now();
    while (now() - t0 < (want ? 0.6 : 0.2)) wait();   // a started receiver runs for a while with the interface on it
}

// 5.4: a panel's background work (Signal Lab's analysis, a fast scan opening the radio) shows or enables its controls only when it ends.
// With frames 15x faster after the pop-out fix the crawl got there first and missed them (candidates, Bytes, Mode Builder, scan settings):
// wait by the clock, not by frames. An analysis ends by itself (fail when it does not); a fast scan sweeps until stopped, so it gets
// 2 s to show its spectrum and hits, then is stopped like its Stop button does: its settings are enabled again for the crawl
// (waiting for it to end cost 68 x 60 s on arm64, release rehearsal 50645741840)
// 5.4: the same for Mode Builder's test signal (Clear and the exports need its frames), the Passes orbit download, the Live rooms check
// (its consent box opens when it ends) and Share this radio's connection test. These end by themselves but may need the network: 20 s
bool waitIdle(const std::string& step) {
    const auto busy = [] { return protolabBusy() || modebuilderBusy() || passesBusy() || roomsBusy() || websharePreviewBusy(); };
    if (!busy() && !fastscanui::running()) return false;
    const double t0 = now();
    while ((protolabBusy() && now() - t0 < 60) || ((modebuilderBusy() || passesBusy() || roomsBusy() || websharePreviewBusy()) && now() - t0 < 20) ||
           (fastscanui::running() && now() - t0 < 2))
        wait();
    if (protolabBusy()) fail("buttons: " + step + ": Signal Lab analysis still running after 60 s");
    if (fastscanui::running()) fastscanui::stop();
    wait(3);   // the result is drawn the frame after
    return true;
}

// a shortcut typed while a text box has the keyboard goes into the box: leave the box first
void leaveBox() { if (GImGui->ActiveId) { ImGui::ClearActiveID(); wait(2); } }
ImGuiID pickerBox() {
    if (ImGuiID id = findLabel("##mpq")) return id;
    leaveBox();
    press(ImGuiKey_M);
    wait(3);
    return findLabel("##mpq");
}
// the search box of the mode list, opened when it is not on screen
ImGuiID modeListBox() {
    if (gUi_ == Ui::New) return pickerBox();
    if (ImGuiID id = findLabel("##tmodeq")) return id;
    for (const Item& it : gLast)   // the mode button of the top bar ("<mode>  v##modechip", touch_shell.cpp)
        if (!it.disabled && it.label.find("##modechip") != std::string::npos) { click(it.id); break; }
    wait(3);
    return findLabel("##tmodeq");
}
ImGuiID paletteBox() {
    if (ImGuiID id = findLabel("##cmdq")) return id;
    leaveBox();
    chord(ImGuiMod_Ctrl, ImGuiKey_K);
    wait(3);
    return findLabel("##cmdq");
}

// ---------------------------------------------------------------------------------------------------- scenario: search
void typeAll(const char* name, ImGuiID (*open)(), bool bigrams, bool names, bool walk) {
    say(std::string("search: ") + name);
    ImGuiID box = open();
    if (!box) { fail(std::string("search: the ") + name + " search box did not open"); say(screenState()); return; }
    std::vector<std::string> q = queries(bigrams);
    if (names) for (int i = 0; i < kNumModes; i++) q.push_back(kModes[i].name);
    size_t n = 0;
    for (const std::string& s : q) {
        box = open();
        if (!box) { fail(std::string("search: the ") + name + " search box went away after \"" + q[n ? n - 1 : 0] + "\""); say(screenState()); return; }
        say(std::string("search: ") + name + ": \"" + s + "\"");
        if (!replaceText(box, s)) say(std::string("search: ") + name + ": could not type, " + screenState());
        else if (!holds(box, s)) { fail(std::string("search: the ") + name + " search box does not hold \"" + s + "\" after typing it"); return; }
        if (walk && n % 7 == 0) { press(ImGuiKey_DownArrow); press(ImGuiKey_DownArrow); press(ImGuiKey_UpArrow); press(ImGuiKey_PageDown); }
        n++;
    }
    // and a result picked with Enter, as people do
    for (const char* s : {"fm", "ads", "ant", "dect", "ft8", "zzzz"}) {
        box = open();
        if (!box) break;
        say(std::string("search: ") + name + ": Enter on \"" + s + "\"");
        replaceText(box, s);
        press(ImGuiKey_Enter);
        wait(10);
    }
}

void scenarioSearch() {
    const std::set<ImGuiID> base = windowIds();
    if (gUi_ == Ui::Touch) {
        typeAll("mode list", modeListBox, true, true, false);
        if (ImGuiID box = modeListBox()) replaceText(box, "");
        closeExtras(base);
    } else {
        typeAll("mode list (M)", pickerBox, true, true, true);
        closeExtras(base);
        typeAll("command palette (Ctrl+K)", paletteBox, false, true, true);
        closeExtras(base);
        // the Modes shown window, from the palette
        say(N_("search: Modes shown"));
        if (ImGuiID box = paletteBox()) {
            replaceText(box, "Modes shown");
            press(ImGuiKey_Enter);
            wait(5);
            if (ImGuiID q = findLabel("##modevisq")) {
                for (const std::string& s : queries(false)) { say("search: Modes shown: \"" + s + "\""); replaceText(q, s); }
                replaceText(q, "");
            } else fail("search: the Modes shown window did not open");
            closeExtras(base);
        }
    }
}

// ---------------------------------------------------------------------------------------------------- scenario: every mode
void startStopAndTabs(const ModeDef& m) {
    useTestSignal();
    scrollTops();
    if (!gApp->engine.running()) say(std::string("modes: Start ") + m.name);
    setRunning(true);
    if (gApp->engine.running()) gModesStarted++;
    // every tab the mode shows, once
    std::vector<ImGuiID> tabs;
    for (const Item& it : gLast) if (it.kind == ImGuiA11yValue_Tab && !it.disabled) tabs.push_back(it.id);
    for (ImGuiID t : tabs) {
        const Item* it = byId(t);
        if (!it) continue;
        say(std::string("modes: ") + m.name + ": tab " + shown(it->label));
        click(t);
        wait(4);
    }
    say(std::string("modes: Stop ") + m.name);
    setRunning(false);
    wait(2);
}

void scenarioModes(int shard, int shards) {
    const std::set<ImGuiID> base = windowIds();
    int tried = 0;
    for (int i = shard; i < kNumModes; i += shards) {
        const ModeDef& m = kModes[i];
        tried++;
        say("modes: " + std::to_string(i + 1) + "/" + std::to_string(kNumModes) + " open " + m.name);
        ImGuiID box = modeListBox();
        if (!box) { closeExtras(base); box = modeListBox(); }
        if (!box) { fail("modes: the mode list did not open before " + std::string(m.name)); break; }
        replaceText(box, m.name);
        ImGuiID row = findModeRow(i);
        if (!row) { fail("modes: searching for \"" + std::string(m.name) + "\" does not list it"); continue; }
        click(row);
        wait(4);
        if (!modeSelected(*gApp, m)) { fail("modes: clicking " + std::string(m.name) + " does not select it"); continue; }
        gModesOpened++;
        closeExtras(base);
        startStopAndTabs(m);
        closeExtras(base);
    }
    if (tried > 5 && gModesStarted == 0) fail("modes: Start never started the receiver");
    if (gModesOpened < tried) fail("modes: opened " + std::to_string(gModesOpened) + " of " + std::to_string(tried));
}

// ---------------------------------------------------------------------------------------------------- scenario: buttons and boxes
// not pressed: they leave the program, change the interface or language under the test, or reach outside this computer
bool leftAlone(const std::string& label) {
    static const char* const part[] = {"Quit", "Exit", "Restart", "Update now", "Install", "Uninstall", "Download", "Upload", "Publish", "Send", "Submit", "Share on", "Sign in", "Log in",
                                       "Classic interface", "New interface", "Touch interface", "Touch", "Language", "Restore the default view", "Fullscreen", "Full screen",
                                       "Factory", "Erase", "Delete all", "Star on GitHub", "Transmit", "Arm",
                                       "incognito window"};   // starts a second copy of the app
    const std::string s = shown(label);
    for (const char* p : part) if (s.find(p) != std::string::npos) return true;
    return false;
}

void typeIntoBoxes(const std::string& where, std::set<std::string>& seen) {
    std::vector<ImGuiID> boxes;
    for (const Item& it : gLast) if (it.kind == ImGuiA11yValue_InputText && !it.disabled && !seen.count(keyOf(it))) { seen.insert(keyOf(it)); boxes.push_back(it.id); }
    for (ImGuiID id : boxes) {
        const Item* it = byId(id);
        if (!it) continue;
        say("buttons: " + where + ": type into " + keyOf(*it));
        const std::string before = it->value;
        for (const char* s : {"a", "test 123", "%s%n \"'<>", "\xc4\x85\xe5\xb9\xbf\xf0\x9f\x93\xbb", "999999999999999999999999999999", "-1.5e308",
                              "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"}) {
            if (!replaceText(id, s)) break;
        }
        if (replaceText(id, before)) press(ImGuiKey_Escape);
    }
}

struct Crawl {
    std::set<std::string> pressed;
    std::set<std::string> typed;
    std::unordered_map<std::string, int> reopened;
    long budget = 6000;
    double deadline = 0;                        // stop pressing here (0: no limit)
    int shard = 0, shards = 1, shardDepth = -1; // at this depth, only every shards-th control
    std::unordered_map<std::string, int> order;
    std::unordered_map<std::string, int> settled;
    // the main screen's crawl: menus (and menus in them) are opened by every part, and what they hold is shared out by its name; the
    // other controls of the main screen as before. 5.4: the Tools menu (Antenna designer, Mode Builder, Signal Lab ...) fell to one part
    // whole, which took 22 min while another took 3
    bool splitMenus = false;
    bool inMenus = true;                         // every control pressed on the way here opened a menu
    bool inPart(const Item& it, int depth) {
        if (shards <= 1) return true;
        if (splitMenus && inMenus && depth <= shardDepth) {
            if (it.kind == ImGuiA11yValue_Menu) return true;
            return std::hash<std::string>{}(keyOf(it)) % (size_t)shards == (size_t)shard;
        }
        if (depth == shardDepth) return order.emplace(keyOf(it), (int)order.size()).first->second % shards == shard;
        return true;
    }

    // a window's control counts once however it was reached; menus and drop-downs share their window names, so there the path counts too
    static std::string pressKey(const std::string& where, const Item& it) {
        const std::string k = keyOf(it);
        const bool shared = k.rfind("##Menu", 0) == 0 || k.rfind("##Combo", 0) == 0 || k.rfind("##Popup", 0) == 0;
        return shared ? where + " | " + k : k;
    }

    // presses every control of the windows `roots` (all windows when empty), and what each one opens, to a depth
    void windows(const std::string& where, const std::set<ImGuiID>& roots, int depth) {
        typeIntoBoxes(where, typed);
        for (int round = 0; round < 400 && budget > 0; round++) {
            if (deadline > 0 && now() > deadline) { if (!gCutShort) say(N_("buttons: time is up, the rest of this part is left out")); gCutShort = true; return; }
            const Item* next = nullptr;
            for (const Item& it : gLast) {
                if (it.disabled || it.label.empty() || it.mode >= 0) continue;
                if (!roots.empty() && !roots.count(it.root)) continue;
                if (it.kind == ImGuiA11yValue_InputText || it.kind == ImGuiA11yValue_Password || it.kind == ImGuiA11yValue_Slider || it.kind == ImGuiA11yValue_Drag || it.kind == ImGuiA11yValue_InputScalar) continue;
                if (leftAlone(it.label)) continue;
                if (pressed.count(pressKey(where, it))) continue;
                if (!inPart(it, depth)) continue;
                next = &it;
                break;
            }
            if (!next) {
                // controls that wait for background work (Mode Builder's exports, Passes' update, a consent box) appear when it ends:
                // look again once after it did; a window also needs a few frames to reach its size before its boxes are all in view
                if (!settled[where]++) { waitIdle(where); wait(6); typeIntoBoxes(where, typed); continue; }
                return;
            }
            const ImGuiID id = next->id;
            const std::string key = pressKey(where, *next);
            const std::string text = shown(next->label);
            const int kind = next->kind;
            pressed.insert(key);
            budget--;
            say("buttons: " + where + ": press " + keyOf(*next));
            const std::set<ImGuiID> before = windowIds();
            click(id);
            wait(3);
            waitIdle(where + ": " + text);
            std::set<ImGuiID> fresh;
            for (ImGuiID w : windowIds()) if (!before.count(w)) fresh.insert(w);
            if (!fresh.empty() && depth > 0) {
                const size_t had = pressed.size();
                const bool wasInMenus = inMenus;
                inMenus = inMenus && kind == ImGuiA11yValue_Menu;
                windows(where + " > " + text, fresh, depth - 1);
                inMenus = wasInMenus;
                closeExtras(before);
                // choosing an entry closes a menu or drop-down: open it again until every entry has had its turn
                if ((kind == ImGuiA11yValue_Menu || kind == ImGuiA11yValue_Combo) && pressed.size() > had && reopened[key]++ < 60) pressed.erase(key);
            } else typeIntoBoxes(where, typed);
        }
    }
};

// frames and seconds a part of a scenario took (the CI log: where a slow part spends its time)
void lap(const char* part) {
    static long f0 = 0;
    static double t0 = 0;
    static long long d0 = 0;
    const long f = gFrames.load();
    const double t = now();
    const long long d = gWorkUs.load();
    if (t0 > 0) note(std::string("time: ") + part + " " + std::to_string(f - f0) + " frames, " + std::to_string((int)(t - t0)) + " s, working " + std::to_string((int)((d - d0) / 1000000)) + " s");
    // 5.4: frames that wait far longer than they work (build their windows and draw) are something a click left running (a popped-out
    // window presenting every frame took an Intel crawl to 30 ms a frame for 20 min, release rehearsal 50623369038): fail and name the
    // slowest steps, so it cannot come back unseen. Building counts as work: the mode list's search is 15 ms of it on Intel
    if (t0 > 0 && f - f0 >= 300) {
        const double perFrame = (t - t0) / (f - f0), workPerFrame = (d - d0) / 1e6 / (f - f0);
        if (perFrame > 0.010 && perFrame > 10 * workPerFrame) {   // 10 ms: the fixed Intel crawl ran 4.5 ms a frame with a receiver on
            std::sort(gStepTimes.begin(), gStepTimes.end(), [](const StepTime& x, const StepTime& y) { return x.s > y.s; });
            std::string slowest;
            for (size_t i = 0; i < gStepTimes.size() && i < 5; i++)
                slowest += "\n  " + std::to_string((int)(gStepTimes[i].s * 1000)) + " ms, " + std::to_string(gStepTimes[i].frames) + " frames: " + gStepTimes[i].step;
            fail(std::string(part) + ": " + std::to_string((int)(perFrame * 1000)) + " ms a frame but working " + std::to_string((int)(workPerFrame * 1000)) +
                 " ms: something left running slows every frame; the slowest steps:" + slowest);
        }
    }
    gStepTimes.clear();
    f0 = f;
    t0 = t;
    d0 = d;
}

void scenarioButtons(int shard, int shards) {
    const std::set<ImGuiID> base = windowIds();
    Crawl c;
    c.shard = shard;
    c.shards = shards;
    c.shardDepth = 3;
    c.deadline = now() + 900;
    c.splitMenus = true;
    say(N_("buttons: the main screen"));
    c.windows("main screen", {}, 3);
    closeExtras(base);
    c.splitMenus = false;   // the palette's windows are shared out by name below
    lap("main screen");
    // every panel and action of the command palette (the View, Tools and Help windows are all in it)
    if (gUi_ != Ui::Touch) {
        std::vector<std::string> names;
        if (paletteBox()) {
            for (const Item& it : gLast) if (it.kind == ImGuiA11yValue_Selectable && windowName(it.root).find("Command palette") != std::string::npos) names.push_back(shown(it.label));
            closeExtras(base);
        } else fail("buttons: the command palette did not open");
        c.deadline = now() + 600;
        c.budget = 3000;
        int at = 0;
        for (const std::string& n : names) {
            if (at++ % shards != shard) continue;
            if (now() > c.deadline) { say(N_("buttons: time is up, the rest of the palette is left out")); gCutShort = true; break; }
            bool isMode = false;
            for (int i = 0; i < kNumModes; i++) if (n == kModes[i].name) isMode = true;
            if (isMode || leftAlone(n) || n == tr("Documentation") || n == tr("Troubleshooting")) continue;
            ImGuiID box = paletteBox();
            if (!box) { closeExtras(base); box = paletteBox(); }
            if (!box) { fail("buttons: the command palette did not open before " + n); break; }
            say("buttons: palette: " + n);
            const std::set<ImGuiID> before = windowIds();
            replaceText(box, n);
            press(ImGuiKey_Enter);
            wait(6);
            waitIdle("palette: " + n);
            std::set<ImGuiID> fresh;
            for (ImGuiID w : windowIds()) if (!before.count(w)) fresh.insert(w);
            if (!fresh.empty()) c.windows(n, fresh, 2);
            closeExtras(base);
        }
        lap("palette");
    }
    // the receiver running on the test signal, and the main screen's controls again
    say(N_("buttons: with the receiver running"));
    scrollTops();
    setRunning(true);
    if (gApp->engine.running()) {
        wait(60);
        Crawl r;
        r.budget = 800;
        r.deadline = now() + 240;
        r.shard = shard;   // each part presses its share of the main screen's controls (every part pressed all of them)
        r.shards = shards;
        r.shardDepth = 1;
        r.windows("running", {}, 1);
        closeExtras(base);
        setRunning(false);
        lap("running");
    }
    const size_t least = gUi_ == Ui::Touch ? 25 : shards > 1 ? 40 : 60;
    if (c.pressed.size() < least) fail("buttons: only " + std::to_string(c.pressed.size()) + " controls were found: the test is not seeing the interface");
}

// ---------------------------------------------------------------------------------------------------- the script
void script() {
    {
        std::unique_lock<std::mutex> lk(gSync->mu);
        gSync->cv.wait(lk, [] { return gSync->scriptTurn; });
    }
    const char* sc = std::getenv("DECT2_UIDRIVE");
    const std::string scenario = sc ? sc : "";
    int shard = 1, shards = 1;
    if (const char* s = std::getenv("DECT2_UIDRIVE_SHARD")) std::sscanf(s, "%d/%d", &shard, &shards);
    shards = std::max(1, shards);
    shard = std::max(1, std::min(shard, shards));
    say("scenario " + scenario + ", " + uiName() + " interface, " + std::to_string(kNumModes) + " modes");
    wait(5);
    firstStart();
    lap("start");
    if (scenario == "search") scenarioSearch();
    else if (scenario == "modes") scenarioModes(shard - 1, shards);
    else if (scenario == "buttons") scenarioButtons(shard - 1, shards);
    else fail("unknown scenario \"" + scenario + "\"");
    if (scenario != "buttons") lap(scenario.c_str());
    wait(10);
    say("SUMMARY scenario=" + scenario + " ui=" + uiName() + " modes_opened=" + std::to_string(gModesOpened) + " modes_started=" + std::to_string(gModesStarted) +
        " text_boxes=" + std::to_string(gBoxes.size()) + " queries=" + std::to_string(gQueries) + " clicks=" + std::to_string(gClicks) +
        " activated=" + std::to_string(gActivated) + " cut_short=" + std::to_string(gCutShort ? 1 : 0) + " frames=" + std::to_string(gFrames.load()) + " failures=" + std::to_string(gFailures.size()));
    for (const std::string& b : gBoxes) note("box " + b);
    for (const std::string& f : gFailures) note("FAILURE " + f);
    say(gFailures.empty() ? "PASS" : "FAILED");
    gExit = gFailures.empty() ? 0 : 5;
    gDone = true;
    std::unique_lock<std::mutex> lk(gSync->mu);
    gSync->scriptTurn = false;
    gSync->cv.notify_all();
}

// a frame that does not come within this long is a hang: say where and abort, so the crash report holds the stacks
void watchdog() {
    long last = -1;
    int still = 0;
    for (;;) {
        std::this_thread::sleep_for(std::chrono::seconds(5));
        if (gDone) {   // the script is through: the app must close by itself, or its threads are stuck (a run printed PASS and never ended)
            std::this_thread::sleep_for(std::chrono::seconds(60));
            note("HANG: the app did not close within 60 s after the last step");
#ifndef _WIN32
            pthread_kill(gMain, SIGABRT);   // the crash report shows where the shutdown is stuck
            std::this_thread::sleep_for(std::chrono::seconds(20));
#endif
            std::abort();
        }
        const long n = gFrames.load();
        still = n == last ? still + 5 : 0;
        last = n;
        if (still >= 90) {
            std::string at;
            { std::lock_guard<std::mutex> lk(gStepMu); at = gStep; }
            note("HANG: no frame for " + std::to_string(still) + " s, at: " + at);
#ifndef _WIN32
            pthread_kill(gMain, SIGABRT);   // the crash report then shows where the frame loop is stuck
            std::this_thread::sleep_for(std::chrono::seconds(20));
#endif
            std::abort();
        }
    }
}

}  // namespace

bool wanted() { const char* e = std::getenv("DECT2_UIDRIVE"); return e && *e; }
bool active() { return gOn; }
// software drawing (llvmpipe, an Intel Mac without a GPU) took 6-32 ms a frame, most of the click-through's time; the script reads the
// controls, not the picture. Every 50th frame is always drawn at full size (shrinkPicture), so the drawing code still runs on what the crawl opens
bool drawThisFrame() {
    if (!gOn) return false;
    static const long every = [] { const char* e = std::getenv("DECT2_UIDRIVE_DRAW_EVERY"); const long n = e ? std::atol(e) : 1; return n > 1 ? n : 1L; }();
    const long f = gFrames.load();
    return every == 1 || f % every == 0 || f % 50 == 0;
}

void start(App& a) {
    if (!wanted()) return;
    gOn = true;
    gApp = &a;
    gCtx = ImGui::GetCurrentContext();
    gSync = new Sync;
    const char* u = std::getenv("DECT2_UIDRIVE_UI");
    const std::string ui = u ? u : "new";
    gUi_ = ui == "touch" ? Ui::Touch : Ui::New;
    a.touchUi = gUi_ == Ui::Touch;
    a.muted = true;
    a.volume = 0;
#ifndef _WIN32
    gMain = pthread_self();
#endif
    useTestSignal();
    ImGui::GetIO().ConfigInputTrickleEventQueue = false;   // the script spaces its events over frames itself
    std::thread(watchdog).detach();
    std::thread(script).detach();
}

void input() {
    if (!gOn) return;
    ImGuiIO& io = ImGui::GetIO();
    GImGui->InputEventsQueue.resize(0);   // the machine's own mouse and focus stay out of it
    for (const Event& e : gEvents) {
        if (e.type == 1) io.AddMousePosEvent(e.x, e.y);
        else if (e.type == 2) io.AddMouseButtonEvent(0, e.down);
        else if (e.type == 3) io.AddKeyEvent((ImGuiKey)e.key, e.down);
        else if (e.type == 4) io.AddInputCharactersUTF8(e.text.c_str());
    }
    gEvents.clear();
}

// 5.4: the frame rate, said in the log when it falls below 120 frames a second or comes back (with the step and the script's share), so a
// click that leaves something running is found from the log (release rehearsal 50623369038: an Intel crawl at 33 frames a second for 20 min)
void watchRate(double scriptS) {
    static long f0 = 0;
    static double t0 = 0, s0 = 0;
    static bool slow = false;
    s0 += scriptS;
    const long f = gFrames.load();
    if (f - f0 < 300) return;
    const double t = now();
    if (t0 > 0) {
        const double fps = (f - f0) / std::max(1e-6, t - t0);
        if ((fps < 120) != slow) {
            slow = !slow;
            std::string step;
            { std::lock_guard<std::mutex> lk(gStepMu); step = gStep; }
            note("time: " + std::to_string((int)fps) + " frames/s from about here, the script " + std::to_string((int)(100 * s0 / std::max(1e-6, t - t0))) + "% of it: " + step);
        }
    }
    f0 = f;
    t0 = t;
    s0 = 0;
}

// A click that put a panel in an OS window of its own (Pop out) is undone once that window has been made and drawn this frame: it presented
// every frame after, and on an Intel runner each picture waits ~30 ms for the display (release rehearsal 50623369038: the Frequencies
// pop-out took the buttons crawl 2/2 from 59 s to 21 min). The next frame closes it, which the crawl then also covers.
void putBackOwnWindows(App& a) {
    const bool freq = frequenciesInOwnWindow(), map = mapInOwnWindow();
    if (!freq && !map && !a.popOut) return;
    note(std::string("putting back the window that was popped out:") + (freq ? " Frequencies" : "") + (map ? " Map" : "") + (a.popOut ? " video" : ""));
    if (freq) frequenciesSetOwnWindow(false);
    if (map) mapSetOwnWindow(false);
    a.popOut = false;
}

void frameEnd(App& a, GLFWwindow* w) {
    if (!gOn) return;
    gFrames++;
    putBackOwnWindows(a);
    if (!gDone) {
        gLast.swap(gNow);
        const double tw = now();
        std::unique_lock<std::mutex> lk(gSync->mu);
        gSync->scriptTurn = true;
        gSync->cv.notify_all();
        gSync->cv.wait(lk, [] { return !gSync->scriptTurn; });
        lk.unlock();
        watchRate(now() - tw);
    }
    gNow.clear();
    gNowAt.clear();
    if (gDone) glfwSetWindowShouldClose(w, 1);
    else hooksOn();
}

// A software renderer (every CI machine has one) needs about 20 ms to paint a full window, which was most of the test's hour. The test looks
// at what the interface does, not at its pixels (the screenshot runs do that), so most frames are painted at a quarter of the width and
// height: the same windows, the same draw lists and the same calls into the graphics library. Every 50th frame is painted in full size.
void addWorkTime(double seconds) { if (gOn) gWorkUs += (long long)(seconds * 1e6); }

void shrinkPicture(ImDrawData* dd) {
    if (!gOn || !dd || gFrames.load() % 50 == 0) return;
    dd->FramebufferScale.x *= 0.25f;
    dd->FramebufferScale.y *= 0.25f;
}

void tagMode(int modeIndex) {
    if (!gOn || !mine() || !GImGui->LastItemData.ID) return;
    Item* it = itemFor(GImGui->LastItemData.ID);
    it->mode = modeIndex;
    it->rect = GImGui->LastItemData.Rect;
}

int exitCode() { return gOn ? (gDone ? gExit : 5) : 0; }

}  // namespace uidrive
