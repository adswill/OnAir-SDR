// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "hbbtv_ui.h"
#include "../app.h"
#include "dect2/net/netgate.h"
#include "hbbtv_logic.h"
#include "hbbtv_screen.h"
#include "hbbtv_view.h"
#include "imgui_internal.h"
#include <cmath>

namespace hbbtv {
namespace {

Session& session() { static Session s(systemViewer()); return s; }
App gOffer;                      // what offered() found
Context gTried;                  // where the button was last pressed: a reason why nothing opened is shown there only
ImGuiWindow* gWin = nullptr;     // this frame: the window the picture is in, and where
Rect gBox, gClip;
bool gOverPicture = false;       // the last frame had the picture on screen: the keys are the page's

Context contextOf(const ::App& a, int serviceId) {
    return {a.rxId, std::to_string(a.family), serviceId, (int64_t)std::llround(a.freqMhz * 1e6), a.engine.running()};
}

void openOffer(::App& a) {
    const Context here = contextOf(a, a.engine.player().selected());
    std::string channel;
    for (auto& s : a.ts.services) if (s.id == here.serviceId) channel = s.name;
    gTried = here;
    session().open(here, gOffer, channel);
}

// dev/test only: DECT2_TVAPPDEMO=<address> gives every service an application at this address (screenshots; no broadcast needed), and
// DECT2_TVAPPDEMO_OPEN=1 presses its button once
void demoApp(dect2::TsSnapshot& ts) {
    static const char* url = getenv("DECT2_TVAPPDEMO");
    if (!url || ts.services.empty() || !ts.services[0].interactive.empty()) return;
    auto data = ts.data ? std::make_shared<dect2::TsDataSnapshot>(*ts.data) : std::make_shared<dect2::TsDataSnapshot>();
    dect2::AitApplication app;
    app.orgId = 0x17; app.appId = 1; app.controlCode = 1; app.baseUrl = url; app.name = "Demo";
    dect2::AitTable t;
    t.pid = 0x1F00; t.appType = 0x10; t.apps.push_back(app);
    data->ait.push_back(t);
    ts.data = data;
    dect2::PmtData d;
    d.esPid = 0x1F00; d.ait = true;
    for (auto& s : ts.services) s.interactive.push_back(d);
}

Rect rectOf(const ImRect& r) { return {r.Min.x, r.Min.y, r.GetWidth(), r.GetHeight()}; }

// another window, pop-up or tooltip lies over the picture (g.Windows is in drawing order, back to front)
const ImGuiWindow* coveredBy(const Rect& screen) {
    ImGuiContext& g = *ImGui::GetCurrentContext();
    const ImGuiWindow* root = gWin->RootWindow;
    bool above = false;
    for (const ImGuiWindow* w : g.Windows) {
        if (w == root) above = true;
        else if (w->IsFallbackWindow && !w->WriteAccessed) continue;   // ImGui's own "Debug" window: active until the end of the frame, never drawn
        else if (above && w->Active && !w->Hidden && w->RootWindow != root && shared(screen, rectOf(w->Rect())) > 0) return w;
    }
    return nullptr;
}

void openTip(bool allowed) {
    if (!ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) return;
    if (!allowed) { ImGui::SetTooltip("%s", tr("Opening other programs and web links is off in incognito.")); return; }
    ImGui::SetTooltip("%s\n%s", tr("This channel has an app of its own (HbbTV, the red button on a TV set):\nolder programmes, news, more about what is on now.\nThe page comes from the broadcaster over the internet, not from the antenna,\nso the broadcaster sees that you opened it. It never opens by itself."),
                      available() ? tr("It is shown over the picture, with a remote control here.") : tr("It opens in your web browser."));
}

void remote() {
    if (ImGui::Button(tr("Close##tvapp"))) session().close();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Close the channel's app (Esc).\nKeys: R, G, Y and B are the colour keys; the arrows, Enter, Backspace (back) and 0 to 9 work too."));
    static const struct { Key key; const char* label; } colours[] = {{Key::Red, N_("Red##tvapp")}, {Key::Green, N_("Green##tvapp")}, {Key::Yellow, N_("Yellow##tvapp")}, {Key::Blue, N_("Blue##tvapp")}};
    for (int i = 0; i < 4; i++) {
        flowNext();
        if (ImGui::Button(tr(colours[i].label))) key(colours[i].key);
        const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(lo.x, hi.y - std::floor(3 * gUi)), hi, ImGui::GetColorU32(pal::tvKey(i)));
    }
    static const struct { Key key; const char* id; ImGuiDir dir; } arrows[] = {{Key::Left, "Left##tvapp", ImGuiDir_Left}, {Key::Up, "Up##tvapp", ImGuiDir_Up}, {Key::Down, "Down##tvapp", ImGuiDir_Down}, {Key::Right, "Right##tvapp", ImGuiDir_Right}};
    for (auto& w : arrows) { flowNext(); if (ImGui::ArrowButton(w.id, w.dir)) key(w.key); }
    flowNext();
    if (ImGui::Button(tr("OK##tvapp"))) key(Key::Ok);
    flowNext();
    if (ImGui::Button(tr("Back##tvapp"))) key(Key::Back);
    for (int i = 1; i <= 10; i++) {
        char b[16]; snprintf(b, sizeof b, "%d##tvapp", i % 10);
        flowNext();
        if (ImGui::Button(b)) key(Key::Digit0, i % 10);
    }
    flowBreak();
}

}  // namespace

void keysFrame() {
    if (!gOverPicture || !session().isOpen()) return;
    const ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput || io.KeyCtrl || io.KeyAlt || io.KeySuper || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel)) return;
    const ImGuiID owner = ImHashStr("##tvappkeys");
    auto taken = [&](int k, bool repeat = false) {
        ImGui::SetKeyOwner((ImGuiKey)k, owner, ImGuiInputFlags_LockThisFrame);   // nothing else sees the key in this frame, pressed or not
        return ImGui::IsKeyPressed((ImGuiKey)k, repeat ? ImGuiInputFlags_Repeat : ImGuiInputFlags_None, owner);
    };
    static const struct { ImGuiKey from; Key to; bool repeat; } keys[] = {
        {ImGuiKey_R, Key::Red, false}, {ImGuiKey_G, Key::Green, false}, {ImGuiKey_Y, Key::Yellow, false}, {ImGuiKey_B, Key::Blue, false},
        {ImGuiKey_UpArrow, Key::Up, true}, {ImGuiKey_DownArrow, Key::Down, true}, {ImGuiKey_LeftArrow, Key::Left, true}, {ImGuiKey_RightArrow, Key::Right, true},
        {ImGuiKey_Enter, Key::Ok, false}, {ImGuiKey_KeypadEnter, Key::Ok, false}, {ImGuiKey_Backspace, Key::Back, false}};
    for (auto& k : keys) if (taken(k.from, k.repeat)) key(k.to);
    for (int i = 0; i < 10; i++) {
        const bool row = taken(ImGuiKey_0 + i), pad = taken(ImGuiKey_Keypad0 + i);
        if (row || pad) key(Key::Digit0, i);
    }
    if (taken(ImGuiKey_Escape)) session().close();
}

void receiverFrame(::App& a) {
    demoApp(a.ts);
    static bool press = getenv("DECT2_TVAPPDEMO") && getenv("DECT2_TVAPPDEMO_OPEN");
    if (press && a.video.has() && offered(a)) { press = false; openOffer(a); }
    if (session().isOpen()) session().update(contextOf(a, a.engine.player().selected()), a.ts);
}

bool offered(::App& a) {
    if (session().isOpen()) return true;
    const int sid = a.engine.player().selected();
    return a.family != 209 && a.engine.running() && sid >= 0 && chooseApp(a.ts, sid, gOffer);   // Internet TV: a.ts is the antenna's, not its own
}

void controls(::App& a) {
    const Context here = contextOf(a, a.engine.player().selected());
    if (session().isOpen()) remote();
    else {
        const bool allowed = dect2::netgate::programAllowed();
        ImGui::BeginDisabled(!allowed);
        if (ImGui::Button(tr("Open the channel's app##tvapp"))) openOffer(a);
        ImGui::EndDisabled();
        openTip(allowed);
        if (!gOffer.name.empty()) { flowNext(); ImGui::TextDisabled("%s", gOffer.name.c_str()); }
        flowBreak();
    }
    if (const std::string why = status(); !why.empty() && gTried == here) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", why.c_str()); ImGui::PopTextWrapPos(); }
}

void pictureShown(::App&, ImVec2 box) {
    if (!session().isOpen()) return;
    gWin = ImGui::GetCurrentWindow();
    const ImVec2 at = ImGui::GetCursorScreenPos();
    gBox = {at.x, at.y, box.x, box.y};
    gClip = rectOf(gWin->ClipRect);
}

void frameEnd() {
    gOverPicture = false;
    if (gWin && session().isOpen()) {
        const Rect s = screenIn(gBox);
        gOverPicture = inView(s, gClip);
        const ImGuiWindow* over = coveredBy(s);
        const bool show = gOverPicture && !over;
        if (show) place(s.x, s.y, s.w, s.h);
        static int last = -1;
        static const bool demo = getenv("DECT2_TVAPPDEMO") != nullptr;
        if (demo && last != (int)show) { last = show; fprintf(stderr, "tvapp: page %s at %.0f,%.0f %.0fx%.0f, picture %s, under \"%s\"\n", show ? "shown" : "hidden", s.x, s.y, s.w, s.h, gOverPicture ? "on view" : "cut off", over ? over->Name : ""); }
    }
    gWin = nullptr;
    endFrame();
}

}  // namespace hbbtv
