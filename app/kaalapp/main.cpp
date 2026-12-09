// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: a small program of its own that sends KAAL to SimTX and (with the receive panel) decodes it. One window, the graphics back end of the
// main app (app/gfx: Metal on macOS, OpenGL elsewhere) and Dear ImGui.
// Developer flags: --size W H (window, default 1100 x 700), --hidden (window not shown), --shot file.png (save the picture after a few frames and quit), --mute (never open the microphone), --tab N (open on tab N), --expand (open every collapsed section).
// ONAIR_KAAL_CONFIG_DIR moves the settings folder (the main app's settings are never touched).
#include "shared_audio.h"
#include "ui.h"
#include "rx_panel.h"
#include "perf_timers.h"
#include "kaal_style.h"
#include "gfx/gfx.h"
#include "imgui.h"
#include "imgui_impl_glfw.h"
#include <GLFW/glfw3.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

int main(int argc, char** argv) {
    bool hidden = false, send = false;
    double quitAfter = 0;
    const char* shot = nullptr;
    int winW = 1100, winH = 700;   // --size W H overrides (a tall window shows the whole page in a screenshot)
    kaalapp::AppState app;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--hidden")) hidden = true;
        else if (!strcmp(argv[i], "--mute")) app.mute = true;
        else if (!strcmp(argv[i], "--quit-after") && i + 1 < argc) quitAfter = atof(argv[++i]);   // seconds
        else if (!strcmp(argv[i], "--expand")) app.expandAll = true;
        else if (!strcmp(argv[i], "--send")) send = true;   // start transmitting at once with the saved settings
        else if (!strcmp(argv[i], "--tab") && i + 1 < argc) app.startTab = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--size") && i + 2 < argc) { winW = atoi(argv[++i]); winH = atoi(argv[++i]); }
        else if (!strcmp(argv[i], "--shot") && i + 1 < argc) shot = argv[++i];
    }
    if (!glfwInit()) { fprintf(stderr, "onair-kaal: cannot start the window system\n"); return 1; }
    GLFWwindow* window = nullptr;
    for (int lv = 0; lv < gfx::levelCount() && !window; lv++) {
        gfx::setLevel(lv);
        gfx::windowHints();
        if (hidden) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        window = glfwCreateWindow(winW, winH, "OnAir KAAL", nullptr, nullptr);
    }
    if (!window) { fprintf(stderr, "onair-kaal: cannot open a window\n"); glfwTerminate(); return 1; }
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    gfx::Backend* gfxb = gfx::create(window);
    if (!gfxb) { fprintf(stderr, "onair-kaal: cannot start the graphics (%s)\n", gfx::levelName()); return 1; }
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    kaalapp::setupStyle(io);
    ImGui_ImplGlfw_InitForOther(window, true);
    rxPanelSetBackend(gfxb);
    kaalapp::SharedAudio::instance().start();   // the one sound output: opened now, never again (a station or tab switch does not touch it)
    app.backend = gfxb;
    kaalapp::loadSettings(app);
    if (send && !(app.mute && app.settings.tx.audioSrc == 0)) app.tx.start(app.settings, app.message);
    int frame = 0;
    int scale = 0;
    double frameSec = 1.0 / 60;   // the display's refresh interval (60 Hz when it cannot be read)
    if (GLFWmonitor* mon = glfwGetPrimaryMonitor())
        if (const GLFWvidmode* vm = glfwGetVideoMode(mon)) if (vm->refreshRate >= 30 && vm->refreshRate <= 240) frameSec = 1.0 / vm->refreshRate;
    const double t0 = glfwGetTime();
    while (!glfwWindowShouldClose(window) && !(quitAfter > 0 && glfwGetTime() - t0 > quitAfter)) {
        // A live picture (a receiver, a broadcast) is drawn at the display's rate; a still one about 10 times a second (a mouse or key event wakes the wait at once).
        if (shot) glfwPollEvents(); else glfwWaitEventsTimeout(app.live ? frameSec : 0.1);
        app.live = false;
        int w = 0, h = 0;
        glfwGetFramebufferSize(window, &w, &h);
        if (w <= 0 || h <= 0) continue;
        if (scale != app.settings.uiScalePercent) { scale = app.settings.uiScalePercent; io.FontGlobalScale = scale / 100.f; }
        static const float kClear[4] = {0.08f, 0.08f, 0.09f, 1.f};
        const double tFrame = kaalapp::perf::nowMs();
        static kaalapp::perf::Stat* sInt = kaalapp::perf::stat("frame interval");
        static double tPrev = 0;
        if (tPrev > 0) kaalapp::perf::add(sInt, tFrame - tPrev);
        tPrev = tFrame;
        {
            KAAL_PERF("gfx newFrame");
            gfxb->newFrame(w, h, kClear);
            ImGui_ImplGlfw_NewFrame();
            ImGui::NewFrame();
        }
        {
            KAAL_PERF("drawUi");
            kaalapp::drawUi(app);
        }
        {
            KAAL_PERF("ImGui::Render");
            ImGui::Render();
        }
        const bool last = shot && ++frame >= 5 && glfwGetTime() - t0 >= (getenv("ONAIR_KAAL_SHOT_DELAY") ? atof(getenv("ONAIR_KAAL_SHOT_DELAY")) : 0.0);   // the delay lets a live input fill the waterfall
        {
            KAAL_PERF("gfx endFrame");
            gfxb->endFrame(ImGui::GetDrawData(), last ? shot : nullptr);
        }
        if (kaalapp::perf::on()) {
            static kaalapp::perf::Stat* sTot = kaalapp::perf::stat("FRAME total");
            kaalapp::perf::add(sTot, kaalapp::perf::nowMs() - tFrame);
            const ImDrawData* dd = ImGui::GetDrawData();
            static long cmds = 0, verts = 0, nf = 0;
            for (int i = 0; i < dd->CmdListsCount; i++) cmds += dd->CmdLists[i]->CmdBuffer.Size;
            verts += dd->TotalVtxCount; nf++;
            if (kaalapp::perf::due()) {
                char ex[128];
                snprintf(ex, sizeof ex, "(%ld frames, %.0f draw cmds and %.0f vertices per frame)", nf, (double)cmds / (double)nf, (double)verts / (double)nf);
                kaalapp::perf::report(ex);
                cmds = verts = nf = 0;
            }
        }
        if (last) break;
    }
    if (send) fprintf(stderr, "onair-kaal: %s, %.1f s sent\n", app.tx.status().c_str(), app.tx.seconds());
    app.tx.stop();
    rxPanelShutdown();
    gfxb->shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
