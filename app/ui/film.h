// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Throwaway: records the running window as video, driven by a script of mouse and keys (never merged).
//   ONAIR_FILM=out.mp4 ONAIR_FILM_SCRIPT=file ONAIR_FILM_FROM=seconds after the start ONAIR_FILM_FPS=60
#pragma once
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>
namespace film {
struct Ev { double t; std::string op; double a = 0, b = 0, c = 0; std::string s; bool done = false; };
struct St {
    std::string out; double from = 5, fps = 60, end = 10, t = -1; long n = 0, late = 0; std::vector<Ev> ev; double mx = 200, my = 200, sx = 0, sy = 0, gx = 0, gy = 0, m0 = -1, md = 1;
    std::mutex m; std::condition_variable cv; std::deque<std::pair<std::vector<uint8_t>, int>> q; std::vector<std::vector<uint8_t>> freeBuf; std::thread th; bool stop = false; int w = 0, h = 0;
};
inline St& st() { static St s; return s; }
inline bool on() { static const bool v = getenv("ONAIR_FILM") != nullptr; return v; }
inline double wall() { static const auto t0 = std::chrono::steady_clock::now(); return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }
inline void init() {
    St& s = st(); wall(); s.out = getenv("ONAIR_FILM");
    if (const char* e = getenv("ONAIR_FILM_FROM")) s.from = atof(e);
    if (const char* e = getenv("ONAIR_FILM_FPS")) s.fps = atof(e);
    std::ifstream f(getenv("ONAIR_FILM_SCRIPT") ? getenv("ONAIR_FILM_SCRIPT") : "/dev/null"); std::string l;
    while (std::getline(f, l)) {
        std::istringstream i(l); Ev e; if (!(i >> e.t >> e.op)) continue;
        if (e.op == "text" || e.op == "key") { std::getline(i >> std::ws, e.s); } else i >> e.a >> e.b >> e.c;
        if (e.op == "at") { s.mx = e.a; s.my = e.b; continue; }
        if (e.op == "end") s.end = e.t;
        s.ev.push_back(e);
    }
}
inline bool recording() { return on() && st().t >= 0; }
inline bool finished() { return on() && st().t >= st().end; }
// the last finished picture, BGRA
inline void frame(std::vector<uint8_t>&& px, int w, int h) {
    St& s = st(); if (!recording()) return;
    const long want = (long)(s.t * s.fps) + 1; const int rep = (int)(want - s.n); if (rep <= 0) return;
    if (rep > 1) s.late += rep - 1;
    s.n = want;
    std::unique_lock<std::mutex> k(s.m);
    if (!s.th.joinable()) {
        s.w = w; s.h = h;
        s.th = std::thread([&s] {
            char c[1200]; snprintf(c, sizeof c, "ffmpeg -v error -y -f rawvideo -pix_fmt bgra -s %dx%d -r %g -i - -vf scale=out_color_matrix=bt709:out_range=tv -colorspace bt709 -color_primaries bt709 -color_trc bt709 -c:v hevc_videotoolbox -b:v 60M -tag:v hvc1 -pix_fmt yuv420p '%s'", s.w, s.h, s.fps, s.out.c_str());
            FILE* p = popen(c, "w");
            for (;;) {
                std::unique_lock<std::mutex> l(s.m); s.cv.wait(l, [&] { return s.stop || !s.q.empty(); });
                if (s.q.empty()) break;
                auto f = std::move(s.q.front()); s.q.pop_front(); l.unlock();
                for (int r = 0; r < f.second && p; r++) fwrite(f.first.data(), 1, f.first.size(), p);
                l.lock(); s.freeBuf.push_back(std::move(f.first)); l.unlock(); s.cv.notify_all();
            }
            if (p) pclose(p);
        });
    }
    if (w != s.w || h != s.h) return;
    s.cv.wait(k, [&] { return s.q.size() < 24; });
    s.q.emplace_back(std::move(px), rep); k.unlock(); s.cv.notify_all();
}
inline std::vector<uint8_t> buffer(size_t n) { St& s = st(); std::lock_guard<std::mutex> k(s.m); std::vector<uint8_t> v; if (!s.freeBuf.empty()) { v = std::move(s.freeBuf.back()); s.freeBuf.pop_back(); } v.resize(n); return v; }
inline void close() { St& s = st(); if (!on()) return; { std::lock_guard<std::mutex> k(s.m); s.stop = true; } s.cv.notify_all(); if (s.th.joinable()) s.th.join(); fprintf(stderr, "film: %ld frames, %ld repeated\n", s.n, s.late); }
#ifdef IMGUI_VERSION
inline void input() {
    if (!on()) return;
    St& s = st(); ImGuiIO& io = ImGui::GetIO(); io.MouseDrawCursor = true; ImGui::GetStyle().MouseCursorScale = 1.6f;
    const double w = wall(); static double next = 0;   // steady pace
    if (next > w) std::this_thread::sleep_for(std::chrono::duration<double>(next - w));
    next = std::max(next + 1 / s.fps, w - 0.05);
    s.t = wall() - s.from; if (s.t < 0) { io.AddMousePosEvent((float)s.mx, (float)s.my); return; }
    static bool up = false; if (up) { io.AddMouseButtonEvent(0, false); up = false; }
    if (s.m0 >= 0) { double u = std::min(1.0, (s.t - s.m0) / s.md); if (u >= 1) s.m0 = -1; u = u * u * u * (u * (6 * u - 15) + 10); s.mx = s.sx + (s.gx - s.sx) * u; s.my = s.sy + (s.gy - s.sy) * u; }
    io.AddMousePosEvent((float)s.mx, (float)s.my);
    for (Ev& e : s.ev) if (!e.done && e.t <= s.t) {
        e.done = true;
        if (e.op == "move") { s.sx = s.mx; s.sy = s.my; s.gx = e.a; s.gy = e.b; s.md = std::max(.05, e.c); s.m0 = s.t; }
        if (e.op == "click") { io.AddMouseButtonEvent(0, true); up = true; }
        if (e.op == "down") io.AddMouseButtonEvent(0, true);
        if (e.op == "up") io.AddMouseButtonEvent(0, false);
        if (e.op == "wheel") io.AddMouseWheelEvent(0, (float)e.a);
        if (e.op == "text") io.AddInputCharactersUTF8(e.s.c_str());
        if (e.op == "key") { const ImGuiKey k = e.s == "enter" ? ImGuiKey_Enter : e.s == "esc" ? ImGuiKey_Escape : e.s == "right" ? ImGuiKey_RightArrow : e.s == "left" ? ImGuiKey_LeftArrow : ImGuiKey_Space; io.AddKeyEvent(k, true); io.AddKeyEvent(k, false); }
    }
}
#endif
}  // namespace film
