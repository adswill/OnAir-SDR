// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "window_state.h"
#include <GLFW/glfw3.h>

namespace winstate {
namespace {
#if defined(__unix__) && !defined(__APPLE__) && !defined(__EMSCRIPTEN__)
constexpr bool kKeep = true;
#else
constexpr bool kKeep = false;        // macOS, Windows: GLFW answers from the process's own memory
#endif
constexpr double kAgain = 0.25;      // s: should a window manager change something without telling
GLFWwindow* gOf = nullptr;
struct Seen { double until = -1; int visible = 0, iconified = 0, focused = 0, w = 0, h = 0, fw = 0, fh = 0; } gSeen;

// the kept answers for this window, or null: ask GLFW
const Seen* kept(GLFWwindow* window) {
    if (!kKeep || !window || window != gOf) return nullptr;
    const double now = glfwGetTime();
    if (now >= gSeen.until || gSeen.until > now + kAgain) {
        gSeen.visible = glfwGetWindowAttrib(window, GLFW_VISIBLE);
        gSeen.iconified = glfwGetWindowAttrib(window, GLFW_ICONIFIED);
        gSeen.focused = glfwGetWindowAttrib(window, GLFW_FOCUSED);
        glfwGetWindowSize(window, &gSeen.w, &gSeen.h);
        glfwGetFramebufferSize(window, &gSeen.fw, &gSeen.fh);
        gSeen.until = now + kAgain;
    }
    return &gSeen;
}
}   // namespace

void changed() { gSeen.until = -1; }

void watch(GLFWwindow* window) {
    gOf = window;
    changed();
    if (!kKeep) return;
    glfwSetWindowSizeCallback(window, [](GLFWwindow*, int, int) { changed(); });
    glfwSetFramebufferSizeCallback(window, [](GLFWwindow*, int, int) { changed(); });
    glfwSetWindowFocusCallback(window, [](GLFWwindow*, int) { changed(); });   // (ImGui's own callback calls this one first)
}

int attrib(GLFWwindow* window, int what) {
    if (what == GLFW_VISIBLE || what == GLFW_ICONIFIED || what == GLFW_FOCUSED)
        if (const Seen* s = kept(window)) return what == GLFW_VISIBLE ? s->visible : what == GLFW_ICONIFIED ? s->iconified : s->focused;
    return glfwGetWindowAttrib(window, what);
}
void size(GLFWwindow* window, int* w, int* h) {
    if (const Seen* s = kept(window)) { if (w) *w = s->w; if (h) *h = s->h; return; }
    glfwGetWindowSize(window, w, h);
}
void framebufferSize(GLFWwindow* window, int* w, int* h) {
    if (const Seen* s = kept(window)) { if (w) *w = s->fw; if (h) *h = s->fh; return; }
    glfwGetFramebufferSize(window, w, h);
}
}   // namespace winstate

// ImGui's GLFW backend asks for the same three every picture: CMakeLists.txt gives it these names for them (Linux, FreeBSD)
extern "C" {
int onairWindowAttrib(GLFWwindow* window, int what) { return winstate::attrib(window, what); }
void onairWindowSize(GLFWwindow* window, int* w, int* h) { winstate::size(window, w, h); }
void onairFramebufferSize(GLFWwindow* window, int* w, int* h) { winstate::framebufferSize(window, w, h); }
}
