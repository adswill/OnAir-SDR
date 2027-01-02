// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// OpenGL 3.2 core back end (falls back to 3.1 and 3.0 where the driver offers no more, see gl_level.h) (Linux, Windows, and macOS when built with DECT2_UI_BACKEND=OpenGL3).
#include "gfx.h"
#ifdef _WIN32
#include "gfx_d3d11.h"
#endif
#include "render_caps.h"
#include "gl_level.h"
#include "tex_shrink.h"
#include "../platform/power.h"
#include "imgui_impl_glfw.h"
#include "imgui_impl_opengl3.h"
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#ifdef _WIN32
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
#endif
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

// ImGui's OpenGL loader (third_party/imgui/backends/imgui_impl_opengl3_loader.h), filled from GLFW for an OpenGL ES context (#470)
extern "C" {
typedef void (*GL3WglProc)(void);
typedef GL3WglProc (*GL3WGetProcAddressProc)(const char* proc);
int imgl3wInit2(GL3WGetProcAddressProc proc);
}
namespace gfx {
namespace {

// The few GL entry points we need, loaded through GLFW (no GL headers or loader library required).
typedef unsigned int GLuint; typedef int GLint; typedef int GLsizei; typedef unsigned int GLenum; typedef unsigned char GLubyte;
typedef float GLfloat; typedef char GLchar; typedef unsigned int GLbitfield;
enum : GLenum {
    TEXTURE_2D = 0x0DE1, RGBA = 0x1908, RED = 0x1903, RG = 0x8227, R8 = 0x8229, RG8 = 0x822B, RGBA8 = 0x8058, UNSIGNED_BYTE = 0x1401,
    TEXTURE_MIN_FILTER = 0x2801, TEXTURE_MAG_FILTER = 0x2800, LINEAR = 0x2601, NEAREST = 0x2600, TEXTURE_WRAP_S = 0x2802, TEXTURE_WRAP_T = 0x2803,
    CLAMP_TO_EDGE = 0x812F, FRAMEBUFFER = 0x8D40, COLOR_ATTACHMENT0 = 0x8CE0, UNPACK_ALIGNMENT = 0x0CF5, FRAGMENT_SHADER = 0x8B30,
    VERTEX_SHADER = 0x8B31, COMPILE_STATUS = 0x8B81, LINK_STATUS = 0x8B82, TRIANGLES = 0x0004, COLOR_BUFFER_BIT = 0x4000, TEXTURE0 = 0x84C0,
    TEXTURE1 = 0x84C1, FRAMEBUFFER_BINDING = 0x8CA6, VIEWPORT = 0x0BA2, CURRENT_PROGRAM = 0x8B8D, TEXTURE_BINDING_2D = 0x8069,
    ACTIVE_TEXTURE = 0x84E0, VERTEX_ARRAY_BINDING = 0x85B5, BACK = 0x0405, FRAMEBUFFER_COMPLETE = 0x8CD5, RENDERER = 0x1F01,
    MAX_TEXTURE_SIZE = 0x0D33
};

#define GLFN(ret, name, args) typedef ret (*PFN_##name) args; PFN_##name name = nullptr;
GLFN(void, glGenTextures, (GLsizei, GLuint*))
GLFN(void, glDeleteTextures, (GLsizei, const GLuint*))
GLFN(void, glBindTexture, (GLenum, GLuint))
GLFN(void, glTexParameteri, (GLenum, GLenum, GLint))
GLFN(void, glTexImage2D, (GLenum, GLint, GLint, GLsizei, GLsizei, GLint, GLenum, GLenum, const void*))
GLFN(void, glTexSubImage2D, (GLenum, GLint, GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, const void*))
GLFN(void, glPixelStorei, (GLenum, GLint))
GLFN(void, glActiveTexture, (GLenum))
GLFN(void, glGenFramebuffers, (GLsizei, GLuint*))
GLFN(void, glDeleteFramebuffers, (GLsizei, const GLuint*))
GLFN(void, glBindFramebuffer, (GLenum, GLuint))
GLFN(void, glFramebufferTexture2D, (GLenum, GLenum, GLenum, GLuint, GLint))
GLFN(GLenum, glCheckFramebufferStatus, (GLenum))
GLFN(GLuint, glCreateShader, (GLenum))
GLFN(void, glShaderSource, (GLuint, GLsizei, const GLchar* const*, const GLint*))
GLFN(void, glCompileShader, (GLuint))
GLFN(void, glGetShaderiv, (GLuint, GLenum, GLint*))
GLFN(void, glGetShaderInfoLog, (GLuint, GLsizei, GLsizei*, GLchar*))
GLFN(void, glDeleteShader, (GLuint))
GLFN(GLuint, glCreateProgram, ())
GLFN(void, glAttachShader, (GLuint, GLuint))
GLFN(void, glLinkProgram, (GLuint))
GLFN(void, glGetProgramiv, (GLuint, GLenum, GLint*))
GLFN(void, glUseProgram, (GLuint))
GLFN(GLint, glGetUniformLocation, (GLuint, const GLchar*))
GLFN(void, glUniform1i, (GLint, GLint))
GLFN(void, glUniform3f, (GLint, GLfloat, GLfloat, GLfloat))
GLFN(void, glGenVertexArrays, (GLsizei, GLuint*))
GLFN(void, glBindVertexArray, (GLuint))
GLFN(void, glDrawArrays, (GLenum, GLint, GLsizei))
GLFN(void, glViewport, (GLint, GLint, GLsizei, GLsizei))
GLFN(void, glClearColor, (GLfloat, GLfloat, GLfloat, GLfloat))
GLFN(void, glClear, (GLbitfield))
GLFN(void, glReadPixels, (GLint, GLint, GLsizei, GLsizei, GLenum, GLenum, void*))
GLFN(void, glReadBuffer, (GLenum))
GLFN(void, glGetIntegerv, (GLenum, GLint*))
GLFN(void, glFlush, ())
GLFN(const GLubyte*, glGetString, (GLenum))
#undef GLFN

bool loadGl() {
    bool ok = true;
#define LOAD(n) { n = (PFN_##n)glfwGetProcAddress(#n); if (!n) { fprintf(stderr, "OpenGL function %s missing\n", #n); ok = false; } }
    LOAD(glGenTextures) LOAD(glDeleteTextures) LOAD(glBindTexture) LOAD(glTexParameteri) LOAD(glTexImage2D) LOAD(glTexSubImage2D)
    LOAD(glPixelStorei) LOAD(glActiveTexture) LOAD(glGenFramebuffers) LOAD(glDeleteFramebuffers) LOAD(glBindFramebuffer)
    LOAD(glFramebufferTexture2D) LOAD(glCheckFramebufferStatus) LOAD(glCreateShader) LOAD(glShaderSource) LOAD(glCompileShader)
    LOAD(glGetShaderiv) LOAD(glGetShaderInfoLog) LOAD(glDeleteShader) LOAD(glCreateProgram) LOAD(glAttachShader) LOAD(glLinkProgram)
    LOAD(glGetProgramiv) LOAD(glUseProgram) LOAD(glGetUniformLocation) LOAD(glUniform1i) LOAD(glUniform3f) LOAD(glGenVertexArrays)
    LOAD(glBindVertexArray) LOAD(glDrawArrays) LOAD(glViewport) LOAD(glClearColor) LOAD(glClear) LOAD(glReadPixels) LOAD(glReadBuffer)
    LOAD(glGetIntegerv) LOAD(glFlush) LOAD(glGetString)
#undef LOAD
    return ok;
}

GLuint makeTexture(GLint internal, GLenum fmt, int w, int h, const void* px, GLenum filter) {
    GLuint t = 0;
    glGenTextures(1, &t);
    glBindTexture(TEXTURE_2D, t);
    glTexParameteri(TEXTURE_2D, TEXTURE_MIN_FILTER, (GLint)filter);
    glTexParameteri(TEXTURE_2D, TEXTURE_MAG_FILTER, (GLint)filter);
    glTexParameteri(TEXTURE_2D, TEXTURE_WRAP_S, CLAMP_TO_EDGE);
    glTexParameteri(TEXTURE_2D, TEXTURE_WRAP_T, CLAMP_TO_EDGE);
    glPixelStorei(UNPACK_ALIGNMENT, 1);
    glTexImage2D(TEXTURE_2D, 0, internal, w, h, 0, fmt, UNSIGNED_BYTE, px);
    glPixelStorei(UNPACK_ALIGNMENT, 4);
    return t;
}

// Saves and restores the GL state we touch outside of the ImGui renderer.
struct StateGuard {
    GLint fbo, prog, tex, active, vao, vp[4];
    StateGuard() {
        glGetIntegerv(FRAMEBUFFER_BINDING, &fbo); glGetIntegerv(CURRENT_PROGRAM, &prog); glGetIntegerv(ACTIVE_TEXTURE, &active);
        glGetIntegerv(TEXTURE_BINDING_2D, &tex); glGetIntegerv(VERTEX_ARRAY_BINDING, &vao); glGetIntegerv(VIEWPORT, vp);
    }
    ~StateGuard() {
        glBindFramebuffer(FRAMEBUFFER, (GLuint)fbo); glUseProgram((GLuint)prog); glBindVertexArray((GLuint)vao);
        glActiveTexture((GLenum)active); glBindTexture(TEXTURE_2D, (GLuint)tex); glViewport(vp[0], vp[1], vp[2], vp[3]);
    }
};

#ifdef __EMSCRIPTEN__
int gLevel = kGlesLevel;   // the browser has one level: WebGL 2 = OpenGL ES 3.0
#else
int gLevel = 0;   // index into kGlLevels: set by setLevel() before the windows are created
#endif

// ------------------------------------------------------------------------------------------------------------------------------------
// The contexts. GLFW makes one per window and uses it for the window's whole life. On Windows a Remote Desktop reconnect can leave them
// dead (Intel's ig75icd64 faults on the first draw, #783), so there a window can get a second context of OnAir's own on the same drawing
// surface; GLFW then holds no current context and every switch goes through makeCurrent(). The old ones are left alone: freeing them is a
// call into the driver that lost them.
// ------------------------------------------------------------------------------------------------------------------------------------
GLFWwindow* gCurrent = nullptr;   // the window whose context is current (interface thread only)

#ifdef _WIN32
struct Wgl {
    HGLRC(WINAPI* create)(HDC, HGLRC, const int*) = nullptr;   // wglCreateContextAttribsARB
    BOOL(WINAPI* interval)(int) = nullptr;                     // wglSwapIntervalEXT
    BOOL(WINAPI* current)(HDC, HGLRC) = nullptr;
    void load() {   // while the first context is current
        create = (decltype(create))(void*)glfwGetProcAddress("wglCreateContextAttribsARB");
        interval = (decltype(interval))(void*)glfwGetProcAddress("wglSwapIntervalEXT");
        if (HMODULE m = GetModuleHandleA("opengl32.dll")) current = (decltype(current))(void*)GetProcAddress(m, "wglMakeCurrent");
    }
};
Wgl gWgl;
std::vector<std::pair<GLFWwindow*, HGLRC>> gOwn;   // the windows with a context of OnAir's own
HGLRC ownContext(GLFWwindow* w) { for (auto& p : gOwn) if (p.first == w) return p.second; return nullptr; }
// a context for w at the level the window was opened with, sharing textures with `share`
HGLRC newContext(HDC dc, HGLRC share) {
    if (!gWgl.create || !gWgl.current) return nullptr;
    const GlLevel& l = glLevel(gLevel);
    const int attr[] = {0x2091 /* MAJOR_VERSION */, l.major, 0x2092 /* MINOR_VERSION */, l.minor, 0x2094 /* CONTEXT_FLAGS */, l.core ? 2 /* forward compatible */ : 0,
                        l.core ? 0x9126 /* PROFILE_MASK */ : 0, l.core ? 1 /* core */ : 0, 0};
    return gWgl.create(dc, share, attr);
}
HGLRC newContext(GLFWwindow* w, HGLRC share) { return newContext(GetDC(glfwGetWin32Window(w)), share); }   // the window class has its own DC: GetDC() is the one GLFW draws on
// The same through the drawing surface of a hidden window made for it: Intel's driver answers "busy" (0xc00700aa) for a window whose old context it
// lost with the display (#783). A context works on every window of the same pixel format.
HGLRC newContextElsewhere(GLFWwindow* w) {
    HDC real = GetDC(glfwGetWin32Window(w));
    const int fmt = GetPixelFormat(real);
    PIXELFORMATDESCRIPTOR pfd{};
    if (!fmt || !DescribePixelFormat(real, fmt, sizeof pfd, &pfd)) return nullptr;
    static const wchar_t* const kName = L"OnAirContextHelper";
    WNDCLASSW wc{};
    wc.style = CS_OWNDC; wc.lpfnWndProc = DefWindowProcW; wc.hInstance = GetModuleHandleW(nullptr); wc.lpszClassName = kName;
    RegisterClassW(&wc);   // fails when it is there already: fine
    HWND h = CreateWindowExW(WS_EX_TOOLWINDOW, kName, L"", WS_POPUP, 0, 0, 16, 16, nullptr, nullptr, wc.hInstance, nullptr);
    if (!h) return nullptr;
    HDC dc = GetDC(h);
    HGLRC rc = SetPixelFormat(dc, fmt, &pfd) ? newContext(dc, nullptr) : nullptr;
    if (!rc) DestroyWindow(h);   // else it stays, hidden: the context was made on it
    return rc;
}
#endif

bool ownContexts() {
#ifdef _WIN32
    return !gOwn.empty();
#else
    return false;
#endif
}

void makeCurrent(GLFWwindow* w) {
#ifdef _WIN32
    if (HGLRC rc = w ? ownContext(w) : nullptr) { gWgl.current(GetDC(glfwGetWin32Window(w)), rc); gCurrent = w; return; }
#endif
    glfwMakeContextCurrent(w);
    gCurrent = w;
}

int gMaxTex = 16384;   // GL_MAX_TEXTURE_SIZE of the context (4096 on the Raspberry Pi 4/5 V3D, #284), read in create()

// An image larger than the GPU takes (the 8192-wide waterfall on a 4096 V3D, #284: glTexImage2D failed and the waterfall stayed empty)
// is kept at the largest size it takes and each update is shrunk onto it (tex_shrink.h). The texture coordinates are 0..1 of the whole
// image, so the callers draw it the same.
struct GlImage;
struct GlVideo;
std::vector<GlImage*> gImages;   // every live picture and video, to make them again in a new context
std::vector<GlVideo*> gVideos;

struct GlImage : Image {
    GLuint tex = 0;
    int lw, lh, pw, ph;          // the size asked for and the size of the texture
    std::vector<uint32_t> tmp;   // the shrunk update
    std::vector<uint32_t> keep;  // Windows: the picture, as a lost context cannot be read back (recover())
    GlImage(int w, int h, uint32_t fill) : lw(w), lh(h), pw(texshrink::side(w, gMaxTex)), ph(texshrink::side(h, gMaxTex)) {
        if (pw != lw || ph != lh) fprintf(stderr, "graphics: a %dx%d picture is larger than this GPU's %d pixel limit, kept at %dx%d\n", lw, lh, gMaxTex, pw, ph);
        std::vector<uint32_t> px((size_t)pw * ph, fill);
        StateGuard g;
        if (!::power::displayMoved()) tex = makeTexture(RGBA8, RGBA, pw, ph, px.data(), LINEAR);
#ifdef _WIN32
        keep = std::move(px);
#endif
        gImages.push_back(this);
    }
    ~GlImage() override {
        gImages.erase(std::find(gImages.begin(), gImages.end(), this));
        if (tex && !::power::displayMoved()) glDeleteTextures(1, &tex);
    }
    // the picture in a texture of the context that is current now
    void remake(bool newContext) {
        if (!newContext && tex) glDeleteTextures(1, &tex);
        StateGuard g;
        tex = makeTexture(RGBA8, RGBA, pw, ph, keep.empty() ? nullptr : keep.data(), LINEAR);
    }
    ImTextureID texture() const override { return (ImTextureID)(intptr_t)tex; }
    void update(int x, int y, int w, int h, const uint32_t* rgba) override {
        pictureChanged();
        int X0 = x, X1 = x + w, Y0 = y, Y1 = y + h;
        if (pw != lw || ph != lh) {
            if (!texshrink::shrink(rgba, x, y, w, h, lw, lh, pw, ph, tmp, X0, X1, Y0, Y1)) return;
            rgba = tmp.data();
        }
        if (!keep.empty() && X0 >= 0 && Y0 >= 0 && X1 <= pw && Y1 <= ph)
            for (int r = Y0; r < Y1; r++) std::memcpy(&keep[(size_t)r * pw + X0], rgba + (size_t)(r - Y0) * (X1 - X0), (size_t)(X1 - X0) * 4);
        if (::power::displayMoved()) return;   // recover() puts the kept picture in the new texture
        StateGuard g;
        glBindTexture(TEXTURE_2D, tex);
        glTexSubImage2D(TEXTURE_2D, 0, X0, Y0, X1 - X0, Y1 - Y0, RGBA, UNSIGNED_BYTE, rgba);
    }
};

const char* kVert = R"(
void main() {
    vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";
// NV12 -> RGB, same maths as the Metal kernel (limited/full range, BT.601/709, optional comb removal for interlaced pictures)
const char* kFrag = R"(
uniform sampler2D Y;
uniform sampler2D UV;
uniform vec3 prm;     // x: BT.709, y: full range, z: deinterlace
out vec4 o;
void main() {
    ivec2 g = ivec2(gl_FragCoord.xy);
    int H = textureSize(Y, 0).y;
    float y = texelFetch(Y, g, 0).r;
    if (prm.z > 0.5) {
        float ya = texelFetch(Y, ivec2(g.x, g.y > 0 ? g.y - 1 : g.y), 0).r;
        float yb = texelFetch(Y, ivec2(g.x, g.y + 1 < H ? g.y + 1 : g.y), 0).r;
        float comb = (y - ya) * (y - yb);
        float w = clamp((comb - 0.0008) / 0.004, 0.0, 1.0);
        y = mix(y, 0.5 * (ya + yb), w);
    }
    vec2 c = texelFetch(UV, g / 2, 0).rg;
    if (prm.y < 0.5) { y = (y - 16.0 / 255.0) * (255.0 / 219.0); c = (c - 128.0 / 255.0) * (255.0 / 224.0); }
    else c -= 0.5;
    vec3 rgb;
    if (prm.x > 0.5) rgb = vec3(y + 1.5748 * c.y, y - 0.1873 * c.x - 0.4681 * c.y, y + 1.8556 * c.x);
    else rgb = vec3(y + 1.402 * c.y, y - 0.344136 * c.x - 0.714136 * c.y, y + 1.772 * c.x);
    o = vec4(clamp(rgb, 0.0, 1.0), 1.0);
}
)";

GLuint compile(GLenum type, const char* body) {
    static char text[4096];
    glShaderText(text, sizeof text, gLevel, body);
    const char* src = text;
    GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, COMPILE_STATUS, &ok);
    if (!ok) { char log[1024]; glGetShaderInfoLog(s, sizeof log, nullptr, log); fprintf(stderr, "shader: %s\n", log); glDeleteShader(s); return 0; }
    return s;
}

struct Converter {
    GLuint prog = 0, vao = 0, locY = -1, locUV = -1, locPrm = -1;
    bool tried = false;
    bool ready() {
        if (prog) return true;
        if (tried) return false;
        tried = true;
        GLuint v = compile(VERTEX_SHADER, kVert), f = compile(FRAGMENT_SHADER, kFrag);
        if (!v || !f) return false;
        prog = glCreateProgram();
        glAttachShader(prog, v); glAttachShader(prog, f);
        glLinkProgram(prog);
        GLint ok = 0;
        glGetProgramiv(prog, LINK_STATUS, &ok);
        if (!ok) { fprintf(stderr, "video shader failed to link\n"); prog = 0; return false; }
        glDeleteShader(v); glDeleteShader(f);
        locY = glGetUniformLocation(prog, "Y"); locUV = glGetUniformLocation(prog, "UV"); locPrm = glGetUniformLocation(prog, "prm");
        glGenVertexArrays(1, &vao);
        return true;
    }
};
Converter gConv;

struct GlVideo : Video {
    int w, h;
    GLuint out = 0, yTex = 0, uvTex = 0, fbo = 0;
    GlVideo(int w_, int h_) : w(w_), h(h_) {
        gVideos.push_back(this);
        if (!::power::displayMoved()) make();
    }
    void make() {
        StateGuard g;
        out = makeTexture(RGBA8, RGBA, w, h, nullptr, LINEAR);
        yTex = makeTexture(R8, RED, w, h, nullptr, NEAREST);
        uvTex = makeTexture(RG8, RG, w / 2, h / 2, nullptr, NEAREST);
        glGenFramebuffers(1, &fbo);
        glBindFramebuffer(FRAMEBUFFER, fbo);
        glFramebufferTexture2D(FRAMEBUFFER, COLOR_ATTACHMENT0, TEXTURE_2D, out, 0);
    }
    void drop() { glDeleteTextures(1, &out); glDeleteTextures(1, &yTex); glDeleteTextures(1, &uvTex); glDeleteFramebuffers(1, &fbo); }
    void remake(bool newContext) { if (!newContext) drop(); make(); }   // black until the next picture
    ~GlVideo() override {
        gVideos.erase(std::find(gVideos.begin(), gVideos.end(), this));
        if (!::power::displayMoved()) drop();
    }
    ImTextureID texture() const override { return (ImTextureID)(intptr_t)out; }
    void uploadRGBA(const uint8_t* rgba) override {
        pictureChanged();
        if (::power::displayMoved()) return;
        StateGuard g;
        glBindTexture(TEXTURE_2D, out);
        glPixelStorei(UNPACK_ALIGNMENT, 1);
        glTexSubImage2D(TEXTURE_2D, 0, 0, 0, w, h, RGBA, UNSIGNED_BYTE, rgba);
        glPixelStorei(UNPACK_ALIGNMENT, 4);
    }
    bool uploadNV12(const uint8_t* y, const uint8_t* uv, bool bt709, bool fullRange, bool deint) override {
        pictureChanged();
        if (::power::displayMoved()) return true;   // this picture is skipped
        StateGuard g;
        if (!gConv.ready()) return false;
        glPixelStorei(UNPACK_ALIGNMENT, 1);
        glActiveTexture(TEXTURE0); glBindTexture(TEXTURE_2D, yTex);
        glTexSubImage2D(TEXTURE_2D, 0, 0, 0, w, h, RED, UNSIGNED_BYTE, y);
        glActiveTexture(TEXTURE1); glBindTexture(TEXTURE_2D, uvTex);
        glTexSubImage2D(TEXTURE_2D, 0, 0, 0, w / 2, h / 2, RG, UNSIGNED_BYTE, uv);
        glPixelStorei(UNPACK_ALIGNMENT, 4);
        glBindFramebuffer(FRAMEBUFFER, fbo);
        glViewport(0, 0, w, h);
        glUseProgram(gConv.prog);
        glUniform1i((GLint)gConv.locY, 0); glUniform1i((GLint)gConv.locUV, 1);
        glUniform3f((GLint)gConv.locPrm, bt709 ? 1.f : 0.f, fullRange ? 1.f : 0.f, deint ? 1.f : 0.f);
        glBindVertexArray(gConv.vao);
        glDrawArrays(TRIANGLES, 0, 3);
        glActiveTexture(TEXTURE0);
        return true;
    }
};

// The pop-out window: its own context, sharing textures and buffers with the main one (the ImGui renderer makes its vertex array per draw,
// as those are not shared). The main context is current again afterwards.
struct GlSurface;
std::vector<GlSurface*> gSurfaces;

struct GlSurface : Surface {
    GLFWwindow* win;
    explicit GlSurface(GLFWwindow* w, GLFWwindow* main) : win(w) {
        gSurfaces.push_back(this);
        if (ownContexts()) { remake(main); makeCurrent(main); return; }
        GLFWwindow* prev = glfwGetCurrentContext();
        makeCurrent(win);
        glfwSwapInterval(0);   // the main window already waits for the display: two waits per frame would halve the frame rate
        makeCurrent(prev);
    }
    ~GlSurface() override {
        gSurfaces.erase(std::find(gSurfaces.begin(), gSurfaces.end(), this));
#ifdef _WIN32
        gOwn.erase(std::remove_if(gOwn.begin(), gOwn.end(), [&](const auto& p) { return p.first == win; }), gOwn.end());
#endif
    }
    // a context of OnAir's own for this window, sharing the main window's new one; leaves it current
    void remake(GLFWwindow* main) {
#ifdef _WIN32
        gOwn.erase(std::remove_if(gOwn.begin(), gOwn.end(), [&](const auto& p) { return p.first == win; }), gOwn.end());
        HGLRC rc = newContext(win, ownContext(main));
        ok = rc != nullptr;
        if (!ok) { fprintf(stderr, "graphics: no new context for a second window; it stays empty\n"); return; }
        gOwn.emplace_back(win, rc);
        makeCurrent(win);
        if (gWgl.interval) gWgl.interval(0);
#else
        (void)main;
#endif
    }
    bool ok = true;
    void present(ImDrawData* dd, int fbW, int fbH) override {
        if (!ok || fbW <= 0 || fbH <= 0 || ::power::sessionAway() || ::power::displayMoved()) return;   // (a Remote Desktop disconnect mid-frame, #783)
        GLFWwindow* prev = gCurrent;
        if (prev) glFlush();   // the picture converted in the main context must reach the GPU before another context samples it
        makeCurrent(win);
        glBindFramebuffer(FRAMEBUFFER, 0);
        glViewport(0, 0, fbW, fbH);
        glClearColor(0, 0, 0, 1);
        glClear(COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(dd);
        glfwSwapBuffers(win);
        makeCurrent(prev);
    }
};

struct GlBackend : Backend {
    GLFWwindow* win;
    explicit GlBackend(GLFWwindow* w) : win(w) {}
    Image* createImage(int w, int h, uint32_t fill) override { return new GlImage(w, h, fill); }
    Video* createVideo(int w, int h) override { return new GlVideo(w, h); }
    int maxImageSize() const override { return gMaxTex; }
    int fbW = 0, fbH = 0;
    float clear[4] = {0, 0, 0, 1};
    void newFrame(int w, int h, const float c[4]) override { fbW = w; fbH = h; std::memcpy(clear, c, sizeof clear); ImGui_ImplOpenGL3_NewFrame(); }
    void endFrame(ImDrawData* dd, const char* shotPath) override {
        if ((!shotPath && ::power::sessionAway()) || ::power::displayMoved()) return;   // the display went away while the frame was built: no GL call (#783)
        glBindFramebuffer(FRAMEBUFFER, 0);
        glViewport(0, 0, fbW, fbH);
        glClearColor(clear[0], clear[1], clear[2], clear[3]);
        glClear(COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(dd);
        if (shotPath) {
            std::vector<uint8_t> px((size_t)fbW * fbH * 4), flipped(px.size());
            glReadBuffer(BACK);
            glReadPixels(0, 0, fbW, fbH, RGBA, UNSIGNED_BYTE, px.data());
            for (int y = 0; y < fbH; y++) std::memcpy(&flipped[(size_t)y * fbW * 4], &px[(size_t)(fbH - 1 - y) * fbW * 4], (size_t)fbW * 4);
            for (size_t i = 3; i < flipped.size(); i += 4) flipped[i] = 255;
            writePng(shotPath, flipped.data(), fbW, fbH);
        }
        glfwSwapBuffers(win);
        rcaps::frameDone(glfwGetTime() - rcaps::frameStart());   // DECT2_FRAMETIME=1: build, render and swap of this frame
    }
    void skipFrame() override { if (!::power::sessionAway() && !::power::displayMoved()) glFlush(); }   // texture rows uploaded meanwhile do not pile up in the driver
    GLFWwindow* shareWindow() const override { return ownContexts() ? nullptr : win; }   // GLFW can only share its own (dead) context
    Surface* createSurface(GLFWwindow* w) override { return new GlSurface(w, win); }
    const char* glText(unsigned id) const override { return ::power::displayMoved() ? nullptr : (const char*)glGetString(id); }
    void recover() override {
#ifdef _WIN32
        static const char* test = getenv("DECT2_GL_REMAKE");   // dev: act as after a reconnect at this frame (tools/release/win_start_check.sh)
        static int frame = 0;
        const bool forced = recoverForced || (test && ++frame == std::max(2, atoi(test)));
        recoverForced = false;
        static double nextTry = 0;
        static int tries = 0;
        if (!::power::displayMoved() && !forced) return;
        if (tries && glfwGetTime() < nextTry) { recoverForced = forced; return; }   // a forced renewal stays one until its next try
        ::power::displaySettled();   // first: a further change during this is seen on the next frame
        // Only Intel's driver is known to lose its context here; elsewhere the pictures are just sent again
        bool fresh = false;
        if (forced || intel) {
            static const char* failTest = getenv("DECT2_GL_REMAKE_FAIL");   // dev: this many tries fail first
            HGLRC rc = nullptr;
            const char* how = "";
            if (failTest && tries < atoi(failTest)) SetLastError(ERROR_BUSY);
            else {
                rc = newContext(win, nullptr);
                glfwMakeContextCurrent(nullptr);   // the lost one: let go of (GLFW would otherwise also switch back to it after opening a window)
                gWgl.current(nullptr, nullptr);
                gCurrent = nullptr;
                if (!rc) { rc = newContext(win, nullptr); how = " after the old one was let go"; }
                if (!rc) { rc = newContextElsewhere(win); how = " through a helper window"; }
                if (rc && !gWgl.current(GetDC(glfwGetWin32Window(win)), rc)) rc = nullptr;
            }
            if (rc) {
                if (*how || tries) fprintf(stderr, "graphics: new drawing context%s, try %d\n", how, tries + 1);
                gOwn.clear();
                gOwn.emplace_back(win, rc);
                makeCurrent(win);
                if (gWgl.interval) gWgl.interval(rcaps::noVsync() ? 0 : 1);
                for (GlSurface* s : gSurfaces) s->remake(win);
                makeCurrent(win);
                fresh = true;
            } else {
                // Never back to the old context: its first draw ends the program inside the driver. Nothing is drawn (the receivers go on) until a try works.
                const unsigned long e = GetLastError();
                if (tries++ < 5 || tries % 30 == 0) fprintf(stderr, "graphics: the driver gave no new context after the display changed (error %lu), try %d; trying again\n", e, tries);
                nextTry = glfwGetTime() + (tries < 5 ? 0.5 : 2.0);
                if (forced) recoverForced = true;
                ::power::displayUnsettled();
                return;
            }
        }
        tries = 0;
        if (fresh) {
            gConv = Converter();
            for (ImTextureData* t : ImGui::GetPlatformIO().Textures)   // ImGui sends its fonts again
                if (t->TexID != ImTextureID_Invalid) { t->SetTexID(ImTextureID_Invalid); t->SetStatus(ImTextureStatus_Destroyed); }
            ImGui_ImplOpenGL3_DestroyDeviceObjects();   // names the new context does not know: ignored; made again by the next NewFrame
        }
        for (GlImage* i : gImages) i->remake(fresh);
        for (GlVideo* v : gVideos) v->remake(fresh);
        pictureChanged();
        fprintf(stderr, "graphics: the display changed (Remote Desktop); %s, %d pictures sent again\n", fresh ? "new drawing context" : "same drawing context", (int)gImages.size());
#endif
    }
    bool intel = false;
    bool recoverForced = false;   // dev: the forced renewal is still to be done
    void shutdown() override { ImGui_ImplOpenGL3_Shutdown(); }
};

} // namespace

int levelCount() {
#ifdef __EMSCRIPTEN__
    return 1;
#else
    return kGlLevelCount;
#endif
}
int level() { return gLevel; }
void setLevel(int l) {
#ifdef __EMSCRIPTEN__
    (void)l;
    gLevel = kGlesLevel;   // the browser gives WebGL 2 whatever level is asked for
#else
    gLevel = l < 0 ? 0 : l >= kGlLevelAll ? kGlLevelAll - 1 : l;
#endif
}
const char* levelName() {
#ifdef _WIN32
    if (d3d11Wanted()) return "Direct3D 11";
#endif
    static const char* n[] = {"OpenGL 3.2 core", "OpenGL 3.1", "OpenGL 3.0", "OpenGL ES 3.0 (EGL)"};
    static_assert(sizeof n / sizeof n[0] == kGlLevelAll, "a name per level");
    return n[gLevel];
}
int glesLevel() { return kGlesLevel; }

void windowHints() {
#ifdef _WIN32
    if (d3d11Wanted()) { glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API); return; }   // Intel graphics (#783)
#endif
    const GlLevel& l = glLevel(gLevel);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, l.major);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, l.minor);
#ifdef __EMSCRIPTEN__
    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);   // the browser's WebGL 2 context: no profile hints
    return;
#endif
    if (l.es) {   // #470: OpenGL ES through EGL (on X11 too): Mesa picks the GPU's driver for it where GLX gave llvmpipe
        glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
        glfwWindowHint(GLFW_CONTEXT_CREATION_API, GLFW_EGL_CONTEXT_API);
        return;
    }
    glfwWindowHint(GLFW_OPENGL_PROFILE, l.core ? GLFW_OPENGL_CORE_PROFILE : GLFW_OPENGL_ANY_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, l.core ? GLFW_TRUE : GLFW_FALSE);
}

#if defined(__linux__)
}   // namespace gfx
extern bool gWayland;   // main_window.cpp
namespace gfx {
#endif

Backend* create(GLFWwindow* window) {
#ifdef _WIN32
    if (d3d11Wanted()) return createD3d11(window);
#endif
    makeCurrent(window);
#if defined(__linux__)
    // Native Wayland: eglSwapBuffers with an interval of 1 waits for the compositor's frame callback, which a hidden, minimised or
    // covered window does not get, so Mesa holds the frame loop (and the whole interface) until the window is shown again. The loop paces
    // itself (paceFrame, rcaps::frameGate) and a Wayland compositor never tears, so interval 0 there. X11 keeps vsync.
    glfwSwapInterval(gWayland || rcaps::noVsync() ? 0 : 1);
#else
    glfwSwapInterval(rcaps::noVsync() ? 0 : 1);
#endif
    if (!loadGl()) return nullptr;
    rcaps::detect((const char*)glGetString(RENDERER));
    GLint maxTex = 0;
    glGetIntegerv(MAX_TEXTURE_SIZE, &maxTex);
    if (maxTex >= 256) gMaxTex = maxTex;
    if (const char* e = getenv("DECT2_MAX_TEXTURE")) {   // a smaller limit, to try the Raspberry Pi's 4096 on another GPU (CI, #284)
        const int m = atoi(e);
        if (m >= 256 && m < gMaxTex) gMaxTex = m;
    }
    // OpenGL ES (#470): ImGui's loader takes its functions from this context's own GetProcAddress (it would otherwise go to libGL / libOpenGL,
    // which may belong to another driver); ImGui finds the ES context by its version string and uses its ES shaders
#ifndef __EMSCRIPTEN__   // the browser's WebGL2 functions are linked in directly: no loader (and no imgl3w in ImGui's ES3 build)
    if (glLevel(gLevel).es && imgl3wInit2([](const char* n) { return (GL3WglProc)glfwGetProcAddress(n); }) != 0) { fprintf(stderr, "OpenGL ES: the function loader failed\n"); return nullptr; }
#endif
    if (!ImGui_ImplOpenGL3_Init(glLevel(gLevel).glsl)) return nullptr;
    auto* b = new GlBackend(window);
#ifdef _WIN32
    gWgl.load();
    const char* vendor = (const char*)glGetString(0x1F00);
    b->intel = vendor && std::strstr(vendor, "Intel");
#endif
    return b;
}

}
