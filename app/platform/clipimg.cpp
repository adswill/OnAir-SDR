// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Clipboard pictures on Windows (CF_DIB) and Linux (wl-paste / wl-copy or xclip, run as programs). Browser and Android: none.
#include "dect2/common/incognito.h"
#include "clipimg.h"

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shellapi.h>
#include <cstring>

namespace plat {
namespace {

std::string utf8(const wchar_t* w) {
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 1) return {};
    std::string s((size_t)n - 1, 0);
    WideCharToMultiByte(CP_UTF8, 0, w, -1, s.data(), n, nullptr, nullptr);
    return s;
}

void put32(std::vector<uint8_t>& v, size_t at, uint32_t x) { memcpy(&v[at], &x, 4); }

// any kind of DIB (bit fields, palette) to a plain 24 bit BMP file, converted by Windows itself
bool dibToBmp(const BITMAPINFO* bi, std::vector<uint8_t>& out) {
    const BITMAPINFOHEADER& h = bi->bmiHeader;
    const int w = h.biWidth, hh = h.biHeight < 0 ? -h.biHeight : h.biHeight;
    if (h.biSize < sizeof(BITMAPINFOHEADER) || w <= 0 || hh <= 0 || w > 16384 || hh > 16384) return false;
    size_t table = h.biClrUsed ? h.biClrUsed : (h.biBitCount <= 8 ? (size_t)1 << h.biBitCount : 0);
    table *= 4;
    if (h.biCompression == BI_BITFIELDS && h.biSize == sizeof(BITMAPINFOHEADER)) table += 12;
    const void* bits = (const uint8_t*)bi + h.biSize + table;
    HDC dc = GetDC(nullptr);
    HBITMAP bm = CreateDIBitmap(dc, &h, CBM_INIT, bits, bi, DIB_RGB_COLORS);
    bool ok = false;
    if (bm) {
        const size_t stride = ((size_t)w * 3 + 3) & ~(size_t)3;
        out.assign(54 + stride * hh, 0);
        out[0] = 'B'; out[1] = 'M';
        put32(out, 2, (uint32_t)out.size()); put32(out, 10, 54);
        BITMAPINFO o{};
        o.bmiHeader.biSize = sizeof(BITMAPINFOHEADER); o.bmiHeader.biWidth = w; o.bmiHeader.biHeight = hh;
        o.bmiHeader.biPlanes = 1; o.bmiHeader.biBitCount = 24; o.bmiHeader.biCompression = BI_RGB;
        memcpy(&out[14], &o.bmiHeader, sizeof o.bmiHeader);
        ok = GetDIBits(dc, bm, 0, (UINT)hh, &out[54], &o, DIB_RGB_COLORS) == hh;
        DeleteObject(bm);
    }
    ReleaseDC(nullptr, dc);
    return ok;
}

}  // namespace

bool clipboardPicture(ClipPicture& out) {
    out = ClipPicture();
    if (!OpenClipboard(nullptr)) return false;
    if (HANDLE f = GetClipboardData(CF_HDROP)) {
        wchar_t p[4096];
        if (DragQueryFileW((HDROP)f, 0, p, 4096) > 0) out.text = utf8(p);
    }
    if (out.text.empty())
        if (HANDLE d = GetClipboardData(CF_DIB)) {
            if (const void* p = GlobalLock(d)) {
                if (!dibToBmp((const BITMAPINFO*)p, out.bytes)) out.bytes.clear();
                GlobalUnlock(d);
            }
        }
    if (out.text.empty() && out.bytes.empty())
        if (HANDLE t = GetClipboardData(CF_UNICODETEXT)) {
            if (const wchar_t* p = (const wchar_t*)GlobalLock(t)) { out.text = utf8(p); GlobalUnlock(t); }
        }
    CloseClipboard();
    return !out.bytes.empty() || !out.text.empty();
}

bool setClipboardPicture(int w, int h, const std::vector<uint8_t>& rgb, const std::vector<uint8_t>&) {
    if (w <= 0 || h <= 0 || rgb.size() < (size_t)w * h * 3) return false;
    const size_t stride = ((size_t)w * 3 + 3) & ~(size_t)3;
    HGLOBAL g = GlobalAlloc(GMEM_MOVEABLE, sizeof(BITMAPINFOHEADER) + stride * h);
    if (!g) return false;
    uint8_t* p = (uint8_t*)GlobalLock(g);
    BITMAPINFOHEADER bh{};
    bh.biSize = sizeof bh; bh.biWidth = w; bh.biHeight = h; bh.biPlanes = 1; bh.biBitCount = 24; bh.biCompression = BI_RGB;
    memcpy(p, &bh, sizeof bh);
    for (int y = 0; y < h; y++) {   // a DIB is bottom up, blue first
        uint8_t* d = p + sizeof bh + stride * (size_t)(h - 1 - y);
        const uint8_t* s = &rgb[(size_t)y * w * 3];
        for (int x = 0; x < w; x++) { d[x * 3] = s[x * 3 + 2]; d[x * 3 + 1] = s[x * 3 + 1]; d[x * 3 + 2] = s[x * 3]; }
    }
    GlobalUnlock(g);
    bool ok = false;
    if (OpenClipboard(GetActiveWindow())) {
        EmptyClipboard();
        ok = SetClipboardData(CF_DIB, g) != nullptr;
        CloseClipboard();
    }
    if (!ok) GlobalFree(g);
    return ok;
}

}  // namespace plat

#elif defined(__linux__) && !defined(__ANDROID__) && !defined(__EMSCRIPTEN__)
#include <cstdio>
#include <cstdlib>
#include <unistd.h>

namespace plat {
namespace {

// the fixed commands below only: nothing from the clipboard or a file name reaches the shell
std::vector<uint8_t> run(const std::string& cmd) {
    std::vector<uint8_t> out;
    if (FILE* f = popen((cmd + " 2>/dev/null").c_str(), "r")) {
        uint8_t b[65536];
        size_t n;
        while ((n = fread(b, 1, sizeof b, f)) > 0 && out.size() < (64u << 20)) out.insert(out.end(), b, b + n);
        pclose(f);
    }
    return out;
}

bool wayland() { return getenv("WAYLAND_DISPLAY") != nullptr && std::system("command -v wl-paste >/dev/null 2>&1") == 0; }

}  // namespace

bool clipboardPicture(ClipPicture& out) {
    out = ClipPicture();
    const bool wl = wayland();
    const std::vector<uint8_t> t = run(wl ? "wl-paste --list-types" : "xclip -selection clipboard -t TARGETS -o");
    const std::string types(t.begin(), t.end());
    auto get = [&](const char* type) {
        return run(wl ? std::string("wl-paste --no-newline --type ") + type : std::string("xclip -selection clipboard -o -t ") + type);
    };
    for (const char* type : {"image/png", "image/jpeg", "image/bmp"})
        if (types.find(type) != std::string::npos) {
            out.bytes = get(type);
            if (!out.bytes.empty()) return true;
        }
    const bool uris = types.find("text/uri-list") != std::string::npos;
    const std::vector<uint8_t> s = get(uris ? "text/uri-list" : (wl ? "text/plain" : "UTF8_STRING"));
    out.text.assign(s.begin(), s.end());
    return !out.text.empty();
}

bool setClipboardPicture(int, int, const std::vector<uint8_t>&, const std::vector<uint8_t>& png) {
    if (png.empty()) return false;
    char path[] = "/tmp/onair-clip-XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) return false;
    const bool wrote = write(fd, png.data(), png.size()) == (ssize_t)png.size();
    close(fd);
    // both tools stay running to hand the picture out, so their output must not be a pipe we wait on
    const std::string cmd = (wayland() ? std::string("wl-copy --type image/png < ") + path
                                       : std::string("xclip -selection clipboard -t image/png -i < ") + path) + " >/dev/null 2>&1";
    const bool ok = wrote && std::system(cmd.c_str()) == 0;
    dect2::saveRemoveC(path);   // the tool has read it by the time it returns
    return ok;
}

}  // namespace plat

#else

namespace plat {
bool clipboardPicture(ClipPicture& out) { out = ClipPicture(); return false; }
bool setClipboardPicture(int, int, const std::vector<uint8_t>&, const std::vector<uint8_t>&) { return false; }
}  // namespace plat

#endif
