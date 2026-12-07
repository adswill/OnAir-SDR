// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/ham/ham_sstv_fonts.h"
#include "dect2/common/u8file.h"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>

namespace dect2::ham::sstved {
namespace {
namespace fs = std::filesystem;

struct File {
    std::unique_ptr<FILE, int (*)(FILE*)> f;
    uint64_t size = 0;
    bool read(uint64_t at, size_t n, std::vector<uint8_t>& b) {
        if (at > size || n > size - at || fseek(f.get(), (long)at, SEEK_SET) != 0) return false;
        b.resize(n);
        return fread(b.data(), 1, n, f.get()) == n;
    }
};
uint32_t u16(const std::vector<uint8_t>& b, size_t i) { return ((uint32_t)b[i] << 8) | b[i + 1]; }
uint32_t u32(const std::vector<uint8_t>& b, size_t i) { return (u16(b, i) << 16) | u16(b, i + 2); }

std::string fromUtf16(const std::vector<uint8_t>& b) {
    std::string o;
    for (size_t i = 0; i + 1 < b.size(); i += 2) {
        const uint32_t c = u16(b, i);
        if (c >= 0xD800 && c <= 0xDFFF) continue;
        if (c < 0x80) o += (char)c;
        else if (c < 0x800) { o += (char)(0xC0 | (c >> 6)); o += (char)(0x80 | (c & 63)); }
        else { o += (char)(0xE0 | (c >> 12)); o += (char)(0x80 | ((c >> 6) & 63)); o += (char)(0x80 | (c & 63)); }
    }
    return o;
}

// one face whose table directory starts at `off`
bool readFace(File& f, uint64_t off, std::string& name, bool& bold) {
    std::vector<uint8_t> h, dir, nm;
    if (!f.read(off, 12, h)) return false;
    const uint32_t tag = u32(h, 0), n = u16(h, 4);
    if (tag != 0x00010000 && tag != 0x4F54544F /*OTTO*/ && tag != 0x74727565 /*true*/) return false;
    if (n == 0 || n > 200 || !f.read(off + 12, n * 16, dir)) return false;
    uint64_t nameAt = 0, nameLen = 0;
    bool cmap = false, glyphs = false, head = false, hmtx = false;
    for (uint32_t i = 0; i < n; i++) {
        const uint32_t t = u32(dir, i * 16);
        const uint64_t at = u32(dir, i * 16 + 8), len = u32(dir, i * 16 + 12);
        if (at > f.size || len > f.size - at) return false;   // a cut-off file
        if (t == 0x6E616D65) { nameAt = at; nameLen = len; }
        cmap |= t == 0x636D6170;
        glyphs |= t == 0x676C7966 || t == 0x43464620;   // glyf or CFF: bitmap-only (colour emoji) faces cannot be drawn
        head |= t == 0x68656164;
        hmtx |= t == 0x686D7478;
    }
    if (!cmap || !glyphs || !head || !hmtx || nameLen < 6 || nameLen > (1u << 20) || !f.read(nameAt, (size_t)nameLen, nm)) return false;
    const uint32_t count = u16(nm, 2), strings = u16(nm, 4);
    std::string fam[2], sub[2];   // [0] = ids 1/2, [1] = typographic ids 16/17
    for (uint32_t i = 0; i < count && 6 + (i + 1) * 12 <= nm.size(); i++) {
        const size_t r = 6 + i * 12;
        const uint32_t plat = u16(nm, r), lang = u16(nm, r + 4), id = u16(nm, r + 6), len = u16(nm, r + 8), at = strings + u16(nm, r + 10);
        if ((id != 1 && id != 2 && id != 16 && id != 17) || (size_t)at + len > nm.size()) continue;
        const std::vector<uint8_t> raw(nm.begin() + at, nm.begin() + at + len);
        std::string s;
        if (plat == 3 && lang == 0x409) s = fromUtf16(raw);
        else if (plat == 1 && lang == 0) s.assign(raw.begin(), raw.end());
        else continue;
        std::string& dst = (id == 1 || id == 16) ? fam[id == 16] : sub[id == 17];
        if (dst.empty() || plat == 3) dst = s;
    }
    const std::string family = fam[1].empty() ? fam[0] : fam[1], style = sub[1].empty() ? sub[0] : sub[1];
    if (family.empty() || family[0] == '.') return false;
    name = style.empty() || style == "Regular" ? family : family + " " + style;
    bold = style.find("Bold") != std::string::npos || style.find("Black") != std::string::npos || style.find("Heavy") != std::string::npos ||
           family.find("Black") != std::string::npos || family == "Impact";
    return true;
}

void readFile(const std::string& path, std::vector<SystemFont>& out) {
    std::error_code ec;
    File f{{u8fopen(path, "rb"), &fclose}, 0};
    if (!f.f) return;
    fseek(f.f.get(), 0, SEEK_END);
    const long sz = ftell(f.f.get());
    if (sz < 12 || sz > (48L << 20)) return;   // the renderer reads at most 48 MB
    f.size = (uint64_t)sz;
    std::vector<uint8_t> h, offs;
    if (!f.read(0, 12, h)) return;
    uint32_t faces = 1;
    const bool ttc = u32(h, 0) == 0x74746366;   // ttcf
    if (ttc) {
        faces = std::min(u32(h, 8), 64u);
        if (!f.read(12, faces * 4, offs)) return;
    }
    for (uint32_t i = 0; i < faces; i++) {
        SystemFont s;
        if (!readFace(f, ttc ? u32(offs, i * 4) : 0, s.name, s.bold)) continue;
        s.spec = i ? path + "#" + std::to_string(i) : path;
        out.push_back(std::move(s));
    }
}
}  // namespace

std::vector<std::string> systemFontDirs() {
    const char* home = std::getenv("HOME");
    const std::string h = home ? home : "";
#if defined(_WIN32)
    const char* win = std::getenv("WINDIR");
    const char* local = std::getenv("LOCALAPPDATA");
    std::vector<std::string> v{std::string(win ? win : "C:\\Windows") + "\\Fonts"};
    if (local) v.push_back(std::string(local) + "\\Microsoft\\Windows\\Fonts");
    return v;
#elif defined(__APPLE__)
    return {"/System/Library/Fonts", "/System/Library/Fonts/Supplemental", "/Library/Fonts", h + "/Library/Fonts"};
#else
    return {"/usr/share/fonts", "/usr/local/share/fonts", h + "/.fonts", h + "/.local/share/fonts"};
#endif
}

std::vector<SystemFont> listFonts(const std::vector<std::string>& dirs) {
    std::vector<SystemFont> out;
    for (const std::string& d : dirs) {
        std::error_code ec;
        fs::recursive_directory_iterator it(fs::path(std::u8string(d.begin(), d.end())), fs::directory_options::skip_permission_denied, ec), end;
        for (int seen = 0; !ec && it != end && seen < 8000; it.increment(ec), seen++) {
            const std::u8string p8 = it->path().u8string();
            const std::string p(p8.begin(), p8.end());
            std::string ext = p.size() > 4 ? p.substr(p.size() - 4) : "";
            for (char& c : ext) c = (char)tolower((unsigned char)c);
            if (ext == ".ttf" || ext == ".otf" || ext == ".ttc") readFile(p, out);
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const SystemFont& a, const SystemFont& b) { return a.name < b.name; });
    out.erase(std::unique(out.begin(), out.end(), [](const SystemFont& a, const SystemFont& b) { return a.name == b.name; }), out.end());
    return out;
}

int defaultBoldFont(const std::vector<SystemFont>& f) {
    for (const char* want : {"Arial Bold", "Helvetica Bold", "Segoe UI Bold", "DejaVu Sans Bold", "Liberation Sans Bold", "Noto Sans Bold"})
        for (size_t i = 0; i < f.size(); i++)
            if (f[i].name == want) return (int)i;
    for (size_t i = 0; i < f.size(); i++)
        if (f[i].bold) return (int)i;
    return f.empty() ? -1 : 0;
}

void splitFontSpec(const std::string& spec, std::string& path, int& face) {
    path = spec;
    face = 0;
    const size_t k = spec.rfind('#');
    if (k == std::string::npos || k + 1 == spec.size() || spec.size() - k > 3 || spec.find_first_not_of("0123456789", k + 1) != std::string::npos) return;
    face = std::atoi(spec.c_str() + k + 1);
    path = spec.substr(0, k);
}

}  // namespace dect2::ham::sstved
