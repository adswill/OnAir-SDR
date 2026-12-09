// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "cjk_fonts.h"
#include "dect2/common/inflate.h"
#include "i18n/i18n.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace cjk::data {
extern const unsigned char regular[];
extern const size_t regularSize;
extern const unsigned char bold[];
extern const size_t boldSize;
extern const unsigned char hebrew[];
extern const size_t hebrewSize;
}

namespace cjk {
namespace {

bool isChinese() { return std::strcmp(i18n::current(), "zh") == 0; }

// The first source of the base font gives the pixel size every merged face is scaled from.
float baseSize(const ImFont* font) {
    if (font && font->Sources.Size > 0 && font->Sources[0]->SizePixels > 0) return font->Sources[0]->SizePixels;
    return 16.f;
}

void mergeFace(ImGuiIO& io, ImFont* font, std::vector<uint8_t>& bytes, const char* name, float size, const ImWchar* ranges) {
    ImFontConfig cfg;
    cfg.MergeMode = true;
    cfg.DstFont = font;
    cfg.FontDataOwnedByAtlas = false;   // the buffer is a static one
    std::snprintf(cfg.Name, sizeof cfg.Name, "%s", name);
    io.Fonts->AddFontFromMemoryTTF(bytes.data(), (int)bytes.size(), size, &cfg, ranges);
}

} // namespace

std::vector<uint8_t> regularFontData() {
    std::vector<uint8_t> out;
    if (!dect2::inflateRaw(data::regular, data::regularSize, out)) out.clear();
    return out;
}

void configureBase(ImFontConfig& config) {
    if (!isChinese()) return;
    // CJK ideographs and radicals, Hangul and fullwidth forms come from the Chinese face, never from the Latin base font
    static const ImWchar kExclude[] = {0x2E80, 0x9FFF, 0xA960, 0xA97F, 0xAC00, 0xD7FF, 0xF900, 0xFAFF, 0xFF00, 0xFFEF, 0};
    config.GlyphExcludeRanges = kExclude;
}

void merge(ImGuiIO& io, ImFont* font, Weight weight) {
    const float size = baseSize(font);
    static std::vector<uint8_t> hebrew;
    static bool hebrewTried = false;
    if (!hebrewTried) {
        hebrewTried = true;
        if (!dect2::inflateRaw(data::hebrew, data::hebrewSize, hebrew)) hebrew.clear();
    }
    if (!hebrew.empty()) {
        static const ImWchar kHebrew[] = {0x0590, 0x05FF, 0};
        mergeFace(io, font, hebrew, "Noto Sans Hebrew", size, kHebrew);
    }
    if (!isChinese()) return;
    static std::vector<uint8_t> faces[2];
    static bool tried[2] = {false, false};
    const int w = weight == Bold ? 1 : 0;
    if (!tried[w]) {
        tried[w] = true;
        const bool ok = w ? dect2::inflateRaw(data::bold, data::boldSize, faces[w])
                          : dect2::inflateRaw(data::regular, data::regularSize, faces[w]);
        if (!ok) faces[w].clear();
    }
    if (faces[w].empty()) {
        // a damaged resource must not quietly change the font family
        std::fprintf(stderr, "Could not load the bundled Chinese font\n");
        std::abort();
    }
    // the face has a 1000 unit em inside a 1448 unit ascender and descender box; scaled so Chinese sits level with Inter and Menlo
    mergeFace(io, font, faces[w], w ? "Noto Sans CJK SC Bold subset" : "Noto Sans CJK SC Regular subset",
              size * (1448.f / 1000.f) * 0.9f, nullptr);
}

} // namespace cjk
