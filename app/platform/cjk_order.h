// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Order of the system CJK fonts that are merged into the UI font. ImGui draws every character from the first merged
// font that has it. Korean and Chinese fonts also carry kana and most kanji, but not the Japanese simplified forms
// (for example 声 録 断 気), so a Japanese line with a Korean font first would be drawn from two fonts. Hangul only
// exists in Korean fonts, so Korean stays first for every language that is not Japanese or Chinese.
#pragma once
#include <string>
#include <vector>

namespace plat {

inline std::vector<std::string> cjkFontOrder(const std::string& lang, const std::vector<std::string>& ja,
                                             const std::vector<std::string>& zh, const std::vector<std::string>& ko) {
    const std::string code = lang.substr(0, 2);   // "ja", "ja-JP", "ja_JP.UTF-8" and "zh-Hans" all start with the language
    const std::vector<std::string>* groups[3] = {&ko, &zh, &ja};
    if (code == "ja") { groups[0] = &ja; groups[1] = &zh; groups[2] = &ko; }
    else if (code == "zh") { groups[0] = &zh; groups[1] = &ja; groups[2] = &ko; }
    std::vector<std::string> out;
    for (const auto* g : groups) out.insert(out.end(), g->begin(), g->end());
    return out;
}

} // namespace plat
