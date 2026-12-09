// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Text format of settings.conf on Linux and Windows (FilePrefs in platform_posix.cpp). One "key=value" per line, so a
// value with a line break has to be escaped; before that, only the first line of such a value survived a restart (#360).
// A new file starts with "settingsFormat=2" and ends with "settingsEnd=1": a file without the last line was cut short.
#pragma once
#include "dect2/common/incognito.h"
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace prefstext {

inline constexpr const char* kFormatKey = "settingsFormat";
inline constexpr const char* kEndKey = "settingsEnd";
inline constexpr int kFormat = 2;

// backslash, LF and CR become two characters each
inline std::string escape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (const char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '\n') out += "\\n";
        else if (c == '\r') out += "\\r";
        else out += c;
    }
    return out;
}

// the reverse of escape(); a backslash before any other character (a hand edit) and a lone last backslash stay as they are
inline std::string unescape(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
        if (s[i] == '\\' && i + 1 < s.size()) {
            const char n = s[i + 1];
            if (n == 'n') { out += '\n'; ++i; continue; }
            if (n == 'r') { out += '\r'; ++i; continue; }
            if (n == '\\') { out += '\\'; ++i; continue; }
        }
        out += s[i];
    }
    return out;
}

// Files from before the escapes have no format line: their values stay untouched (Windows paths keep single backslashes).
inline std::string fromFile(const std::string& raw, int format) { return format >= 2 ? unescape(raw) : raw; }

// A full disk shows at flush or close, not when the file is opened, so the stream is checked after both.
inline bool writeChecked(const std::filesystem::path& p, const std::string& body) {
    dect2::SaveStream f(p, std::ios::binary | std::ios::trunc);
    if (!f.is_open()) return false;
    f.write(body.data(), (std::streamsize)body.size());
    f.flush();
    f.close();
    return !f.fail();
}

inline bool readText(const std::filesystem::path& p, std::string& out) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return true;
}

// Is this the whole file? An old file (no format line) always is; a new one only when its last non-empty line is the end marker.
inline bool complete(const std::string& text) {
    if (text.find('\0') != std::string::npos) return false;
    const std::string head = std::string(kFormatKey) + "=";
    if (text.compare(0, head.size(), head) != 0) return true;
    size_t end = text.size();
    while (end > 0 && (text[end - 1] == '\n' || text[end - 1] == '\r')) --end;
    const size_t start = text.rfind('\n', end == 0 ? 0 : end - 1);
    const size_t from = (start == std::string::npos || end == 0) ? 0 : start + 1;
    return text.substr(from, end - from) == std::string(kEndKey) + "=1";
}

inline std::string stripCR(std::string line) {
    while (!line.empty() && line.back() == '\r') line.pop_back();
    return line;
}

} // namespace prefstext
