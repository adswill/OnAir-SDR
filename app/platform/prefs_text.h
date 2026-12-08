// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// One value of settings.conf (FilePrefs in platform_posix.cpp, the Linux and Windows settings file). The file holds one key=value
// a line, so a value with line breaks (the mesh channel keys, the FM scan list, ...) is written with \n, \r and \\ escapes and read
// back whole (#360: only the first MeshCore key came back after a restart). A file from before the escapes has no settingsFormat
// line and is read as it is, so its Windows paths keep their single backslashes.
#pragma once
#include "dect2/common/incognito.h"
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace prefstext {

constexpr const char* kFormatKey = "settingsFormat";   // the first line of the file: settingsFormat=2
constexpr const char* kEndKey = "settingsEnd";        // the last line of a complete file: a file cut short by a full disk lacks it
constexpr int kFormat = 2;                             // 2: values escaped; none (older files): values as they are

inline std::string escape(const std::string& s) {
    std::string o;
    o.reserve(s.size());
    for (char c : s) {
        if (c == '\\') o += "\\\\";
        else if (c == '\n') o += "\\n";
        else if (c == '\r') o += "\\r";
        else o += c;
    }
    return o;
}

inline std::string unescape(const std::string& s) {
    std::string o;
    o.reserve(s.size());
    for (size_t i = 0; i < s.size(); i++) {
        if (s[i] != '\\' || i + 1 == s.size()) { o += s[i]; continue; }
        const char n = s[++i];
        if (n == 'n') o += '\n';
        else if (n == 'r') o += '\r';
        else if (n == '\\') o += '\\';
        else { o += '\\'; o += n; }   // not one of ours (a hand edit): kept as it is
    }
    return o;
}

// a value as read from the file, given the file's settingsFormat (0 when it has none)
inline std::string fromFile(const std::string& raw, int format) { return format >= kFormat ? unescape(raw) : raw; }

// Writes body to p and reports whether every byte reached the file (a full disk fails at the flush or the close, not at the open).
inline bool writeChecked(const std::filesystem::path& p, const std::string& body) {
    dect2::SaveStream f(p, std::ios::binary | std::ios::trunc);
    if (!f) return false;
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

// A settings file is usable when it has no format line (older files) or, with one, ends with the settingsEnd line the writer adds.
inline bool complete(const std::string& text) {
    if (text.find('\0') != std::string::npos) return false;
    if (text.compare(0, std::char_traits<char>::length(kFormatKey) + 1, std::string(kFormatKey) + "=") != 0) return true;
    size_t e = text.size();
    while (e && (text[e - 1] == '\n' || text[e - 1] == '\r')) e--;
    const std::string tail = std::string(kEndKey) + "=1";
    const size_t nl = text.rfind('\n', e ? e - 1 : 0);
    const size_t b = nl == std::string::npos ? 0 : nl + 1;
    return text.substr(b, e - b) == tail;
}

// One line of the file without a trailing CR (a file saved with Windows line ends)
inline std::string stripCR(std::string l) { while (!l.empty() && l.back() == '\r') l.pop_back(); return l; }

} // namespace prefstext
