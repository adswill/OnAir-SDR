// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
// Cuts a log down to the size limit of a problem report, keeping the newest lines.
#include <algorithm>
#include <cstddef>
#include <string>

namespace dect2 {

constexpr size_t kReportLogBytes = 1024 * 1024;

// Text within the limit is returned as it is. Otherwise: a line saying how many lines were dropped,
// then the newest whole lines. 64 bytes of the limit are kept for that first line.
inline std::string logTail(const std::string& text, size_t maxBytes = kReportLogBytes) {
    if (text.size() <= maxBytes) return text;
    const size_t room = maxBytes > 64 ? maxBytes - 64 : 0;
    size_t start = text.size() - room;
    if (start > 0 && text[start - 1] != '\n') {
        const size_t nl = text.find('\n', start);
        start = nl == std::string::npos ? text.size() : nl + 1;
    }
    const auto dropped = std::count(text.begin(), text.begin() + (std::ptrdiff_t)start, '\n') +
                         (start == text.size() && text.back() != '\n' ? 1 : 0);
    return "[" + std::to_string(dropped) + " earlier lines left out]\n" + text.substr(start);
}

}  // namespace dect2
