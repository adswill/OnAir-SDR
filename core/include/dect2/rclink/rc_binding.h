// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 OnAir contributors

#pragma once
#include <array>
#include <charconv>
#include <cstdint>
#include <optional>
#include <string_view>

namespace dect2::rclink {

// Only an explicit UID: selects decimal input. A malformed UID must never
// be treated as a phrase, even while the user is still typing it.
inline constexpr std::string_view kUidPrefix = "UID:";

inline std::optional<std::array<uint8_t, 6>> parseElrsUid(std::string_view text) {
    if (!text.starts_with(kUidPrefix)) return std::nullopt;
    text.remove_prefix(kUidPrefix.size());
    std::array<uint8_t, 6> uid{};
    auto skipSpaces = [&] {
        while (text.starts_with(' ') || text.starts_with('\t')) text.remove_prefix(1);
    };
    for (size_t i = 0; i < uid.size(); ++i) {
        if (i) {
            if (!text.starts_with(',')) return std::nullopt;
            text.remove_prefix(1);
        }
        skipSpaces();
        const auto result = std::from_chars(text.data(), text.data() + text.size(), uid[i]);
        if (result.ec != std::errc{}) return std::nullopt;
        text.remove_prefix(result.ptr - text.data());
        skipSpaces();
    }
    if (!text.empty()) return std::nullopt;
    return uid;
}

} // namespace dect2::rclink
