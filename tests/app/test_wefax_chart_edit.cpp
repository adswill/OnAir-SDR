// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "../../app/marine/wefax_chart_edit.h"
#include <algorithm>
#include <iterator>

namespace fs = std::filesystem;
using wefaxgal::StagedChart;

static std::string readBytes(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), {});
}

static bool checkChartPixels() {
    struct Case { int width, height; size_t bytes; bool valid; };
    constexpr Case cases[] = {
        {2, 1, 8, true}, {2, 1, 7, false}, {1, 1, 5, false},
        {0, 1, 0, false}, {1, -1, 0, false},
        {8192, 1, 8192 * 4, true}, {8193, 1, 8193 * 4, false},
        {1, 8192, 8192 * 4, true}, {1, 8193, 8193 * 4, false},
    };
    const std::vector<uint32_t> original{0x12345678u};
    return std::all_of(std::begin(cases), std::end(cases), [&](const Case& c) {
        std::vector<uint8_t> rgba(c.bytes);
        for (size_t i = 0; i < rgba.size(); ++i) rgba[i] = static_cast<uint8_t>(i);
        auto pixels = original;
        if (wefaxgal::chartPixels(c.width, c.height, rgba, pixels) != c.valid) return false;
        if (!c.valid) return pixels == original;
        const auto bytes = std::as_bytes(std::span(pixels));
        const auto expected = std::as_bytes(std::span(rgba));
        return std::equal(bytes.begin(), bytes.end(), expected.begin(), expected.end());
    });
}

static bool exercise(const fs::path& dir) {
    const auto target = dir / "chart.png";
    const std::string original("original\0bytes", 14);
    dect2::SaveStream(target, std::ios::binary) << original;
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
    if (chmod(target.c_str(), 0600)) return false;
#endif
    {
        StagedChart first(dir);
        if (first.file.empty()) return false;
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
        if ((fs::status(first.file.parent_path()).permissions() & (fs::perms::group_all | fs::perms::others_all)) != fs::perms::none) return false;
#endif
#if !defined(__EMSCRIPTEN__)
        StagedChart second(dir);
        if (!second.file.empty()) return false;
#endif
        dect2::SaveStream(first.file, std::ios::binary) << "edited";
        fs::path previous;
#if defined(__linux__) && defined(F_SETLEASE) && defined(F_SETSIG)
        dect2::SaveStream writer(target, std::ios::binary | std::ios::app);
        if (!writer) return false;
#endif
        if (!first.exchange(target, previous) || readBytes(target) != "edited") return false;
#if !defined(__EMSCRIPTEN__)
#if !defined(_WIN32)
        if (fs::status(target).permissions() != (fs::perms::owner_read | fs::perms::owner_write)) return false;
#endif
        if (previous.empty()) return false;
        std::string expected = original;
#if defined(__linux__) && defined(F_SETLEASE) && defined(F_SETSIG)
        if (wefaxgal::noPendingWriter(previous)) return false;
        writer << "late";
        writer.close();
        expected += "late";
#endif
        if (readBytes(previous) != expected) return false;
#endif
    }
    StagedChart undo(dir);
    if (undo.file.empty()) return false;
    dect2::SaveStream(undo.file, std::ios::binary) << original;
    // Another editor wins the race between the final read and the exchange.
    dect2::SaveStream(target, std::ios::binary) << "external";
    fs::path previous;
    if (!undo.exchange(target, previous) || readBytes(target) != original) return false;
#if !defined(__EMSCRIPTEN__)
    if (readBytes(previous) != "external") return false;
#endif
    return true;
}

int main() {
    if (!checkChartPixels()) return 1;
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto dir = fs::temp_directory_path() / ("wefax-edit-test-" + std::to_string(stamp));
    if (!fs::create_directory(dir)) return 1;
    const bool ok = exercise(dir);
    std::error_code ec;
    dect2::saveRemoveAll(dir, ec);
    return ok && !ec ? 0 : 1;
}
