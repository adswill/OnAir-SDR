// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include "dect2/common/incognito.h"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <span>
#include <string>
#include <vector>
#if defined(_WIN32)
#include <windows.h>
#elif !defined(__EMSCRIPTEN__)
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <cerrno>
#include <unistd.h>
#if defined(__linux__)
#include <sys/syscall.h>
#include <signal.h>
#endif
#endif

namespace wefaxgal {

// A decoded chart must contain exactly one RGBA8 pixel per texture cell.
// Bound the dimensions before multiplying, and preserve the decoder's byte order.
inline bool chartPixels(int w, int h, std::span<const uint8_t> rgba, std::vector<uint32_t>& pixels) {
    if (w <= 0 || h <= 0 || w > 8192 || h > 8192) return false;
    const size_t count = static_cast<size_t>(w) * h;
    if (rgba.size() != count * sizeof(uint32_t)) return false;
    pixels.resize(count);
    const auto src = std::as_bytes(rgba);
    const auto dst = std::as_writable_bytes(std::span(pixels));
    std::copy(src.begin(), src.end(), dst.begin());
    return true;
}

#if defined(__linux__) && defined(F_SETLEASE) && defined(F_SETSIG)
// After exchange, an editor may still have the old chart open for writing.
// Probe the displaced inode in our private staging directory before checking
// its bytes. Keep the recovery file if the filesystem cannot rule this out.
inline bool noPendingWriter(const std::filesystem::path& previous) {
    const int fd = open(previous.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK);
    if (fd < 0) return false;
    // Use the normally ignored urgent notification instead of SIGIO. The
    // lease lasts only for this probe and never covers the public chart path.
    const bool idle = fcntl(fd, F_SETSIG, SIGURG) == 0 && fcntl(fd, F_SETLEASE, F_RDLCK) == 0;
    close(fd);
    return idle;
}
#endif

// A short, non-blocking gallery write lock. A crashed process releases the
// lock automatically. Its private staging directory cannot block a later edit.
class StagedChart {
    using Path = std::filesystem::path;
#if defined(_WIN32)
    HANDLE lock = INVALID_HANDLE_VALUE;
#elif !defined(__EMSCRIPTEN__)
    int lock = -1;
#endif
public:
    Path file;
    explicit StagedChart(const Path& dir) {
        if (!dect2::incognito::maySave()) return;
#if defined(_WIN32)
        lock = CreateFileW((dir / L".wefax-edit.lock").c_str(), GENERIC_WRITE | DELETE, 0, nullptr,
                           CREATE_NEW, FILE_ATTRIBUTE_HIDDEN | FILE_FLAG_DELETE_ON_CLOSE, nullptr);
        if (lock == INVALID_HANDLE_VALUE) return;
#elif !defined(__EMSCRIPTEN__)
        lock = open(dir.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (lock < 0 || flock(lock, LOCK_EX | LOCK_NB) != 0) return;
#endif
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        for (int i = 0; i < 16; ++i) {
            const auto sub = dir / (".realign-" + std::to_string(stamp) + "-" + std::to_string(i));
#if defined(_WIN32) || defined(__EMSCRIPTEN__)
            std::error_code ec;
            if (std::filesystem::create_directory(sub, ec)) { file = sub / "chart.png"; return; }
            if (ec) return;
#else
            if (mkdir(sub.c_str(), 0700) == 0) { file = sub / "chart.png"; return; }
            if (errno != EEXIST) return;
#endif
        }
    }
    StagedChart(const StagedChart&) = delete;
    StagedChart& operator=(const StagedChart&) = delete;
    ~StagedChart() {
        if (!file.empty()) {
            std::error_code ec;
            dect2::saveRemove(file, ec);
            dect2::saveRemove(file.parent_path(), ec);
        }
#if defined(_WIN32)
        if (lock != INVALID_HANDLE_VALUE) CloseHandle(lock);
#elif !defined(__EMSCRIPTEN__)
        if (lock >= 0) close(lock);
#endif
    }

    bool prepare(const Path& target) const {
        if (file.empty() || !dect2::incognito::maySave()) return false;
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
        struct stat st{};
        // Do not replace another owner's file, a symlink or a read-only original.
        if (lstat(target.c_str(), &st) || !S_ISREG(st.st_mode) || st.st_uid != geteuid() || !(st.st_mode & S_IWUSR)) return false;
        // A new inode may inherit an unrelated group or default ACL. Keep it private.
        return chmod(file.c_str(), st.st_mode & 0600) == 0;
#else
        std::error_code ec;
        return std::filesystem::is_regular_file(std::filesystem::symlink_status(target, ec));
#endif
    }

    // Retain the file actually displaced by the replace, even if an external
    // editor changed it after our last read. Only discard a verified snapshot.
    bool exchange(const Path& target, Path& previous) {
        if (!prepare(target)) return false;
#if defined(_WIN32)
        previous = file.parent_path() / "previous.png";
        if (!ReplaceFileW(target.c_str(), file.c_str(), previous.c_str(), 0, nullptr, nullptr)) return false;
#elif defined(__APPLE__)
        if (renamex_np(file.c_str(), target.c_str(), RENAME_SWAP) != 0) return false;
        previous = file;
#elif defined(__linux__) && defined(SYS_renameat2)
        constexpr unsigned exchangeFlag = 2; // RENAME_EXCHANGE
        if (syscall(SYS_renameat2, AT_FDCWD, file.c_str(), AT_FDCWD, target.c_str(), exchangeFlag) != 0) return false;
        previous = file;
#elif defined(__EMSCRIPTEN__)
        // The browser gallery uses its single-threaded, in-memory filesystem.
        std::error_code ec;
        dect2::saveRename(file, target, ec);
        return !ec;
#else
        return false;
#endif
        file.clear();
        return true;
    }
};

} // namespace wefaxgal
