// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "font_file.h"
#include <map>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace fontfile {

static View open(const std::string& path) {
    View v;
#ifdef _WIN32
    const int n = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
    if (n <= 0) return v;
    std::wstring w((size_t)n, L'\0');
    MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, w.data(), n);
    const HANDLE f = CreateFileW(w.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
    if (f == INVALID_HANDLE_VALUE) return v;
    LARGE_INTEGER len{};
    if (GetFileSizeEx(f, &len) && len.QuadPart > 0) {
        if (const HANDLE m = CreateFileMappingW(f, nullptr, PAGE_READONLY, 0, 0, nullptr)) {
            if (const void* p = MapViewOfFile(m, FILE_MAP_READ, 0, 0, 0)) { v.data = p; v.size = (size_t)len.QuadPart; }
            CloseHandle(m);   // the view keeps the file
        }
    }
    CloseHandle(f);
#else
    const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return v;
    struct stat st{};
    if (fstat(fd, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > 0) {
        void* p = mmap(nullptr, (size_t)st.st_size, PROT_READ, MAP_PRIVATE, fd, 0);
        if (p != MAP_FAILED) { v.data = p; v.size = (size_t)st.st_size; }
    }
    ::close(fd);
#endif
    return v;
}

View map(const std::string& path) {
    static std::map<std::string, View> open_;   // the interface thread only, as the font atlas
    const auto it = open_.find(path);
    if (it != open_.end()) return it->second;
    const View v = open(path);
    if (v) open_[path] = v;
    return v;
}

} // namespace fontfile
