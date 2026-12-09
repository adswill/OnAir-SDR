// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by the two Signal Hound tests: the driver's entry points, a private folder for the libraries and the check macro.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/source/source.h"
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace dect2 {
namespace native {
bool signalHoundApiInstalled();
void listSignalHound(std::vector<DeviceInfo>& out);
std::unique_ptr<IqSource> makeSignalHound(const DeviceInfo& d);
std::unique_ptr<TxSink> makeSignalHoundTx(const DeviceInfo& d);
}  // namespace native
}  // namespace dect2

static int failures = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); failures++; } } while (0)

static inline bool has(const std::string& s, const char* part) { return s.find(part) != std::string::npos; }

static inline dect2::DeviceInfo device(const char* args) {
    dect2::DeviceInfo d;
    d.kind = dect2::DeviceInfo::Native;
    d.board = "signalhound";
    d.nativeArgs = args;
    return d;
}

// an empty folder of this run, and the driver told to load from it
static inline std::filesystem::path libraryFolder(const char* name) {
    const auto dir = std::filesystem::current_path() / name;
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
#ifdef _WIN32
    _putenv_s("DECT2_NATIVE_LIBDIR", dir.string().c_str());
    _putenv_s("DECT2_NO_NATIVE", "");
#else
    setenv("DECT2_NATIVE_LIBDIR", dir.string().c_str(), 1);
    unsetenv("DECT2_NO_NATIVE");
#endif
    return dir;
}
