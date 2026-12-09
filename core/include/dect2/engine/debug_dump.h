// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
// A minidump of this process: the registers and stack memory of every thread, without the heap.
// Written by the system on Windows and by OnAir on Linux x86-64.
#include <string>

namespace dect2::dump {

bool supported();

// Reserves the buffers and installs the thread signal handler. Call early; later calls do nothing.
void prepare();

// Writes a dump of the running process. On failure returns false and says why in err.
bool write(const std::string& utf8Path, std::string& err);

#ifndef _WIN32
// For a crash handler: only async-signal-safe work. fd is an empty file open for writing; siginfo and
// ucontext are the pointers the handler was given.
bool writeFromSignal(int fd, int sig, const void* siginfo, const void* ucontext);
#endif

}  // namespace dect2::dump
