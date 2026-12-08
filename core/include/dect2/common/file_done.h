// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "A file OnAir made is complete": the writers call done() after closing it. With nobody listening this is one atomic load.
// kind: "audio", "iq", "log" (broadcast data) or "logbook". Not called for voice calls or for logs of message text.
#pragma once
#include <atomic>
#include <string>

namespace dect2::filedone {

using Listener = void (*)(const std::string& path, const char* kind);   // any thread, must not block
inline std::atomic<Listener> listener{nullptr};
inline void done(const std::string& path, const char* kind) {
    if (const Listener f = listener.load(std::memory_order_acquire)) f(path, kind);
}

}  // namespace dect2::filedone
