// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A system font file, mapped read-only and shared. The Chinese, Japanese and Korean fonts are 158 MB on a Mac and join each of the five
// text fonts: read into memory for each of them they were 750 MB of the app's memory in every language. Mapped, only the pages of the
// characters drawn are read, once, and the system can drop them again.
#pragma once
#include <cstddef>
#include <string>

namespace fontfile {

struct View {
    const void* data = nullptr;
    size_t size = 0;
    explicit operator bool() const { return data != nullptr; }
};

// The whole file; the same mapping for the same path, kept until the program ends (the font atlas points into it). Empty when it cannot be read.
View map(const std::string& path);

} // namespace fontfile
