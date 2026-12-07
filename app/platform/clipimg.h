// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Pictures on the system clipboard (GLFW carries text only). macOS: clipimg_cocoa.mm; Windows and Linux: clipimg.cpp.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace plat {

struct ClipPicture {
    std::vector<uint8_t> bytes;   // a picture file's bytes (PNG, JPEG or BMP) when the clipboard holds a picture itself
    std::string text;             // otherwise: a copied file's path, or the clipboard's text (maybe a path or file:// address)
};

// False when the clipboard holds neither.
bool clipboardPicture(ClipPicture& out);
// `rgb` is w * h * 3 bytes, `png` the same picture as a PNG file. False when it could not be put on the clipboard.
bool setClipboardPicture(int w, int h, const std::vector<uint8_t>& rgb, const std::vector<uint8_t>& png);

}  // namespace plat
