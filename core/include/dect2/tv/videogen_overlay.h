// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Video generator: a logo, parameter blocks, fixed text and rolling text laid over the picture before encoding.
// The same renderer draws the editor preview and the encoded picture.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "dect2/tv/videogen_params.h"

namespace dect2::vgen {

// The order is saved to disk.
enum class BlockKind { Logo, Param, Text, Rolling };

struct Block {
    BlockKind kind = BlockKind::Text;
    vgen::Param param = vgen::Param::VideoCodec;
    std::string text;    // Text/Rolling: content. Param: label prefix. Logo: file path (UTF-8).
    float x = 0.05f, y = 0.05f;    // top left, as fractions of the picture size
    float w = 0.2f, h = 0.15f;     // fractions; the Logo box. Rolling uses w only.
    float fontPx = 24;             // in pixels of the encoded picture
    uint32_t color = 0xFFFFFFFF;   // 0xAABBGGRR
    bool background = true;
    int direction = 0;             // 0: left to right, 1: right to left
    float charsPerSec = 1;
};

struct Layout {
    std::vector<Block> blocks;
};

struct Rect {
    float x = 0, y = 0, w = 0, h = 0;
};

std::string saveLayout(const Layout&);
Layout loadLayout(const std::string&);

// Moves r (never resizes it) onto the picture edges, the picture centre or other rectangles closer than dist.
Rect snapRect(Rect r, const std::vector<Rect>& others, float W, float H, float dist);

// Keeps glyph and logo caches: use one per thread.
class OverlayRenderer {
public:
    OverlayRenderer();
    ~OverlayRenderer();
    OverlayRenderer(const OverlayRenderer&) = delete;
    OverlayRenderer& operator=(const OverlayRenderer&) = delete;

    bool setFont(std::shared_ptr<const std::vector<uint8_t>> ttf);    // false: unusable, no text is drawn
    bool hasFont() const;

    static std::string blockText(const Block&, const Settings&);
    Rect blockRect(const Block&, const Settings&, int W, int H);    // picture pixels
    // rgba becomes W x H x 4 with straight alpha, transparent where nothing is drawn. t is in seconds.
    void render(const Layout&, const Settings&, double t, int W, int H, std::vector<uint8_t>& rgba);
    float textWidth(const std::string& utf8, float px);

    // BT.601 limited range.
    static void blendYuv420(const uint8_t* rgba, int W, int H, uint8_t* y, int ys, uint8_t* u, int us, uint8_t* v, int vs);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace dect2::vgen
