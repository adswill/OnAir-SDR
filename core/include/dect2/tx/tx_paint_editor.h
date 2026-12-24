// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting's picture editor, the part without a screen. A picture is a stack of items (texts, picture files, shapes) on a canvas, all
// in shades of grey: a waterfall shows the strength of a signal and nothing else, so the editor has no colours to offer. The stack is
// drawn into one byte a point (0 black .. 255 white), saved to / read from JSON, and resized with the transmitter's band.
//
// Texts and picture files are drawn by the SSTV editor's renderer (ham_sstv_editor.h), used as it is: one item at a time, once on black
// and once on white, which gives the item's own brightness and coverage. Shapes, the stacking with an opacity and everything else are
// this file's own. The panel (app/panels/tx_paint_ui.cpp) only edits the stack and shows the picture drawn here.
#pragma once
#include "dect2/ham/ham_sstv_editor.h"
#include "dect2/tx/tx_paint.h"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::painted {

namespace sv = dect2::ham::sstved;

// Greys are 0 (black, nothing sent) .. 255 (white, the full strength).
struct Item {
    enum Kind { Text = 0, Picture = 1, Shape = 2 } kind = Text;
    enum ShapeKind { Rect = 0, Ellipse = 1, Line = 2, Triangle = 3, Star = 4, Heart = 5, Snowflake = 6, Tree = 7, Burst = 8, ShapeCount = 9 };
    std::string name;                 // in the list of items; empty: made from the content (itemLabel)
    bool visible = true;
    bool locked = false;              // not picked or moved with the mouse
    int x = 0, y = 0;                 // top-left of the item's box in picture points (a text: of the unrotated text)
    int w = 0, h = 0;                 // the box of a picture or a shape (a text has the size of its characters)
    double rotation = 0;              // degrees, clockwise, about the box centre
    int grey = 255;                   // of a text or a shape
    double opacity = 1;               // 0 .. 1 over what lies under the item
    // Text
    std::string text;                 // may hold {mycall} {call} {rsv} {grid} {name} {date} {utc}
    std::string fontPath;             // a .ttf / .otf file ("#n" for a face of a collection); empty = the default font
    int sizePx = 24;                  // em height in points
    bool vertical = false;            // characters stacked top to bottom
    bool slashedZero = false;
    bool outline = false;
    int outlineGrey = 0;
    int outlineW = 2;                 // 1 .. 8
    // Picture
    std::string path;                 // PNG, JPEG, GIF, BMP or PPM; its colours become their brightness
    sv::PicAdj adj;
    bool negative = false;            // dark and bright swapped
    int borderW = 0;                  // inside the box edge, 0 = none
    int borderGrey = 255;
    // Shape
    int shape = Rect;                 // Line: from the middle of the left edge to the middle of the right one. Snowflake and Burst are lines only
    bool filled = true;               // false: the outline only, strokeW wide
    int strokeW = 2;                  // 1 .. 40: the outline, and the lines of Line, Snowflake and Burst
};

struct Doc {
    int w = 0, h = 0;                 // the canvas the positions are for; 0 = not known yet
    int background = 0;               // grey of the empty canvas
    std::vector<Item> items;          // drawn in order: the last one is on top
};

Item textItem(const std::string& text, int sizePx, int grey = 255);
Item pictureItem(const std::string& path, int x, int y, int w, int h);
Item shapeItem(int shape, int x, int y, int w, int h, int grey = 255, bool filled = true);
const char* shapeName(int shape);     // "Rectangle", "Ellipse", ... (English; the panel translates it)
// What the list of items calls it: its name, else the text's first words, the file's name or the shape's name.
std::string itemLabel(const Item& it);

std::string toJson(const Doc& d);
// False and err when the text is not a picture of this editor.
bool fromJson(const std::string& json, Doc& out, std::string& err);

class Painter {
public:
    Painter();
    ~Painter();
    // The default font (TrueType bytes). False when it is not one.
    bool setDefaultFont(std::shared_ptr<const std::vector<uint8_t>> ttf);
    bool hasDefaultFont() const;
    // The values of the {variables} in texts
    void setVars(const sv::Vars& v);
    // The picture as d.w * d.h greys. Missing files and fonts are skipped; `warn` says what.
    void render(const Doc& d, std::vector<uint8_t>& grey, std::string* warn = nullptr);
    // The same as brightness 0 .. 1, row 0 the top row: what the transmit mode takes.
    PaintImage image(const Doc& d, std::string* warn = nullptr);
    // The item's bounding box in the picture (turned: the box around the turned rectangle), for clicks and selection frames
    sv::Box bounds(const Item& it);
    // the item's own box size (unrotated)
    void measure(const Item& it, int& w, int& h);
    // Shrinks a text until it is no wider than maxW.
    void fitText(Item& it, int maxW);
    // The topmost visible, unlocked item at the point; -1 when there is none.
    int hit(const Doc& d, int x, int y);
    // Moves and scales the items to another canvas: centres keep their relative place, texts and shapes keep their proportions.
    // A picture without a size yet only takes this one. True when anything changed.
    bool resize(Doc& d, int w, int h);
    // Scales all visible items together, about their common centre, until they fill the canvas (a margin of 3 % a side), and centres
    // them. True when anything changed; false for an empty picture.
    bool fitAll(Doc& d);
    // a picture file's size after `quarterTurns`; false when it cannot be read
    bool pictureSize(const std::string& path, int quarterTurns, int& w, int& h);
    // drops decoded pictures, fonts and drawn items (after the files changed)
    void clearCaches();

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// The ready-made pictures: 0 Happy New Year (of `year`), 1 Merry Christmas, 2 CQ card, 3 73, anything else an empty canvas.
// boldFont: the font of their texts (a font spec; empty = the default font).
constexpr int kTemplateCount = 5;
const char* templateName(int which);  // English; the panel translates it
Doc templateDoc(Painter& p, int which, int w, int h, int year, const std::string& boldFont = {});

// Undo and redo over whole pictures. note() records the picture when it differs from the last one recorded.
class History {
public:
    void note(const Doc& d);
    bool undo(Doc& d);
    bool redo(Doc& d);
    bool canUndo() const { return !past_.empty(); }
    bool canRedo() const { return !future_.empty(); }

private:
    bool step(std::vector<std::string>& from, std::vector<std::string>& to, Doc& d);
    std::vector<std::string> past_, future_;
    std::string cur_;
};

}  // namespace dect2::painted
