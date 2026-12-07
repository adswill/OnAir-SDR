// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SSTV picture editor, the part without a screen: a layout (background picture, header bar, image layers with a border, text layers with
// a font, size, colour, shadow, gradient fill, rotation, vertical stacking and slashed zero) is drawn into an RGB picture of the SSTV
// mode's size, and saved to / read from JSON. The transmit panel (app/panels/sstv_editor_ui.cpp) only edits the layout and shows this
// picture; what is sent is exactly the picture rendered here. Text is drawn with stb_truetype (the copy that comes with Dear ImGui).
#pragma once
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace dect2::ham::sstved {

// How a picture file sits in its box (the whole canvas for the background).
struct PicAdj {
    enum Fit { Fill = 0, Contain = 1, Stretch = 2 };   // Fill crops, Contain ("Fit" on screen) leaves bars
    int fit = Fill;
    double zoom = 1;                  // 1 .. 8, on top of the fit
    double panX = 0.5, panY = 0.5;    // 0 .. 1: which part is cut off (or where the bars are), 0.5 = centred
    int quarterTurns = 0;             // clockwise
    int brightness = 0, contrast = 0; // -100 .. 100
};
// The picture's rectangle relative to its box: left, top, width, height. pw, ph: the picture after turning.
void placePicture(int pw, int ph, int boxW, int boxH, const PicAdj& a, double& x, double& y, double& w, double& h);

// Colours are 0xRRGGBB.
struct Layer {
    enum Kind { Image = 0, Text = 1 } kind = Text;
    int x = 0, y = 0;                 // top-left of the layer's box in picture pixels (a text box is the unrotated text)
    // Image
    std::string path;                 // PNG, JPEG, GIF, BMP or PPM
    PicAdj adj;
    int w = 0, h = 0;                 // the box the picture is scaled into
    int borderW = 0;                  // border inside the box edge, 0 = none
    uint32_t borderColor = 0xFFFFFF;
    // Text
    std::string text;
    std::string fontPath;             // a .ttf / .otf file; empty = the default font
    int sizePx = 24;                  // em height in pixels
    uint32_t color = 0xFFFFFF;
    bool shadow = false;
    uint32_t shadowColor = 0x000000;
    int shadowDx = 2, shadowDy = 2;
    bool gradient = false;            // fill from `color` to `color2` across the text box
    uint32_t color2 = 0xFFFF00;
    bool gradientVertical = true;     // true: top to bottom, false: left to right
    double rotation = 0;              // degrees, clockwise, about the box centre
    bool vertical = false;            // characters stacked top to bottom
    bool slashedZero = false;
    bool outline = false;
    uint32_t outlineColor = 0x000000;
    int outlineW = 2;                 // pixels, 1 .. 8
    int anchor = -1;                  // image or text: -1 = free, else 0 .. 8 (row * 3 + column) held to that place on the picture
};

// Values for the {mycall} {call} {rsv} {grid} {name} {date} {utc} variables in layer and header texts. The layout keeps the
// variables; they are filled in when the picture is drawn.
struct Vars {
    std::string mycall, call, rsv, grid, name, date, utc;
};
// Unknown {words} stay as typed. An empty value leaves no double or trailing space.
std::string expandVars(const std::string& text, const Vars& v);

struct Header {
    bool enabled = true;
    std::string text;
    int height = 24;                  // rows of the bar
    int sizePx = 16;
    uint32_t textColor = 0xFFFFFF;
    uint32_t color1 = 0x1B3A8C, color2 = 0x5B8DEF;   // the bar's gradient, left to right (top to bottom when headerVertical)
    bool vertical = false;
    bool slashedZero = false;
    std::string fontPath;
};

struct Layout {
    std::string background;           // picture file; empty = dark grey
    PicAdj bgAdj;
    int canvasW = 0, canvasH = 0;     // the picture size the positions are for; 0 = not known yet
    uint32_t backgroundColor = 0x202020;
    Header header;
    std::vector<Layer> layers;        // drawn in order: the last one is on top
};

// "OnAir <version> <callsign>"
std::string headerText(const std::string& version, const std::string& callsign);
Layout defaultLayout(const std::string& version, const std::string& callsign);

std::string toJson(const Layout& l);
bool fromJson(const std::string& json, Layout& out, std::string& err);

struct Box { int x0 = 0, y0 = 0, x1 = 0, y1 = 0; };   // x1, y1 exclusive

class Renderer {
public:
    Renderer();
    ~Renderer();
    // The default font (TrueType bytes). False when it is not one.
    bool setDefaultFont(std::shared_ptr<const std::vector<uint8_t>> ttf);
    bool hasDefaultFont() const;
    // The layout as w * h RGB bytes. Missing files and fonts are skipped (the font falls back to the default one); `warn` says what.
    void render(const Layout& l, int w, int h, std::vector<uint8_t>& rgb, std::string* warn = nullptr);
    // The layer's bounding box in the picture (rotated text: the box around the rotated rectangle), for clicks and selection frames
    Box bounds(const Layer& l);
    Box headerBounds(const Header& h, int w);
    void setVars(const Vars& v);
    // Puts every anchored layer where its anchor says (below the header bar for the top row).
    void applyAnchors(Layout& l, int w, int h);
    // Shrinks a text layer until it is no wider than maxW.
    void fitText(Layer& l, int maxW);
    // the text's own box size in pixels (unrotated)
    void measure(const Layer& l, int& w, int& h);
    // Moves and scales the layers and header to another picture size: centres keep their relative place, text keeps its proportions.
    // A layout without a size yet only takes this one. True when anything may have changed.
    bool resize(Layout& l, int w, int h);
    // a picture file's size after `quarterTurns`; false when it cannot be read
    bool pictureSize(const std::string& path, int quarterTurns, int& w, int& h);
    // drops decoded pictures and fonts (after the files changed)
    void clearCaches();

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

// A text preset or a new text: bold outline so it survives SSTV noise. size: em height in pixels.
Layer textLayer(const std::string& text, int anchor, int size, uint32_t color);

// The reply template on top of `l`: the received picture as a framed inset (replacing an earlier reply inset) and the answering text.
void addReply(Layout& l, const std::string& picturePath, int picW, int picH, int w, int h);

// Undo and redo over whole layouts. note() records the layout when it differs from the last one recorded.
class History {
public:
    void note(const Layout& l);
    bool undo(Layout& l);
    bool redo(Layout& l);
    bool canUndo() const { return !past_.empty(); }
    bool canRedo() const { return !future_.empty(); }

private:
    bool step(std::vector<std::string>& from, std::vector<std::string>& to, Layout& l);
    std::vector<std::string> past_, future_;
    std::string cur_;
};

// PPM (P6) bytes of an RGB picture, for the transmitter's picture file
std::string ppmBytes(int w, int h, const std::vector<uint8_t>& rgb);

// The same picture as a PNG file (for the clipboard)
std::vector<uint8_t> pngBytes(int w, int h, const std::vector<uint8_t>& rgb);
// Pasted text as a local file: a path or file:// address (the first line of a list, quotes removed) that exists and has a picture's
// extension. Empty otherwise; web addresses are not fetched.
std::string pastedPicturePath(const std::string& text);
bool isPictureName(const std::string& path);   // by the extension

}  // namespace dect2::ham::sstved
