// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting's picture editor without a screen (tx_paint_editor.h): shapes, texts and picture files in greys, the stacking with an
// opacity, JSON there and back, another canvas size, clicks, the ready-made pictures and undo.
#include "dect2/tx/tx_paint_editor.h"
#include <iostream>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#ifndef DECT2_SOURCE_DIR
#define DECT2_SOURCE_DIR ".."
#endif

using namespace dect2;
using namespace dect2::painted;

static int fails = 0;
template <class... A> static void failed(const char* file, int line, const A&... a) {
    fails++;
    std::cout << "FAIL " << file << ":" << line << ":";
    ((std::cout << " " << a), ...);
    std::cout << std::endl;
}
#define CHECK(c, ...) do { if (!(c)) failed(__FILE__, __LINE__, __VA_ARGS__); } while (0)

static std::shared_ptr<const std::vector<uint8_t>> readFont() {
    for (const char* p : {"third_party/fonts/Inter-Regular.ttf", "../third_party/fonts/Inter-Regular.ttf", "../../third_party/fonts/Inter-Regular.ttf",
                          DECT2_SOURCE_DIR "/third_party/fonts/Inter-Regular.ttf"}) {
        std::ifstream f(p, std::ios::binary);
        if (!f) continue;
        return std::make_shared<std::vector<uint8_t>>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    return nullptr;
}

static int at(const std::vector<uint8_t>& g, int W, int x, int y) { return g[(size_t)y * W + x]; }
static long sum(const std::vector<uint8_t>& g) { long s = 0; for (uint8_t v : g) s += v; return s; }

int main() {
    Painter p;
    const auto font = readFont();
    CHECK(font && p.setDefaultFont(font), "the bundled font was not found");
    std::vector<uint8_t> g;

    // an empty canvas is its background
    Doc d;
    d.w = 80; d.h = 40; d.background = 30;
    p.render(d, g);
    CHECK(g.size() == 80u * 40u && at(g, 80, 0, 0) == 30 && at(g, 80, 79, 39) == 30, "background %d", (int)at(g, 80, 0, 0));

    // a filled rectangle in a grey, half opaque on top of it, and nothing outside its box
    d.background = 0;
    d.items.push_back(shapeItem(Item::Rect, 10, 10, 20, 10, 200));
    p.render(d, g);
    CHECK(at(g, 80, 20, 15) == 200 && at(g, 80, 5, 5) == 0 && at(g, 80, 31, 15) == 0, "rect %d %d", at(g, 80, 20, 15), at(g, 80, 31, 15));
    d.items.push_back(shapeItem(Item::Rect, 15, 5, 10, 30, 0));
    d.items.back().opacity = 0.5;
    p.render(d, g);
    CHECK(at(g, 80, 20, 15) == 100 && at(g, 80, 12, 15) == 200, "half opaque %d", at(g, 80, 20, 15));
    d.items.back().visible = false;
    p.render(d, g);
    CHECK(at(g, 80, 20, 15) == 200, "hidden item drawn");

    // every shape draws something inside its box and stays inside it
    for (int s = 0; s < Item::ShapeCount; s++) {
        Doc x;
        x.w = 64; x.h = 64;
        x.items.push_back(shapeItem(s, 16, 16, 32, 32, 255));
        p.render(x, g);
        long in = 0, out = 0;
        for (int yy = 0; yy < 64; yy++)
            for (int xx = 0; xx < 64; xx++) (xx >= 13 && xx < 51 && yy >= 13 && yy < 51 ? in : out) += at(g, 64, xx, yy);
        CHECK(in > 255 * 20 && out == 0, "shape %s: inside %ld outside %ld", shapeName(s), in, out);
        CHECK(shapeName(s)[0] != 0, "shape %d has no name", s);
    }

    // a text: white on black, grey when asked, inside its bounds, with the variables filled in
    Doc t;
    t.w = 220; t.h = 60;
    t.items.push_back(textItem("DE {mycall}", 30));
    t.items.back().x = 10; t.items.back().y = 10;
    sv::Vars v;
    v.mycall = "HB9XYZ";
    p.setVars(v);
    p.render(t, g);
    const sv::Box b = p.bounds(t.items[0]);
    long in = 0, out = 0;
    int top = 0;
    for (int yy = 0; yy < 60; yy++)
        for (int xx = 0; xx < 220; xx++) {
            const int val = at(g, 220, xx, yy);
            top = std::max(top, val);
            (xx >= b.x0 - 1 && xx < b.x1 + 1 && yy >= b.y0 - 1 && yy < b.y1 + 1 ? in : out) += val;
        }
    CHECK(in > 255 * 100 && out == 0 && top == 255, "text: inside %ld outside %ld top %d", in, out, top);
    const long withCall = sum(g);
    v.mycall = "";
    p.setVars(v);
    p.render(t, g);
    CHECK(sum(g) < withCall * 0.7, "the callsign made no difference: %ld of %ld", sum(g), withCall);
    v.mycall = "HB9XYZ";
    p.setVars(v);
    t.items[0].grey = 128;
    p.render(t, g);
    top = 0;
    for (uint8_t x : g) top = std::max(top, (int)x);
    CHECK(std::abs(top - 128) <= 2, "grey text peaks at %d", top);
    // a text under a shape is covered by it: the order of the stack is kept across the two ways of drawing
    t.items[0].grey = 255;
    t.items.push_back(shapeItem(Item::Rect, 0, 0, 220, 60, 40));
    p.render(t, g);
    CHECK(sum(g) == 40L * 220 * 60, "text shows through the shape above it");
    std::swap(t.items[0], t.items[1]);
    p.render(t, g);
    top = 0;
    for (uint8_t x : g) top = std::max(top, (int)x);
    CHECK(top == 255 && at(g, 220, 219, 59) == 40, "text above the shape: top %d", top);
    // fitText
    Item wide = textItem("A LONG LINE OF TEXT", 60);
    p.fitText(wide, 100);
    int tw = 0, th = 0;
    p.measure(wide, tw, th);
    CHECK(tw <= 100 && wide.sizePx < 60 && wide.sizePx >= 4, "fitText: %d wide at %d", tw, wide.sizePx);

    // a picture file: its colours become their brightness, and the negative swaps them
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "onair_paint_editor_test";
    fs::create_directories(dir);
    const std::string pic = (dir / "half.ppm").string();
    {
        std::vector<uint8_t> rgb(8 * 8 * 3);
        for (int yy = 0; yy < 8; yy++)
            for (int xx = 0; xx < 8; xx++)
                for (int c = 0; c < 3; c++) rgb[(size_t)(yy * 8 + xx) * 3 + c] = xx < 4 ? 255 : 0;
        const std::string bytes = sv::ppmBytes(8, 8, rgb);
        std::ofstream(pic, std::ios::binary).write(bytes.data(), (std::streamsize)bytes.size());
    }
    Doc ph;
    ph.w = 40; ph.h = 40; ph.background = 90;
    ph.items.push_back(pictureItem(pic, 4, 4, 32, 32));
    ph.items.back().adj.fit = sv::PicAdj::Stretch;
    std::string warn;
    p.render(ph, g, &warn);
    CHECK(at(g, 40, 8, 20) > 240 && at(g, 40, 32, 20) < 15 && at(g, 40, 1, 1) == 90, "picture: %d %d %d (%s)", at(g, 40, 8, 20), at(g, 40, 32, 20), at(g, 40, 1, 1), warn.c_str());
    ph.items.back().negative = true;
    p.render(ph, g);
    CHECK(at(g, 40, 8, 20) < 15 && at(g, 40, 32, 20) > 240, "negative: %d %d", at(g, 40, 8, 20), at(g, 40, 32, 20));
    int pw = 0, phh = 0;
    CHECK(p.pictureSize(pic, 0, pw, phh) && pw == 8 && phh == 8, "pictureSize %d x %d", pw, phh);
    // a missing file leaves the rest of the picture alone
    ph.items.back().path = (dir / "no such file.png").string();
    p.render(ph, g);
    CHECK(at(g, 40, 20, 20) == 90, "missing picture drew %d", at(g, 40, 20, 20));
    std::error_code ec;
    fs::remove_all(dir, ec);

    // the picture as the transmit mode takes it
    const PaintImage im = p.image(d);
    CHECK(im.w == 80 && im.h == 40 && std::fabs(im.at(20, 15) - 200 / 255.f) < 1e-4 && im.at(0, 0) == 0, "image %d x %d", im.w, im.h);

    // JSON there and back, and other JSON refused
    Doc full;
    full.w = 220; full.h = 150; full.background = 12;
    Item a = textItem("CQ \"test\" {utc}\nline two", 33, 180);
    a.name = "first"; a.x = -5; a.y = 7; a.rotation = 12.5; a.opacity = 0.75; a.fontPath = "C:/Fonts/x.ttf#2"; a.vertical = true; a.slashedZero = true;
    a.outline = true; a.outlineGrey = 60; a.outlineW = 3; a.locked = true;
    Item pc = pictureItem("C:/pics/a b.png", 3, 4, 50, 60);
    pc.adj.fit = sv::PicAdj::Contain; pc.adj.zoom = 2.5; pc.adj.panX = 0.25; pc.adj.panY = 0.75; pc.adj.quarterTurns = 3; pc.adj.brightness = -20; pc.adj.contrast = 35;
    pc.negative = true; pc.borderW = 2; pc.borderGrey = 77; pc.visible = false;
    Item sh = shapeItem(Item::Star, 100, 20, 40, 44, 99, false);
    sh.strokeW = 5; sh.rotation = -30;
    full.items = {a, pc, sh};
    const std::string js = toJson(full);
    Doc back;
    std::string err;
    CHECK(fromJson(js, back, err), "fromJson: %s", err.c_str());
    CHECK(toJson(back) == js, "JSON changed on the way back");
    CHECK(back.items.size() == 3 && back.items[0].text == a.text && back.items[0].locked && !back.items[1].visible && back.items[2].shape == Item::Star
          && back.items[1].adj.quarterTurns == 3 && back.items[0].opacity == 0.75 && back.background == 12, "fields lost in JSON");
    CHECK(!fromJson("{\"kind\":\"something else\"}", back, err) && !err.empty(), "foreign JSON accepted");
    CHECK(!fromJson("not json", back, err), "junk accepted");
    CHECK(itemLabel(a) == "first" && itemLabel(sh) == "Star" && itemLabel(pc) == "a b.png", "labels %s / %s / %s", itemLabel(a).c_str(), itemLabel(sh).c_str(), itemLabel(pc).c_str());
    a.name.clear();
    CHECK(itemLabel(a) == "CQ \"test\" {utc}", "text label %s", itemLabel(a).c_str());

    // clicks: the topmost item, not a hidden or locked one
    Doc h;
    h.w = 100; h.h = 100;
    h.items.push_back(shapeItem(Item::Rect, 10, 10, 50, 50));
    h.items.push_back(shapeItem(Item::Rect, 30, 30, 50, 50));
    CHECK(p.hit(h, 40, 40) == 1 && p.hit(h, 15, 15) == 0 && p.hit(h, 90, 90) == -1, "hit %d %d %d", p.hit(h, 40, 40), p.hit(h, 15, 15), p.hit(h, 90, 90));
    h.items[1].locked = true;
    CHECK(p.hit(h, 40, 40) == 0, "locked item picked");
    h.items[1].locked = false; h.items[1].visible = false;
    CHECK(p.hit(h, 40, 40) == 0 && p.hit(h, 70, 70) == -1, "hidden item picked");

    // another canvas: the centres keep their relative place
    Doc r;
    r.w = 100; r.h = 50;
    r.items.push_back(shapeItem(Item::Ellipse, 40, 15, 20, 20));   // centred
    r.items.push_back(textItem("73", 20));
    int w0 = 0, h0 = 0;
    p.measure(r.items[1], w0, h0);
    r.items[1].x = 75 - w0 / 2; r.items[1].y = 25 - h0 / 2;       // centred on three quarters of the width
    CHECK(p.resize(r, 200, 100) && r.w == 200 && r.h == 100, "resize did nothing");
    CHECK(r.items[0].w == 40 && r.items[0].h == 40 && r.items[0].x == 80 && r.items[0].y == 30, "shape after resize: %d %d %d %d", r.items[0].x, r.items[0].y, r.items[0].w, r.items[0].h);
    p.measure(r.items[1], w0, h0);
    CHECK(r.items[1].sizePx == 40 && std::abs(r.items[1].x + w0 / 2 - 150) <= 2 && std::abs(r.items[1].y + h0 / 2 - 50) <= 2, "text after resize: size %d centre %d %d",
          r.items[1].sizePx, r.items[1].x + w0 / 2, r.items[1].y + h0 / 2);
    CHECK(!p.resize(r, 200, 100), "resize to the same size changed something");
    Doc fresh;
    CHECK(p.resize(fresh, 64, 32) && fresh.w == 64 && fresh.h == 32, "a picture without a size");

    // a picture turned by any angle: a white square turned 45 degrees is a diamond, bright in the middle, dark in the box's corners
    {
        fs::create_directories(dir);
        const std::string ppm = (dir / "white.ppm").string();
        {
            const std::string bytes = sv::ppmBytes(8, 8, std::vector<uint8_t>(8 * 8 * 3, 255));
            std::ofstream(ppm, std::ios::binary).write(bytes.data(), (std::streamsize)bytes.size());
        }
        Doc r;
        r.w = 100; r.h = 100;
        Item wp = pictureItem(ppm, 30, 30, 40, 40);
        wp.adj.fit = sv::PicAdj::Stretch;
        r.items.push_back(wp);
        std::vector<uint8_t> g0, g45;
        p.render(r, g0);
        CHECK(g0[50 * 100 + 50] > 240 && g0[32 * 100 + 32] > 240 && g0[20 * 100 + 50] == 0, "upright square: %d %d %d", g0[50 * 100 + 50], g0[32 * 100 + 32], g0[20 * 100 + 50]);
        r.items[0].rotation = 45;
        p.render(r, g45);
        CHECK(g45[50 * 100 + 50] > 240, "turned square's middle is %d", g45[50 * 100 + 50]);
        CHECK(g45[32 * 100 + 32] == 0, "turned square's old corner is %d", g45[32 * 100 + 32]);
        CHECK(g45[24 * 100 + 50] > 240, "turned square's tip is %d", g45[24 * 100 + 50]);
        const sv::Box tb = p.bounds(r.items[0]);
        CHECK(tb.x0 <= 22 && tb.x1 >= 78, "turned square's box is %d..%d", tb.x0, tb.x1);
        long s0 = 0, s45 = 0;
        for (uint8_t v : g0) s0 += v;
        for (uint8_t v : g45) s45 += v;
        CHECK(std::labs(s0 - s45) < s0 / 25, "turning changed the light: %ld to %ld", s0, s45);
        std::error_code ec2;
        fs::remove_all(dir, ec2);
    }

    // everything made to fill the canvas: a small group in a corner grows to the canvas and sits in the middle
    {
        Doc f;
        f.w = 200; f.h = 100;
        f.items.push_back(shapeItem(Item::Rect, 5, 5, 10, 10));
        f.items.push_back(shapeItem(Item::Rect, 25, 5, 10, 10));
        f.items.push_back(textItem("AB", 8));
        f.items.back().x = 6; f.items.back().y = 16;
        CHECK(p.fitAll(f), "fitAll did nothing");
        int ax0 = 1 << 30, ay0 = 1 << 30, ax1 = 0, ay1 = 0;
        for (const Item& it : f.items) { const sv::Box bb = p.bounds(it); ax0 = std::min(ax0, bb.x0); ay0 = std::min(ay0, bb.y0); ax1 = std::max(ax1, bb.x1); ay1 = std::max(ay1, bb.y1); }
        CHECK(ax0 >= 0 && ay0 >= 0 && ax1 <= 200 && ay1 <= 100, "fitAll went outside: %d %d %d %d", ax0, ay0, ax1, ay1);
        CHECK(ax1 - ax0 > 160 || ay1 - ay0 > 85, "fitAll left it small: %d x %d", ax1 - ax0, ay1 - ay0);
        CHECK(std::abs((ax0 + ax1) / 2 - 100) <= 4 && std::abs((ay0 + ay1) / 2 - 50) <= 4, "fitAll off centre: %d %d", (ax0 + ax1) / 2, (ay0 + ay1) / 2);
        CHECK(f.items[2].sizePx > 20, "text stayed %d", f.items[2].sizePx);
        Doc none;
        none.w = 50; none.h = 50;
        CHECK(!p.fitAll(none), "fitAll on an empty picture");
    }

    // the ready-made pictures: something on black, inside the canvas, and each one different
    std::vector<long> sums;
    for (int i = 0; i < kTemplateCount; i++) {
        const Doc td = templateDoc(p, i, 220, 150, 2027);
        CHECK(td.w == 220 && td.h == 150 && td.background == 0 && templateName(i)[0] != 0, "template %d", i);
        p.render(td, g);
        sums.push_back(sum(g));
        if (i < 4) {
            CHECK(sums.back() > 255L * 500, "template %s is nearly empty: %ld", templateName(i), sums.back());
            for (const Item& it : td.items)
                if (it.kind == Item::Text) {
                    const sv::Box tb = p.bounds(it);
                    CHECK(tb.x0 >= -2 && tb.x1 <= 222, "template %s: text '%s' from %d to %d", templateName(i), it.text.c_str(), tb.x0, tb.x1);
                }
        } else CHECK(sums.back() == 0 && td.items.empty(), "the empty template is not empty");
        for (int k = 0; k < i; k++) CHECK(sums[(size_t)k] != sums.back(), "templates %d and %d look the same", k, i);
    }
    bool has2027 = false;
    for (const Item& it : templateDoc(p, 0, 220, 150, 2027).items) has2027 |= it.text == "2027";
    CHECK(has2027, "the new year card has no year");
    // a wide canvas (an IQ transmitter) takes them too
    {
        const Doc td = templateDoc(p, 0, 1200, 300, 2027);
        p.render(td, g);
        CHECK(g.size() == 1200u * 300u && sum(g) > 255L * 5000, "wide template");
    }

    // undo and redo
    History hist;
    Doc u;
    u.w = 10; u.h = 10;
    hist.note(u);
    CHECK(!hist.canUndo(), "undo before any change");
    u.items.push_back(shapeItem(Item::Rect, 1, 1, 3, 3));
    hist.note(u);
    hist.note(u);   // the same picture again is not a step
    u.items.push_back(shapeItem(Item::Star, 2, 2, 4, 4));
    hist.note(u);
    CHECK(hist.canUndo() && hist.undo(u) && u.items.size() == 1, "first undo: %d items", (int)u.items.size());
    CHECK(hist.undo(u) && u.items.empty() && !hist.canUndo(), "second undo");
    CHECK(hist.canRedo() && hist.redo(u) && u.items.size() == 1 && hist.redo(u) && u.items.size() == 2 && !hist.canRedo(), "redo");
    hist.undo(u);
    u.items[0].grey = 10;
    hist.note(u);
    CHECK(!hist.canRedo(), "a change after undo keeps the redo steps");

    if (fails) { printf("test_tx_paint_editor: %d failed\n", fails); return 1; }
    printf("test_tx_paint_editor: all passed\n");
    return 0;
}
