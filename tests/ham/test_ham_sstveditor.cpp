// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// SSTV picture editor renderer: header colours, gradient text, slashed zero, rotation, a 1 px move, JSON round trip.
#include "dect2/ham/ham_sstv.h"
#include "dect2/ham/ham_sstv_editor.h"
#define STBI_WRITE_NO_STDIO
#include "../../third_party/stb/stb_image_write.h"
#include "dect2/ham/ham_sstv_fonts.h"
#include <filesystem>
#include "../common/test_util.h"
#include <cstdio>
#include <fstream>
#include <cstring>
#include <iterator>
#define CK(c) CHECK(c, "%s", #c)
using namespace dect2::ham::sstved;

static std::shared_ptr<const std::vector<uint8_t>> readFont() {
    for (const char* p : {"third_party/fonts/Inter-Regular.ttf", "../third_party/fonts/Inter-Regular.ttf", "../../third_party/fonts/Inter-Regular.ttf",
                          DECT2_SOURCE_DIR "/third_party/fonts/Inter-Regular.ttf"}) {
        std::ifstream f(p, std::ios::binary);
        if (f) return std::make_shared<std::vector<uint8_t>>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    }
    return nullptr;
}
static int inkCount(const std::vector<uint8_t>& a, const std::vector<uint8_t>& bg) { int n = 0; for (size_t i = 0; i < a.size(); i += 3) if (memcmp(&a[i], &bg[i], 3)) n++; return n; }

static void fontList() {
    namespace fs = std::filesystem;
    const fs::path d = fs::temp_directory_path() / "onair_sstv_fonts_test";
    fs::remove_all(d);
    fs::create_directories(d);
    const auto good = readFont();
    CK(good != nullptr);
    std::ofstream(d / "good.ttf", std::ios::binary).write((const char*)good->data(), (std::streamsize)good->size());
    std::ofstream(d / "cut.ttf", std::ios::binary).write((const char*)good->data(), 2000);
    std::ofstream(d / "junk.otf", std::ios::binary) << "this is not a font at all";
    const auto f = listFonts({d.string(), (d / "missing").string()});
    CK(f.size() == 1);
    CK(!f.empty() && f[0].name.rfind("Inter", 0) == 0);
    CK(defaultBoldFont(f) == 0 && defaultBoldFont({}) == -1);
    CK(defaultBoldFont({{"A", "a", false}, {"Arial Bold", "b", true}}) == 1);
    std::string p;
    int face = -1;
    splitFontSpec("/x/y.ttc#3", p, face);
    CK(p == "/x/y.ttc" && face == 3);
    splitFontSpec("/a#b/y.ttf", p, face);
    CK(p == "/a#b/y.ttf" && face == 0);
    fs::remove_all(d);
}

static void textTools(Renderer& r) {
    Vars v;
    v.mycall = "LY1ABC"; v.rsv = "595";
    CK(expandVars("{call} de {mycall} {rsv}", v) == "de LY1ABC 595");
    CK(expandVars("73 de {mycall} {grid}", v) == "73 de LY1ABC");
    CK(expandVars("{nope} {", v) == "{nope} {");
    // the layer keeps the variable; the picture and its box follow the value
    const int W = 320, H = 256;
    Layout l;
    l.header.enabled = false;
    l.layers.push_back(textLayer("{mycall}", 8, 24, 0xFFFFFF));
    v.mycall = "A"; r.setVars(v);
    std::vector<uint8_t> a, b;
    r.render(l, W, H, a);
    v.mycall = "LY1ABCDEF"; r.setVars(v);
    r.render(l, W, H, b);
    CK(a != b && l.layers[0].text == "{mycall}");
    // anchored: the box stays in its corner whatever the text's width
    r.applyAnchors(l, W, H);
    Box x = r.bounds(l.layers[0]);
    CK(x.x1 == W - 8 && x.y1 == H - 8);
    l.layers[0].anchor = 0;
    r.applyAnchors(l, W, H);
    x = r.bounds(l.layers[0]);
    CK(x.x0 == 8 && x.y0 == 8);
    // outline: more ink, in the outline colour
    Layout n = l;
    n.layers[0].outline = false;
    std::vector<uint8_t> bg, plain, edged;
    Layout none = n;
    none.layers.clear();
    r.render(none, W, H, bg);
    r.render(n, W, H, plain);
    n.layers[0].outline = true; n.layers[0].outlineColor = 0xFF0000; n.layers[0].outlineW = 3;
    r.render(n, W, H, edged);
    CK(inkCount(edged, bg) > inkCount(plain, bg));
    bool red = false;
    for (size_t i = 0; i < edged.size(); i += 3) red = red || (edged[i] > 200 && edged[i + 1] < 40 && edged[i + 2] < 40);
    CK(red);
    Layout back; std::string err;
    CK(fromJson(toJson(n), back, err) && back.layers[0].outline && back.layers[0].outlineW == 3 && back.layers[0].anchor == 0 && back.layers[0].outlineColor == 0xFF0000);
    Layer wide = textLayer("CQ CQ CQ SSTV de LY1ABCDEF", 7, 60, 0xFFFFFF);
    r.fitText(wide, 300);
    int tw = 0, th = 0;
    r.measure(wide, tw, th);
    CK(tw <= 300 && wide.sizePx < 60);
    // reply: one inset and one text; again only swaps the inset
    Layout rp;
    addReply(rp, "/x/reply_inset_1.png", 320, 256, W, H);
    CK(rp.layers.size() == 2 && rp.layers[0].kind == Layer::Image && rp.layers[0].w == 128);
    addReply(rp, "/x/reply_inset_2.png", 320, 256, W, H);
    CK(rp.layers.size() == 2 && rp.layers.back().path == "/x/reply_inset_2.png");
    // undo and redo
    History hist;
    Layout u;
    hist.note(u);
    u.layers.push_back(textLayer("one", -1, 20, 0xFFFFFF)); hist.note(u);
    u.layers[0].x = 50; hist.note(u); hist.note(u);
    CK(hist.undo(u) && u.layers.size() == 1 && u.layers[0].x == 0);
    CK(hist.undo(u) && u.layers.empty() && !hist.canUndo());
    CK(!hist.undo(u));
    CK(hist.redo(u) && hist.redo(u) && u.layers[0].x == 50 && !hist.canRedo());
    CK(hist.undo(u));
    u.layers[0].x = 9; hist.note(u);
    CK(!hist.canRedo());
    r.setVars(Vars());
}

int main() {
    fontList();
    Renderer r;
    CK(r.setDefaultFont(readFont()));
    const int W = 320, H = 256;
    Layout l = defaultLayout("5.1", "LY1ABC");
    l.header.color1 = l.header.color2 = 0x112233;
    CK(l.header.text == "OnAir 5.1 LY1ABC");
    std::vector<uint8_t> a, base;
    r.render(l, W, H, base);
    CK(base[0] == 0x11 && base[1] == 0x22 && base[2] == 0x33);                  // header colour in the top row
    CK(base[((size_t)(H - 1) * W) * 3] == 0x20);                                // below the header: background
    int hdrInk = 0; for (int x = 0; x < 120; x++) if (base[((size_t)10 * W + x) * 3] != 0x11) hdrInk++;
    CK(hdrInk > 5);                                                              // header text pixels

    Layer t; t.kind = Layer::Text; t.text = "100"; t.sizePx = 48; t.x = 40; t.y = 100; t.gradient = true; t.color = 0xFF0000; t.color2 = 0x0000FF;
    l.layers = {t};
    r.render(l, W, H, a);
    CK(inkCount(a, base) > 100);
    // gradient: the top of the text is redder than its bottom
    long topR = 0, botB = 0;
    for (int y = 100; y < 150; y++) for (int x = 40; x < 140; x++) { const uint8_t* p = &a[((size_t)y * W + x) * 3]; if (p[0] > 150 && y < 125) topR++; if (p[2] > 150 && y >= 125) botB++; }
    CK(topR > 20 && botB > 20);
    // slashed zero adds ink
    Layout ls = l; ls.layers[0].slashedZero = true;
    std::vector<uint8_t> b; r.render(ls, W, H, b);
    CK(inkCount(b, base) > inkCount(a, base));
    // moved one pixel: the picture shifts by exactly 1 px
    Layout lm = l; lm.layers[0].x += 1;
    std::vector<uint8_t> c; r.render(lm, W, H, c);
    bool same = true;
    for (int y = 60; y < 200 && same; y++) for (int x = 20; x < 200; x++) if (memcmp(&a[((size_t)y * W + x) * 3], &c[((size_t)y * W + x + 1) * 3], 3)) { same = false; break; }
    CK(same);
    // rotation 90: the box becomes tall
    Layout lr = l; lr.layers[0].rotation = 90;
    const Box bx = r.bounds(lr.layers[0]);
    CK((bx.y1 - bx.y0) > (bx.x1 - bx.x0));
    std::vector<uint8_t> d; r.render(lr, W, H, d);
    CK(inkCount(d, base) > 100 && d != a);
    // vertical text is taller than wide
    Layout lv = l; lv.layers[0].vertical = true;
    int vw = 0, vh = 0; r.measure(lv.layers[0], vw, vh);
    CK(vh > vw);
    // JSON round trip
    Layout back; std::string err;
    CK(fromJson(toJson(ls), back, err));
    CK(back.layers.size() == 1 && back.layers[0].slashedZero && back.layers[0].gradient && back.header.text == ls.header.text);
    std::vector<uint8_t> e; r.render(back, W, H, e);
    CK(e == b);
    CK(!fromJson("{\"format\":\"x\"}", back, err));
    // border-only image layer (empty path): the border is drawn, the inside stays untouched
    {
        Layout lb = l; lb.layers.clear();
        Layer bl; bl.kind = Layer::Image; bl.x = 100; bl.y = 100; bl.w = 40; bl.h = 30; bl.borderW = 3; bl.borderColor = 0xFF8000;
        lb.layers = {bl};
        std::vector<uint8_t> o; r.render(lb, W, H, o);
        const uint8_t* e0 = &o[((size_t)101 * W + 120) * 3];                      // inside the top border
        CK(e0[0] == 0xFF && e0[1] == 0x80 && e0[2] == 0x00);
        CK(!memcmp(&o[((size_t)115 * W + 120) * 3], &base[((size_t)115 * W + 120) * 3], 3));   // inside: no placeholder
    }
    // PNG for the clipboard reads back as the same picture; pasted text counts only as an existing local picture file
    {
        const std::vector<uint8_t> png = pngBytes(W, H, a);
        dect2::ham::SstvPicture p; std::string e2;
        CK(dect2::ham::sstvDecodePicture(png, p, e2) && p.w == W && p.h == H && p.rgb == a);
        const std::string file = "sstved paste test.png";
        if (FILE* f = fopen(file.c_str(), "wb")) { fwrite(png.data(), 1, png.size(), f); fclose(f); }
        CK(pastedPicturePath(file) == file);
        CK(pastedPicturePath("  \"" + file + "\"\nsecond line") == file);
        CK(pastedPicturePath("file://sstved%20paste%20test.png\r\n") == file);
        CK(pastedPicturePath("https://example.com/x.png").empty());
        CK(pastedPicturePath("no_such_file.png").empty());
        std::remove(file.c_str());
    }
    // picture placement: a 100 x 100 JPEG, left half red and right half blue, as the background of a 200 x 100 canvas
    {
        std::vector<uint8_t> src(100 * 100 * 3, 0);
        for (int y = 0; y < 100; y++) for (int x = 0; x < 100; x++) src[((size_t)y * 100 + x) * 3 + (x < 50 ? 0 : 2)] = 220;
        std::vector<uint8_t> jpg;
        stbi_write_jpg_to_func([](void* ctx, void* d, int n) { auto* o = (std::vector<uint8_t>*)ctx; o->insert(o->end(), (uint8_t*)d, (uint8_t*)d + n); }, &jpg, 100, 100, 3, src.data(), 95);
        const std::string file = "sstved_fit_test.jpg";
        if (FILE* f = fopen(file.c_str(), "wb")) { fwrite(jpg.data(), 1, jpg.size(), f); fclose(f); }
        Layout lp; lp.header.enabled = false; lp.background = file; lp.backgroundColor = 0x00FF00;
        std::vector<uint8_t> o;
        auto is = [&](int x, int y, int r0, int g0, int b0) {
            const uint8_t* p = &o[((size_t)y * 200 + x) * 3];
            return std::abs(p[0] - r0) < 30 && std::abs(p[1] - g0) < 30 && std::abs(p[2] - b0) < 30;
        };
        CK(lp.bgAdj.fit == PicAdj::Fill);
        r.render(lp, 200, 100, o);
        CK(is(5, 50, 220, 0, 0) && is(195, 50, 0, 0, 220));
        lp.bgAdj.fit = PicAdj::Contain; r.render(lp, 200, 100, o);
        CK(is(5, 50, 0, 255, 0) && is(60, 50, 220, 0, 0) && is(140, 50, 0, 0, 220) && is(195, 50, 0, 255, 0));
        lp.bgAdj.panX = 0; r.render(lp, 200, 100, o);
        CK(is(5, 50, 220, 0, 0) && is(140, 50, 0, 255, 0));
        lp.bgAdj = PicAdj(); lp.bgAdj.quarterTurns = 1; r.render(lp, 200, 100, o);   // clockwise: left (red) goes to the top
        lp.bgAdj.panY = 0; r.render(lp, 200, 100, o);
        CK(is(100, 5, 220, 0, 0));
        lp.bgAdj.panY = 1; r.render(lp, 200, 100, o);
        CK(is(100, 95, 0, 0, 220));
        lp.bgAdj = PicAdj(); lp.bgAdj.zoom = 2; lp.bgAdj.panX = 0; r.render(lp, 200, 100, o);
        CK(is(195, 50, 220, 0, 0) || is(150, 50, 220, 0, 0));
        lp.bgAdj = PicAdj(); lp.bgAdj.brightness = 100; r.render(lp, 200, 100, o);
        CK(is(5, 50, 255, 255, 255));
        lp.bgAdj = PicAdj(); lp.bgAdj.contrast = -100; r.render(lp, 200, 100, o);
        CK(is(5, 50, 128, 128, 128));
        lp.bgAdj = {PicAdj::Contain, 2.5, 0.25, 0.75, 3, 10, -20};
        Layout back2; std::string err2;
        CK(fromJson(toJson(lp), back2, err2));
        const PicAdj& q = back2.bgAdj;
        CK(q.fit == PicAdj::Contain && q.zoom == 2.5 && q.panX == 0.25 && q.panY == 0.75 && q.quarterTurns == 3 && q.brightness == 10 && q.contrast == -20);
        // an image layer saved before there was a choice keeps stretching
        CK(fromJson("{\"format\":\"onair-sstv-layout\",\"layers\":[{\"kind\":\"image\",\"path\":\"a.png\"}]}", back2, err2));
        CK(back2.layers.size() == 1 && back2.layers[0].adj.fit == PicAdj::Stretch);
        std::remove(file.c_str());
    }
    // another picture size: layers keep their relative place, and a round trip comes back
    {
        Layout ls2 = l;
        Layer im; im.kind = Layer::Image; im.x = 220; im.y = 170; im.w = 80; im.h = 60;
        ls2.layers.push_back(im);
        CK(r.resize(ls2, 320, 256) && ls2.layers.back().x == 220);   // first size: taken, nothing moves
        const Layout orig = ls2;
        CK(!r.resize(ls2, 320, 256));
        CK(r.resize(ls2, 640, 496));
        const Layer& big = ls2.layers.back();
        CK(std::abs((big.x + big.w / 2.0) - 520) <= 1 && std::abs((big.y + big.h / 2.0) - 200 * 496 / 256.0) <= 1);
        CK(big.w > 150 && big.x + big.w <= 640 && big.y + big.h <= 496);
        CK(ls2.layers[0].sizePx > orig.layers[0].sizePx);
        Layout back3; std::string err3;
        CK(fromJson(toJson(ls2), back3, err3) && back3.canvasW == 640 && back3.canvasH == 496);
        CK(r.resize(ls2, 320, 256));
        CK(std::abs(ls2.layers.back().x - 220) <= 2 && std::abs(ls2.layers.back().y - 170) <= 2 && std::abs(ls2.layers.back().w - 80) <= 2);
        CK(std::abs(ls2.layers[0].sizePx - orig.layers[0].sizePx) <= 1);
    }
    textTools(r);
    return testSummary("ham_sstveditor");
}
