// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RF painting's picture editor on screen: a rail of tools on the left, the canvas in the middle with the chosen item's settings under
// it, the stack of items on the right. Everything is in shades of grey (a waterfall shows strength, not colour). The picture itself is
// made by core/src/tx/tx_paint_editor.cpp; this file only edits the stack and shows what that draws. The panel around it (the kind of
// transmitter, the band, the file) is tx_paint_ui.cpp.
#include "../ui/kit/kit.h"
#include "../app.h"
#include "../i18n/i18n.h"
#include "../platform/platform.h"
#include "dect2/common/incognito.h"
#include "../platform/clipimg.h"
#include "tx_state.h"
#include "dect2/tx/tx_paint_editor.h"
#include "dect2/ham/ham_sstv_fonts.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

namespace txui {
namespace {

using namespace dect2;
namespace pe = dect2::painted;
namespace sv = dect2::ham::sstved;

struct PaintEd {
    pe::Doc doc;
    pe::Doc base;                         // the picture as last edited, at the canvas it was edited on: another canvas is always made from this one, so
                                          // a band or a row time that is tried and taken back leaves the sizes as they were
    pe::Painter painter;
    pe::History hist;
    bool inited = false, dirty = true, focus = false;
    int sel = -1;                         // index into doc.items, -1 none
    gfx::Image* tex = nullptr;
    int tw = 0, th = 0;
    PaintImage img;                       // the picture as last drawn: what is sent
    int rev = 0;                          // counts the drawings
    std::string outPath, docPath;
    std::vector<sv::SystemFont> fonts;    // read once, the first time a font is needed
    bool fontsRead = false;
    std::string boldFont;
    char fontFind[64] = {};
    sv::Vars vars;
    int grab = 0;                         // dragging: 0 move, 1 resize by a corner
    float grabDist = 1;
    int grabSize = 0, grabW = 0, grabH = 0;
    std::string warn;                     // what the last drawing could not read
    std::string toCall, rst, opName;      // {call} {rsv} {name}
    std::string tryFont;                  // the font under the mouse in the list: shown on the canvas before it is chosen ("-": the standard one)
    bool focusText = false;               // a double click on a text: the next frame its text box takes the keyboard
    std::string note;                     // one line about the last paste or copy
    bool noteBad = false;
    int shownFrame = -10;                 // the last frame the canvas was on screen (dropped files go to it only then)
    std::string dropped;                  // a picture dropped on the window, used by the next frame
    std::vector<std::string> names;       // the pictures kept by name
    bool namesRead = false;
    char newName[64] = {};
    gfx::Image* thumb[pe::kTemplateCount] = {};   // the ready-made pictures, small
    std::string thumbKey;                 // what they were drawn for
};
PaintEd& PE() { static PaintEd e; return e; }

// The interface's own TrueType font for the default text.
std::shared_ptr<const std::vector<uint8_t>> uiFont() {
    const ImFontAtlas* at = ImGui::GetIO().Fonts;
    const ImFontConfig* best = nullptr;
    for (const ImFontConfig& c : at->Sources)
        if (!c.MergeMode && c.FontData && c.FontDataSize > 1000 && (!best || c.FontDataSize > best->FontDataSize)) best = &c;
    if (!best) return nullptr;
    const uint8_t* d = (const uint8_t*)best->FontData;
    return std::make_shared<std::vector<uint8_t>>(d, d + best->FontDataSize);
}

std::string readAll(const std::string& p) {
    std::ifstream f(p, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
bool writeAll(const std::string& p, const std::string& d) {
    dect2::SaveStream f(p, std::ios::binary);   // (in incognito the data folder is the throwaway one)
    f.write(d.data(), (std::streamsize)d.size());
    return (bool)f;
}

void readFonts(PaintEd& e) {
    if (e.fontsRead) return;
    e.fontsRead = true;
    e.fonts = sv::listFonts(sv::systemFontDirs());
    if (const int i = sv::defaultBoldFont(e.fonts); i >= 0) e.boldFont = e.fonts[(size_t)i].spec;
}

int thisYearsCard() {   // from November on it is next year's card
    const std::time_t now = std::time(nullptr);
    const std::tm* t = std::gmtime(&now);
    return t ? t->tm_year + 1900 + (t->tm_mon >= 10 ? 1 : 0) : 2027;
}

// the variables' values now; true when the picture has to be drawn again
bool updateVars(PaintEd& e, const TxUi& s) {
    sv::Vars v;
    v.mycall = s.callsign;
    v.call = e.toCall;
    v.rsv = e.rst;
    v.grid = s.grid[0] ? std::string(s.grid) : plat::prefs().getS("stationLocator", "");
    v.name = e.opName;
    const std::time_t now = std::time(nullptr);
    if (const std::tm* t = std::gmtime(&now)) {
        char buf[16];
        std::strftime(buf, sizeof buf, "%Y-%m-%d", t); v.date = buf;
        std::strftime(buf, sizeof buf, "%H:%M", t); v.utc = buf;
    }
    const bool changed = v.mycall != e.vars.mycall || v.call != e.vars.call || v.rsv != e.vars.rsv || v.grid != e.vars.grid || v.name != e.vars.name ||
                         v.date != e.vars.date || v.utc != e.vars.utc;
    e.vars = v;
    e.painter.setVars(v);
    return changed;
}

pe::Item* selected(PaintEd& e) { return e.sel >= 0 && e.sel < (int)e.doc.items.size() ? &e.doc.items[(size_t)e.sel] : nullptr; }

void addItem(PaintEd& e, const pe::Item& it) {
    e.doc.items.push_back(it);
    e.sel = (int)e.doc.items.size() - 1;
    e.dirty = true;
}

// an item's centre goes to (cx, cy) of the canvas
void centreOn(PaintEd& e, pe::Item& it, double cx, double cy) {
    int w = 0, h = 0;
    e.painter.measure(it, w, h);
    it.x = (int)std::lround(cx - w / 2.0); it.y = (int)std::lround(cy - h / 2.0);
}

void addText(PaintEd& e, const std::string& text, int W, int H) {
    readFonts(e);
    pe::Item it = pe::textItem(text, std::max(8, H / 5));
    it.fontPath = e.boldFont;
    e.painter.fitText(it, W * 9 / 10);
    centreOn(e, it, W / 2.0, H / 2.0);
    addItem(e, it);
}

void addPicture(PaintEd& e, const std::string& path, int W, int H) {
    // the box takes the file's own shape, as large as fits the canvas
    int pw = 0, ph = 0, bw = W, bh = H;
    if (e.painter.pictureSize(path, 0, pw, ph) && pw > 0 && ph > 0) {
        const double k = std::min((double)W / pw, (double)H / ph);
        bw = std::max(4, (int)std::lround(pw * k)); bh = std::max(4, (int)std::lround(ph * k));
    }
    pe::Item it = pe::pictureItem(path, (W - bw) / 2, (H - bh) / 2, bw, bh);
    it.adj.fit = sv::PicAdj::Contain;
    addItem(e, it);
}

void say(PaintEd& e, const char* text, bool bad) { e.note = text; e.noteBad = bad; }

// A picture from the clipboard: the picture itself (kept as a file beside the settings), a copied file, or a path as text.
void pastePicture(PaintEd& e, int W, int H) {
    plat::ClipPicture c;
    std::string path;
    if (plat::clipboardPicture(c)) {
        if (!c.bytes.empty()) {
            const std::string dir = plat::dataDir() + "/paint_paste";
            std::error_code ec;
            std::filesystem::create_directories(dir, ec);
            const char* ext = c.bytes[0] == 0x89 ? ".png" : c.bytes[0] == 'B' ? ".bmp" : ".jpg";
            static int n = 0;
            const std::string f = dir + "/paste_" + std::to_string((long long)std::time(nullptr)) + "_" + std::to_string(n++) + ext;
            if (writeAll(f, std::string(c.bytes.begin(), c.bytes.end()))) path = f;
        } else {
            path = sv::pastedPicturePath(c.text);
        }
    }
    if (path.empty()) { say(e, tr("No picture on the clipboard"), true); return; }
    addPicture(e, path, W, H);
    e.note.clear();
}

void copyPicture(PaintEd& e) {
    const int W = e.img.w, H = e.img.h;
    if (W <= 0 || H <= 0) return;
    std::vector<uint8_t> rgb((size_t)W * H * 3);
    for (size_t i = 0; i < e.img.px.size(); i++) rgb[i * 3] = rgb[i * 3 + 1] = rgb[i * 3 + 2] = (uint8_t)std::lround(255 * e.img.px[i]);
    if (plat::setClipboardPicture(W, H, rgb, sv::pngBytes(W, H, rgb))) say(e, tr("Copied"), false);
    else say(e, tr("Could not copy the picture"), true);
}

const char* const kShapeNames[] = {N_("Rectangle"), N_("Ellipse"), N_("Line"), N_("Triangle"), N_("Star"), N_("Heart"), N_("Snowflake"), N_("Fir tree"), N_("Fireworks")};
const char* const kTemplateNames[] = {N_("Happy New Year"), N_("Merry Christmas"), N_("CQ card"), N_("73"), N_("Empty")};

// ---- the small drawn buttons of the rail and of the item list ----
enum class Tool { Text, Picture, Shape, Template, Undo, Redo, Up, Down, Copy, Bin, Eye, EyeOff, Lock, LockOpen };

void drawTool(ImDrawList* dl, Tool t, ImVec2 c, float h, ImU32 col) {
    const float th = std::max(1.f, h * 0.14f);
    auto P = [&](float x, float y) { return ImVec2(c.x + x * h, c.y + y * h); };
    switch (t) {
    case Tool::Text:
        dl->AddLine(P(-0.7f, -0.7f), P(0.7f, -0.7f), col, th * 1.4f);
        dl->AddLine(P(0, -0.7f), P(0, 0.75f), col, th * 1.4f);
        break;
    case Tool::Picture:
        dl->AddRect(P(-0.85f, -0.65f), P(0.85f, 0.65f), col, 0, 0, th);
        dl->AddCircleFilled(P(-0.4f, -0.25f), h * 0.16f, col);
        dl->AddLine(P(-0.75f, 0.55f), P(-0.1f, 0.0f), col, th);
        dl->AddLine(P(-0.1f, 0.0f), P(0.3f, 0.35f), col, th);
        dl->AddLine(P(0.3f, 0.35f), P(0.75f, -0.1f), col, th);
        break;
    case Tool::Shape:
        dl->AddRect(P(-0.85f, -0.1f), P(0.1f, 0.8f), col, 0, 0, th);
        dl->AddCircle(P(0.3f, -0.3f), h * 0.5f, col, 0, th);
        break;
    case Tool::Template:
        dl->AddRect(P(-0.8f, -0.8f), P(-0.1f, -0.1f), col, 0, 0, th);
        dl->AddRect(P(0.1f, -0.8f), P(0.8f, -0.1f), col, 0, 0, th);
        dl->AddRect(P(-0.8f, 0.1f), P(-0.1f, 0.8f), col, 0, 0, th);
        dl->AddRectFilled(P(0.1f, 0.1f), P(0.8f, 0.8f), col);
        break;
    case Tool::Undo:
    case Tool::Redo: {
        const float m = t == Tool::Undo ? 1.f : -1.f;
        dl->PathArcTo(P(0, 0.15f), h * 0.6f, t == Tool::Undo ? 3.6f : -3.46f, t == Tool::Undo ? 6.6f : -0.46f, 12);
        dl->PathStroke(col, 0, th);
        dl->AddTriangleFilled(P(-0.95f * m, -0.45f), P(-0.3f * m, -0.5f), P(-0.75f * m, 0.15f), col);
        break;
    }
    case Tool::Up:
        dl->AddTriangleFilled(P(0, -0.6f), P(0.65f, 0.45f), P(-0.65f, 0.45f), col);
        break;
    case Tool::Down:
        dl->AddTriangleFilled(P(0, 0.6f), P(0.65f, -0.45f), P(-0.65f, -0.45f), col);
        break;
    case Tool::Copy:
        dl->AddRect(P(-0.8f, -0.8f), P(0.3f, 0.3f), col, 0, 0, th);
        dl->AddRectFilled(P(-0.3f, -0.3f), P(0.8f, 0.8f), col);
        break;
    case Tool::Bin:
        dl->AddLine(P(-0.75f, -0.5f), P(0.75f, -0.5f), col, th);
        dl->AddLine(P(-0.25f, -0.8f), P(0.25f, -0.8f), col, th);
        dl->AddRect(P(-0.55f, -0.5f), P(0.55f, 0.8f), col, 0, 0, th);
        break;
    case Tool::Eye:
    case Tool::EyeOff:
        dl->PathArcTo(P(0, 0.55f), h * 0.95f, 3.1416f * 1.22f, 3.1416f * 1.78f, 10);
        dl->PathStroke(col, 0, th);
        dl->PathArcTo(P(0, -0.55f), h * 0.95f, 3.1416f * 0.22f, 3.1416f * 0.78f, 10);
        dl->PathStroke(col, 0, th);
        if (t == Tool::Eye) dl->AddCircleFilled(P(0, 0), h * 0.22f, col);
        else dl->AddLine(P(-0.7f, 0.6f), P(0.7f, -0.6f), col, th);
        break;
    case Tool::Lock:
    case Tool::LockOpen:
        dl->AddRectFilled(P(-0.55f, -0.05f), P(0.55f, 0.8f), col);
        dl->PathArcTo(P(t == Tool::Lock ? 0.f : 0.45f, -0.1f), h * 0.4f, 3.1416f, 2 * 3.1416f, 10);
        dl->PathStroke(col, 0, th);
        break;
    }
}

bool toolButton(const char* id, Tool t, const char* tip, float side, bool dim = false) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool hit = ImGui::InvisibleButton(id, ImVec2(side, side));
    const bool hov = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (hov) dl->AddRectFilled(p, ImVec2(p.x + side, p.y + side), kit::u32(kit::tokens().hover), kit::px(kit::tokens().radius));
    drawTool(dl, t, ImVec2(p.x + side / 2, p.y + side / 2), side * 0.3f, kit::u32(dim ? kit::tokens().textDim : kit::tokens().text));
    if (tip && hov) ImGui::SetItemTooltip("%s", tip);
    return hit;
}

// ---- the canvas ----
void moveSel(PaintEd& e, int dx, int dy) {
    pe::Item* it = selected(e);
    if (!it || it->locked || (!dx && !dy)) return;
    it->x += dx; it->y += dy;
    e.dirty = true;
}

void canvas(PaintEd& e, int W, int H, float roomW, float roomH, bool running) {
    const float sc = std::min(roomW / (float)W, roomH / (float)H);
    const ImVec2 size(W * sc, H * sc);
    const ImVec2 r0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##paintcanvas", ImVec2(roomW, size.y));
    const bool hovered = ImGui::IsItemHovered(), active = ImGui::IsItemActive() && !running;
    if (ImGui::IsItemVisible()) e.shownFrame = ImGui::GetFrameCount();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(r0, ImVec2(r0.x + roomW, r0.y + size.y), kit::u32(kit::tokens().well));
    const ImVec2 p0(r0.x + std::floor((roomW - size.x) / 2), r0.y);
    if (e.tex) dl->AddImage(e.tex->texture(), p0, ImVec2(p0.x + size.x, p0.y + size.y));
    dl->AddRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), kit::u32(kit::tokens().border));
    const ImVec2 m = ImGui::GetIO().MousePos;
    const float mxp = (m.x - p0.x) / sc, myp = (m.y - p0.y) / sc;
    if (ImGui::IsItemActivated() && !running) {
        e.focus = true;
        int hit = e.painter.hit(e.doc, (int)std::floor(mxp), (int)std::floor(myp));
        e.grab = 0;
        if (pe::Item* it = selected(e); it && !it->locked) {   // a corner of the selected item resizes it
            const sv::Box b = e.painter.bounds(*it);
            const float r = 7.f * gUi / sc;
            if (std::min(std::fabs(mxp - b.x0), std::fabs(mxp - b.x1)) <= r && std::min(std::fabs(myp - b.y0), std::fabs(myp - b.y1)) <= r) {
                e.grab = 1;
                e.grabDist = std::max(4.f, std::hypot(mxp - (b.x0 + b.x1) / 2.f, myp - (b.y0 + b.y1) / 2.f));
                e.grabSize = it->sizePx; e.grabW = it->w; e.grabH = it->h;
                hit = e.sel;
            }
        }
        e.sel = hit;
    } else if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !hovered) {
        e.focus = false;
    }
    pe::Item* it = selected(e);
    if (hovered && !running && it && it->kind == pe::Item::Text && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) e.focusText = true;
    const bool dragging = active && it && !it->locked && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.f);
    // a picture in hand: Alt and a drag moves the file inside its box, the wheel zooms it
    const bool panning = dragging && e.grab == 0 && it->kind == pe::Item::Picture && ImGui::GetIO().KeyAlt;
    if (panning) {
        int pw = 0, ph = 0;
        if (e.painter.pictureSize(it->path, it->adj.quarterTurns, pw, ph)) {
            double x, y, w, h;
            sv::placePicture(pw, ph, std::max(1, it->w), std::max(1, it->h), it->adj, x, y, w, h);
            const ImVec2 d = ImGui::GetIO().MouseDelta;
            if (std::fabs(it->w - w) > 0.5) it->adj.panX = std::clamp(it->adj.panX + d.x / sc / (it->w - w), 0.0, 1.0);
            if (std::fabs(it->h - h) > 0.5) it->adj.panY = std::clamp(it->adj.panY + d.y / sc / (it->h - h), 0.0, 1.0);
            if (d.x || d.y) e.dirty = true;
        }
    }
    if (it && it->kind == pe::Item::Picture && hovered && !running) {
        ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);   // the wheel zooms here instead of scrolling the panel
        if (const float wheel = ImGui::GetIO().MouseWheel; wheel != 0) {
            it->adj.zoom = std::clamp(it->adj.zoom * std::pow(1.1, wheel), 1.0, 8.0);
            e.dirty = true;
        }
    }
    if (dragging && e.grab == 1) {   // by a corner: larger or smaller about the centre
        const sv::Box b = e.painter.bounds(*it);
        const float cx = (b.x0 + b.x1) / 2.f, cy = (b.y0 + b.y1) / 2.f;
        const float k = std::hypot(mxp - cx, myp - cy) / e.grabDist;
        if (it->kind == pe::Item::Text) {
            it->sizePx = std::clamp((int)std::lround(e.grabSize * k), 6, 4 * H);
        } else {
            it->w = std::clamp((int)std::lround(e.grabW * k), 4, 4 * W);
            it->h = std::clamp((int)std::lround(e.grabH * k), 4, 4 * H);
            if (it->kind == pe::Item::Shape) it->strokeW = std::clamp(it->strokeW, 1, 40);
        }
        centreOn(e, *it, cx, cy);
        e.dirty = true;
    }
    if (dragging && e.grab == 0 && !panning) {
        static float ax = 0, ay = 0;   // what is left of the drag under one point
        const ImVec2 d = ImGui::GetIO().MouseDelta;
        ax += d.x / sc; ay += d.y / sc;
        const int dx = (int)ax, dy = (int)ay;
        ax -= (float)dx; ay -= (float)dy;
        moveSel(e, dx, dy);
    }
    if ((hovered || e.focus) && !ImGui::GetIO().WantTextInput && !running) {
        const int st = ImGui::GetIO().KeyShift ? 10 : 1;
        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) moveSel(e, -st, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) moveSel(e, st, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) moveSel(e, 0, -st);
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) moveSel(e, 0, st);
        if (ImGui::IsKeyPressed(ImGuiKey_Delete, false) && it) { e.doc.items.erase(e.doc.items.begin() + e.sel); e.sel = -1; e.dirty = true; it = nullptr; }
    }
    if ((it = selected(e))) {
        dl->PushClipRect(r0, ImVec2(r0.x + roomW, r0.y + size.y), true);
        const sv::Box b = e.painter.bounds(*it);
        const ImU32 ac = kit::u32(kit::tokens().accent);
        dl->AddRect(ImVec2(p0.x + b.x0 * sc, p0.y + b.y0 * sc), ImVec2(p0.x + b.x1 * sc, p0.y + b.y1 * sc), ac, 0, 0, 1.5f);
        if (!it->locked) {
            const float h = 3.5f * gUi;
            for (const ImVec2 q : {ImVec2((float)b.x0, (float)b.y0), ImVec2((float)b.x1, (float)b.y0), ImVec2((float)b.x0, (float)b.y1), ImVec2((float)b.x1, (float)b.y1)}) {
                const ImVec2 at(p0.x + q.x * sc, p0.y + q.y * sc);
                dl->AddRectFilled(ImVec2(at.x - h, at.y - h), ImVec2(at.x + h, at.y + h), ac);
            }
        }
        dl->PopClipRect();
    }
}

// ---- the chosen item's settings, under the canvas ----
bool greySlider(const char* label, int& grey, float w) {
    int pct = (int)std::lround(grey / 2.55);
    ImGui::SetNextItemWidth(w);
    if (!ImGui::SliderInt(label, &pct, 0, 100, "%d %%")) return false;
    grey = std::clamp((int)std::lround(pct * 2.55), 0, 255);
    return true;
}

bool pctSlider(const char* label, double& v, float w) {
    int pct = (int)std::lround(v * 100);
    ImGui::SetNextItemWidth(w);
    if (!ImGui::SliderInt(label, &pct, 0, 100, "%d %%")) return false;
    v = pct / 100.0;
    return true;
}

bool fontCombo(PaintEd& e, std::string& spec, float w) {
    readFonts(e);
    std::string cur = spec.empty() ? std::string(tr("Standard font")) : spec.substr(spec.find_last_of("/\\") + 1);
    for (const auto& f : e.fonts)
        if (f.spec == spec) cur = f.name;
    bool ch = false;
    ImGui::SetNextItemWidth(w);
    if (!ImGui::BeginCombo(tr("Font"), cur.c_str(), ImGuiComboFlags_HeightLarge)) return false;
    if (ImGui::IsWindowAppearing()) { e.fontFind[0] = 0; ImGui::SetKeyboardFocusHere(); }
    ImGui::InputTextWithHint("##pfontfind", tr("Search fonts"), e.fontFind, sizeof e.fontFind);
    auto lower = [](std::string s) { for (char& c : s) c = (char)tolower((unsigned char)c); return s; };
    const std::string want = lower(e.fontFind);
    auto row = [&](const char* name, const std::string& v) {
        ImGui::PushID(v.c_str());
        if (ImGui::Selectable(name, spec == v)) { spec = v; ch = true; }
        if (ImGui::IsItemHovered()) e.tryFont = v.empty() ? std::string("-") : v;
        ImGui::PopID();
    };
    if (want.empty()) row(tr("Standard font"), std::string());
    for (const auto& f : e.fonts)
        if (want.empty() || lower(f.name).find(want) != std::string::npos) row(f.name.c_str(), f.spec);
    ImGui::EndCombo();
    return ch;
}

// The next control goes on the same line when it fits there with its label, else on a new line.
void nextField(float gap, float width, const char* label) {
    const float need = width + (label && *label ? ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(label).x : 0);
    ImGui::SameLine(0, gap);
    if (ImGui::GetContentRegionAvail().x < need) ImGui::NewLine();
}

void itemSettings(PaintEd& e, int W, int H) {
    pe::Item* it = selected(e);
    bool c = false;
    const float w1 = 120 * gUi, gap = 14 * gUi;
    if (!it) {
        c |= greySlider(tr("Background"), e.doc.background, w1);
        const float bpad = ImGui::GetStyle().FramePadding.x * 2, bgap = ImGui::GetStyle().ItemSpacing.x;
        nextField(gap, ImGui::CalcTextSize(tr("Paste picture")).x + bpad, nullptr);
        if (ImGui::SmallButton(tr("Paste picture"))) pastePicture(e, W, H);
        nextField(bgap, ImGui::CalcTextSize(tr("Copy picture")).x + bpad, nullptr);
        if (ImGui::SmallButton(tr("Copy picture"))) copyPicture(e);
        nextField(bgap, ImGui::CalcTextSize(tr("Fit all to the canvas")).x + bpad, nullptr);
        if (ImGui::SmallButton(tr("Fit all to the canvas")) && e.painter.fitAll(e.doc)) c = true;
        ImGui::SetItemTooltip("%s", tr("Makes everything larger or smaller together until it fills the canvas, and puts it in the middle."));
        if (!e.note.empty()) { ImGui::SameLine(); ImGui::TextColored(e.noteBad ? kit::tokens().error : kit::tokens().textDim, "%s", e.note.c_str()); }
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", tr("Click an item to change it. Drag moves it, a corner resizes it, the arrow keys nudge it."));
        ImGui::PopTextWrapPos();
        if (c) e.dirty = true;
        return;
    }
    ImGui::PushID(it->kind);   // the same labels (Rotation, Opacity ...) under each kind of item are different widgets
    if (it->kind == pe::Item::Text) {
        char buf[512];
        snprintf(buf, sizeof buf, "%s", it->text.c_str());
        const float vw = ImGui::CalcTextSize("{ }").x + ImGui::GetStyle().FramePadding.x * 2 + ImGui::GetStyle().ItemSpacing.x;
        ImGui::SetNextItemWidth(-vw);
        if (e.focusText) { ImGui::SetKeyboardFocusHere(); e.focusText = false; }
        if (ImGui::InputTextWithHint("##ptext", tr("Text"), buf, sizeof buf)) { it->text = buf; c = true; }
        ImGui::SameLine();
        if (ImGui::Button("{ }")) ImGui::OpenPopup("##pvars");
        ImGui::SetItemTooltip("%s", tr("Puts in a word that is filled in when the picture is drawn: your callsign, the date, the time..."));
        if (ImGui::BeginPopup("##pvars")) {
            const struct { const char* var; const char* what; const std::string* val; } vars[] = {
                {"{mycall}", N_("Your callsign"), &e.vars.mycall}, {"{call}", N_("The other station"), &e.vars.call}, {"{rsv}", N_("Signal report"), &e.vars.rsv},
                {"{grid}", N_("Locator"), &e.vars.grid}, {"{name}", N_("Name"), &e.vars.name}, {"{date}", N_("Date"), &e.vars.date}, {"{utc}", N_("Time, UTC"), &e.vars.utc}};
            for (const auto& v : vars) {
                char lab[160];
                snprintf(lab, sizeof lab, "%s   %s: %s", v.var, tr(v.what), v.val->empty() ? "-" : v.val->c_str());
                if (ImGui::Selectable(lab)) { it->text += (it->text.empty() || it->text.back() == ' ' ? "" : " ") + std::string(v.var); c = true; }
            }
            ImGui::EndPopup();
        }
        c |= fontCombo(e, it->fontPath, 170 * gUi);
        nextField(gap, w1, tr("Size"));
        ImGui::SetNextItemWidth(w1);
        c |= ImGui::SliderInt(tr("Size"), &it->sizePx, 6, std::max(24, H));
        c |= greySlider(tr("Brightness"), it->grey, w1);
        nextField(gap, w1, tr("Opacity"));
        c |= pctSlider(tr("Opacity"), it->opacity, w1);
        nextField(gap, w1, tr("Rotation"));
        float rot = (float)it->rotation;
        ImGui::SetNextItemWidth(w1);
        if (ImGui::SliderFloat(tr("Rotation"), &rot, -180, 180, "%.0f")) { it->rotation = rot; c = true; }
        c |= ImGui::Checkbox(tr("Outline"), &it->outline);
        if (it->outline) {
            nextField(gap, w1, tr("Outline brightness"));
            c |= greySlider(tr("Outline brightness"), it->outlineGrey, w1);
            nextField(gap, 80 * gUi, tr("Outline width"));
            ImGui::SetNextItemWidth(80 * gUi);
            c |= ImGui::SliderInt(tr("Outline width"), &it->outlineW, 1, 8);
        }
        nextField(gap, ImGui::GetFrameHeight(), tr("Vertical"));
        c |= ImGui::Checkbox(tr("Vertical"), &it->vertical);
        nextField(gap, ImGui::GetFrameHeight(), tr("Slashed zero"));
        c |= ImGui::Checkbox(tr("Slashed zero"), &it->slashedZero);
    } else if (it->kind == pe::Item::Picture) {
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(pe::itemLabel(*it).c_str());
        nextField(gap, ImGui::CalcTextSize(tr("Other file...")).x + ImGui::GetStyle().FramePadding.x * 2, nullptr);
        if (ImGui::SmallButton(tr("Other file..."))) {
            const std::string p = plat::openFileDialog();
            if (!p.empty()) { it->path = p; e.painter.clearCaches(); c = true; }
        }
        nextField(gap, ImGui::CalcTextSize(tr("Turn")).x + ImGui::GetStyle().FramePadding.x * 2, nullptr);
        if (ImGui::SmallButton(tr("Turn"))) { it->adj.quarterTurns = (it->adj.quarterTurns + 1) & 3; std::swap(it->w, it->h); c = true; }
        nextField(gap, ImGui::GetFrameHeight(), tr("Negative"));
        c |= ImGui::Checkbox(tr("Negative"), &it->negative);
        const char* fits[] = {tr("Fill"), tr("Fit"), tr("Stretch")};
        ImGui::SetNextItemWidth(w1);
        c |= ImGui::Combo(tr("Placing"), &it->adj.fit, fits, 3);
        nextField(gap, w1, tr("Zoom"));
        float zoom = (float)it->adj.zoom;
        ImGui::SetNextItemWidth(w1);
        if (ImGui::SliderFloat(tr("Zoom"), &zoom, 1, 8, "%.2f")) { it->adj.zoom = zoom; c = true; }
        ImGui::SetNextItemWidth(w1);
        c |= ImGui::SliderInt(tr("Brightness"), &it->adj.brightness, -100, 100);
        nextField(gap, w1, tr("Contrast"));
        ImGui::SetNextItemWidth(w1);
        c |= ImGui::SliderInt(tr("Contrast"), &it->adj.contrast, -100, 100);
        nextField(gap, w1, tr("Opacity"));
        c |= pctSlider(tr("Opacity"), it->opacity, w1);
        nextField(gap, w1, tr("Rotation"));
        float rot = (float)it->rotation;
        ImGui::SetNextItemWidth(w1);
        if (ImGui::SliderFloat(tr("Rotation"), &rot, -180, 180, "%.0f")) { it->rotation = rot; c = true; }
        ImGui::SetNextItemWidth(80 * gUi);
        c |= ImGui::SliderInt(tr("Border"), &it->borderW, 0, 20);
        if (it->borderW > 0) { nextField(gap, w1, tr("Border brightness")); c |= greySlider(tr("Border brightness"), it->borderGrey, w1); }
    } else {
        const char* names[pe::Item::ShapeCount];
        for (int i = 0; i < pe::Item::ShapeCount; i++) names[i] = tr(kShapeNames[i]);
        ImGui::SetNextItemWidth(150 * gUi);
        c |= ImGui::Combo(tr("Shape"), &it->shape, names, pe::Item::ShapeCount);
        nextField(gap, ImGui::GetFrameHeight(), tr("Filled"));
        c |= ImGui::Checkbox(tr("Filled"), &it->filled);
        nextField(gap, 80 * gUi, tr("Line width"));
        ImGui::SetNextItemWidth(80 * gUi);
        c |= ImGui::SliderInt(tr("Line width"), &it->strokeW, 1, 40);
        c |= greySlider(tr("Brightness"), it->grey, w1);
        nextField(gap, w1, tr("Opacity"));
        c |= pctSlider(tr("Opacity"), it->opacity, w1);
        nextField(gap, w1, tr("Rotation"));
        float rot = (float)it->rotation;
        ImGui::SetNextItemWidth(w1);
        if (ImGui::SliderFloat(tr("Rotation"), &rot, -180, 180, "%.0f")) { it->rotation = rot; c = true; }
        ImGui::SetNextItemWidth(w1);
        c |= ImGui::SliderInt(tr("Width"), &it->w, 2, 2 * W);
        nextField(gap, w1, tr("Height"));
        ImGui::SetNextItemWidth(w1);
        c |= ImGui::SliderInt(tr("Height"), &it->h, 2, 2 * H);
    }
    ImGui::PopID();
    if (ImGui::SmallButton(tr("Centre across"))) { int w = 0, h = 0; e.painter.measure(*it, w, h); it->x = (W - w) / 2; c = true; }
    nextField(ImGui::GetStyle().ItemSpacing.x, ImGui::CalcTextSize(tr("Centre down")).x + ImGui::GetStyle().FramePadding.x * 2, nullptr);
    if (ImGui::SmallButton(tr("Centre down"))) { int w = 0, h = 0; e.painter.measure(*it, w, h); it->y = (H - h) / 2; c = true; }
    if (it->kind == pe::Item::Text) {
        nextField(ImGui::GetStyle().ItemSpacing.x, ImGui::CalcTextSize(tr("Fit the width")).x + ImGui::GetStyle().FramePadding.x * 2, nullptr);
        if (ImGui::SmallButton(tr("Fit the width"))) { e.painter.fitText(*it, W * 96 / 100); int w = 0, h = 0; e.painter.measure(*it, w, h); it->x = (W - w) / 2; c = true; }
    } else if (it->kind == pe::Item::Picture) {
        nextField(ImGui::GetStyle().ItemSpacing.x, ImGui::CalcTextSize(tr("Whole canvas")).x + ImGui::GetStyle().FramePadding.x * 2, nullptr);
        if (ImGui::SmallButton(tr("Whole canvas"))) { it->x = 0; it->y = 0; it->w = W; it->h = H; c = true; }
    }
    if (c) e.dirty = true;
}

// ---- the stack of items, the top one first ----
void itemList(PaintEd& e, float side) {
    ImGui::TextDisabled("%s", tr("Layers"));
    if (e.doc.items.empty()) ImGui::TextDisabled("%s", tr("(empty)"));
    const float rowH = ImGui::GetFrameHeight();
    for (int i = (int)e.doc.items.size() - 1; i >= 0; i--) {
        pe::Item& it = e.doc.items[(size_t)i];
        ImGui::PushID(i);
        if (toolButton("##eye", it.visible ? Tool::Eye : Tool::EyeOff, it.visible ? tr("Hide") : tr("Show"), rowH, !it.visible)) { it.visible = !it.visible; e.dirty = true; }
        ImGui::SameLine(0, 2 * gUi);
        if (toolButton("##lock", it.locked ? Tool::Lock : Tool::LockOpen, it.locked ? tr("Locked: the mouse does not pick it") : tr("Lock"), rowH, !it.locked)) it.locked = !it.locked;
        ImGui::SameLine(0, 4 * gUi);
        std::string lab = it.kind == pe::Item::Text ? sv::expandVars(pe::itemLabel(it), e.vars) : it.kind == pe::Item::Shape && it.name.empty() ? std::string(tr(kShapeNames[it.shape])) : pe::itemLabel(it);
        if (lab.empty()) lab = tr("(empty)");
        ImGui::AlignTextToFramePadding();
        if (ImGui::Selectable(lab.c_str(), e.sel == i, 0, ImVec2(0, rowH))) e.sel = i;
        ImGui::PopID();
    }
    ImGui::Spacing();
    const bool has = selected(e) != nullptr;
    ImGui::BeginDisabled(!has);
    if (toolButton("##up", Tool::Up, tr("Up"), side) && e.sel + 1 < (int)e.doc.items.size()) { std::swap(e.doc.items[(size_t)e.sel], e.doc.items[(size_t)e.sel + 1]); e.sel++; e.dirty = true; }
    ImGui::SameLine(0, 2 * gUi);
    if (toolButton("##down", Tool::Down, tr("Down"), side) && e.sel > 0) { std::swap(e.doc.items[(size_t)e.sel], e.doc.items[(size_t)e.sel - 1]); e.sel--; e.dirty = true; }
    ImGui::SameLine(0, 2 * gUi);
    if (toolButton("##dup", Tool::Copy, tr("Duplicate"), side) && has) {
        pe::Item c = *selected(e);
        c.x += 6; c.y += 6;
        e.doc.items.insert(e.doc.items.begin() + e.sel + 1, c);
        e.sel++; e.dirty = true;
    }
    ImGui::SameLine(0, 2 * gUi);
    if (toolButton("##del", Tool::Bin, tr("Delete"), side) && has) { e.doc.items.erase(e.doc.items.begin() + e.sel); e.sel = -1; e.dirty = true; }
    ImGui::EndDisabled();
}

bool smallText(const char* label, std::string& s, float w) {
    char buf[64];
    snprintf(buf, sizeof buf, "%s", s.c_str());
    ImGui::SetNextItemWidth(w);
    if (!ImGui::InputText(label, buf, sizeof buf)) return false;
    s = buf;
    return true;
}

// Texts of a contact, one click each: they keep their {words}, filled in from the station's data below them.
void quickTexts(PaintEd& e, int W, int H) {
    ImGui::Spacing();
    ImGui::TextDisabled("%s", tr("Quick text"));
    const struct { const char* label; const char* text; } q[] = {{"CQ", "CQ DE {mycall}"}, {tr("Reply"), "{call} DE {mycall} {rsv}"}, {"73", "73 DE {mycall}"},
                                                                {tr("Callsign"), "{mycall}"}, {tr("Date, UTC"), "{date} {utc} UTC"}, {tr("Locator"), "{grid}"}, {tr("Name"), "{name}"}};
    kit::beginFlow();
    int i = 0;
    for (const auto& x : q) {
        const std::string id = std::string(x.label) + "##pq" + std::to_string(i++);
        kit::flowItem(ImGui::CalcTextSize(x.label).x + ImGui::GetStyle().FramePadding.x * 2);
        if (ImGui::SmallButton(id.c_str())) {
            readFonts(e);
            pe::Item it = pe::textItem(x.text, std::max(8, H / 7));
            it.fontPath = e.boldFont;
            e.painter.fitText(it, W * 9 / 10);
            centreOn(e, it, W / 2.0, H * 0.86);   // near the lower edge, where a card has its line of text
            addItem(e, it);
        }
    }
    kit::endFlow();
    const float w = std::max(50 * gUi, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(tr("Signal report")).x - 12 * gUi);
    bool c = smallText(tr("To station"), e.toCall, w);
    ImGui::SetItemTooltip("%s", tr("The other station's callsign: {call} in a text."));
    if (smallText(tr("Signal report"), e.rst, w)) { c = true; plat::prefs().setS("paintRsv", e.rst); }
    if (smallText(tr("Name"), e.opName, w)) { c = true; plat::prefs().setS("paintOpName", e.opName); }
    if (c) e.dirty = true;
}

// The ready-made pictures as small pictures to pick from; true when one was taken.
bool templatePicker(PaintEd& e, int W, int H) {
    readFonts(e);
    const std::string key = std::to_string(W) + "x" + std::to_string(H) + "|" + e.vars.mycall + "|" + e.vars.grid;
    if (key != e.thumbKey) {
        e.thumbKey = key;
        for (int i = 0; i < pe::kTemplateCount; i++) {
            std::vector<uint8_t> grey;
            e.painter.render(pe::templateDoc(e.painter, i, W, H, thisYearsCard(), e.boldFont), grey);
            delete e.thumb[i];
            e.thumb[i] = gGfx->createImage(W, H, 0xFF000000u);
            std::vector<uint32_t> px(grey.size());
            for (size_t k = 0; k < grey.size(); k++) px[k] = 0xFF000000u | grey[k] * 0x010101u;
            e.thumb[i]->update(0, 0, W, H, px.data());
        }
    }
    ImGui::TextDisabled("%s", tr("A ready-made picture replaces this one (Undo brings it back)."));
    const float tw = 150 * gUi, thh = std::max(18 * gUi, tw * H / (float)W);
    const int perRow = W > 3 * H ? 1 : 3;
    bool took = false;
    for (int i = 0; i < pe::kTemplateCount; i++) {
        if (i % perRow) ImGui::SameLine();
        ImGui::BeginGroup();
        ImGui::PushID(i);
        if (e.thumb[i] && ImGui::ImageButton("##tpl", e.thumb[i]->texture(), ImVec2(tw, thh))) {
            e.doc = pe::templateDoc(e.painter, i, W, H, thisYearsCard(), e.boldFont);
            e.sel = -1; e.dirty = true; took = true;
        }
        ImGui::PopID();
        ImGui::TextUnformatted(tr(kTemplateNames[i]));
        ImGui::EndGroup();
    }
    return took;
}

std::string keptDir() { return plat::dataDir() + "/paint_pictures"; }

void readNames(PaintEd& e) {
    e.names.clear();
    std::error_code ec;
    for (const auto& de : std::filesystem::directory_iterator(std::filesystem::u8path(keptDir()), ec))
        if (de.path().extension() == ".json") { const auto n = de.path().stem().u8string(); e.names.emplace_back((const char*)n.c_str(), n.size()); }
    std::sort(e.names.begin(), e.names.end());
    e.namesRead = true;
}

void start(PaintEd& e, int W, int H) {
    e.inited = true;
    e.painter.setDefaultFont(uiFont());
    e.docPath = plat::dataDir() + "/paint_picture.json";
    e.outPath = plat::dataDir() + "/paint_editor_out.ppm";
    e.rst = plat::prefs().getS("paintRsv", plat::prefs().getS("sstvRsv", "595"));
    e.opName = plat::prefs().getS("paintOpName", plat::prefs().getS("sstvOpName", ""));
    std::string err;
    const std::string cur = readAll(e.docPath);
    if (cur.empty() || !pe::fromJson(cur, e.doc, err)) {
        readFonts(e);
        e.doc = pe::templateDoc(e.painter, 0, W, H, thisYearsCard(), e.boldFont);
    }
    e.dirty = true;
}

}  // namespace

void paintEditor(TxUi& s, bool running, int W, int H) {
    PaintEd& e = PE();
    if (!e.inited) start(e, W, H);
    bool redraw = false;
    if (e.dirty) { e.base = e.doc; redraw = true; e.dirty = false; }   // changed since the last frame: a picture was loaded, or the first frame
    if (updateVars(e, s)) redraw = true;
    if (e.doc.w != W || e.doc.h != H) {   // the band, the row time or the rows changed
        e.doc = e.base;
        e.painter.resize(e.doc, W, H);
        redraw = true;
    }
    if (!e.dropped.empty()) { if (!running) addPicture(e, e.dropped, W, H); e.dropped.clear(); }
    e.tryFont.clear();   // the font list sets it again while the mouse is over a font

    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float room = ImGui::GetContentRegionAvail().x;
    const float side = std::round(30 * gUi);
    const float listW = std::clamp(room * 0.26f, 130 * gUi, 210 * gUi);
    const float midW = std::max(120 * gUi, room - side - listW - 2 * gap);
    const float maxH = 330 * gUi;

    // the rail: what can be added, and undo
    ImGui::BeginGroup();
    ImGui::BeginDisabled(running);
    if (toolButton("##ttext", Tool::Text, tr("Add text"), side)) addText(e, "TEXT", W, H);
    if (toolButton("##tpic", Tool::Picture, tr("Add image"), side)) {
        const std::string p = plat::openFileDialog();
        if (!p.empty()) addPicture(e, p, W, H);
    }
    if (toolButton("##tshape", Tool::Shape, tr("Add shape"), side)) ImGui::OpenPopup("##paddshape");
    if (ImGui::BeginPopup("##paddshape")) {
        for (int i = 0; i < pe::Item::ShapeCount; i++)
            if (ImGui::Selectable(tr(kShapeNames[i]))) {
                const int d = std::max(8, std::min(W, H) / 3);
                addItem(e, pe::shapeItem(i, (W - d) / 2, (H - d) / 2, d, d));
            }
        ImGui::EndPopup();
    }
    if (toolButton("##ttempl", Tool::Template, tr("Templates"), side)) ImGui::OpenPopup("##ptempl");
    if (ImGui::BeginPopup("##ptempl")) {
        if (templatePicker(e, W, H)) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
    ImGui::Dummy(ImVec2(side, 6 * gUi));
    const bool keys = !ImGui::GetIO().WantTextInput && ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows) && !running;
    if (keys && ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_V)) pastePicture(e, W, H);
    bool undo = keys && ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Z);
    bool redo = keys && (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_Z) || ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Y));
    ImGui::BeginDisabled(!e.hist.canUndo());
    undo |= toolButton("##tundo", Tool::Undo, tr("Undo"), side, !e.hist.canUndo());
    ImGui::EndDisabled();
    ImGui::BeginDisabled(!e.hist.canRedo());
    redo |= toolButton("##tredo", Tool::Redo, tr("Redo"), side, !e.hist.canRedo());
    ImGui::EndDisabled();
    if ((undo && e.hist.undo(e.doc)) || (redo && e.hist.redo(e.doc))) {
        e.sel = std::min(e.sel, (int)e.doc.items.size() - 1);
        e.dirty = true;
    }
    ImGui::EndDisabled();
    ImGui::EndGroup();

    // the canvas, and under it what the chosen item is made of
    ImGui::SameLine();
    ImGui::BeginGroup();
    canvas(e, W, H, midW, maxH, running);
    ImGui::BeginDisabled(running);
    if (ImGui::BeginChild("##pitem", ImVec2(midW, 0), ImGuiChildFlags_AutoResizeY)) itemSettings(e, W, H);
    ImGui::EndChild();
    ImGui::EndDisabled();
    ImGui::EndGroup();

    // the stack
    ImGui::SameLine();
    ImGui::BeginGroup();
    ImGui::BeginDisabled(running);
    if (ImGui::BeginChild("##pstack", ImVec2(listW, 0), ImGuiChildFlags_AutoResizeY)) { itemList(e, side); quickTexts(e, W, H); }
    ImGui::EndChild();
    ImGui::EndDisabled();
    ImGui::EndGroup();

    if (!e.warn.empty()) ImGui::TextColored(kit::tokens().warn, "%s", e.warn.c_str());

    // draw, show, write. One undo step for each finished change: not while a slider, a drag or a text box is still in use.
    if (e.dirty) { e.base = e.doc; redraw = true; e.dirty = false; }   // edited in this frame
    if (e.doc.w != W || e.doc.h != H) {   // a picture made for another band was just loaded
        e.doc = e.base;
        e.painter.resize(e.doc, W, H);
        redraw = true;
    }
    if (!ImGui::IsAnyItemActive()) e.hist.note(e.doc);
    static std::string shownFont;   // the font the canvas was last drawn with while trying one
    if (redraw || !e.tex || e.tw != W || e.th != H || e.tryFont != shownFont) {
        std::vector<uint8_t> grey;
        e.warn.clear();
        e.painter.render(e.doc, grey, &e.warn);
        shownFont = e.tryFont;
        std::vector<uint8_t> shown;   // what is sent never has a font that is only being tried
        if (pe::Item* it = selected(e); !shownFont.empty() && it && it->kind == pe::Item::Text) {
            pe::Doc d2 = e.doc;
            d2.items[(size_t)e.sel].fontPath = shownFont == "-" ? std::string() : shownFont;
            e.painter.render(d2, shown);
        }
        if (!e.tex || e.tw != W || e.th != H) { delete e.tex; e.tex = gGfx->createImage(W, H, 0xFF000000u); e.tw = W; e.th = H; }
        std::vector<uint32_t> px(grey.size());
        std::vector<uint8_t> rgb(grey.size() * 3);
        e.img.w = W; e.img.h = H; e.img.px.resize(grey.size());
        for (size_t i = 0; i < grey.size(); i++) {
            const uint32_t v = grey[i];
            const uint32_t sh = shown.size() == grey.size() ? shown[i] : v;
            px[i] = 0xFF000000u | sh | (sh << 8) | (sh << 16);
            rgb[i * 3] = rgb[i * 3 + 1] = rgb[i * 3 + 2] = grey[i];
            e.img.px[i] = v / 255.f;
        }
        e.tex->update(0, 0, W, H, px.data());
        if (writeAll(e.outPath, sv::ppmBytes(W, H, rgb))) snprintf(s.file, sizeof s.file, "%s", e.outPath.c_str());
        writeAll(e.docPath, pe::toJson(e.doc));
        e.rev++;
        e.dirty = false;
    }
}

// In the panel's "Project" popup: a new picture, the picture as a PNG file, and the pictures kept by name.
void paintEditorPictures() {
    PaintEd& e = PE();
    if (!e.inited) return;
    if (!e.namesRead) readNames(e);
    if (ImGui::Selectable(tr("New empty picture"))) { e.doc.items.clear(); e.doc.background = 0; e.sel = -1; e.dirty = true; }
    if (ImGui::Selectable(tr("Save the picture as PNG..."))) {
        std::string path = plat::saveFileDialog("rf_painting.png");
        if (!path.empty() && e.img.w > 0) {
            if (path.size() < 4 || path.compare(path.size() - 4, 4, ".png")) path += ".png";
            const int W = e.img.w, H = e.img.h;
            std::vector<uint8_t> rgb((size_t)W * H * 3);
            for (size_t i = 0; i < e.img.px.size(); i++) rgb[i * 3] = rgb[i * 3 + 1] = rgb[i * 3 + 2] = (uint8_t)std::lround(255 * e.img.px[i]);
            const std::vector<uint8_t> png = sv::pngBytes(W, H, rgb);
            if (writeAll(path, std::string(png.begin(), png.end()))) say(e, tr("Saved"), false);
            else say(e, tr("Could not write the file."), true);
        }
    }
    ImGui::Separator();
    ImGui::TextDisabled("%s", tr("Kept pictures"));
    ImGui::SetNextItemWidth(160 * gUi);
    ImGui::InputTextWithHint("##pkeepname", tr("Name"), e.newName, sizeof e.newName);
    ImGui::SameLine();
    ImGui::BeginDisabled(!e.newName[0]);
    if (ImGui::SmallButton(tr("Keep"))) {
        std::string n;
        for (const char* c = e.newName; *c; c++) n += (isalnum((unsigned char)*c) || *c == '-' || *c == '_' || *c == ' ' || (unsigned char)*c >= 0x80) ? *c : '_';
        std::error_code ec;
        std::filesystem::create_directories(std::filesystem::u8path(keptDir()), ec);
        if (writeAll(keptDir() + "/" + n + ".json", pe::toJson(e.doc))) { readNames(e); e.newName[0] = 0; }
    }
    ImGui::EndDisabled();
    ImGui::SetItemTooltip("%s", tr("Keeps this picture under the name, to take it again later. The same name replaces the picture kept before."));
    int drop = -1;
    for (int i = 0; i < (int)e.names.size(); i++) {
        ImGui::PushID(i);
        if (ImGui::SmallButton("x")) drop = i;
        ImGui::SetItemTooltip("%s", tr("Delete"));
        ImGui::SameLine();
        if (ImGui::Selectable(e.names[(size_t)i].c_str())) {
            pe::Doc d;
            std::string err;
            if (pe::fromJson(readAll(keptDir() + "/" + e.names[(size_t)i] + ".json"), d, err)) { e.doc = d; e.sel = -1; e.dirty = true; e.painter.clearCaches(); }
        }
        ImGui::PopID();
    }
    if (drop >= 0) {
        std::error_code ec;
        dect2::saveRemove(std::filesystem::u8path(keptDir() + "/" + e.names[(size_t)drop] + ".json"), ec);
        readNames(e);
    }
    if (e.names.empty()) ImGui::TextDisabled("%s", tr("(empty)"));
}

const PaintImage* paintEditorImage(int& rev) {
    PaintEd& e = PE();
    rev = e.rev;
    return e.img.w > 0 ? &e.img : nullptr;
}

std::string paintEditorJson() { return pe::toJson(PE().doc); }

bool paintEditorLoadJson(const std::string& json, std::string& err) {
    pe::Doc d;
    if (!pe::fromJson(json, d, err)) return false;
    PaintEd& e = PE();
    e.doc = d; e.sel = -1; e.dirty = true;
    e.painter.clearCaches();
    return true;
}

}  // namespace txui

bool paintEditorQueueDrop(int n, const char** paths) {
    if (!ImGui::GetCurrentContext()) return false;
    txui::PaintEd& e = txui::PE();
    if (ImGui::GetFrameCount() - e.shownFrame > 1) return false;   // the canvas is not on screen
    for (int i = 0; i < n; i++)
        if (dect2::ham::sstved::isPictureName(paths[i])) { e.dropped = paths[i]; return true; }
    return false;
}
