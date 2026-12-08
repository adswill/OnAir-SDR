// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The SSTV picture editor in the transmit panel (under "What to send" of the SSTV mode): a preview of the picture, a layer list, a header
// bar, text and image layers, quick texts and named layouts. The picture is drawn by core/src/ham/ham_sstv_editor.cpp; with "Send the
// editor picture" ticked it is written to a PPM in the data folder and that file becomes the picture the transmitter sends.
#include "dect2/common/incognito.h"
#include "../ui/kit/kit.h"
#include "../app.h"
#include "../i18n/i18n.h"
#include "../platform/platform.h"
#include "../platform/clipimg.h"
#include "tx_state.h"
#include "dect2/ham/ham_sstv.h"
#include "dect2/ham/ham_sstv_editor.h"
#include "dect2/ham/ham_sstv_fonts.h"
#include "dect2/ham/ham_sstv_mmsstv.h"
#include "dect2/hfdig/hfdig_sstv.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

std::shared_ptr<const dect2::HfdigSstvImage> sstvLastReceived();   // hfdig/hfdig_sstv_ui.cpp

namespace txui {
namespace {

namespace ed = dect2::ham::sstved;
namespace fs = std::filesystem;

// The interface's own TrueType font for the default text (as the video generator's overlay does).
std::shared_ptr<const std::vector<uint8_t>> atlasFont() {
    const ImFontAtlas* at = ImGui::GetIO().Fonts;
    const ImFontConfig* best = nullptr;
    for (const ImFontConfig& c : at->Sources)
        if (!c.MergeMode && c.FontData && c.FontDataSize > 1000 && (!best || c.FontDataSize > best->FontDataSize)) best = &c;
    if (!best) return nullptr;
    const uint8_t* d = (const uint8_t*)best->FontData;
    return std::make_shared<std::vector<uint8_t>>(d, d + best->FontDataSize);
}

struct Editor {
    ed::Layout lay;
    ed::Renderer rend;
    bool inited = false, dirty = true, send = false, focus = false;
    int sel = -1;                         // index into lay.layers, -1 none
    gfx::Image* img = nullptr;
    int iw = 0, ih = 0;
    std::string toCall, rst = "595", layName;
    std::string outPath;
    std::vector<std::string> names;
    int nameSel = -1;
    bool namesLoaded = false;
    std::string importErr;                // one line, empty when the last import worked
    std::vector<std::string> importNotes;
    std::vector<ed::SystemFont> fonts;    // read once, the first time the editor is opened
    bool fontsRead = false;
    char fontFind[64] = {};
    std::string tryFont;                  // the font under the mouse in the list: shown on the picture before it is chosen
    std::string note;                     // one line about the last paste or copy
    bool noteBad = false;
    int shownFrame = -10;                 // the last frame the editor's picture was on screen (drops go to it only then)
    std::string dropped;                  // a picture dropped on the window, used by the next frame
    std::string opName;                   // {name}
    ed::Vars vars;
    ed::History hist;
    ed::Layout presets;                   // the user's own text presets, one text layer each
    int grab = 0;                         // dragging: 0 move, 1 resize by a corner
    float grabDist = 1;
    int grabSize = 0, grabW = 0, grabH = 0;
};

Editor& E() { static Editor e; return e; }

std::string layoutDir() { return plat::dataDir() + "/sstv_layouts"; }

std::string readFile(const std::string& p) {
    std::ifstream f(p, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
bool writeFile(const std::string& p, const std::string& d) {
    dect2::SaveStream f(p, std::ios::binary);
    if (!f) return false;
    f.write(d.data(), (std::streamsize)d.size());
    return (bool)f;
}

void refreshNames(Editor& e) {
    e.names.clear();
    std::error_code ec;
    for (const auto& de : fs::directory_iterator(layoutDir(), ec)) {
        const std::string n = de.path().stem().string();
        if (de.path().extension() == ".json" && n != "_current") e.names.push_back(n);
    }
    std::sort(e.names.begin(), e.names.end());
    e.namesLoaded = true;
}

ImU32 toIm(uint32_t c) { return 0xFF000000u | ((c & 255u) << 16) | (c & 0xFF00u) | ((c >> 16) & 255u); }   // picture pixel 0xRRGGBB to ImGui ABGR, not a UI colour

bool colorEdit(const char* label, uint32_t& c) {
    float f[3] = {((c >> 16) & 255) / 255.f, ((c >> 8) & 255) / 255.f, (c & 255) / 255.f};
    if (!ImGui::ColorEdit3(label, f, ImGuiColorEditFlags_NoInputs)) return false;
    auto b = [](float v) { return (uint32_t)(std::clamp(v, 0.f, 1.f) * 255.f + 0.5f); };
    c = (b(f[0]) << 16) | (b(f[1]) << 8) | b(f[2]);
    return true;
}

bool textRow(const char* label, std::string& s, float w = 220) {
    char buf[512];
    snprintf(buf, sizeof buf, "%s", s.c_str());
    ImGui::SetNextItemWidth(w);
    if (!ImGui::InputText(label, buf, sizeof buf)) return false;
    s = buf;
    return true;
}

bool fileRow(const char* id, std::string& path) {
    bool ch = textRow(id, path, 200);
    ImGui::SameLine();
    const std::string b = std::string(tr("Browse")) + std::string("##b") + id;
    if (ImGui::SmallButton(b.c_str())) {
        const std::string p = plat::openFileDialog();
        if (!p.empty()) { path = p; ch = true; }
    }
    return ch;
}

std::string baseName(const std::string& p) {
    const auto k = p.find_last_of("/\\");
    return k == std::string::npos ? p : p.substr(k + 1);
}

void readFonts(Editor& e) {
    if (e.fontsRead) return;
    e.fontsRead = true;
    e.fonts = ed::listFonts(ed::systemFontDirs());
}

// installed fonts by name, with a search box
bool fontCombo(Editor& e, std::string& spec) {
    readFonts(e);
    std::string cur = spec.empty() ? std::string(tr("Standard font")) : baseName(spec);
    for (const auto& f : e.fonts)
        if (f.spec == spec) cur = f.name;
    bool ch = false;
    ImGui::SetNextItemWidth(220 * gUi);
    if (!ImGui::BeginCombo(tr("Font"), cur.c_str(), ImGuiComboFlags_HeightLarge)) return false;
    if (ImGui::IsWindowAppearing()) { e.fontFind[0] = 0; ImGui::SetKeyboardFocusHere(); }
    ImGui::InputTextWithHint("##fontfind", tr("Search fonts"), e.fontFind, sizeof e.fontFind);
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

void addText(Editor& e, ed::Layer l, int w) {
    readFonts(e);
    if (l.fontPath.empty())
        if (const int i = ed::defaultBoldFont(e.fonts); i >= 0) l.fontPath = e.fonts[(size_t)i].spec;
    e.rend.fitText(l, w * 94 / 100);
    // a second text in a taken place goes one row further in, not on top
    for (int tries = 0; tries < 2; tries++)
        for (const ed::Layer& o : e.lay.layers)
            if (o.kind == ed::Layer::Text && l.anchor >= 0 && o.anchor == l.anchor) { l.anchor = l.anchor >= 3 ? l.anchor - 3 : l.anchor + 3; break; }
    e.lay.layers.push_back(l);
    e.sel = (int)e.lay.layers.size() - 1;
    e.dirty = true;
}

void moveLayer(Editor& e, int dx, int dy) {
    if (e.sel < 0 || e.sel >= (int)e.lay.layers.size() || (!dx && !dy)) return;
    ed::Layer& l = e.lay.layers[(size_t)e.sel];
    l.anchor = -1;
    l.x += dx;
    l.y += dy;
    e.dirty = true;
}

// the variables' values now; true when the picture has to be drawn again
bool updateVars(Editor& e, const TxUi& s) {
    ed::Vars v;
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
    const bool changed = v.mycall != e.vars.mycall || v.call != e.vars.call || v.rsv != e.vars.rsv || v.grid != e.vars.grid ||
                         v.name != e.vars.name || v.date != e.vars.date || v.utc != e.vars.utc;
    e.vars = v;
    e.rend.setVars(v);
    return changed;
}

// SameLine when a button with this label still fits on the row
void flow(const char* next) {
    const float w = ImGui::CalcTextSize(next, nullptr, true).x + ImGui::GetStyle().FramePadding.x * 2;
    const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    if (ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x + w < right) ImGui::SameLine();
}

std::string presetFile() { return plat::dataDir() + "/sstv_presets.json"; }

void textPresets(Editor& e, int W, int H) {
    struct P { const char* label; const char* text; int anchor, div; uint32_t color; };
    const P built[] = {{"CQ", "CQ SSTV de {mycall}", 7, 8, 0xFFFF00}, {tr("Reply"), "{call} de {mycall} {rsv}", 7, 9, 0xFFFFFF},
                       {"73", "73 de {mycall}", 7, 8, 0x00FFFF}, {tr("Date, UTC"), "{date} {utc} UTC", 6, 14, 0xFFFFFF},
                       {tr("Locator"), "{grid}", 8, 12, 0xFFFFFF}, {tr("Name"), "{name}", 4, 9, 0xFFFFFF}};
    int i = 0;
    for (const P& p : built) {
        const std::string id = std::string(p.label) + "##tp" + std::to_string(i);
        if (i++) flow(id.c_str());
        if (ImGui::SmallButton(id.c_str())) addText(e, ed::textLayer(p.text, p.anchor, H / p.div, p.color), W);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", ed::expandVars(p.text, e.vars).c_str());
    }
    int gone = -1;
    for (int k = 0; k < (int)e.presets.layers.size(); k++) {
        const ed::Layer& p = e.presets.layers[(size_t)k];
        std::string lab = p.text.size() > 18 ? p.text.substr(0, 18) : p.text;
        lab += "##up" + std::to_string(k);
        flow(lab.c_str());
        if (ImGui::SmallButton(lab.c_str())) addText(e, p, W);
        if (ImGui::BeginPopupContextItem()) {
            if (ImGui::Selectable(tr("Delete"))) gone = k;
            ImGui::EndPopup();
        }
    }
    if (gone >= 0) {
        e.presets.layers.erase(e.presets.layers.begin() + gone);
        writeFile(presetFile(), ed::toJson(e.presets));
    }
}

// the other station, the report and the operator's name, used by the variables
void stationRow(Editor& e) {
    bool c = false;
    textRow("##tocall", e.toCall, 90 * gUi);
    if (ImGui::IsItemDeactivatedAfterEdit()) c = true;
    ImGui::SameLine(); ImGui::TextUnformatted(tr("To")); ImGui::SameLine();
    textRow("##rst", e.rst, 46 * gUi);
    c |= ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SameLine(); ImGui::TextUnformatted("RSV"); ImGui::SameLine();
    textRow("##opname", e.opName, 80 * gUi);
    c |= ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SameLine(); ImGui::TextUnformatted(tr("Name"));
    if (c) { plat::prefs().setS("sstvRsv", e.rst); plat::prefs().setS("sstvOpName", e.opName); }
}

// the last received picture as an inset with the answer
void replyToLast(Editor& e, int W, int H) {
    const std::shared_ptr<const dect2::HfdigSstvImage> im = sstvLastReceived();
    ImGui::BeginDisabled(!im || im->width <= 0 || im->rgb.size() < (size_t)im->width * (size_t)im->height * 3);
    if (ImGui::SmallButton(tr("Reply with last picture"))) {
        const std::string dir = plat::dataDir() + "/sstv_pictures";
        std::error_code ec;
        fs::create_directories(dir, ec);
        const std::string p = dir + "/reply_inset_" + std::to_string((long long)std::time(nullptr)) + ".png";
        const std::vector<uint8_t> png = ed::pngBytes(im->width, im->height, im->rgb);
        if (writeFile(p, std::string(png.begin(), png.end()))) {
            ed::addReply(e.lay, p, im->width, im->height, W, H);
            for (ed::Layer& l : e.lay.layers)
                if (l.kind == ed::Layer::Text) e.rend.fitText(l, W * 94 / 100);
            e.sel = -1;
            e.dirty = true;
        }
    }
    ImGui::EndDisabled();
}

// the nine places on the picture
bool anchorGrid(ed::Layer& l) {
    bool c = false;
    ImGui::BeginGroup();
    const float d = ImGui::GetFontSize();
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(2, 2));
    for (int i = 0; i < 9; i++) {
        if (i % 3) ImGui::SameLine();
        ImGui::PushID(i);
        const bool on = l.anchor == i;
        if (on) ImGui::PushStyleColor(ImGuiCol_Button, kit::tokens().accent);
        if (ImGui::Button("##an", ImVec2(d, d * 0.8f))) { l.anchor = i; c = true; }
        if (on) ImGui::PopStyleColor();
        ImGui::PopID();
    }
    ImGui::PopStyleVar();
    ImGui::EndGroup();
    return c;
}

// A new picture: into the selected image layer, otherwise as the background.
void usePicture(Editor& e, const std::string& path) {
    if (e.sel >= 0 && e.sel < (int)e.lay.layers.size() && e.lay.layers[(size_t)e.sel].kind == ed::Layer::Image) {
        e.lay.layers[(size_t)e.sel].path = path;
        e.lay.layers[(size_t)e.sel].adj = ed::PicAdj();
    } else {
        e.lay.background = path;
        e.lay.bgAdj = ed::PicAdj();
    }
    e.rend.clearCaches();
    e.dirty = true;
}

void say(Editor& e, const char* text, bool bad) { e.note = text; e.noteBad = bad; }

void pastePicture(Editor& e) {
    plat::ClipPicture c;
    std::string path;
    if (plat::clipboardPicture(c)) {
        dect2::ham::SstvPicture pic;
        std::string err;
        if (!c.bytes.empty()) {
            if (dect2::ham::sstvDecodePicture(c.bytes, pic, err)) {   // kept as a file: layouts refer to pictures by path
                const std::string dir = plat::dataDir() + "/sstv_pictures";
                std::error_code ec;
                fs::create_directories(dir, ec);
                const char* ext = c.bytes[0] == 0x89 ? ".png" : c.bytes[0] == 'B' ? ".bmp" : ".jpg";
                static int n = 0;
                const std::string p = dir + "/paste_" + std::to_string((long long)std::time(nullptr)) + "_" + std::to_string(n++) + ext;
                if (writeFile(p, std::string(c.bytes.begin(), c.bytes.end()))) path = p;
            }
        } else {
            path = ed::pastedPicturePath(c.text);
        }
    }
    if (path.empty()) { say(e, tr("No picture on the clipboard"), true); return; }
    usePicture(e, path);
    e.note.clear();
}

void copyPicture(Editor& e, int W, int H) {
    std::vector<uint8_t> rgb;
    e.rend.render(e.lay, W, H, rgb);
    if (plat::setClipboardPicture(W, H, rgb, ed::pngBytes(W, H, rgb))) say(e, tr("Copied"), false);
    else say(e, tr("Could not copy the picture"), true);
}

void preview(Editor& e, int W, int H) {
    const float availW = std::min(ImGui::GetContentRegionAvail().x, 420.f);
    const float sc = availW / (float)W;
    const ImVec2 size(W * sc, H * sc);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##sstvcanvas", size);
    const bool hovered = ImGui::IsItemHovered();
    ImDrawList* dl = ImGui::GetWindowDrawList();
    if (e.img) dl->AddImage(e.img->texture(), p0, ImVec2(p0.x + size.x, p0.y + size.y));
    if (ImGui::IsItemActivated()) {
        e.focus = true;
        const ImVec2 m = ImGui::GetIO().MousePos;
        const int px = (int)((m.x - p0.x) / sc), py = (int)((m.y - p0.y) / sc);
        int hit = -1;
        for (int i = (int)e.lay.layers.size() - 1; i >= 0; i--) {
            const ed::Box b = e.rend.bounds(e.lay.layers[(size_t)i]);
            if (px >= b.x0 && px < b.x1 && py >= b.y0 && py < b.y1) { hit = i; break; }
        }
        e.grab = 0;
        if (e.sel >= 0 && e.sel < (int)e.lay.layers.size()) {   // a corner of the selected layer resizes it
            const ed::Layer& l = e.lay.layers[(size_t)e.sel];
            const ed::Box b = e.rend.bounds(l);
            const float r = 7.f * gUi / sc;
            if (std::min(std::abs(px - b.x0), std::abs(px - b.x1)) <= r && std::min(std::abs(py - b.y0), std::abs(py - b.y1)) <= r) {
                e.grab = 1;
                e.grabDist = std::max(4.f, std::hypot(px - (b.x0 + b.x1) / 2.f, py - (b.y0 + b.y1) / 2.f));
                e.grabSize = l.sizePx; e.grabW = l.w; e.grabH = l.h;
                hit = e.sel;
            }
        }
        e.sel = hit;
    } else if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !hovered) {
        e.focus = false;
    }
    // the picture in hand: a selected image layer's, otherwise the background
    ed::Layer* il = e.sel >= 0 && e.sel < (int)e.lay.layers.size() && e.lay.layers[(size_t)e.sel].kind == ed::Layer::Image ? &e.lay.layers[(size_t)e.sel] : nullptr;
    ed::PicAdj* adj = il ? &il->adj : e.sel < 0 && !e.lay.background.empty() ? &e.lay.bgAdj : nullptr;
    const bool panning = ImGui::IsItemActive() && e.grab == 0 && adj && (!il || ImGui::GetIO().KeyAlt) && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.f);
    if (panning) {   // background: drag; image layer: Alt+drag (a plain drag moves the layer)
        int pw = 0, ph = 0;
        if (e.rend.pictureSize(il ? il->path : e.lay.background, adj->quarterTurns, pw, ph)) {
            const int bw = il ? std::max(1, il->w) : W, bh = il ? std::max(1, il->h) : H;
            double x, y, w, h;
            ed::placePicture(pw, ph, bw, bh, *adj, x, y, w, h);
            const ImVec2 d = ImGui::GetIO().MouseDelta;
            if (std::abs(bw - w) > 0.5) adj->panX = std::clamp(adj->panX + d.x / sc / (bw - w), 0.0, 1.0);
            if (std::abs(bh - h) > 0.5) adj->panY = std::clamp(adj->panY + d.y / sc / (bh - h), 0.0, 1.0);
            if (d.x || d.y) e.dirty = true;
        }
    }
    if (adj && hovered) {
        ImGui::SetItemKeyOwner(ImGuiKey_MouseWheelY);   // the wheel zooms here instead of scrolling the panel
        if (const float wheel = ImGui::GetIO().MouseWheel; wheel != 0) {
            adj->zoom = std::clamp(adj->zoom * std::pow(1.1, wheel), 1.0, 8.0);
            e.dirty = true;
        }
    }
    if (e.grab == 1 && ImGui::IsItemActive() && e.sel >= 0 && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.f)) {
        ed::Layer& l = e.lay.layers[(size_t)e.sel];
        const ed::Box b = e.rend.bounds(l);
        const float cx = (b.x0 + b.x1) / 2.f, cy = (b.y0 + b.y1) / 2.f;
        const ImVec2 m = ImGui::GetIO().MousePos;
        const float k = std::hypot((m.x - p0.x) / sc - cx, (m.y - p0.y) / sc - cy) / e.grabDist;
        if (l.kind == ed::Layer::Text) {
            l.sizePx = std::clamp((int)std::lround(e.grabSize * k), 8, 200);
            l.outlineW = std::clamp(l.sizePx / 16, 1, 8);
        } else {
            l.w = std::clamp((int)std::lround(e.grabW * k), 8, 4 * W);
            l.h = std::clamp((int)std::lround(e.grabH * k), 8, 4 * H);
        }
        int nw = 0, nh = 0;
        e.rend.measure(l, nw, nh);   // about the centre
        l.x = (int)std::lround(cx - nw / 2.f);
        l.y = (int)std::lround(cy - nh / 2.f);
        e.dirty = true;
    }
    if (e.grab == 0 && !panning && ImGui::IsItemActive() && e.sel >= 0 && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 0.f)) {
        static float ax = 0, ay = 0;   // sub-pixel remainder of the drag
        const ImVec2 d = ImGui::GetIO().MouseDelta;
        ax += d.x / sc; ay += d.y / sc;
        const int dx = (int)ax, dy = (int)ay;
        ax -= (float)dx; ay -= (float)dy;
        if (dx || dy) moveLayer(e, dx, dy);
    }
    if ((hovered || e.focus) && !ImGui::GetIO().WantTextInput) {
        const int st = ImGui::GetIO().KeyShift ? 10 : 1;
        if (ImGui::IsKeyPressed(ImGuiKey_LeftArrow)) moveLayer(e, -st, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_RightArrow)) moveLayer(e, st, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_UpArrow)) moveLayer(e, 0, -st);
        if (ImGui::IsKeyPressed(ImGuiKey_DownArrow)) moveLayer(e, 0, st);
    }
    if (e.sel >= 0 && e.sel < (int)e.lay.layers.size()) {
        const ed::Box b = e.rend.bounds(e.lay.layers[(size_t)e.sel]);
        dl->AddRect(ImVec2(p0.x + b.x0 * sc, p0.y + b.y0 * sc), ImVec2(p0.x + b.x1 * sc, p0.y + b.y1 * sc), ImGui::GetColorU32(kit::tokens().accent), 0, 0, 1.5f);
        const float h = 3.5f * gUi;
        for (const ImVec2 q : {ImVec2((float)b.x0, (float)b.y0), ImVec2((float)b.x1, (float)b.y0), ImVec2((float)b.x0, (float)b.y1), ImVec2((float)b.x1, (float)b.y1)}) {
            const ImVec2 at(p0.x + q.x * sc, p0.y + q.y * sc);
            dl->AddRectFilled(ImVec2(at.x - h, at.y - h), ImVec2(at.x + h, at.y + h), ImGui::GetColorU32(kit::tokens().accent));
        }
    }
}

void textOptions(Editor& e, ed::Layer& l) {
    bool c = false;
    c |= textRow("##ltext", l.text, 240 * gUi);
    ImGui::SameLine();
    if (ImGui::SmallButton("{ }")) ImGui::OpenPopup("##vars");
    if (ImGui::BeginPopup("##vars")) {
        for (const char* v : {"{mycall}", "{call}", "{rsv}", "{grid}", "{name}", "{date}", "{utc}"})
            if (ImGui::Selectable(v)) { l.text += v; c = true; }
        ImGui::EndPopup();
    }
    // fill and outline pairs that stay readable
    const uint32_t cols[] = {0xFFFFFF, 0xFFFF00, 0x00FFFF, 0x00FF40, 0xFF3030, 0x000000};
    for (int i = 0; i < 6; i++) {
        if (i) ImGui::SameLine();
        ImGui::PushID(i);
        const ImVec4 v = ImGui::ColorConvertU32ToFloat4(toIm(cols[i]));
        if (ImGui::ColorButton("##sw", v, ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoDragDrop)) {
            l.color = cols[i];
            l.outlineColor = ed::textLayer("", -1, 16, cols[i]).outlineColor;
            l.gradient = false;
            c = true;
        }
        ImGui::PopID();
    }
    ImGui::SameLine(); c |= colorEdit("##any", l.color);
    c |= anchorGrid(l);
    ImGui::SameLine();
    ImGui::BeginGroup();
    ImGui::SetNextItemWidth(130 * gUi);
    c |= ImGui::SliderInt(tr("Size"), &l.sizePx, 8, 120);
    c |= ImGui::Checkbox(tr("Outline"), &l.outline);
    if (l.outline) {
        ImGui::SameLine(); c |= colorEdit("##olc", l.outlineColor);
        ImGui::SameLine(); ImGui::SetNextItemWidth(70 * gUi); c |= ImGui::SliderInt("##olw", &l.outlineW, 1, 8);
    }
    c |= ImGui::Checkbox(tr("Shadow"), &l.shadow);
    if (l.shadow) { ImGui::SameLine(); c |= colorEdit("##shc", l.shadowColor); }
    ImGui::EndGroup();
    c |= fontCombo(e, l.fontPath);
    if (ImGui::SmallButton(tr("Save as preset"))) {
        e.presets.layers.push_back(l);
        writeFile(presetFile(), ed::toJson(e.presets));
    }
    if (ImGui::TreeNode(trw("More"))) {
        ImGui::TextUnformatted(tr("Other font file"));
        c |= fileRow("##lfont", l.fontPath);
        c |= ImGui::Checkbox(tr("Gradient"), &l.gradient);
        if (l.gradient) {
            ImGui::SameLine(); c |= colorEdit("##g2", l.color2);
            ImGui::SameLine();
            int dir = l.gradientVertical ? 1 : 0;
            ImGui::SetNextItemWidth(110 * gUi);
            if (ImGui::Combo("##gdir", &dir, "Horizontal\0Vertical\0")) { l.gradientVertical = dir == 1; c = true; }
        }
        float rot = (float)l.rotation;
        ImGui::SetNextItemWidth(140 * gUi);
        if (ImGui::SliderFloat(tr("Rotation"), &rot, -180.f, 180.f, "%.0f")) { l.rotation = rot; c = true; }
        c |= ImGui::Checkbox(tr("Vertical text"), &l.vertical);
        c |= ImGui::Checkbox(tr("Slashed zero"), &l.slashedZero);
        ImGui::TreePop();
    }
    if (c) e.dirty = true;
}

bool adjustOptions(ed::PicAdj& a) {
    bool c = false;
    const char* const fits[3] = {tr("Fill"), tr("Fit"), tr("Stretch")};
    for (int i = 0; i < 3; i++) {
        if (i) ImGui::SameLine();
        if (ImGui::RadioButton(fits[i], a.fit == i)) { a.fit = i; a.panX = a.panY = 0.5; c = true; }
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Rotate 90"))) { a.quarterTurns = (a.quarterTurns + 1) & 3; a.panX = a.panY = 0.5; c = true; }
    float z = (float)a.zoom;
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::SliderFloat(tr("Zoom"), &z, 1.f, 8.f, "%.1f", ImGuiSliderFlags_Logarithmic)) { a.zoom = z; c = true; }
    ImGui::SetNextItemWidth(140 * gUi);
    c |= ImGui::SliderInt(tr("Brightness"), &a.brightness, -100, 100);
    ImGui::SetNextItemWidth(140 * gUi);
    c |= ImGui::SliderInt(tr("Contrast"), &a.contrast, -100, 100);
    return c;
}

void imageOptions(Editor& e, ed::Layer& l) {
    bool c = false;
    if (fileRow("##lpath", l.path)) { e.rend.clearCaches(); c = true; }
    c |= adjustOptions(l.adj);
    ImGui::SetNextItemWidth(80 * gUi); c |= ImGui::InputInt(tr("Width"), &l.w, 0);
    ImGui::SameLine(); ImGui::SetNextItemWidth(80 * gUi); c |= ImGui::InputInt(tr("Height"), &l.h, 0);
    ImGui::SetNextItemWidth(80 * gUi); c |= ImGui::SliderInt(tr("Border"), &l.borderW, 0, 20);
    if (l.borderW > 0) { ImGui::SameLine(); c |= colorEdit("##bc", l.borderColor); }
    l.w = std::max(1, l.w); l.h = std::max(1, l.h);
    if (c) e.dirty = true;
}

}  // namespace

void sstvEditorPanel(TxUi& s, bool running) {
    Editor& e = E();
    const auto& info = sstvModeInfo(std::max(0, s.variant));
    const int W = info.width, H = info.height;
    if (!e.inited) {
        e.inited = true;
        e.rend.setDefaultFont(atlasFont());
        std::error_code ec;
        fs::create_directories(layoutDir(), ec);
        std::string err;
        const std::string cur = readFile(layoutDir() + "/_current.json");
        if (cur.empty() || !ed::fromJson(cur, e.lay, err)) e.lay = ed::defaultLayout(ONAIR_VERSION, s.callsign);
        e.outPath = plat::dataDir() + "/sstv_editor_out.ppm";
        e.rst = plat::prefs().getS("sstvRsv", "595");
        e.opName = plat::prefs().getS("sstvOpName", "");
        std::string perr;
        const std::string saved = readFile(presetFile());
        if (!saved.empty() && !ed::fromJson(saved, e.presets, perr)) e.presets = ed::Layout();
    }
    if (!ImGui::TreeNode(trw("Picture editor"))) return;
    ImGui::BeginDisabled(running);
    if (ImGui::Checkbox(tr("Send the editor picture"), &e.send)) {
        e.dirty = true;
        if (!e.send && e.outPath == s.file) s.file[0] = 0;
    }
    ImGui::EndDisabled();

    if (updateVars(e, s)) e.dirty = true;
    if (e.rend.resize(e.lay, W, H)) e.dirty = true;   // the SSTV mode changed
    e.rend.applyAnchors(e.lay, W, H);
    if (!e.dropped.empty()) { usePicture(e, e.dropped); e.dropped.clear(); }
    preview(e, W, H);
    if (ImGui::IsItemVisible()) e.shownFrame = ImGui::GetFrameCount();

    const bool keys = !ImGui::GetIO().WantTextInput && ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows);
    bool undo = keys && ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Z);   // Cmd on macOS
    bool redo = keys && (ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiMod_Shift | ImGuiKey_Z) || ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_Y));
    ImGui::BeginDisabled(!e.hist.canUndo());
    undo |= ImGui::SmallButton(tr("Undo"));
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!e.hist.canRedo());
    redo |= ImGui::SmallButton(tr("Redo"));
    ImGui::EndDisabled();
    ImGui::SameLine();
    if ((undo && e.hist.undo(e.lay)) || (redo && e.hist.redo(e.lay))) {
        e.sel = std::min(e.sel, (int)e.lay.layers.size() - 1);
        e.dirty = true;
    }
    if (ImGui::SmallButton(tr("Paste picture"))) pastePicture(e);
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Copy picture"))) copyPicture(e, W, H);
    if (!e.note.empty()) {
        ImGui::SameLine();
        if (e.noteBad) ImGui::TextColored(kit::tokens().error, "%s", e.note.c_str());
        else ImGui::TextUnformatted(e.note.c_str());
    }
    if (!ImGui::GetIO().WantTextInput && ImGui::IsWindowFocused(ImGuiFocusedFlags_ChildWindows) && ImGui::IsKeyChordPressed(ImGuiMod_Ctrl | ImGuiKey_V))
        pastePicture(e);   // Cmd+V on macOS

    // the font list below sets tryFont again while the mouse is over a font
    e.tryFont.clear();
    bool c = false;
    ImGui::SeparatorText(tr("Quick text"));
    textPresets(e, W, H);
    stationRow(e);
    replyToLast(e, W, H);
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Add text"))) addText(e, ed::textLayer("", 4, H / 8, 0xFFFFFF), W);
    // selected layer
    if (e.sel >= 0 && e.sel < (int)e.lay.layers.size()) {
        ed::Layer& l = e.lay.layers[(size_t)e.sel];
        ImGui::Separator();
        if (l.kind == ed::Layer::Text) textOptions(e, l); else imageOptions(e, l);
    }
    ImGui::SeparatorText(tr("Layers"));
    ed::Header& h = e.lay.header;
    c |= ImGui::Checkbox(tr("Header bar"), &h.enabled);
    if (h.enabled) { ImGui::SameLine(); c |= textRow("##htext", h.text, 200); }
    for (int i = (int)e.lay.layers.size() - 1; i >= 0; i--) {
        const ed::Layer& l = e.lay.layers[(size_t)i];
        std::string lab = (l.kind == ed::Layer::Text ? ed::expandVars(l.text, e.vars) : baseName(l.path));
        if (lab.empty()) lab = tr("(empty)");
        lab += "##ly" + std::to_string(i);
        if (ImGui::Selectable(lab.c_str(), e.sel == i)) e.sel = i;
    }
    const bool has = e.sel >= 0 && e.sel < (int)e.lay.layers.size();
    ImGui::BeginDisabled(!has);
    if (ImGui::SmallButton(tr("Up")) && e.sel + 1 < (int)e.lay.layers.size()) { std::swap(e.lay.layers[(size_t)e.sel], e.lay.layers[(size_t)e.sel + 1]); e.sel++; c = true; }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Down")) && e.sel > 0) { std::swap(e.lay.layers[(size_t)e.sel], e.lay.layers[(size_t)e.sel - 1]); e.sel--; c = true; }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Delete"))) { e.lay.layers.erase(e.lay.layers.begin() + e.sel); e.sel = -1; c = true; }
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Add image"))) {
        const std::string p = plat::openFileDialog();
        if (!p.empty()) {
            ed::Layer l;
            l.kind = ed::Layer::Image; l.path = p; l.w = W / 3; l.h = H / 3; l.x = W / 3; l.y = H / 3;
            e.lay.layers.push_back(l);
            e.sel = (int)e.lay.layers.size() - 1;
            c = true;
        }
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Background"))) {
        const std::string p = plat::openFileDialog();
        if (!p.empty()) { e.lay.background = p; e.lay.bgAdj = ed::PicAdj(); e.rend.clearCaches(); e.sel = -1; c = true; }
    }
    if (!e.lay.background.empty()) { ImGui::SameLine(); if (ImGui::SmallButton(tr("No background"))) { e.lay.background.clear(); c = true; } }
    if (e.sel < 0 && !e.lay.background.empty()) c |= adjustOptions(e.lay.bgAdj);
    // MMSSTV template import
    if (ImGui::SmallButton(tr("Import MMSSTV template (.mtm)..."))) {
        const std::string p = plat::openFileDialog();   // the dialog has no filter: the reader rejects anything that is not a template
        if (!p.empty()) {
            const std::string bytes = readFile(p);
            ed::MmsstvMacros m;
            m.myCall = s.callsign; m.toCall = e.toCall; m.rstSent = e.rst; m.version = ONAIR_VERSION;
            ed::MmsstvImport r = ed::importMmsstvTemplate((const uint8_t*)bytes.data(), bytes.size(), W, H, m);
            if (!r.ok) {
                e.importErr = std::string(tr("Could not read this file as an MMSSTV template: ")) + baseName(p);
                e.importNotes.clear();
            } else {
                const fs::path stem = fs::path(p).stem();
                std::error_code ec;
                fs::create_directories(plat::dataDir() + "/sstv_import", ec);
                ed::writeMmsstvPictures(r, plat::dataDir() + "/sstv_import", stem.string() + "_");
                e.lay = r.layout;
                e.importNotes = r.notes;
                e.importErr.clear();
                e.sel = -1;
                e.rend.clearCaches();
                c = true;
            }
        }
    }
    if (!e.importErr.empty()) ImGui::TextColored(kit::tokens().error, "%s", e.importErr.c_str());
    if (!e.importNotes.empty() && ImGui::TreeNode(trw("Import notes"))) {
        for (const std::string& n : e.importNotes) ImGui::BulletText("%s", n.c_str());
        ImGui::TreePop();
    }
    // layouts
    ImGui::Separator();
    if (!e.namesLoaded) refreshNames(e);
    ImGui::SetNextItemWidth(140 * gUi);
    if (ImGui::BeginCombo("##laylist", e.nameSel >= 0 && e.nameSel < (int)e.names.size() ? e.names[(size_t)e.nameSel].c_str() : tr("Layouts"))) {
        for (int i = 0; i < (int)e.names.size(); i++)
            if (ImGui::Selectable(e.names[(size_t)i].c_str(), e.nameSel == i)) {
                e.nameSel = i;
                ed::Layout l2; std::string err;
                if (ed::fromJson(readFile(layoutDir() + "/" + e.names[(size_t)i] + ".json"), l2, err)) { e.lay = l2; e.sel = -1; e.layName = e.names[(size_t)i]; e.rend.clearCaches(); c = true; }
            }
        ImGui::EndCombo();
    }
    ImGui::SameLine();
    textRow("##layname", e.layName, 120);
    ImGui::SameLine();
    ImGui::BeginDisabled(e.layName.empty());
    if (ImGui::SmallButton(tr("Save"))) {
        std::string n;
        for (char ch : e.layName) n += (isalnum((unsigned char)ch) || ch == '-' || ch == '_' || ch == ' ') ? ch : '_';
        if (writeFile(layoutDir() + "/" + n + ".json", ed::toJson(e.lay))) { refreshNames(e); e.nameSel = -1; }
    }
    ImGui::EndDisabled();
    if (c) e.dirty = true;

    // draw, show, write
    if (e.rend.resize(e.lay, W, H)) e.dirty = true;   // a layout saved for another mode was just loaded
    e.rend.applyAnchors(e.lay, W, H);
    // one undo step per finished edit: not while a slider, a drag or a text box is still in use
    if (!ImGui::IsAnyItemActive()) e.hist.note(e.lay);
    static std::string shownFont;   // the font the picture was last drawn with while trying one
    if (e.dirty || !e.img || e.iw != W || e.ih != H || e.tryFont != shownFont) {
        std::vector<uint8_t> rgb;
        e.rend.render(e.lay, W, H, rgb);
        shownFont = e.tryFont;
        std::vector<uint8_t> shown = rgb;   // what is sent never includes a font that is only being tried
        if (!shownFont.empty() && e.sel >= 0 && e.sel < (int)e.lay.layers.size()) {
            ed::Layout t = e.lay;
            t.layers[(size_t)e.sel].fontPath = shownFont == "-" ? std::string() : shownFont;
            e.rend.render(t, W, H, shown);
        }
        if (!e.img || e.iw != W || e.ih != H) { delete e.img; e.img = gGfx->createImage(W, H, 0xFF000000u); e.iw = W; e.ih = H; }
        std::vector<uint32_t> px((size_t)W * (size_t)H);
        for (size_t i = 0; i < px.size(); i++) px[i] = 0xFF000000u | shown[i * 3] | ((uint32_t)shown[i * 3 + 1] << 8) | ((uint32_t)shown[i * 3 + 2] << 16);
        e.img->update(0, 0, W, H, px.data());
        if (e.send && writeFile(e.outPath, ed::ppmBytes(W, H, rgb))) snprintf(s.file, sizeof s.file, "%s", e.outPath.c_str());
        writeFile(layoutDir() + "/_current.json", ed::toJson(e.lay));
        e.dirty = false;
    }
    ImGui::TreePop();
}

}  // namespace txui

bool sstvEditorQueueDrop(int n, const char** paths) {
    txui::Editor& e = txui::E();
    if (!ImGui::GetCurrentContext() || ImGui::GetFrameCount() - e.shownFrame > 1) return false;
    for (int i = 0; i < n; i++)
        if (dect2::ham::sstved::isPictureName(paths[i])) { e.dropped = paths[i]; return true; }
    return false;
}
