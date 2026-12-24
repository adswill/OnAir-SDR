// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Carousels view of the TV data tab (DTMB and the DVB TV modes): the DSM-CC carousels with progress, their files, "Save all files", and a preview of the selected file:
// text as text, PNG/JPEG/MPEG I-frames as a picture, MHEG-5 files as the parsed object tree and, for a Scene, a static drawing (experimental: no real broadcast stream
// was available; nothing is executed and the interactive links are not followed). Any file can also be shown as its text strings or as a hex dump.
// The "Data / Interactive" window shows this for one service: the AIT and carousel streams of its PMT, its applications with their launch addresses, its carousels.
#include "dect2/common/incognito.h"
#include "../app.h"
#include "dect2/dab/dab_pad.h"
#include "dect2/tv/mheg.h"
#include "dect2/tv/mheg_engine.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <functional>
#include <map>
#include <memory>

namespace {
struct Pv {
    enum Kind { None, Text, Image, Mheg, Hex, Incomplete } kind = None;
    std::string key, text, error;
    std::unique_ptr<gfx::Image> img;
    int iw = 0, ih = 0;
    dect2::MhegRender render;
    bool haveRender = false;
    std::vector<std::unique_ptr<gfx::Image>> opImg;   // one texture per Bitmap draw op (null when it did not decode)
    std::vector<std::pair<int, int>> opImgSize;
};
struct State {
    std::map<int, std::vector<dect2::DsmccFile>> files;
    std::string sig;
    double lastFetch = -100;
    int pid = -1;
    std::string path;
    std::string saved;
    Pv pv;
    bool showTree = false;
    int mode = 0;   // 0 what the file is, 1 its text strings, 2 hex
    bool reveal = false;   // the selection was not made by a click in the list: open its folders and scroll to it
};
State S;

double nowS() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

bool decodeAny(const std::vector<uint8_t>& b, int& w, int& h, std::vector<uint32_t>& px) {
    const std::string kind = dect2::mhegAssetKind(b.data(), b.size());
    const int sub = kind == "PNG" ? 3 : kind == "JPEG" ? 1 : kind == "MPEG-2 I-frame" ? dect2::kStillMpeg2 : kind == "H.264 I-frame" ? dect2::kStillH264 : -1;   // decodeSlideImage: PNG by OnAir's decoder, the others by FFmpeg
    std::vector<uint8_t> rgba;
    if (sub < 0 || !dect2::decodeSlideImage(b.data(), b.size(), sub, w, h, rgba) || w <= 0 || h <= 0) return false;
    px.resize((size_t)w * h);
    memcpy(px.data(), rgba.data(), px.size() * 4);
    return true;
}
std::unique_ptr<gfx::Image> makeImage(const std::vector<uint8_t>& b, int& w, int& h) {
    std::vector<uint32_t> px;
    if (!gGfx || !decodeAny(b, w, h, px)) return nullptr;
    std::unique_ptr<gfx::Image> im(gGfx->createImage(w, h, 0));
    if (im) im->update(0, 0, w, h, px.data());
    return im;
}
// offset, 16 bytes, the same bytes as text; the first 64 KB
std::string hexDump(const std::vector<uint8_t>& d) {
    std::string o;
    char b[24];
    const size_t n = std::min<size_t>(d.size(), 65536);
    for (size_t i = 0; i < n; i += 16) {
        snprintf(b, sizeof b, "%06zX  ", i);
        o += b;
        std::string asc;
        for (size_t k = i; k < i + 16; k++) {
            if (k >= n) { o += "   "; continue; }
            snprintf(b, sizeof b, "%02X ", d[k]);
            o += b;
            asc += d[k] >= 32 && d[k] < 127 ? (char)d[k] : '.';
        }
        o += " " + asc + "\n";
    }
    if (n < d.size()) o += "...\n";
    return o;
}
std::string lower(std::string s) { for (char& c : s) if (c >= 'A' && c <= 'Z') c = (char)(c + 32); return s; }

void buildPreview(const std::vector<dect2::DsmccFile>& all, const dect2::DsmccFile* f, bool complete, const std::string& key) {
    Pv& p = S.pv;
    p = Pv();
    p.key = key;
    if (!f || !complete) { p.kind = Pv::Incomplete; return; }
    if (S.mode == 2) { p.kind = Pv::Hex; p.text = hexDump(f->data); return; }
    if (S.mode == 1) {
        p.kind = Pv::Text;
        for (const std::string& t : dect2::mhegStrings(f->data.data(), f->data.size())) { if (p.text.size() > 262144) break; p.text += t; p.text += '\n'; }
        if (p.text.empty()) p.text = tr("no readable text in this file");
        return;
    }
    if (dect2::mhegLooksLikeApplication(f->data.data(), f->data.size())) {
        dect2::MhegParse r = dect2::mhegParse(f->data.data(), f->data.size());
        p.kind = Pv::Mheg;
        for (const auto& n : r.roots) p.text += dect2::mhegDump(n, 14);
        if (!r.error.empty()) p.error = r.error;
        if (!r.roots.empty() && r.roots[0].cls == 2 && r.roots[0].tag == 1) {
            p.render = dect2::mhegRenderScene(r.roots[0], [&](const std::string& ref, std::vector<uint8_t>& out) {
                const dect2::DsmccFile* g = dect2::mhegFindFile(all, ref);
                if (!g) return false;
                out = g->data;
                return true;
            });
            p.haveRender = true;
            for (const auto& op : p.render.ops) {
                int w = 0, h = 0;
                std::unique_ptr<gfx::Image> im;
                if (op.kind == dect2::MhegDrawOp::Bitmap && !op.image.empty()) im = makeImage(op.image, w, h);
                p.opImg.push_back(std::move(im));
                p.opImgSize.push_back({w, h});
            }
        }
        return;
    }
    p.img = makeImage(f->data, p.iw, p.ih);   // PNG, JPEG or an MPEG I-frame, by what the bytes are
    if (p.img) { p.kind = Pv::Image; return; }
    const std::string kind = dect2::mhegAssetKind(f->data.data(), f->data.size());
    if (kind == "text" || kind == "HTML") {
        p.kind = Pv::Text;
        p.text.assign((const char*)f->data.data(), std::min<size_t>(f->data.size(), 16384));
        for (char& c : p.text) if ((unsigned char)c < 9 || ((unsigned char)c > 13 && (unsigned char)c < 32)) c = '.';
        return;
    }
    p.kind = Pv::Hex;
    p.text = hexDump(f->data);
}

ImU32 col(uint32_t rgba) { return IM_COL32(rgba >> 24, (rgba >> 16) & 255, (rgba >> 8) & 255, rgba & 255); }

// returns true and the scene coordinates when the user clicked inside the drawing
bool drawScene(const dect2::MhegRender& r, const std::vector<std::unique_ptr<gfx::Image>>& opImg,
               const std::vector<std::pair<int, int>>* opSize = nullptr, int* cx = nullptr, int* cy = nullptr, bool fitHeight = false) {
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    float sc = std::min(fitHeight ? 1.0f : 1.5f, avail.x / (float)r.width);
    if (fitHeight) {
        const float availY = avail.y - 44.f * gUi;
        if (availY > 120.f) sc = std::min(sc, availY / (float)r.height);
    }
    sc = std::max(0.2f, sc);
    const ImVec2 o = ImGui::GetCursorScreenPos();
    ImGui::Dummy(ImVec2(r.width * sc, r.height * sc));
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(o, ImVec2(o.x + r.width * sc, o.y + r.height * sc), IM_COL32(24, 28, 36, 255));
    dl->PushClipRect(o, ImVec2(o.x + r.width * sc, o.y + r.height * sc), true);
    ImFont* font = ImGui::GetFont();
    for (size_t i = 0; i < r.ops.size(); i++) {
        const auto& op = r.ops[i];
        if (op.w <= 0 || op.h <= 0) continue;   // 0x0 objects are hidden data buffers (e.g. stock tables read by GetTextData)
        const ImVec2 a(o.x + op.x * sc, o.y + op.y * sc), b(o.x + (op.x + op.w) * sc, o.y + (op.y + op.h) * sc);
        if (op.kind == dect2::MhegDrawOp::Rectangle) {
            if ((op.fill & 255) && op.fill) dl->AddRectFilled(a, b, col(op.fill));
            if ((op.line & 255) && op.lineWidth > 0) dl->AddRect(a, b, col(op.line), 0, 0, std::max(1.f, op.lineWidth * sc));
        } else if (op.kind == dect2::MhegDrawOp::Bitmap) {
            if (i < opImg.size() && opImg[i]) {
                // ISO/IEC 13522-5: unscaled bitmaps render at intrinsic pixel dimensions anchored at Position, clipped to BoxSize
                ImVec2 db = b;
                if (opSize && i < opSize->size() && (*opSize)[i].first > 0 && (*opSize)[i].second > 0)
                    db = ImVec2(a.x + (*opSize)[i].first * sc, a.y + (*opSize)[i].second * sc);
                dl->PushClipRect(a, b, true);
                dl->AddImage(opImg[i]->texture(), a, db);
                dl->PopClipRect();
            } else { dl->AddRect(a, b, IM_COL32(200, 120, 60, 255)); dl->AddText(ImVec2(a.x + 3, a.y + 2), IM_COL32(200, 120, 60, 255), op.missing ? "bitmap not received" : "bitmap"); }
        } else {
            dl->PushClipRect(a, b, true);
            if (op.background & 255) dl->AddRectFilled(a, b, col(op.background));
            const float fs = std::max(8.f, (op.fontSize > 0 ? (float)op.fontSize : 24.f) * sc);
            const float wrapW = op.wrap ? (b.x - a.x) : 0.f;
            if (op.missing) { dl->AddText(font, fs, a, IM_COL32(200, 120, 60, 255), "text not received"); dl->PopClipRect(); continue; }
            // lines: the text is split at line breaks; with wrapping a line is wrapped to the box
            std::vector<std::string> lines;
            size_t s = 0;
            while (s <= op.text.size()) { size_t e = op.text.find('\n', s); if (e == std::string::npos) e = op.text.size(); lines.push_back(op.text.substr(s, e - s)); s = e + 1; }
            std::vector<ImVec2> sz;
            float total = 0;
            for (auto& l : lines) { ImVec2 t = font->CalcTextSizeA(fs, 1e9f, wrapW, l.c_str(), l.c_str() + l.size()); sz.push_back(t); total += t.y; }
            float y = a.y;
            if (op.vJust == 2) y = b.y - total; else if (op.vJust == 3) y = a.y + ((b.y - a.y) - total) / 2;
            for (size_t k = 0; k < lines.size(); k++) {
                float x = a.x;
                if (op.hJust == 2) x = b.x - sz[k].x; else if (op.hJust == 3) x = a.x + ((b.x - a.x) - sz[k].x) / 2;
                dl->AddText(font, fs, ImVec2(x, y), col(op.textColour), lines[k].c_str(), lines[k].c_str() + lines[k].size(), wrapW);
                y += sz[k].y;
            }
            dl->PopClipRect();
        }
    }
    if (r.focus >= 0 && r.focusW > 0) dl->AddRect(ImVec2(o.x + r.focusX * sc, o.y + r.focusY * sc), ImVec2(o.x + (r.focusX + r.focusW) * sc, o.y + (r.focusY + r.focusH) * sc), IM_COL32(255, 220, 60, 255), 0, 0, 2.f);
    dl->PopClipRect();
    dl->AddRect(o, ImVec2(o.x + r.width * sc, o.y + r.height * sc), IM_COL32(120, 120, 120, 255));
    if (cx && cy && ImGui::IsMouseClicked(0) && ImGui::IsMouseHoveringRect(o, ImVec2(o.x + r.width * sc, o.y + r.height * sc))) {
        const ImVec2 m = ImGui::GetMousePos();
        *cx = (int)((m.x - o.x) / sc); *cy = (int)((m.y - o.y) / sc);
        return true;
    }
    return false;
}
// Red Button: the MHEG-5 interpreter runs the application of the first object carousel that has a start-up file ("a" or "startup"), with on-screen remote keys.
struct CachedImg {
    std::unique_ptr<gfx::Image> tex;
    size_t bytes = 0;
    uint64_t hash = 0;
    int w = 0, h = 0;
};
uint64_t imgHash(const std::vector<uint8_t>& d) {
    uint64_t h = 14695981039346656037ull;
    for (uint8_t b : d) { h ^= b; h *= 1099511628211ull; }
    return h;
}
struct Live {
    std::unique_ptr<dect2::MhegEngine> eng;
    std::map<std::string, dect2::DsmccFile> files;   // snapshot used by the fetch callback
    std::map<std::string, CachedImg> img;
    std::string msg;
    int sid = -1;
    int onid = 0, tsid = 0;
    uint64_t lastPackets = 0;
    bool hasPidFilter = false;
    std::vector<int> pids;
    std::vector<int> serviceSids;
    std::vector<dect2::MhegServiceInfo> services;
};
Live L;
int gInspectorSid = -1;
bool isDifferentMux(const TsSnapshot& ts) {
    return (L.onid != 0 && ts.onid != 0 && L.onid != ts.onid) ||
           (L.tsid != 0 && ts.tsid != 0 && L.tsid != ts.tsid) ||
           (ts.totalPackets < L.lastPackets);
}
bool liveFetch(const std::string& path, std::vector<uint8_t>& out) {
    for (const std::string& pre : {std::string(), std::string("/"), std::string("~/")}) {
        auto it = L.files.find(pre + path);
        if (it != L.files.end()) { out = it->second.data; return true; }
    }
    for (auto& kv : L.files) { const std::string& k = kv.first; if (k.size() >= path.size() && k.compare(k.size() - path.size(), path.size(), path) == 0 && (k.size() == path.size() || k[k.size() - path.size() - 1] == '/')) { out = kv.second.data; return true; } }
    return false;
}
std::map<int, std::vector<dect2::DsmccFile>> carouselFilesOf(App& a) {
    std::map<int, std::vector<dect2::DsmccFile>> out;
    if (tvRecCarouselFiles(out)) return out;
    return a.engine.carouselFiles();
}
size_t saveCarouselFilesOf(App& a, const std::string& dir) {
    bool active = false;
    const size_t n = tvRecSaveCarouselFiles(dir, active);
    return active ? n : a.engine.saveCarouselFiles(dir);
}
void syncLiveServices(const TsSnapshot& ts, int activeSid) {
    if (L.onid == 0 && ts.onid != 0) L.onid = ts.onid;
    if (L.tsid == 0 && ts.tsid != 0) L.tsid = ts.tsid;
    L.lastPackets = ts.totalPackets;
    int nid = ts.onid;
    if (ts.si) {
        for (const auto& net : ts.si->networks) if (net.actual) { nid = net.id; break; }
    }
    for (const auto& sv : ts.services) {
        auto it = std::find(L.serviceSids.begin(), L.serviceSids.end(), sv.id);
        const dect2::MhegServiceInfo info{ts.onid, ts.tsid, sv.id, nid, sv.lcn};
        if (it != L.serviceSids.end()) L.services[(size_t)(it - L.serviceSids.begin())] = info;
        else { L.serviceSids.push_back(sv.id); L.services.push_back(info); }
    }
    int curIdx = -1;
    if (activeSid >= 0) {
        auto it = std::find(L.serviceSids.begin(), L.serviceSids.end(), activeSid);
        if (it != L.serviceSids.end()) curIdx = (int)(it - L.serviceSids.begin());
    }
    if (L.eng) L.eng->setServices(L.services, curIdx);
}
void redButton(App& a, int activeSid, const std::vector<int>* pids) {
    ImGui::TextColored(pal::accent(), "%s", tr("Red Button (MHEG-5 interactive TV)"));
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", tr("Runs the application from the carousel with a subset of MHEG-5. Tested with synthetic carousels only, not with a real UK broadcast."));
    ImGui::TextDisabled("%s", tr("Keys: R G Y B, arrows, Enter, Backspace, T. Buttons in the page can be clicked."));
    ImGui::PopTextWrapPos();
    if (L.eng && isDifferentMux(a.ts)) {
        L.eng.reset(); L.files.clear(); L.img.clear();
        L.serviceSids.clear(); L.services.clear(); L.msg.clear();
        L.onid = 0; L.tsid = 0; L.lastPackets = 0;
    }
    const bool sameContext = L.eng && L.eng->running() && L.sid == activeSid &&
                             L.hasPidFilter == (pids != nullptr) && (!pids || L.pids == *pids);
    auto allowedForLive = [&](int pid) { return !L.hasPidFilter || std::find(L.pids.begin(), L.pids.end(), pid) != L.pids.end(); };
    if (!L.eng || !L.eng->running()) {
        if (ImGui::Button(tr("Start Red Button"))) {
            L.files.clear(); L.img.clear();
            L.sid = activeSid;
            L.onid = a.ts.onid; L.tsid = a.ts.tsid; L.lastPackets = a.ts.totalPackets;
            L.hasPidFilter = (pids != nullptr);
            L.pids = pids ? *pids : std::vector<int>();
            L.serviceSids.clear(); L.services.clear();
            for (const auto& kv : carouselFilesOf(a)) {
                if (!allowedForLive(kv.first)) continue;
                for (const auto& f : kv.second) L.files[f.path] = f;
            }
            L.eng.reset(new dect2::MhegEngine(liveFetch));
            syncLiveServices(a.ts, activeSid);
            bool ok = false;
            for (const char* e : {"a", "startup", "//startup", "~//a"}) if (L.eng->start(e, (uint64_t)(nowS() * 1000))) { ok = true; break; }
            L.msg = ok ? "" : tr("No start-up application in the carousel yet.");
            if (!ok) L.eng.reset();
        }
        if (!L.msg.empty()) ImGui::TextDisabled("%s", L.msg.c_str());
        return;
    }
    if (!sameContext) {
        ImGui::PushID("rb_other");
        if (ImGui::Button(tr("Stop"))) L.eng.reset();
        ImGui::PopID();
        return;
    }
    {   // the carousel keeps downloading: refresh the snapshot about once a second so pages that were missing at start-up load as their files arrive
        static double last = 0;
        const double t = nowS();
        if (t - last > 1.0) {
            last = t;
            syncLiveServices(a.ts, L.sid);
            std::map<std::string, dect2::DsmccFile> next;
            for (const auto& kv : carouselFilesOf(a)) {
                if (!allowedForLive(kv.first)) continue;
                for (const auto& f : kv.second) next[f.path] = f;
            }
            bool changed = next.size() != L.files.size();
            if (!changed) {
                auto aIt = next.begin(), bIt = L.files.begin();
                for (; aIt != next.end(); ++aIt, ++bIt) {
                    if (aIt->first != bIt->first || aIt->second.data != bIt->second.data) { changed = true; break; }
                }
            }
            if (changed) {
                L.files = std::move(next);
                L.eng->invalidateFiles();
                L.img.clear();
            }
        }
    }
    L.eng->step((uint64_t)(nowS() * 1000));
    int k = 0;
    if (ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) && !ImGui::GetIO().WantTextInput) {   // keyboard: R G Y B, arrows, Enter, Backspace, T
        struct KM { ImGuiKey key; int code; } km[] = {{ImGuiKey_R, dect2::MhegKeys::Red}, {ImGuiKey_G, dect2::MhegKeys::Green}, {ImGuiKey_Y, dect2::MhegKeys::Yellow}, {ImGuiKey_B, dect2::MhegKeys::Blue}, {ImGuiKey_T, dect2::MhegKeys::Text},
                                                      {ImGuiKey_UpArrow, dect2::MhegKeys::Up}, {ImGuiKey_DownArrow, dect2::MhegKeys::Down}, {ImGuiKey_LeftArrow, dect2::MhegKeys::Left}, {ImGuiKey_RightArrow, dect2::MhegKeys::Right},
                                                      {ImGuiKey_Enter, dect2::MhegKeys::Select}, {ImGuiKey_Backspace, dect2::MhegKeys::Cancel}};
        for (auto& m : km) if (ImGui::IsKeyPressed(m.key, false)) k = m.code;
        for (int d = 0; d <= 9; d++) if (ImGui::IsKeyPressed((ImGuiKey)(ImGuiKey_0 + d), false)) k = dect2::MhegKeys::Digit0 + d;
    }
    struct B { const char* n; ImU32 c; int code; } bs[] = {{"Red", IM_COL32(200, 40, 40, 255), dect2::MhegKeys::Red}, {"Green", IM_COL32(40, 160, 60, 255), dect2::MhegKeys::Green}, {"Yellow", IM_COL32(200, 170, 30, 255), dect2::MhegKeys::Yellow}, {"Blue", IM_COL32(50, 90, 200, 255), dect2::MhegKeys::Blue}};
    for (auto& b : bs) {
        ImGui::PushStyleColor(ImGuiCol_Button, b.c);
        if (ImGui::Button(tr(b.n))) k = b.code;
        ImGui::PopStyleColor();
        ImGui::SameLine();
    }
    if (ImGui::Button(tr("Up"))) k = dect2::MhegKeys::Up;
    ImGui::SameLine(); if (ImGui::Button(tr("Down"))) k = dect2::MhegKeys::Down;
    ImGui::SameLine(); if (ImGui::Button(tr("Left"))) k = dect2::MhegKeys::Left;
    ImGui::SameLine(); if (ImGui::Button(tr("Right"))) k = dect2::MhegKeys::Right;
    ImGui::SameLine(); if (ImGui::Button(tr("OK"))) k = dect2::MhegKeys::Select;
    ImGui::SameLine(); if (ImGui::Button(tr("Back"))) k = dect2::MhegKeys::Cancel;
    ImGui::SameLine(); if (ImGui::Button(tr("Stop"))) { L.eng.reset(); return; }
    if (k) { L.eng->key(k); L.eng->step((uint64_t)(nowS() * 1000)); }
    dect2::MhegRender r = L.eng->render();
    std::vector<std::unique_ptr<gfx::Image>> imgs;   // textures are cached by file reference and content signature
    std::vector<std::pair<int, int>> imgSizes;
    for (const auto& op : r.ops) {
        if (op.kind == dect2::MhegDrawOp::Bitmap && !op.image.empty()) {
            const uint64_t h = imgHash(op.image);
            auto it = L.img.find(op.ref);
            if (it == L.img.end() || it->second.bytes != op.image.size() || it->second.hash != h) {
                int w = 0, hgt = 0;
                L.img[op.ref] = CachedImg{makeImage(op.image, w, hgt), op.image.size(), h, w, hgt};
            }
        }
        imgs.push_back(nullptr);
        imgSizes.push_back({0, 0});
    }
    // draw with cached textures: temporarily move them into the per-op vector, then back
    for (size_t i = 0; i < r.ops.size(); i++)
        if (r.ops[i].kind == dect2::MhegDrawOp::Bitmap && !r.ops[i].missing && !r.ops[i].image.empty()) {
            auto it = L.img.find(r.ops[i].ref);
            if (it != L.img.end()) { imgs[i] = std::move(it->second.tex); imgSizes[i] = {it->second.w, it->second.h}; }
        }
    int clickX = 0, clickY = 0;
    const bool clicked = r.width > 0 && drawScene(r, imgs, &imgSizes, &clickX, &clickY, true);
    if (clicked) { L.eng->click(clickX, clickY); L.eng->step((uint64_t)(nowS() * 1000)); }
    for (size_t i = 0; i < r.ops.size(); i++) if (imgs[i]) L.img[r.ops[i].ref].tex = std::move(imgs[i]);
    if (ImGui::TreeNode(trw("Page text"))) {   // the text of the page as a list, top to bottom
        std::vector<const dect2::MhegDrawOp*> tl;
        for (const auto& op : r.ops) if (op.kind == dect2::MhegDrawOp::Text && op.w > 0 && op.h > 0 && !op.text.empty()) tl.push_back(&op);
        std::stable_sort(tl.begin(), tl.end(), [](const dect2::MhegDrawOp* x, const dect2::MhegDrawOp* y) { return x->y != y->y ? x->y < y->y : x->x < y->x; });
        for (const auto* op : tl) { ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(op->text.c_str()); ImGui::PopTextWrapPos(); }
        if (tl.empty()) ImGui::TextDisabled("%s", tr("no text on this page"));
        ImGui::TreePop();
    }
    ImGui::TextDisabled(tr("scene %s, %llu events, %llu links fired, %llu unsupported actions"), L.eng->scene().c_str(), (unsigned long long)L.eng->stats().events, (unsigned long long)L.eng->stats().linksFired, (unsigned long long)L.eng->stats().unsupported);
    ImGui::Separator();
}
} // namespace

// The applications of one AIT with where they start: a broadband address can be opened in the system's browser (http and https only, see aitUrlIsWeb),
// a carousel application names its file and, through the component tag of the service's PMT, the PID of its carousel.
void aitTableView(const TsSnapshot& ts, const dect2::AitTable& t) {
    auto carouselPid = [&](int tag) {
        for (const TsService& sv : ts.services) {
            bool mine = false;
            for (const auto& d : sv.interactive) mine = mine || (d.ait && d.esPid == t.pid);
            if (mine) for (const auto& d : sv.interactive) if (d.carousel && d.componentTag == tag) return d.esPid;
        }
        return -1;
    };
    ImGui::TextColored(pal::accent(), tr("AIT on PID 0x%04X: %s (type 0x%04X), version %d"), t.pid, t.typeName.c_str(), t.appType, t.version);
    ImGui::PushID(t.pid * 65536 + t.appType);
    for (size_t i = 0; i < t.apps.size(); i++) {
        const dect2::AitApplication& ap = t.apps[i];
        ImGui::PushID((int)i);
        ImGui::Text("  %s  org 0x%X app 0x%X  %s", ap.name.empty() ? "(no name)" : ap.name.c_str(), ap.orgId, ap.appId, ap.controlName.c_str());
        for (const auto& x : ap.transports) ImGui::TextDisabled("      %s", x.c_str());
        const std::string url = dect2::aitLaunchUrl(ap);
        if (!ap.baseUrl.empty()) {
            ImGui::Text("      %s", url.c_str());
            ImGui::SameLine();
            if (!dect2::aitUrlIsWeb(url)) ImGui::TextDisabled("%s", tr("(not a plain web address: not opened)"));
            else {
                if (ImGui::SmallButton(tr("Open in browser"))) dect2::openUrl(url);
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Opens this address from the broadcast in your web browser. HbbTV pages are made for TV sets: many show little or nothing in a desktop browser."));
                ImGui::SameLine();
                if (ImGui::SmallButton(tr("Copy"))) ImGui::SetClipboardText(url.c_str());
            }
        } else if (!url.empty()) {
            const int pid = carouselPid(ap.componentTag);
            if (pid >= 0) ImGui::Text("      %s %s  (PID 0x%04X)", tr("carousel file"), url.c_str(), pid);
            else ImGui::Text("      %s %s", tr("carousel file"), url.c_str());
            // the file itself, once the carousel has it: selected in the file list below (the path without its query and leading slashes)
            std::string want = url.substr(0, url.find_first_of("?#"));
            want.erase(0, want.find_first_not_of('/'));
            if (pid >= 0 && ts.carousels && !want.empty()) for (const auto& c : *ts.carousels) if (c.pid == pid) for (const auto& f : c.files) if (f.path == want) {
                ImGui::SameLine();
                if (ImGui::SmallButton(tr("Show file"))) { S.pid = pid; S.path = f.path; S.pv.key.clear(); S.reveal = true; }
            }
        }
        ImGui::PopID();
    }
    ImGui::PopID();
}

// pids: only the carousels on these PIDs (the streams of one service's PMT); null: every carousel of the multiplex
void carouselView(App& a, const std::vector<int>* pids) {
    const TsSnapshot& ts = a.ts;
    auto shown = [&](int pid) { return !pids || std::find(pids->begin(), pids->end(), pid) != pids->end(); };
    bool any = false;
    if (ts.carousels) for (const auto& c : *ts.carousels) any = any || shown(c.pid);
    if (!any) { ImGui::TextDisabled("%s", pids ? tr("the carousel of this service has not been received yet") : tr("no DSM-CC carousel found")); return; }
    ImGui::PushTextWrapPos(0);
    ImGui::TextColored(pal::accent(), "%s", tr("Data services: the files of the data carousels are shown (name, size, save to disk, text, pictures, MHEG-5 object tree and scene drawing); interactive pages are not run, except by the limited Red Button subset below. EXPERIMENTAL: untested on a real broadcast stream, and the Hong Kong DTMB MHEG-5 profile (weather and stock pages) is not verified."));
    ImGui::PopTextWrapPos();
    redButton(a, pids ? gInspectorSid : -1, pids);
    if (ImGui::Button(tr("Save all files"))) {
        const std::string dir = plat::dataDir() + "/carousels";
        S.saved = std::to_string(saveCarouselFilesOf(a, dir)) + tr(" files saved to ") + dir + tr("  (open index.html there for a gallery)");
    }
    if (!S.saved.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", S.saved.c_str()); }
    // the signature of what is complete, to refetch the file bodies when something new arrived (a copy of the files is taken under the engine's lock)
    std::string sig;
    for (const auto& c : *ts.carousels) { size_t done = 0; for (const auto& f : c.files) done += f.complete; sig += std::to_string(c.pid) + ":" + std::to_string(done) + ":" + std::to_string(c.files.size()) + ";"; }
    ImGui::SameLine();
    const bool manual = ImGui::SmallButton(tr("Refresh preview"));
    if (manual || (sig != S.sig && nowS() - S.lastFetch > 2.0)) { S.files = carouselFilesOf(a); S.sig = sig; S.lastFetch = nowS(); S.pv.key.clear(); }
    for (const auto& c : *ts.carousels) {
        if (!shown(c.pid)) continue;
        const float frac = c.bytesTotal ? (float)((double)c.bytesDone / (double)c.bytesTotal) : 0.f;
        ImGui::TextColored(pal::accent(), "PID 0x%04X  %s", c.pid, c.objectCarousel ? (c.gatewayKnown ? tr("object carousel") : tr("object carousel (gateway not yet received)")) : tr("data carousel"));
        char ov[96];
        snprintf(ov, sizeof ov, "%.0f / %.0f KB, %zu files", (double)c.bytesDone / 1024, (double)c.bytesTotal / 1024, c.files.size());
        ImGui::ProgressBar(frac, ImVec2(-1, 0), ov);
        if (c.files.empty()) continue;
        ImGui::PushID(c.pid);
        if (ImGui::BeginTable("files", 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable, ImVec2(0, std::min<float>(240.f * gUi, (24.f + 20.f * (float)c.files.size()) * gUi)))) {
            ImGui::TableSetupColumn(tr("Path"), ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn(tr("Size"), ImGuiTableColumnFlags_WidthFixed, 90.f * gUi);
            ImGui::TableSetupColumn(tr("Complete"), ImGuiTableColumnFlags_WidthFixed, 80.f * gUi);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            // the files as a tree of their folders: a broadcast carousel has a thousand files and more
            std::vector<const dect2::DsmccFileInfo*> order;
            for (const auto& f : c.files) order.push_back(&f);
            std::sort(order.begin(), order.end(), [](const dect2::DsmccFileInfo* x, const dect2::DsmccFileInfo* y) { return x->path < y->path; });
            std::function<void(size_t, size_t, size_t)> level = [&](size_t lo, size_t hi, size_t at) {   // the files [lo, hi) share the first `at` characters of their path
                for (size_t i = lo; i < hi;) {
                    const dect2::DsmccFileInfo& f = *order[i];
                    const size_t slash = f.path.find('/', at);
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    if (slash == std::string::npos) {
                        const bool sel = S.pid == c.pid && S.path == f.path;
                        ImGui::Indent(ImGui::GetTreeNodeToLabelSpacing());   // file names under the folder names, not under their arrows
                        if (ImGui::Selectable((f.path.substr(at) + "##" + f.path).c_str(), sel, ImGuiSelectableFlags_SpanAllColumns)) { S.pid = c.pid; S.path = f.path; S.pv.key.clear(); }
                        ImGui::Unindent(ImGui::GetTreeNodeToLabelSpacing());
                        if (sel && S.reveal) { ImGui::SetScrollHereY(); S.reveal = false; }
                        ImGui::TableNextColumn();
                        ImGui::Text("%llu", (unsigned long long)f.size);
                        ImGui::TableNextColumn();
                        ImGui::TextUnformatted(f.complete ? tr("yes") : tr("not yet"));
                        i++;
                        continue;
                    }
                    size_t j = i + 1;
                    while (j < hi && order[j]->path.compare(0, slash + 1, f.path, 0, slash + 1) == 0) j++;
                    if (S.reveal && S.pid == c.pid && S.path.compare(0, slash + 1, f.path, 0, slash + 1) == 0) ImGui::SetNextItemOpen(true);
                    const bool open = ImGui::TreeNodeEx((f.path.substr(at, slash - at) + "/##" + f.path.substr(0, slash + 1)).c_str(), ImGuiTreeNodeFlags_SpanFullWidth);   // the id is the folder's path: it stays open while files arrive
                    ImGui::TableNextColumn();
                    ImGui::TextDisabled("%zu %s", j - i, tr("files"));
                    if (open) { level(i, j, slash + 1); ImGui::TreePop(); }
                    i = j;
                }
            };
            level(0, order.size(), 0);
            ImGui::EndTable();
        }
        ImGui::PopID();
    }
    S.reveal = false;   // done, or the file is not in the list (any more)
    if (S.pid < 0 && !S.path.empty() && ts.carousels) for (const auto& c : *ts.carousels) if (shown(c.pid) && S.pid < 0) for (const auto& f : c.files) if (f.path == S.path) { S.pid = c.pid; S.reveal = true; }   // a file named at the start (--tvdata)
    if (S.pid < 0 || S.path.empty()) { ImGui::TextDisabled("%s", tr("Select a file to preview it.")); return; }
    bool complete = false;
    for (const auto& c : *ts.carousels) if (c.pid == S.pid) for (const auto& f : c.files) if (f.path == S.path) complete = f.complete;
    const std::vector<dect2::DsmccFile> empty;
    auto it = S.files.find(S.pid);
    const std::vector<dect2::DsmccFile>& all = it == S.files.end() ? empty : it->second;
    const dect2::DsmccFile* sf = nullptr;
    for (const auto& f : all) if (f.path == S.path) sf = &f;
    const std::string key = std::to_string(S.pid) + "/" + S.path + "/" + std::to_string(sf ? sf->data.size() : 0) + (complete ? "c" : "i") + std::to_string(S.mode);
    if (S.pv.key != key) buildPreview(all, sf, complete && sf, key);
    const Pv& p = S.pv;
    ImGui::Separator();
    ImGui::TextColored(pal::accent(), "%s  (%s)", S.path.c_str(), sf ? (std::to_string(sf->data.size()) + " bytes, " + dect2::mhegAssetKind(sf->data.data(), sf->data.size())).c_str() : "");
    ImGui::RadioButton(tr("Auto"), &S.mode, 0);
    ImGui::SameLine(); ImGui::RadioButton(tr("Text strings"), &S.mode, 1);
    ImGui::SameLine(); ImGui::RadioButton(tr("Hex"), &S.mode, 2);
    // a page of the carousel in the system's browser: the files are saved first so the page finds its pictures and scripts. Only names the system
    // opens with a browser: a file from the air is never handed to whatever program its extension asks for.
    const std::string safe = dect2::dsmccSafePath(S.path), ext = lower(safe.substr(safe.find_last_of('.') == std::string::npos ? safe.size() : safe.find_last_of('.') + 1));
    if (complete && sf && (ext == "html" || ext == "htm" || ext == "xhtml")) {
        ImGui::SameLine();
        if (ImGui::Button(tr("Open in browser"))) {
            const std::string dir = plat::dataDir() + "/carousels";
            char sub[16];
            snprintf(sub, sizeof sub, "pid_%04X", S.pid);
            saveCarouselFilesOf(a, dir);
            dect2::openUrl(dir + "/" + sub + "/" + safe);
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Saves the carousel files and opens this page in your web browser. The page comes from the broadcast: it is not checked."));
    }
    switch (p.kind) {
    case Pv::Incomplete: ImGui::TextDisabled("%s", tr("This file is not complete yet (the carousel is still being received).")); break;
    case Pv::Image: if (p.img) ImGui::Image(p.img->texture(), ImVec2((float)p.iw, (float)p.ih)); break;
    case Pv::Text: ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(p.text.c_str()); ImGui::PopTextWrapPos(); break;
    case Pv::Hex: ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(p.text.c_str()); ImGui::PopFont(); break;
    case Pv::Mheg:
        ImGui::TextDisabled("%s", tr("MHEG-5 file (ISO/IEC 13522-5). Interactive links not followed."));
        if (p.haveRender) {
            ImGui::Text(tr("Scene %dx%d: %zu drawn items, %d links and %d programs (not run)"), p.render.width, p.render.height, p.render.ops.size(), p.render.links, p.render.programs);
            drawScene(p.render, p.opImg, &p.opImgSize);
            for (const auto& n : p.render.notes) ImGui::TextDisabled("%s", tr(n.c_str()));
        }
        ImGui::Checkbox(tr("Show the object tree"), &S.showTree);
        if (!p.error.empty()) ImGui::TextColored(ImVec4(1.f, 0.6f, 0.3f, 1.f), "%s %s", tr("parse stopped:"), p.error.c_str());
        if (S.showTree || !p.haveRender) { ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(p.text.c_str()); ImGui::PopFont(); }
        break;
    default: break;
    }
}

void carouselViewShutdown() { S.pv = Pv(); L = Live(); }

// ---- the "Data / Interactive" window of one service: a data service (service_type 0x0C, e.g. the UK Freeview MHEG-5 channels) or the red button of a TV service
namespace {
bool gInspectorOpen = false;
}
void tvDataInspectorOpen(int serviceId) { gInspectorOpen = true; gInspectorSid = serviceId; }
// dev (screenshots): "service id[:carousel file[:view]]", the view as the buttons of the preview (0 auto, 1 text strings, 2 hex)
void tvDataInspectorDev(const std::string& spec) {
    const size_t c1 = spec.find(':'), c2 = c1 == std::string::npos ? c1 : spec.find(':', c1 + 1);
    tvDataInspectorOpen(atoi(spec.c_str()));
    if (c1 != std::string::npos) { S.pid = -1; S.path = spec.substr(c1 + 1, c2 == std::string::npos ? c2 : c2 - c1 - 1); }
    if (c2 != std::string::npos) S.mode = std::max(0, std::min(2, atoi(spec.c_str() + c2 + 1)));
}

void tvDataInspector(App& a) {
    static int lastFrame = -1;   // the list panel can be drawn more than once in a frame (layout probes): the window only once
    if (!gInspectorOpen || lastFrame == ImGui::GetFrameCount()) return;
    lastFrame = ImGui::GetFrameCount();
    firstWindowSize(820 * gUi, std::min(900 * gUi, ImGui::GetMainViewport()->WorkSize.y * 0.9f));   // tall: the file preview is at the bottom
    if (!ImGui::Begin(trw("Data / Interactive"), &gInspectorOpen)) { ImGui::End(); return; }
    const TsService* sv = nullptr;
    for (const TsService& s : a.ts.services) if (s.id == gInspectorSid) sv = &s;
    if (!sv) { ImGui::TextDisabled("%s", tr("This service is not in the stream being received.")); ImGui::End(); return; }
    ImGui::TextColored(pal::accent(), "%s  (%s %d, %s)", sv->name.empty() ? "?" : sv->name.c_str(), tr("service"), sv->id, sv->typeName());
    std::vector<int> aitPids, carouselPids;
    for (const dect2::PmtData& d : sv->interactive) {
        if (d.ait) {
            aitPids.push_back(d.esPid);
            std::string types;
            for (int t : d.appTypes) types += std::string(types.empty() ? ": " : ", ") + dect2::aitAppTypeName(t);
            ImGui::Text(tr("PID 0x%04X  AIT (stream type 0x05)%s"), d.esPid, types.c_str());
        } else {
            carouselPids.push_back(d.esPid);
            std::string l;
            char b[80];
            if (d.componentTag >= 0) { snprintf(b, sizeof b, ", component tag 0x%02X", d.componentTag); l += b; }
            if (d.hasCarouselId) { snprintf(b, sizeof b, ", carousel id %u", d.carouselId); l += b; }
            if (d.dataBroadcastId >= 0) { snprintf(b, sizeof b, ", data broadcast id 0x%04X %s", d.dataBroadcastId, dect2::dataBroadcastIdName(d.dataBroadcastId)); l += b; }
            ImGui::Text(tr("PID 0x%04X  DSM-CC carousel (stream type 0x0B)%s"), d.esPid, l.c_str());
        }
    }
    if (sv->interactive.empty()) ImGui::TextDisabled("%s", sv->havePmt ? tr("The PMT of this service announces no application table (AIT) and no DSM-CC carousel.") : tr("Waiting for the PMT of this service..."));
    bool anyAit = false;
    if (a.ts.data) for (const dect2::AitTable& t : a.ts.data->ait) if (std::find(aitPids.begin(), aitPids.end(), t.pid) != aitPids.end()) { if (!anyAit) ImGui::Separator(); anyAit = true; aitTableView(a.ts, t); }
    if (!aitPids.empty() && !anyAit) ImGui::TextDisabled("%s", tr("Waiting for the application table (AIT)..."));
    ImGui::Separator();
    if (carouselPids.empty()) ImGui::TextDisabled("%s", tr("No carousel in the PMT of this service: every carousel of the multiplex is shown."));
    carouselView(a, carouselPids.empty() ? nullptr : &carouselPids);
    ImGui::End();
}
