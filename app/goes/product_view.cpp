// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The product list and viewer of the geostationary weather satellites (see product_view.h).
#include "product_view.h"
#include "dect2/common/incognito.h"
#include "gfx/gfx.h"
#include "panels/gallery.h"
#include "platform/platform.h"
#include "dect2/goes/goes_proto.h"
#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <mutex>

namespace productview {

namespace goes = dect2::goes;

namespace {

const char* const kFilters[] = {"All products", "Images", "Text"};

double nowSec() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

bool writeFile(const std::string& path, const uint8_t* d, size_t n) {
    dect2::SaveStream o(std::filesystem::path(reinterpret_cast<const char8_t*>(path.c_str())), std::ios::binary);
    if (!o) return false;
    o.write((const char*)d, (std::streamsize)n);
    return (bool)o;
}

std::string productDir(const std::string& folder) {
    const std::string dir = plat::dataDir() + "/" + folder;
    std::error_code ec;
    std::filesystem::create_directories(std::filesystem::path(reinterpret_cast<const char8_t*>(dir.c_str())), ec);
    return dir;
}

// the annotation as a file name, its extension replaced by `ext`
std::string fileName(const Product& p, const std::string& folder, const char* ext) {
    std::string n = p.name;
    for (char& c : n) if (c == '/' || c == '\\' || c == ':' || c == ' ' || c == '*' || c == '?' || c == '"' || c == '<' || c == '>' || c == '|') c = '_';
    const size_t dot = n.rfind('.');
    if (dot != std::string::npos && dot + 6 >= n.size()) n.resize(dot);
    if (n.empty()) n = folder + "-" + std::to_string(p.id);
    return n + ext;
}

} // namespace

void View::loadSettings() {
    autoSave_ = plat::prefs().getB((src_.key + "AutoSave").c_str(), true);
    filter_ = std::clamp((int)plat::prefs().getI((src_.key + "Filter").c_str(), 0), 0, 2);
}

std::string View::widgetId(const char* part) const { return "##" + src_.widgetPrefix + part; }

bool View::isImage(const Product& p) const {
    if (p.w > 0) return true;
    return src_.noaaFiles && p.hdr.hasImage && (p.hdr.noaaCompression == 2 || p.hdr.noaaCompression == 5);   // JPEG, GIF
}

bool View::isText(const Product& p) const {
    if (isImage(p)) return false;
    return !p.text.empty() || p.kind == goes::KAdmin || p.kind == goes::KText || (src_.noaaFiles && p.kind == goes::KEmwin);
}

bool View::passes(const Product& p) const { return filter_ == 0 || (filter_ == 1 ? isImage(p) : isText(p)); }

std::shared_ptr<Product> View::selected(const Products& products) const {
    if (follow_) {
        for (const auto& p : products) if (isImage(*p) && passes(*p)) return p;
        for (const auto& p : products) if (passes(*p)) return p;
        return nullptr;
    }
    for (const auto& p : products) if (p->id == selId_) return p;
    return nullptr;
}

bool View::saveProduct(const Product& p, std::string& where) {
    const std::string dir = productDir(src_.folder);
    std::lock_guard<std::mutex> lk(p.mu);
    if (p.w > 0 && p.h > 0) {
        std::vector<uint32_t> px(p.pix.size());
        for (size_t i = 0; i < px.size(); i++) { const uint32_t v = p.pix[i]; px[i] = 0xFF000000u | v << 16 | v << 8 | v; }
        where = dir + "/" + fileName(p, src_.folder, ".png");
        return gfx::writePng(where.c_str(), reinterpret_cast<const uint8_t*>(px.data()), p.w, p.h);
    }
    if (p.data.empty()) return false;
    const char* ext = ".bin";
    const int c = p.hdr.hasNoaa ? p.hdr.noaaCompression : 0;
    if (c == 2) ext = ".jpg"; else if (c == 5) ext = ".gif"; else if (c == 10 || (p.data.size() > 2 && p.data[0] == 'P' && p.data[1] == 'K')) ext = ".zip";
    else if (!p.text.empty()) ext = ".txt";
    where = dir + "/" + fileName(p, src_.folder, ext);
    bool ok = writeFile(where, p.data.data(), p.data.size());
    if (ok && !p.innerName.empty() && !p.text.empty()) {
        std::string inner = p.innerName;
        for (char& ch : inner) if (ch == '/' || ch == '\\' || ch == ':') ch = '_';
        ok = writeFile(dir + "/" + inner, reinterpret_cast<const uint8_t*>(p.text.data()), p.text.size());
    }
    return ok;
}

void View::saveNew(const Products& products) {
    if (!autoSave_) return;
    for (const auto& p : products) {
        if (saved_.count(p->id)) continue;
        bool done;
        { std::lock_guard<std::mutex> lk(p->mu); done = p->complete; }
        if (!done) continue;
        saved_.insert(p->id);
        std::string where;
        if (saveProduct(*p, where)) msg = "saved " + where;
    }
}

void View::upload(const Product& p) {
    const double now = nowSec();
    const bool same = p.id == texId_;
    uint64_t ver;
    { std::lock_guard<std::mutex> lk(p.mu); ver = p.version; }
    if (same && (ver == texVersion_ || (now - texTime_ < 0.5 && tex_))) return;
    if (same && texFailed_) return;
    if (!gGfx) return;
    texTime_ = now; texVersion_ = ver; texFailed_ = false;
    if (!same) { delete tex_; tex_ = nullptr; texId_ = p.id; texW_ = texH_ = 0; }
    std::vector<uint32_t> px;
    int w = 0, h = 0, step = 1;
    {
        std::lock_guard<std::mutex> lk(p.mu);
        if (p.w > 0 && p.h > 0) {
            // a picture that is still arriving (S-VISSR grows a line at a time over 25 minutes): only the lines received so far
            int last = p.h;
            if (src_.cropToReceived && !p.complete && p.rowsDone > 0) {
                last = 0;
                for (int y = p.h - 1; y >= 0; y--) if (p.rowDone[(size_t)y]) { last = y + 1; break; }
                last = std::min(p.h, std::max(last, 8));
            }
            step = std::max(1, (std::max(p.w, last) + 4095) / 4096);
            w = p.w / step; h = last / step;
            if (src_.cropToReceived && h < 1) h = 1;
            px.resize((size_t)w * h);
            for (int y = 0; y < h; y++) {
                const uint8_t* r = p.pix.data() + (size_t)y * step * p.w;
                for (int x = 0; x < w; x++) { const uint32_t v = r[(size_t)x * step]; px[(size_t)y * w + x] = 0xFF000000u | v << 16 | v << 8 | v; }
            }
        } else if (p.complete && !p.data.empty()) {
            const std::string path = plat::cacheDir() + "/" + src_.key + "_" + std::to_string(p.id) + ".img";
            if (!writeFile(path, p.data.data(), p.data.size()) || !plat::decodeImage(path, w, h, px) || w <= 0 || h <= 0 || w > 8192 || h > 8192) { texFailed_ = true; return; }
        } else return;
    }
    if (!tex_ || texW_ != w || texH_ != h) { delete tex_; tex_ = gGfx->createImage(w, h, 0xFF000000u); texW_ = w; texH_ = h; }
    if (tex_) tex_->update(0, 0, w, h, px.data());
}

void View::show(App& a, const Product& p, void (*aboveText)(const std::string&)) {
    int rows, h, segs, segsT;
    bool complete, errors;
    uint64_t bytes;
    {
        std::lock_guard<std::mutex> lk(p.mu);
        rows = p.rowsDone; h = p.h; segs = p.segsDone; segsT = p.segsTotal; complete = p.complete; errors = p.errors; bytes = p.bytes;
    }
    ImGui::PushTextWrapPos(0);
    ImGui::PushFont(a.mono, 0); ImGui::TextUnformatted(p.name.c_str()); ImGui::PopFont();
    char info[256];
    if (p.w > 0) snprintf(info, sizeof info, "%s, %d x %d, %d bits, %s, %d of %d lines, segment %d of %d%s%s", goes::kindName(p.kind), p.w, h, p.hdr.bpp,
                          goes::compressionName(p.hdr), rows, h, segs, segsT, complete ? "" : ", receiving", errors ? ", with errors" : "");
    else snprintf(info, sizeof info, "%s, %s, %llu bytes, VC %d%s%s", goes::kindName(p.kind), goes::compressionName(p.hdr), (unsigned long long)bytes, p.vcid,
                  complete ? "" : ", receiving", errors ? ", with errors" : "");
    ImGui::TextDisabled("%s", tr(info));
    ImGui::PopTextWrapPos();
    if (isImage(p)) {
        upload(p);
        if (!tex_ || texId_ != p.id) { ImGui::TextDisabled("%s", texFailed_ ? "this picture could not be decoded here (it is saved as it came)" : "waiting for the picture"); return; }
        ImGui::BeginChild(widgetId("pic").c_str(), ImVec2(0, 0), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar);
        const ImVec2 av = ImGui::GetContentRegionAvail();
        const float z = std::max(0.05f, std::min(av.x / texW_, std::max(av.y, 100.f) / texH_));
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddImage(tex_->texture(), p0, ImVec2(p0.x + texW_ * z, p0.y + texH_ * z));
        ImGui::Dummy(ImVec2(texW_ * z, texH_ * z));
        ImGui::EndChild();
        return;
    }
    std::string txt;
    { std::lock_guard<std::mutex> lk(p.mu); txt = p.text; if (!p.innerName.empty()) txt = p.innerName + ":\n" + txt; }
    if (txt.empty()) { ImGui::TextDisabled("%s", complete ? "no text in this product (it can still be saved)" : "receiving"); return; }
    for (char& c : txt) if (c == '\r') c = ' '; else if ((unsigned char)c < 32 && c != '\n' && c != '\t') c = '.';
    if (aboveText) aboveText(txt);
    ImGui::BeginChild(widgetId("txt").c_str(), ImVec2(0, 0), ImGuiChildFlags_Borders);
    ImGui::PushFont(a.mono, 0); ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(tr(txt.c_str())); ImGui::PopTextWrapPos(); ImGui::PopFont();
    ImGui::EndChild();
}

std::shared_ptr<Product> View::toolbar(const Products& products, bool on) {
    ImGui::SetNextItemWidth(std::min(150 * gUi, ImGui::GetContentRegionAvail().x));
    if (ImGui::Combo(widgetId("f").c_str(), &filter_, kFilters, 3)) { plat::prefs().setI((src_.key + "Filter").c_str(), filter_); plat::prefs().flush(); }
    flowNext(8 * gUi);
    ImGui::Checkbox(tr("Newest"), &follow_);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Show the newest image as it arrives (choosing a product in the list turns this off)"));
    flowNext(8 * gUi);
    auto sel = on ? selected(products) : nullptr;
    if (ImGui::Button(tr("Save")) && sel) { std::string where; msg = saveProduct(*sel, where) ? "saved " + where : "nothing to save yet"; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(src_.saveTip));
    flowNext(5 * gUi);
    if (ImGui::Checkbox(tr("Save automatically"), &autoSave_)) { plat::prefs().setB((src_.key + "AutoSave").c_str(), autoSave_); plat::prefs().flush(); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(src_.autoSaveTip));
    flowNext(5 * gUi);
    return sel;
}

bool View::toolbarEnd() {
    const bool clear = ImGui::Button(tr("Clear"));
    if (clear) {
        msg.clear();
        selId_ = 0;
        follow_ = true;
    }
    flowEnd();
    if (!msg.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", msg.c_str()); ImGui::PopTextWrapPos(); }
    return clear;
}

void View::list(const Products& products) {
    if (products.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled(tr("no products yet")); ImGui::PopTextWrapPos(); return; }
    if (!ImGui::BeginTable(widgetId("l").c_str(), 3, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollY)) return;
    ImGui::TableSetupColumn(tr("Product"), ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn(tr("Kind"));
    ImGui::TableSetupColumn(tr("Done"));
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableHeadersRow();
    const auto cur = selected(products);
    for (const auto& p : products) {
        if (!passes(*p)) continue;
        int rows, h; bool complete, errors; uint64_t bytes;
        { std::lock_guard<std::mutex> lk(p->mu); rows = p->rowsDone; h = p->h; complete = p->complete; errors = p->errors; bytes = p->bytes; }
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::PushID((int)p->id);
        if (ImGui::Selectable(p->name.c_str(), cur && cur->id == p->id, ImGuiSelectableFlags_SpanAllColumns)) { selId_ = p->id; follow_ = false; }
        if (ImGui::IsItemHovered()) {
            if (src_.noaaFiles) ImGui::SetTooltip(tr("%s\nvirtual channel %d, APID %d, %s"), p->name.c_str(), p->vcid, p->apid, goes::compressionName(p->hdr));
            else ImGui::SetTooltip(tr("%s\nvirtual channel %d, APID %d"), p->name.c_str(), p->vcid, p->apid);
        }
        ImGui::PopID();
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s", goes::kindName(p->kind));
        ImGui::TableNextColumn();
        if (p->w > 0 && h > 0) ImGui::TextDisabled("%d%%%s", rows * 100 / h, errors ? " !" : "");
        else ImGui::TextDisabled("%s", complete ? (errors ? "errors" : (bytes >= 10240 ? (std::to_string(bytes / 1024) + " kB").c_str() : (std::to_string(bytes) + " B").c_str())) : "...");
    }
    ImGui::EndTable();
}

void View::publishNew(const Products& products) {
    for (const auto& p : products) {
        if (published_.count(p->id)) continue;
        bool fin;
        { std::lock_guard<std::mutex> lk(p->mu); fin = p->complete; }
        if (!fin) continue;
        published_.insert(p->id);
        gallery::Meta m;
        m.detail = p->name;
        std::lock_guard<std::mutex> lk(p->mu);
        const std::string key = src_.folder + "-" + std::to_string((long long)time(nullptr)) + "-" + std::to_string(p->id);
        if (p->w > 0 && p->h > 0 && p->pix.size() >= (size_t)p->w * p->h) gallery::publishGray(key, src_.galleryName, (double)time(nullptr), p->w, p->h, p->pix.data(), m);
        else if (src_.noaaFiles && p->hdr.hasNoaa && (p->hdr.noaaCompression == 2 || p->hdr.noaaCompression == 5)) gallery::publishFile(key, src_.galleryName, (double)time(nullptr), p->data, m);
    }
}

} // namespace productview
