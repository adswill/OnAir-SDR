// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/incognito.h"
#include "../ui/typography.h"
#include "app.h"
#include "dect2/common/diag.h"
#include "dect2/common/png.h"
#include "wefax_gallery.h"
#include "wefax_chart_edit.h"
#include "platform/platform.h"
#include "dect2/marine/wefax_archive.h"
#include "dect2/marine/wefax_rotate.h"
#include "dect2/marine/wefax_phase.h"
#include "dect2/marine/marine_wefax_stations.h"
#include "dect2/engine/updater.h"
#include <algorithm>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <sstream>
#include "ui/kit/kit.h"

namespace fs = std::filesystem;
using namespace dect2;

namespace wefaxgal {
namespace {

fs::path P(const std::string& utf8) { return fs::path(reinterpret_cast<const char8_t*>(utf8.c_str())); }
std::string U(const fs::path& p) { const auto s = p.u8string(); return std::string(s.begin(), s.end()); }

struct Thumb { std::unique_ptr<gfx::Image> img; int w = 0, h = 0; bool failed = false; };

// Keep the last displaced inode until the next edit or exit. Writers that
// already had it open can still finish. Never unlink a changed recovery file.
struct PreviousChart {
    fs::path path;
    std::string bytes;
    void release();
    ~PreviousChart() { release(); }
};

struct G {
    bool loaded = false;
    bool dirty = true;
    std::vector<WefaxArchiveEntry> entries;
    std::map<std::string, WefaxArchiveMeta> meta;
    std::map<std::string, Thumb> thumbs;
    int sort = 0;
    char query[64] = "";
    bool starredOnly = false;
    std::string sel;                          // base of the chart in the large view, "" = grid
    std::unique_ptr<gfx::Image> big; int bigW = 0, bigH = 0; std::string bigBase;
    std::vector<uint8_t> bigGrey;             // empty when the preview is not editable
    std::string bigFileBytes, bigDir;         // original PNG including any ancillary chunks
    PreviousChart previous;
    std::string undoAfterFileBytes;
    std::string undoBase, undoDir;
    bool realignOn = false;                   // manual clock-slip realignment editor active (#390)
    int realignRow = 0;                       // first row (0..bigH-1) affected by the shift
    int realignShift = 0;                     // horizontal pixel shift applied from realignRow downward
    bool realignDragging = false;
    float realignLastX = 0.f;                 // mouse X on previous frame (avoids pre-click jump and keeps release-frame delta)
    float realignDragAccum = 0.f;             // fractional drag accumulation in image pixels (immune to mid-drag zoom)
    int realignDragBaseShift = 0;
    float zoom = 0; ImVec2 pan{0, 0};         // zoom 0 = fit
    std::vector<std::string> trashed;         // bases moved to .trash by the last delete (the undo)
    std::string msg;
};
G g;

bool enabled() { return plat::prefs().getB("wefaxAutosave", true); }
long budgetMb() { return plat::prefs().getI("wefaxBudgetMb", 500); }
std::string folder() {
    const std::string d = plat::prefs().getS("wefaxDir", "");
    return d.empty() ? plat::dataDir() + "/wefax" : d;
}
void ensureFolder() { std::error_code ec; fs::create_directories(P(folder()), ec); }

bool readFile(const fs::path& p, std::string& out) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    // Require a complete read before using a file as an undo snapshot.
    f.seekg(0, std::ios::end);
    const auto size = f.tellg();
    if (size <= 0 || size > 128 * 1024 * 1024) return false;
    f.seekg(0);
    out.resize(static_cast<size_t>(size));
    if (!f.read(out.data(), size) || f.peek() != EOF || f.bad()) return false;
    return true;
}
bool writeFile(const fs::path& p, const std::string& s) {
    dect2::SaveStream f(p, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f << s;
    f.close();
    return (bool)f;
}

void scan() {
    g.entries.clear(); g.meta.clear(); g.dirty = false;
    std::error_code ec;
    const fs::path dir = P(folder());
    if (!fs::is_directory(dir, ec)) return;
    for (const auto& de : fs::directory_iterator(dir, ec)) {
        if (!de.is_regular_file(ec) || de.path().extension() != ".json") continue;
        const std::string base = U(de.path().stem());
        if (base.rfind("wefax_", 0) != 0) continue;
        std::string js;
        if (!readFile(de.path(), js)) continue;
        WefaxArchiveMeta m;
        if (!wefaxMetaFromJson(js, m)) continue;
        const fs::path png = dir / P(base + ".png");
        if (!fs::exists(png, ec)) continue;
        WefaxArchiveEntry e;
        e.base = base; e.startUtc = m.startUtc; e.dialKhz = m.dialKhz; e.station = m.station; e.starred = m.starred;
        e.bytes = (long long)fs::file_size(png, ec) + (long long)js.size();
        g.entries.push_back(e);
        g.meta[base] = m;
    }
}

void writeMeta(const std::string& base) {
    auto it = g.meta.find(base);
    if (it != g.meta.end()) writeFile(P(folder()) / P(base + ".json"), wefaxMetaToJson(it->second));
}

void PreviousChart::release() {
    if (!path.empty()) {
        std::string current;
#if defined(__linux__) && defined(F_SETLEASE) && defined(F_SETSIG)
        if (!wefaxgal::noPendingWriter(path)) path.clear();
#elif defined(__linux__)
        path.clear();   // cannot check for a pending writer on this build
#endif
        if (!path.empty() && readFile(path, current) && current == bytes) {
            std::error_code ec;
            dect2::saveRemove(path, ec);
            dect2::saveRemove(path.parent_path(), ec);
        }
        path.clear();
    }
    std::string().swap(bytes);
}

void clearUndo() {
    g.undoBase.clear(); g.undoDir.clear(); g.previous.release(); std::string().swap(g.undoAfterFileBytes);
}
void invalidateUndoIf(const std::string& base) {
    if (g.undoBase == base && g.undoDir == folder()) clearUndo();
}

void removeBase(const std::string& base) {
    invalidateUndoIf(base);
    std::error_code ec;
    const fs::path d = P(folder());
    dect2::saveRemove(d / P(base + ".png"), ec);
    dect2::saveRemove(d / P(base + ".json"), ec);
}

void cleanup() {
    scan();
    for (size_t i : wefaxCleanupPlan(g.entries, budgetMb() * 1024LL * 1024LL)) removeBase(g.entries[i].base);
    g.dirty = true;
}

bool writeGreyPng(const fs::path& path, const FaxImage& im) {
    std::vector<uint8_t> rgba((size_t)im.width * im.height * 4);
    for (size_t i = 0; i < (size_t)im.width * im.height && i < im.pix.size(); i++) {
        rgba[i * 4] = rgba[i * 4 + 1] = rgba[i * 4 + 2] = im.pix[i]; rgba[i * 4 + 3] = 255;
    }
    return gfx::writePng(U(path).c_str(), rgba.data(), im.width, im.height);
}

void emptyTrash() {
    std::error_code ec;
    dect2::saveRemoveAll(P(folder()) / ".trash", ec);
    g.trashed.clear();
}

bool moveBase(const std::string& base, const fs::path& from, const fs::path& to) {
    std::error_code ec;
    fs::create_directories(to, ec);
    bool ok = true;
    for (const char* ext : {".png", ".json"}) {
        dect2::saveRename(from / P(base + ext), to / P(base + ext), ec);
        if (ec) ok = false;
    }
    return ok;
}

void clearPreview() {
    g.big.reset(); g.bigBase.clear(); g.bigW = g.bigH = 0;
    std::vector<uint8_t>().swap(g.bigGrey);
    std::string().swap(g.bigFileBytes);
    g.realignOn = g.realignDragging = false;
    g.realignRow = g.realignShift = 0;
}

// Decode exactly the bytes that Apply will compare and Undo can restore. The core
// PNG decoder limits the total pixel count, including for tall weather charts.
bool decodeChart(const std::string& raw, int& w, int& h, std::vector<uint32_t>& px) {
    std::vector<uint8_t> bytes;
    return decodePng(reinterpret_cast<const uint8_t*>(raw.data()), raw.size(), w, h, bytes)
        && wefaxgal::chartPixels(w, h, bytes, px);
}

void loadBig(const std::string& base) {
    clearPreview();
    g.bigBase = base; g.bigDir = folder();
    std::string raw;
    if (!gGfx || !readFile(P(g.bigDir) / P(base + ".png"), raw)) return;
    int w = 0, h = 0; std::vector<uint32_t> px;
    if (!decodeChart(raw, w, h, px)) return;
    g.big.reset(gGfx->createImage(w, h, 0xFF000000u));
    if (!g.big) return;
    g.big->update(0, 0, w, h, px.data());
    g.bigW = w; g.bigH = h;
    if (raw.size() < 26 || raw[24] != 8) return;
    std::vector<uint8_t> grey(px.size());
    for (size_t i = 0; i < px.size(); i++) {
        const uint32_t r = px[i] & 0xffu;
        if (px[i] != (0xff000000u | (r << 16) | (r << 8) | r)) return;
        grey[i] = (uint8_t)r;
    }
    g.bigFileBytes = std::move(raw);
    g.bigGrey = std::move(grey);
}

void changedOnDisk(const std::string& base) {
    invalidateUndoIf(base);
    g.thumbs.erase(base);
    clearPreview();
    g.dirty = true;
    g.msg = tr("The picture changed on disk. Reloading without overwriting it.");
}

bool readyToEdit(const StagedChart& stage) {
    if (!stage.file.empty()) return true;
    g.msg = incognito::maySave() ? tr("Chart busy or folder not writable. Try again.") : tr("Recording and saving are off in incognito.");
    return false;
}

bool replaceChart(StagedChart& stage, const fs::path& png, std::string& expected, const std::string& base) {
    std::string current;
    if (!readFile(png, current)) { g.msg = tr("Could not read the picture. Try again."); return false; }
    if (current != expected) { changedOnDisk(base); return false; }
    fs::path previous;
    if (!stage.exchange(png, previous)) {
        g.msg = tr("Could not replace the picture.");
        std::error_code ec;
        if (!previous.empty() && fs::exists(previous, ec)) g.msg += " " + U(previous);
        return false;
    }
    if (!previous.empty()) {
        if (!readFile(previous, current) || current != expected) {
            changedOnDisk(base);
            g.msg = std::string(tr("Concurrent change. Previous file kept at")) + " " + U(previous);
            return false;
        }
    }
    g.previous.release();
    g.previous.path = std::move(previous);
    g.previous.bytes = std::move(expected);
    g.thumbs.erase(base);
    g.bigBase.clear();
    g.dirty = true;
    return true;
}

void realignSaved(const std::string& base, int startRow, int shift) {
    const std::string dir = folder();
    if (g.bigBase != base || g.bigDir != dir) { changedOnDisk(base); return; }
    if (g.bigGrey.empty()) { g.msg = tr("Only opaque 8-bit greyscale charts can be realigned."); return; }
    const int w = g.bigW, h = g.bigH;
    startRow = std::clamp(startRow, 0, h - 1);
    shift = std::clamp(shift, -(w / 2), w / 2);
    if (wefaxPhaseWrap(shift, w) == 0) return;
    StagedChart stage(P(dir));
    if (!readyToEdit(stage)) return;
    FaxImage o; o.width = w; o.height = h;
    wefaxPhaseShiftFromRow(g.bigGrey.data(), w, h, startRow, shift, o.pix);
    std::string written;
    if (!writeGreyPng(stage.file, o) || !readFile(stage.file, written)) {
        g.msg = tr("Could not save the preview. Try again.");
        return;
    }
    if (!replaceChart(stage, P(dir) / P(base + ".png"), g.bigFileBytes, base)) return;
    g.undoBase = base; g.undoDir = dir;
    g.undoAfterFileBytes = std::move(written);
    g.msg = tr("Chart realigned.");
}

void undoRealignSaved(const std::string& base) {
    const std::string dir = folder();
    if (g.undoBase != base || g.undoDir != dir || g.previous.bytes.empty() || g.undoAfterFileBytes.empty()) return;
    StagedChart stage(P(dir));
    if (!readyToEdit(stage)) return;
    if (!writeFile(stage.file, g.previous.bytes)) { g.msg = tr("Could not restore the picture. Try again."); return; }
    if (!replaceChart(stage, P(dir) / P(base + ".png"), g.undoAfterFileBytes, base)) return;
    g.undoBase.clear(); g.undoDir.clear();
    g.msg = tr("Realignment undone.");
}

void makeThumb(const std::string& base) {
    Thumb& t = g.thumbs[base];
    int w = 0, h = 0; std::vector<uint32_t> px;
    std::string raw;
    if (!gGfx || !readFile(P(folder()) / P(base + ".png"), raw) || !decodeChart(raw, w, h, px)) { t.failed = true; return; }
    std::vector<uint8_t> grey(px.size());
    for (size_t i = 0; i < px.size(); i++) grey[i] = (uint8_t)(px[i] & 0xFF);
    int tw, th; wefaxThumbSize(w, h, 200, tw, th);
    std::vector<uint8_t> out; wefaxThumbnail(grey.data(), w, h, tw, th, out);
    std::vector<uint32_t> rgba(out.size());
    for (size_t i = 0; i < out.size(); i++) rgba[i] = 0xFF000000u | (out[i] << 16) | (out[i] << 8) | out[i];
    t.img.reset(gGfx->createImage(tw, th, 0xFF000000u));
    if (!t.img) { t.failed = true; return; }
    t.img->update(0, 0, tw, th, rgba.data());
    t.w = tw; t.h = th;
}

// Turns a saved chart on disk by `turns` quarter turns clockwise: the PNG is rewritten, the side-car gets the new size, the thumbnail goes
void rotateSaved(const std::string& base, int turns) {
    StagedChart stage(P(folder()));
    if (!readyToEdit(stage)) return;
    int w = 0, h = 0; std::vector<uint32_t> px;
    const fs::path png = P(folder()) / P(base + ".png");
    std::string raw;
    if (!readFile(png, raw) || !decodeChart(raw, w, h, px)) { DIAG(201001, "The saved weather fax picture %s could not be read for rotating, so it was left as it is.", base.c_str()); g.msg = "could not read the picture"; return; }
    FaxImage grey;
    grey.pix.resize(px.size());
    for (size_t i = 0; i < px.size(); i++) grey.pix[i] = (uint8_t)(px[i] & 0xFF);
    FaxImage o;
    wefaxRotate(grey.pix.data(), w, h, turns, o.pix, o.width, o.height);
    const auto& tmp = stage.file;
    if (!writeGreyPng(tmp, o)) { DIAG(198735, "Writing the rotated weather fax picture %s failed (the disk may be full), so the picture was not rotated.", base.c_str()); g.msg = "could not write the rotated picture"; return; }
    std::error_code ec;
    if (!stage.prepare(png)) { g.msg = tr("Could not replace the picture."); return; }
    dect2::saveRename(tmp, png, ec);
    if (ec) { DIAG(387132, "Replacing the weather fax picture %s with its rotated copy failed, so the picture was not rotated.", base.c_str()); dect2::saveRemove(tmp, ec); g.msg = "could not replace the picture"; return; }
    auto mi = g.meta.find(base);
    if (mi != g.meta.end()) { mi->second.width = o.width; mi->second.height = o.height; writeMeta(base); }
    invalidateUndoIf(base);
    g.thumbs.erase(base);
    g.bigBase.clear();                  // reloaded by the big view
    g.msg = "rotated";
    g.dirty = true;
}

// Phases a saved chart: every line moves `shift` pixels to the right (circular); `automatic` searches the black margin bar instead.
// The PNG is rewritten, so a wrong step is undone by the opposite shift.
void phaseSaved(const std::string& base, int shift, bool automatic) {
    StagedChart stage(P(folder()));
    if (!readyToEdit(stage)) return;
    int w = 0, h = 0; std::vector<uint32_t> px;
    const fs::path png = P(folder()) / P(base + ".png");
    std::string raw;
    if (!readFile(png, raw) || !decodeChart(raw, w, h, px)) { g.msg = "could not read the picture"; return; }
    std::vector<uint8_t> grey(px.size());
    for (size_t i = 0; i < px.size(); i++) grey[i] = (uint8_t)(px[i] & 0xFF);
    if (automatic) shift = wefaxPhaseAuto(grey.data(), w, h);
    if (wefaxPhaseWrap(shift, w) == 0) { g.msg = automatic ? "no black bar found" : ""; return; }
    FaxImage o; o.width = w; o.height = h;
    wefaxPhaseShift(grey.data(), w, h, shift, o.pix);
    const auto& tmp = stage.file;
    if (!writeGreyPng(tmp, o)) { g.msg = "could not write the phased picture"; return; }
    std::error_code ec;
    if (!stage.prepare(png)) { g.msg = tr("Could not replace the picture."); return; }
    dect2::saveRename(tmp, png, ec);
    if (ec) { dect2::saveRemove(tmp, ec); g.msg = "could not replace the picture"; return; }
    invalidateUndoIf(base);
    g.thumbs.erase(base);
    g.bigBase.clear();                  // reloaded by the big view
    g.msg = "phased";
    g.dirty = true;
}

std::string when(long long t) {
    char b[40]; const time_t tt = (time_t)t; struct tm tmv;
#ifdef _WIN32
    gmtime_s(&tmv, &tt);
#else
    gmtime_r(&tt, &tmv);
#endif
    strftime(b, sizeof b, "%Y-%m-%d %H:%M UTC", &tmv);
    return b;
}

void bigView(App&) {
    const auto mi = g.meta.find(g.sel);
    if (mi == g.meta.end()) { clearPreview(); g.sel.clear(); return; }
    WefaxArchiveMeta& m = mi->second;
    if (g.bigBase != g.sel || g.bigDir != folder()) { loadBig(g.sel); g.zoom = 0; g.pan = ImVec2(0, 0); }
    if (ImGui::SmallButton(tr("< Back"))) { g.sel.clear(); clearPreview(); return; }
    ImGui::SameLine();
    if (ImGui::SmallButton(m.starred ? "Unstar" : "Star")) { m.starred = !m.starred; writeMeta(g.sel); g.dirty = true; }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Delete"))) {
        emptyTrash();
        if (moveBase(g.sel, P(folder()), P(folder()) / ".trash")) { invalidateUndoIf(g.sel); g.trashed = {g.sel}; g.msg = "deleted, Undo brings it back"; }
        g.sel.clear(); clearPreview(); g.dirty = true;
        return;
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Export PNG"))) {
        const std::string out = plat::saveFileDialog((g.sel + ".png").c_str());
        if (!out.empty()) {
            std::error_code ec;
            dect2::saveCopyFile(P(folder()) / P(g.sel + ".png"), P(out), fs::copy_options::overwrite_existing, ec);
            g.msg = ec ? "could not write " + out : "saved " + out;
        }
    }
    ImGui::SameLine();
    ImGui::BeginDisabled(g.realignOn);
    if (ImGui::SmallButton(tr("Rotate right"))) { ImGui::EndDisabled(); rotateSaved(g.sel, 1); return; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Turn this saved chart 90 degrees clockwise. The PNG on disk is rewritten."));
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("left"))) { ImGui::EndDisabled(); rotateSaved(g.sel, 3); return; }
    ImGui::SameLine();
    if (ImGui::SmallButton("180")) { ImGui::EndDisabled(); rotateSaved(g.sel, 2); return; }
    ImGui::SameLine();
    {   // hand phasing of the saved picture: the slider shows the step, it is applied when you let go (the PNG is rewritten)
        static int step = 0; static std::string stepFor;
        if (stepFor != g.sel) { step = 0; stepFor = g.sel; }
        const int pw = g.bigW > 1 ? g.bigW : 2;
        ImGui::TextDisabled(tr("Phase"));
        ImGui::SameLine();
        if (ImGui::SmallButton("-##gph-")) { ImGui::EndDisabled(); phaseSaved(g.sel, -1, false); return; }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160 * gUi);
        ImGui::SliderInt("##gphase", &step, -(pw / 2), pw / 2, "%d px");
        if (ImGui::IsItemDeactivatedAfterEdit()) { ImGui::EndDisabled(); const int s = step; step = 0; phaseSaved(g.sel, s, false); return; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Slide every line of this saved chart sideways (wrapping round), for a chart whose black margin bar is in the middle. Applied when you let go; the PNG on disk is rewritten, the opposite shift undoes it."));
        ImGui::SameLine();
        if (ImGui::SmallButton("+##gph+")) { ImGui::EndDisabled(); phaseSaved(g.sel, 1, false); return; }
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Auto##gpha"))) { ImGui::EndDisabled(); phaseSaved(g.sel, 0, true); return; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Finds the darkest vertical bar and moves it to the left edge."));
    }
    ImGui::EndDisabled();
    const auto btnW = [](const char* label) { return ImGui::CalcTextSize(label).x + 2.f * ImGui::GetStyle().FramePadding.x; };
    const char* realignLbl = g.realignOn ? tr("Cancel realign") : tr("Realign slip");
    sameLineIf(btnW(realignLbl));
    ImGui::BeginDisabled(g.bigGrey.empty());
    if (ImGui::SmallButton(realignLbl)) {
        g.realignOn = !g.realignOn;
        g.realignShift = 0;
        g.realignDragging = false;
        if (g.realignOn && g.bigH > 0) g.realignRow = std::clamp(g.realignRow, 0, g.bigH - 1);
    }
    ImGui::EndDisabled();
    if (g.bigGrey.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Only opaque 8-bit greyscale charts can be realigned."));
    else if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Drag sideways from the first slipped row. Apply rewrites the PNG without extra metadata. Undo restores the original file."));
    if (g.undoBase == g.sel && g.undoDir == folder() && !g.previous.bytes.empty()) {
        sameLineIf(btnW(tr("Undo realign")));
        if (ImGui::SmallButton(tr("Undo realign"))) { undoRealignSaved(g.sel); return; }
    }
    sameLineIf(btnW(tr("Copy path")));
    if (ImGui::SmallButton(tr("Copy path"))) ImGui::SetClipboardText(U(P(folder()) / P(g.sel + ".png")).c_str());
    sameLineIf(btnW(tr("fit")));
    if (ImGui::SmallButton(tr("fit"))) { g.zoom = 0; g.pan = ImVec2(0, 0); }
    sameLineIf(btnW("1:1"));
    if (ImGui::SmallButton("1:1")) g.zoom = 1;
    if (g.realignOn && g.bigW > 1 && g.bigH > 0) {
        const int pw = g.bigW;
        g.realignRow = std::clamp(g.realignRow, 0, g.bigH - 1);
        g.realignShift = std::clamp(g.realignShift, -(pw / 2), pw / 2);
        ImGui::TextDisabled("%s", tr("From row"));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(100 * gUi);
        ImGui::SliderInt("##grrow", &g.realignRow, 0, g.bigH - 1, "%d", ImGuiSliderFlags_AlwaysClamp);
        sameLineIf(ImGui::CalcTextSize(tr("Pixel shift")).x + 210 * gUi);
        ImGui::TextDisabled("%s", tr("Pixel shift"));
        ImGui::SameLine();
        if (ImGui::SmallButton("-##grs-")) { g.realignShift = std::max(-(pw / 2), g.realignShift - 1); }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(160 * gUi);
        ImGui::SliderInt("##grshift", &g.realignShift, -(pw / 2), pw / 2, "%d px", ImGuiSliderFlags_AlwaysClamp);
        ImGui::SameLine();
        if (ImGui::SmallButton("+##grs+")) { g.realignShift = std::min(pw / 2, g.realignShift + 1); }
        sameLineIf(btnW(tr("Apply slip")));
        ImGui::BeginDisabled(wefaxPhaseWrap(g.realignShift, pw) == 0);
        const bool applyClick = ImGui::SmallButton(tr("Apply slip"));
        ImGui::EndDisabled();
        if (applyClick) {
            const int row = std::clamp(g.realignRow, 0, g.bigH - 1);
            const int sh = std::clamp(g.realignShift, -(pw / 2), pw / 2);
            realignSaved(g.sel, row, sh);
            return;
        }
        sameLineIf(btnW(tr("Reset slip")));
        if (ImGui::SmallButton(tr("Reset slip"))) { g.realignShift = 0; }
    }
    if (!g.msg.empty()) {
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", g.msg.c_str());
        ImGui::PopTextWrapPos();
    }
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled(tr("%s  %.1f kHz USB  %s  IOC %d  %d lpm  %d x %d  sync %s, SNR %.0f dB  ended: %s"),
                        when(m.startUtc).c_str(), m.dialKhz, m.station.empty() ? "station unknown" : m.station.c_str(), m.ioc, m.lpm, m.width, m.height,
                        m.phasingLines > 0 ? "phased" : "no phasing", m.snrDb, m.endReason.c_str());
    ImGui::PopTextWrapPos();
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    const ImVec2 box = ImGui::GetContentRegionAvail();
    if (box.x < 20 || box.y < 20) return;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + box.x, p0.y + box.y), IM_COL32(18, 19, 21, 255));
    ImGui::InvisibleButton("##wfgbig", box, g.realignOn ? (ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight) : ImGuiButtonFlags_MouseButtonLeft);
    if (!g.big) { dl->AddText(ImVec2(p0.x + 8, p0.y + 8), IM_COL32(150, 154, 158, 255), "could not read the picture"); return; }
    const bool hov = ImGui::IsItemHovered();
    const float fit = std::min(box.x / g.bigW, box.y / g.bigH);
    float z = g.zoom > 0 ? g.zoom : fit;
    if (hov && ImGui::GetIO().MouseWheel != 0) {
        const ImVec2 mp = ImGui::GetIO().MousePos;
        const float nz = std::max(fit * 0.25f, std::min(8.f, z * std::pow(1.15f, ImGui::GetIO().MouseWheel)));
        if (g.zoom <= 0) { g.pan.x = (box.x - g.bigW * z) * 0.5f; g.pan.y = (box.y - g.bigH * z) * 0.5f; }
        g.pan.x = (mp.x - p0.x) - ((mp.x - p0.x) - g.pan.x) * nz / z;
        g.pan.y = (mp.y - p0.y) - ((mp.y - p0.y) - g.pan.y) * nz / z;
        g.zoom = nz; z = nz;
    }
    auto clampPan = [&] {
        const float w = g.bigW * z, h = g.bigH * z;
        if (g.zoom <= 0) g.pan = ImVec2((box.x - w) * 0.5f, (box.y - h) * 0.5f);
        else {
            g.pan.x = w <= box.x ? (box.x - w) * 0.5f : std::min(0.f, std::max(g.pan.x, box.x - w));
            g.pan.y = h <= box.y ? (box.y - h) * 0.5f : std::min(0.f, std::max(g.pan.y, box.y - h));
        }
    };
    clampPan();
    if (g.realignOn) {
        const ImVec2 mp = ImGui::GetIO().MousePos;
        const float imgX0 = p0.x + g.pan.x, imgY0 = p0.y + g.pan.y;
        const float imgX1 = imgX0 + g.bigW * z, imgY1 = imgY0 + g.bigH * z;
        const bool inImage = mp.x >= imgX0 && mp.x <= imgX1 && mp.y >= imgY0 && mp.y <= imgY1;
        bool startedClick = false;
        if (hov && inImage && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const float imgY = (mp.y - imgY0) / std::max(1e-4f, z);
            g.realignRow = std::clamp((int)std::floor(imgY), 0, std::max(0, g.bigH - 1));
            g.realignDragging = true;
            g.realignLastX = mp.x;
            g.realignDragAccum = 0.f;
            g.realignDragBaseShift = std::clamp(g.realignShift, -(g.bigW / 2), g.bigW / 2);
            startedClick = true;
        }
        if (g.realignDragging && !startedClick) {
            const bool down = ImGui::IsMouseDown(ImGuiMouseButton_Left);
            const bool released = ImGui::IsMouseReleased(ImGuiMouseButton_Left);
            if (!ImGui::IsMousePosValid(&mp)) g.realignDragging = false;
            else if (down || released) {
                g.realignDragAccum += (mp.x - g.realignLastX) / std::max(1e-4f, z);
                g.realignLastX = mp.x;
                const float limit = (float)(g.bigW / 2);
                g.realignShift = (int)std::lround(std::clamp(g.realignDragBaseShift + g.realignDragAccum, -limit, limit));
            }
            if (!down) g.realignDragging = false;
        }
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Right)) {
            if (g.zoom <= 0) { g.zoom = z; g.pan = ImVec2((box.x - g.bigW * z) * 0.5f, (box.y - g.bigH * z) * 0.5f); }
            g.pan.x += ImGui::GetIO().MouseDelta.x; g.pan.y += ImGui::GetIO().MouseDelta.y;
            clampPan();
        }
    } else if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
        if (g.zoom <= 0) { g.zoom = z; g.pan = ImVec2((box.x - g.bigW * z) * 0.5f, (box.y - g.bigH * z) * 0.5f); }
        g.pan.x += ImGui::GetIO().MouseDelta.x; g.pan.y += ImGui::GetIO().MouseDelta.y;
        clampPan();
    }
    const float w = g.bigW * z, h = g.bigH * z;
    dl->PushClipRect(p0, ImVec2(p0.x + box.x, p0.y + box.y), true);
    // Split the original texture at the chosen row and wrap point. No 8000-line CPU
    // copy or texture upload on each mouse move, and the preview preserves RGBA.
    const ImVec2 origin(p0.x + g.pan.x, p0.y + g.pan.y), end(origin.x + w, origin.y + h);
    const int shift = g.realignOn ? wefaxPhaseWrap(g.realignShift, g.bigW) : 0;
    if (shift == 0) {
        dl->AddImage(g.big->texture(), origin, end);
    } else {
        const float u = 1.f - (float)shift / g.bigW, v = (float)g.realignRow / g.bigH;
        const float x = origin.x + shift * z, y = origin.y + g.realignRow * z;
        if (g.realignRow > 0)
            dl->AddImage(g.big->texture(), origin, ImVec2(end.x, y), ImVec2(0, 0), ImVec2(1, v));
        dl->AddImage(g.big->texture(), ImVec2(origin.x, y), ImVec2(x, end.y), ImVec2(u, v), ImVec2(1, 1));
        dl->AddImage(g.big->texture(), ImVec2(x, y), end, ImVec2(0, v), ImVec2(u, 1));
    }
    if (g.realignOn && g.bigH > 0) {
        const float lineY = p0.y + g.pan.y + g.realignRow * z;
        dl->AddLine(ImVec2(p0.x + g.pan.x, lineY), ImVec2(p0.x + g.pan.x + w, lineY), ImGui::GetColorU32(ImGuiCol_PlotLines), 2.f);
    }
    dl->PopClipRect();
}

} // namespace

std::string autosave(const Capture& c) {
    if (!enabled() || c.im.width <= 0 || c.im.height < 50 || c.im.pix.size() < (size_t)c.im.width * c.im.height) return "";
    ensureFolder();
    if (g.dirty || !g.loaded) { scan(); g.loaded = true; }
    std::vector<std::string> taken;
    for (const auto& e : g.entries) taken.push_back(e.base);
    const std::string base = wefaxArchiveUniqueBase(wefaxArchiveBase(c.startUtc, c.dialKhz), taken);
    WefaxArchiveMeta m;
    m.dialKhz = c.dialKhz; m.ioc = c.ioc; m.lpm = c.lpm; m.startUtc = c.startUtc; m.stopUtc = c.stopUtc;
    m.width = c.im.width; m.height = c.im.height; m.snrDb = c.snrDb; m.phasingLines = c.phasingLines; m.endReason = c.reason;
    if (const WefaxStation* s = wefaxStationForDial(c.dialKhz)) { m.station = s->name; m.stationId = s->id; }
    const fs::path d = P(folder());
    if (!writeGreyPng(d / P(base + ".png"), c.im)) return "autosave: could not write " + U(d / P(base + ".png"));
    if (!writeFile(d / P(base + ".json"), wefaxMetaToJson(m))) return "autosave: could not write the side-car";
    cleanup();
    g.loaded = true;
    return "autosaved " + base + ".png";
}

void settingsBlock() {
    bool on = enabled();
    if (ImGui::Checkbox(tr("Save every chart automatically"), &on)) plat::prefs().setB("wefaxAutosave", on);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("At the end of each chart (stop tone, signal gone, or a new start tone) a PNG and a small JSON file\n(frequency, IOC, lpm, UTC times, station, sync quality) go into the folder below."));
    ImGui::TextDisabled(tr("Folder")); ImGui::SameLine();
    static char buf[512]; static bool init = false;
    if (!init) { snprintf(buf, sizeof buf, "%s", plat::prefs().getS("wefaxDir", "").c_str()); init = true; }
    ImGui::SetNextItemWidth(260 * gUi);
    if (ImGui::InputTextWithHint("##wfgdir", folder().c_str(), buf, sizeof buf)) { plat::prefs().setS("wefaxDir", buf); clearUndo(); g.dirty = true; g.thumbs.clear(); }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Choose..."))) {
        const std::string d = plat::openFolderDialog();
        if (!d.empty()) { snprintf(buf, sizeof buf, "%s", d.c_str()); plat::prefs().setS("wefaxDir", d); clearUndo(); g.dirty = true; g.thumbs.clear(); }
    }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Default"))) { buf[0] = 0; plat::prefs().setS("wefaxDir", ""); clearUndo(); g.dirty = true; g.thumbs.clear(); }
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Open folder"))) { ensureFolder(); dect2::openUrl(folder()); }
    ImGui::TextDisabled(tr("Disk budget (MB, 0 = no limit)")); ImGui::SameLine();
    int mb = (int)budgetMb();
    ImGui::SetNextItemWidth(90 * gUi);
    if (kit::inputIntDone("##wfgmb", &mb, 0, 2000000000, 0, 0)) plat::prefs().setI("wefaxBudgetMb", std::max(0, mb));
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("When the saved charts exceed this, the oldest are deleted first. Starred charts are never deleted."));
}

void galleryView(App& a) {
    if (!g.loaded) { g.loaded = true; emptyTrash(); g.dirty = true; g.sort = (int)plat::prefs().getI("wefaxSort", 0); }
    if (g.dirty) scan();
    if (!g.sel.empty()) { bigView(a); return; }

    if (typo::collapsingHeader("Autosave settings")) settingsBlock();
    static const char* const sortN[] = {"newest", "oldest", "station", "frequency"};
    ImGui::SetNextItemWidth(110 * gUi);
    if (ImGui::Combo("##wfgsort", &g.sort, sortN, 4)) plat::prefs().setI("wefaxSort", g.sort);
    ImGui::SameLine(); ImGui::SetNextItemWidth(160 * gUi);
    ImGui::InputTextWithHint("##wfgq", tr("search station, frequency, date"), g.query, sizeof g.query);
    ImGui::SameLine(); ImGui::Checkbox(tr("starred"), &g.starredOnly);
    if (!g.trashed.empty()) {
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("Undo delete"))) {
            for (const auto& b : g.trashed) moveBase(b, P(folder()) / ".trash", P(folder()));
            g.trashed.clear(); g.dirty = true; g.msg = "restored";
        }
    }
    if (!g.msg.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", g.msg.c_str()); }
    long long total = 0; for (const auto& e : g.entries) total += e.bytes;
    ImGui::TextDisabled(tr("%zu charts, %.1f MB in %s"), g.entries.size(), total / 1048576.0, folder().c_str());

    const std::vector<size_t> order = wefaxGalleryList(g.entries, (WefaxSort)g.sort, g.query, g.starredOnly);
    if (g.entries.empty()) { ImGui::TextDisabled(tr("No charts yet. Each chart that ends is saved here when autosave is on.")); return; }
    ImGui::BeginChild("##wfggrid", ImVec2(0, 0), false);
    const float cell = 190 * gUi;
    const int cols = std::max(1, (int)(ImGui::GetContentRegionAvail().x / cell));
    int built = 0, col = 0;
    for (size_t oi : order) {
        const WefaxArchiveEntry& e = g.entries[oi];
        ImGui::PushID(e.base.c_str());
        ImGui::BeginGroup();
        auto it = g.thumbs.find(e.base);
        if (it == g.thumbs.end() && built < 2) { makeThumb(e.base); built++; it = g.thumbs.find(e.base); }
        const ImVec2 box(cell - 10 * gUi, 130 * gUi);
        bool clicked = false;
        if (it != g.thumbs.end() && it->second.img) {
            const Thumb& t = it->second;
            const float s = std::min(box.x / t.w, box.y / t.h);
            clicked = ImGui::ImageButton("##t", t.img->texture(), ImVec2(t.w * s, t.h * s));
        } else clicked = ImGui::Button(it != g.thumbs.end() && it->second.failed ? "unreadable" : "loading", box);
        if (clicked) { g.sel = e.base; g.msg.clear(); }
        ImGui::TextUnformatted(((e.starred ? "* " : "") + when(e.startUtc)).c_str());
        ImGui::TextDisabled("%.1f kHz %s", e.dialKhz, e.station.empty() ? "" : e.station.c_str());
        ImGui::EndGroup();
        ImGui::PopID();
        if (++col < cols) ImGui::SameLine(); else col = 0;
    }
    ImGui::EndChild();
}

} // namespace wefaxgal
