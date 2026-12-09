// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DMR Map and Table sub-tabs: the LRRP positions of the radios on the shared slippy map (one badge per radio, its track, a detail card, a
// list of the radios) and a table of every position received with a CSV export.
#include "dmr_map.h"
#include "app.h"
#include "platform/platform.h"
#include "map/my_location.h"
#include "../adsb/adsb_map.h"
#include "dect2/common/incognito.h"
#include "dect2/common/u8file.h"
#include "dect2/dmr/dmr_tel.h"
#include "dect2/geo/maplayers.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr double kStaleSec = 300.0;      // older than this: the radio is greyed, no heading arrow
constexpr double kFadeFrom = 120.0, kFadeTo = 600.0;

struct Radio {
    uint32_t src = 0;
    dect2::MapMarker m;
    dect2::DmrLocation fix;   // its newest fix with a position
    std::string freq;         // where that fix was heard (empty when unknown)
};

struct MapState {
    bool init = false;
    adsbmap::View view;
    char srcBuf[16] = "", tgBuf[16] = "";
    int lastIdx = 0;
    bool unitMph = false;
    bool collapsed = false, savedKnown = false, savedCollapsed = false;
    uint32_t sel = 0; bool haveSel = false;
    bool follow = false;
    bool followReset = true;
    uint32_t followSrc = 0; double followFixT = -1, followT = -1e9;
    int sortMode = 0;   // 0 Src, 1 Newest
    // snapshot hold: the last good locations, so a brief gap in the reports does not blank the map
    std::vector<dect2::DmrLocation> kept; uint64_t keptSeq = 0; bool haveKept = false; double keptAt = 0;
    ImVec2 cardMin{0, 0}, cardMax{0, 0}; bool cardShown = false;
    ImVec2 cardSize{190, 170};
};
MapState S;

const ImVec4 kDim(0.62f, 0.65f, 0.68f, 1);

const int kMinutes[6] = {0, 1, 5, 15, 30, 60};

double wallNow() { return (double)std::time(nullptr); }

void initOnce() {
    if (S.init) return;
    S.init = true;
    receiverLocation(S.view.lat, S.view.lon);
    S.view.zoom = 8;
    S.collapsed = plat::prefs().getB("dmrMapPanel", false);
}

uint32_t parseId(const char* s) {
    if (!s || !*s) return 0;
    unsigned long long v = 0;
    for (const char* p = s; *p; p++) {
        if (*p < '0' || *p > '9') return 0;
        v = v * 10 + (unsigned)(*p - '0');
        if (v > 0xFFFFFFFFull) return 0;
    }
    return (uint32_t)v;
}

bool passes(const dect2::DmrLocation& f, uint32_t srcF, uint32_t tgF, int minutes, double now) {
    if (srcF && f.src != srcF) return false;
    if (tgF && f.dst != tgF) return false;
    if (minutes > 0 && std::max(0.0, now - f.unixSec) > minutes * 60.0) return false;
    return true;
}

ImU32 radioColour(uint32_t src) {
    static const unsigned pal[10] = {0x22D3EE, 0xF59E0B, 0x34D399, 0xA78BFA, 0xFB7185, 0x60A5FA, 0xFACC15, 0xE879F9, 0xF97316, 0x2DD4BF};
    const unsigned c = pal[src % 10];
    return IM_COL32((c >> 16) & 0xFF, (c >> 8) & 0xFF, c & 0xFF, 255);
}

// c blended toward its own luminance by k (1 = full grey); ImGui keeps R in the low byte, read and written the same way
ImU32 mixGrey(ImU32 c, float k) {
    const int r = (int)((c >> IM_COL32_R_SHIFT) & 0xFF), g = (int)((c >> IM_COL32_G_SHIFT) & 0xFF), b = (int)((c >> IM_COL32_B_SHIFT) & 0xFF);
    const int a = (int)((c >> IM_COL32_A_SHIFT) & 0xFF);
    const float L = (299.f * r + 587.f * g + 114.f * b) / 1000.f;
    auto mix = [&](int v) { return (int)std::lround(v + (L - v) * k); };
    return IM_COL32(mix(r), mix(g), mix(b), a);
}

float badgeRadius(int zoom) { return std::clamp(20.f - (15 - zoom) * 5.f, 4.f, 20.f); }

const char* compass(double deg) {
    static const char* n[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
    if (deg < 0) return "-";
    return n[((int)std::lround(deg / 45.0) % 8 + 8) % 8];
}

double speedKmh(const dect2::DmrLocation& f) { return f.hasSpeed ? f.speedMs * 3.6 : 0.0; }
double unitSpeed(double kmh) { return S.unitMph ? kmh * 0.621371 : kmh; }
const char* unitName() { return S.unitMph ? "mph" : "km/h"; }

bool isStale(const Radio& r) { return r.m.ageSec > kStaleSec; }
bool isStopped(const Radio& r) { return !isStale(r) && r.fix.hasSpeed && speedKmh(r.fix) < 1.0; }

std::string idText(uint32_t src) { return src ? std::to_string(src) : std::string("?"); }

std::string clockText(double unixSec) {
    const std::time_t t = (std::time_t)unixSec;
    std::tm tmv{};
#ifdef _WIN32
    localtime_s(&tmv, &t);
#else
    localtime_r(&t, &tmv);
#endif
    char b[16];
    std::snprintf(b, sizeof b, "%02d:%02d:%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
    return b;
}

// the locations to work from: live data, or the kept copy over a short gap
const std::vector<dect2::DmrLocation>& source(const App& a, bool live) {
    static const std::vector<dect2::DmrLocation> none;
    const double now = wallNow();
    if (!live) return S.haveKept && now - S.keptAt <= 30.0 ? S.kept : none;
    const dect2::DmrTelemetry& t = a.rx.dmr;
    const auto& L = t.locations;
    if (!S.haveKept || (t.seq != S.keptSeq && (L.size() + 2 >= S.kept.size() || now - S.keptAt > 120.0))) {
        S.kept = L; S.keptSeq = t.seq; S.haveKept = true; S.keptAt = now;
    }
    const bool cleared = L.empty() && t.callLog.empty();
    if (cleared) { S.kept.clear(); S.haveKept = false; return L; }
    const bool collapsed = L.empty() || (S.kept.size() >= 3 && S.kept.size() > L.size() + 2);
    if (collapsed && S.haveKept && now - S.keptAt <= 30.0) return S.kept;
    return L;
}

std::vector<Radio> buildRadios(const std::vector<dect2::DmrLocation>& locs, uint32_t srcF, uint32_t tgF, int minutes, double centreMhz) {
    std::vector<Radio> v;
    const double now = wallNow();
    for (size_t i = locs.size(); i-- > 0;) {   // newest first: the first fix seen for a radio is its latest
        const dect2::DmrLocation& f = locs[i];
        if (!f.hasFix || !passes(f, srcF, tgF, minutes, now)) continue;
        bool known = false;
        for (const Radio& r : v) if (r.src == f.src) { known = true; break; }
        if (known) continue;
        Radio r; r.src = f.src; r.fix = f;
        dect2::MapMarker& m = r.m;
        m.layer = dect2::LayerDmr; m.id = m.label = std::to_string(f.src);
        m.lat = f.lat; m.lon = f.lon;
        if (f.hasSpeed) { m.hasSpeed = true; m.speedKt = f.speedMs * 1.943844; }
        m.headingDeg = f.hasHeading ? f.headingDeg : -1;
        m.ageSec = std::max(0.0, now - f.unixSec);
        m.detail = "TG " + std::to_string(f.dst) + ", slot " + std::to_string(f.slot);
        const std::string fq = dect2::dmrFixFreqText(f, centreMhz);
        if (!fq.empty()) m.detail += ", " + fq;
        r.freq = fq;
        v.push_back(std::move(r));
    }
    for (Radio& r : v)
        for (const dect2::DmrLocation& f : locs)
            if (f.hasFix && f.src == r.src && passes(f, srcF, tgF, minutes, now)) r.m.track.push_back({(float)f.lat, (float)f.lon});
    return v;
}

void filterRow() {
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(tr("Src")); ImGui::SameLine();
    ImGui::SetNextItemWidth(90 * gUi);
    ImGui::InputTextWithHint("##dmrsrcf", tr("all"), S.srcBuf, sizeof S.srcBuf, ImGuiInputTextFlags_CharsDecimal);
    ImGui::SameLine(); ImGui::TextUnformatted(tr("TG")); ImGui::SameLine();
    ImGui::SetNextItemWidth(90 * gUi);
    ImGui::InputTextWithHint("##dmrtgf", tr("all"), S.tgBuf, sizeof S.tgBuf, ImGuiInputTextFlags_CharsDecimal);
    ImGui::SameLine(); ImGui::TextUnformatted(tr("last")); ImGui::SameLine();
    ImGui::SetNextItemWidth(120 * gUi);
    const char* labels[6] = {tr("all"), tr("1 min"), tr("5 min"), tr("15 min"), tr("30 min"), tr("1 h")};
    if (ImGui::BeginCombo("##dmrlastf", labels[S.lastIdx])) {
        for (int i = 0; i < 6; i++) if (ImGui::Selectable(labels[i], i == S.lastIdx)) S.lastIdx = i;
        ImGui::EndCombo();
    }
}

void selectRadio(const Radio& r, bool centre) {
    S.sel = r.src; S.haveSel = true;
    if (centre) {
        S.view.lat = r.m.lat; S.view.lon = r.m.lon;
        S.view.zoom = std::min(adsbmap::kMaxZoom, std::max(S.view.zoom, 13));
    }
}

void drawBadge(ImDrawList* dl, const Radio& r, ImVec2 c, int zoom, bool selected) {
    const float rad = badgeRadius(zoom) * gUi;
    const bool withId = badgeRadius(zoom) >= 9.f;
    const bool stale = isStale(r), stopped = isStopped(r);
    float a = 255.f;
    if (r.m.ageSec > kFadeFrom) a = 255.f - 145.f * (float)std::min(1.0, (r.m.ageSec - kFadeFrom) / (kFadeTo - kFadeFrom));
    int alpha = (int)std::lround(a);
    ImU32 ring = radioColour(r.src);
    if (stale) { ring = mixGrey(ring, 0.8f); alpha = 150; }
    else if (stopped) ring = mixGrey(ring, 0.15f);
    ring = (ring & ~IM_COL32_A_MASK) | ((ImU32)alpha << IM_COL32_A_SHIFT);
    if (badgeRadius(zoom) >= 12.f) {
        dl->AddCircleFilled(ImVec2(c.x, c.y + 1.5f * gUi), rad + 2.f * gUi, IM_COL32(0, 0, 0, std::min(alpha, 255) / 4));
        dl->AddCircle(c, rad + 3.f * gUi, (ring & ~IM_COL32_A_MASK) | ((ImU32)(alpha / 5) << IM_COL32_A_SHIFT), 0, 2.f * gUi);
    }
    if (selected) dl->AddCircle(c, rad + 3.f * gUi, IM_COL32(255, 255, 255, 255), 0, 2.f * gUi);
    dl->AddCircleFilled(c, rad, IM_COL32(27, 34, 42, std::min(alpha, 235)));
    dl->AddCircle(c, rad, ring, 0, (withId ? 2.f : 1.6f) * gUi);
    if (r.m.headingDeg >= 0 && !stale) {
        const double h = r.m.headingDeg * 0.017453292519943295;
        const ImVec2 d((float)std::sin(h), (float)-std::cos(h)), n(-d.y, d.x);
        const float gap = (selected ? 5.f : 3.5f) * gUi, hw = (withId ? 4.6f : 3.4f) * gUi, len = (withId ? 11.f : 8.5f) * gUi;
        const float b0 = rad + gap;
        const ImVec2 base(c.x + d.x * b0, c.y + d.y * b0);
        dl->AddTriangleFilled(ImVec2(c.x + d.x * (b0 + len), c.y + d.y * (b0 + len)),
                              ImVec2(base.x + n.x * hw, base.y + n.y * hw), ImVec2(base.x - n.x * hw, base.y - n.y * hw), ring);
    }
    const std::string id = idText(r.src);
    if (withId) {
        const float fs = std::min(ImGui::GetFontSize(), rad * 1.05f);
        const ImVec2 ts = ImGui::GetFont()->CalcTextSizeA(fs, 1e9f, 0.f, id.c_str());
        dl->AddText(ImGui::GetFont(), fs, ImVec2(c.x - ts.x / 2, c.y - ts.y / 2), IM_COL32(230, 237, 243, 255), id.c_str());
    } else if (selected) {
        const ImVec2 ts = ImGui::CalcTextSize(id.c_str());
        const ImVec2 p0(c.x + rad + 6.f * gUi, c.y - ts.y / 2 - 2.f * gUi), p1(p0.x + ts.x + 8.f * gUi, p0.y + ts.y + 4.f * gUi);
        dl->AddRectFilled(p0, p1, IM_COL32(34, 42, 51, 255), 4.f * gUi);
        dl->AddRect(p0, p1, IM_COL32(58, 69, 82, 255), 4.f * gUi);
        dl->AddText(ImVec2(p0.x + 4.f * gUi, p0.y + 2.f * gUi), IM_COL32(230, 237, 243, 255), id.c_str());
    }
}

void detailCard(const Radio& r, ImVec2 pt, ImVec2 mapP0, ImVec2 mapSize) {
    float w = S.cardSize.x, h = S.cardSize.y;
    ImVec2 pos(pt.x + 20.f * gUi, pt.y + 12.f * gUi);
    if (pos.x + w > mapP0.x + mapSize.x - 4.f * gUi) pos.x = pt.x - 20.f * gUi - w;
    if (pos.y + h > mapP0.y + mapSize.y - 4.f * gUi) pos.y = pt.y - 12.f * gUi - h;
    pos.x = std::max(mapP0.x + 4.f * gUi, std::min(pos.x, mapP0.x + mapSize.x - 4.f * gUi - w));
    pos.y = std::max(mapP0.y + 4.f * gUi, std::min(pos.y, mapP0.y + mapSize.y - 4.f * gUi - h));
    ImGui::SetNextWindowPos(pos);
    ImGui::SetNextWindowBgAlpha(0.94f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    const ImGuiWindowFlags fl = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
                                ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoFocusOnAppearing;
    if (ImGui::Begin("##dmrcard", nullptr, fl)) {
        ImDrawList* wl = ImGui::GetWindowDrawList();
        const ImVec2 cp = ImGui::GetCursorScreenPos();
        const float fh = ImGui::GetTextLineHeight();
        wl->AddCircleFilled(ImVec2(cp.x + fh * 0.4f, cp.y + fh * 0.5f), fh * 0.3f, r.src ? radioColour(r.src) : IM_COL32(150, 160, 175, 255));
        ImGui::Dummy(ImVec2(fh * 0.9f, fh)); ImGui::SameLine();
        if (r.src) ImGui::TextColored(ImVec4(1, 1, 1, 1), "%s %u", tr("Src"), r.src);
        else ImGui::TextColored(ImVec4(1, 1, 1, 1), "%s", tr("? unknown"));
        ImGui::SameLine();
        const char* st; ImVec4 sc;
        if (isStale(r)) { st = tr("STALE"); sc = ImVec4(240 / 255.f, 190 / 255.f, 60 / 255.f, 1); }
        else if (isStopped(r)) { st = tr("STOPPED"); sc = ImVec4(150 / 255.f, 160 / 255.f, 175 / 255.f, 1); }
        else { st = tr("MOVING"); sc = ImVec4(80 / 255.f, 200 / 255.f, 120 / 255.f, 1); }
        ImGui::TextColored(sc, "[%s]", st);
        ImGui::Separator();
        if (ImGui::BeginTable("##dmrcardt", 2, ImGuiTableFlags_SizingFixedFit)) {
            auto row = [&](const char* k, const std::string& v) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextColored(kDim, "%s", k);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(v.c_str());
            };
            char b[64];
            std::snprintf(b, sizeof b, "%.1f %s", unitSpeed(speedKmh(r.fix)), unitName());
            row(tr("Speed"), r.fix.hasSpeed ? b : "-");
            if (r.m.headingDeg >= 0) std::snprintf(b, sizeof b, "%.0f deg  %s", r.m.headingDeg, compass(r.m.headingDeg));
            else std::snprintf(b, sizeof b, "-");
            row(tr("Course"), b);
            std::snprintf(b, sizeof b, "%.5f", r.fix.lat); row(tr("Latitude"), b);
            std::snprintf(b, sizeof b, "%.5f", r.fix.lon); row(tr("Longitude"), b);
            row(tr("Updated"), clockText(r.fix.unixSec));
            row(tr("Age"), dect2::ageText(r.m.ageSec));
            ImGui::EndTable();
        }
        const bool fol = S.follow;
        if (ImGui::SmallButton(fol ? tr("Following") : tr("Follow"))) {
            S.follow = !S.follow;
            if (S.follow) { S.followReset = true; S.followT = -1e9; S.followFixT = -1; }
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Keep the map centred on this radio's new fixes (a manual pan pauses it)."));
        ImGui::SameLine();
        if (ImGui::SmallButton(tr("copy coords"))) {
            char b[64]; std::snprintf(b, sizeof b, "%.6f, %.6f", r.fix.lat, r.fix.lon);
            ImGui::SetClipboardText(b);
        }
        ImGui::TextColored(kDim, "TG %u, slot %d", r.fix.dst, r.fix.slot);
        if (!r.freq.empty()) ImGui::TextColored(kDim, "%s %s", tr("Frequency"), r.freq.c_str());
    }
    S.cardSize = ImGui::GetWindowSize();
    S.cardMin = ImGui::GetWindowPos();
    S.cardMax = ImVec2(S.cardMin.x + S.cardSize.x, S.cardMin.y + S.cardSize.y);
    S.cardShown = true;
    ImGui::End();
    ImGui::PopStyleVar();
}

bool inCard(ImVec2 p) { return S.cardShown && p.x >= S.cardMin.x && p.x <= S.cardMax.x && p.y >= S.cardMin.y && p.y <= S.cardMax.y; }

void sideList(const std::vector<Radio>& radios) {
    if (ImGui::SmallButton(">>##dmrcol")) S.collapsed = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Collapse to a strip"));
    ImGui::SameLine();
    ImGui::TextDisabled(tr("radios %d"), (int)radios.size());
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(tr("Sort")); ImGui::SameLine();
    const char* sortNames[2] = {tr("Src"), tr("Newest")};
    ImGui::SetNextItemWidth(-1);
    if (ImGui::BeginCombo("##dmrsort", sortNames[S.sortMode])) {
        for (int i = 0; i < 2; i++) if (ImGui::Selectable(sortNames[i], i == S.sortMode)) S.sortMode = i;
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Src: by radio number (an unknown source last). Newest: the freshest radio first."));
    ImGui::Separator();
    std::vector<const Radio*> order;
    for (const Radio& r : radios) order.push_back(&r);
    if (S.sortMode == 0)
        std::stable_sort(order.begin(), order.end(), [](const Radio* a, const Radio* b) {
            if ((a->src == 0) != (b->src == 0)) return b->src == 0;
            return a->src < b->src;
        });
    else
        std::stable_sort(order.begin(), order.end(), [](const Radio* a, const Radio* b) { return a->m.ageSec < b->m.ageSec; });
    for (const Radio* r : order) {
        ImGui::PushID((int)r->src);
        const float fh = ImGui::GetTextLineHeight();
        const ImVec2 cp = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(cp.x + fh * 0.4f, cp.y + fh * 0.5f), fh * 0.3f, r->src ? radioColour(r->src) : IM_COL32(150, 160, 175, 255));
        ImGui::Dummy(ImVec2(fh * 0.9f, fh)); ImGui::SameLine();
        char b[96];
        const double sp = unitSpeed(speedKmh(r->fix));
        if (r->src) std::snprintf(b, sizeof b, "%s %u  %.0f %s", tr("Src"), r->src, sp, unitName());
        else std::snprintf(b, sizeof b, "%s  %.0f %s", tr("? unknown"), sp, unitName());
        std::string line = b;
        if (r->m.headingDeg >= 0) { std::snprintf(b, sizeof b, "  %s %.0f", compass(r->m.headingDeg), r->m.headingDeg); line += b; }
        if (ImGui::Selectable((line + "##row").c_str(), S.haveSel && S.sel == r->src)) selectRadio(*r, true);
        ImGui::TextDisabled("%.5f, %.5f", r->fix.lat, r->fix.lon);
        mylocmap::infoLine(r->fix.lat, r->fix.lon);
        if (!r->m.detail.empty()) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", r->m.detail.c_str()); ImGui::PopTextWrapPos(); }
        ImGui::TextDisabled(tr("last heard %s ago"), dect2::ageText(r->m.ageSec).c_str());
        ImGui::Separator();
        ImGui::PopID();
    }
}

void collapsedStrip(size_t n) {
    if (ImGui::SmallButton("<<##dmrexp")) S.collapsed = false;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Expand the radios panel"));
    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const ImVec2 cp = ImGui::GetCursorScreenPos();
    if (ImGui::InvisibleButton("##dmrstripclick", ImVec2(std::max(1.f, avail.x), std::max(1.f, avail.y)))) S.collapsed = false;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("radios %d: click to expand"), (int)n);
    char b[16]; std::snprintf(b, sizeof b, "%d", (int)n);
    const ImVec2 ts = ImGui::CalcTextSize(b);
    const ImVec2 p0(cp.x + 2.f * gUi, cp.y + 2.f * gUi), p1(p0.x + ts.x + 8.f * gUi, p0.y + ts.y + 4.f * gUi);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, p1, IM_COL32(66, 92, 120, 255), 6.f * gUi);
    dl->AddText(ImVec2(p0.x + 4.f * gUi, p0.y + 2.f * gUi), IM_COL32(235, 240, 245, 255), b);
}

void savePanelSetting() {
    if (!S.savedKnown) { S.savedKnown = true; S.savedCollapsed = S.collapsed; return; }
    if (S.collapsed != S.savedCollapsed) {
        S.savedCollapsed = S.collapsed;
        plat::prefs().setB("dmrMapPanel", S.collapsed);
        plat::prefs().flush();
    }
}

}  // namespace

void dmrMapFocus(uint32_t src, double lat, double lon) {
    initOnce();
    S.sel = src; S.haveSel = true; S.follow = false;
    S.view.lat = lat; S.view.lon = lon;
    S.view.zoom = std::min(adsbmap::kMaxZoom, std::max(S.view.zoom, 13));
}

void dmrMap(App& a) {
    initOnce();
    const bool live = a.rx.standard == 10;
    filterRow();
    const std::vector<dect2::DmrLocation>& locs = source(a, live);
    if (!live && locs.empty()) {
        ImGui::TextDisabled("%s", a.engine.running() ? tr("starting") : tr("start the receiver to see radios on the map"));
        return;
    }
    const uint32_t srcF = parseId(S.srcBuf), tgF = parseId(S.tgBuf);
    const std::vector<Radio> radios = buildRadios(locs, srcF, tgF, kMinutes[S.lastIdx], radioCenterMhz(a));
    const Radio* sel = nullptr;
    if (S.haveSel) for (const Radio& r : radios) if (r.src == S.sel) { sel = &r; break; }

    // follow the selected radio
    if (S.follow && sel) {
        const double now = ImGui::GetTime();
        if (S.followReset || (now - S.followT >= 1.0 && (sel->src != S.followSrc || sel->fix.unixSec != S.followFixT))) {
            S.view.lat = sel->m.lat; S.view.lon = sel->m.lon;
            S.followT = now; S.followSrc = sel->src; S.followFixT = sel->fix.unixSec; S.followReset = false;
        }
    }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    const float gap = 8.f * gUi;
    const float panelW = S.collapsed ? 32.f * gUi : std::min(250.f * gUi, avail.x * 0.28f);
    const float mapW = std::max(50.f, avail.x - panelW - gap);

    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(0, 0));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::BeginChild("##dmrmap", ImVec2(mapW, avail.y), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
    ImGui::PopStyleVar();
    {
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        const ImVec2 size = ImGui::GetContentRegionAvail();
        const ImGuiIO& io = ImGui::GetIO();
        if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) && !io.WantTextInput && !adsbmap::fullActive()) {
            S.haveSel = false; S.sel = 0; S.follow = false; sel = nullptr;
        }
        const double lat0 = S.view.lat, lon0 = S.view.lon; const int zoom0 = S.view.zoom;
        adsbmap::draw(S.view, size);
        if (S.view.zoom == zoom0 && (S.view.lat != lat0 || S.view.lon != lon0)) S.follow = false;   // panned by hand

        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);
        for (const Radio& r : radios) {
            if (r.m.track.size() < 2) continue;
            const ImU32 col = (radioColour(r.src) & ~IM_COL32_A_MASK) | ((ImU32)0x99 << IM_COL32_A_SHIFT);
            for (size_t i = 1; i < r.m.track.size(); i++) {
                if (std::fabs((double)r.m.track[i].second - (double)r.m.track[i - 1].second) >= 180.0) continue;
                dl->AddLine(adsbmap::project(r.m.track[i - 1].first, r.m.track[i - 1].second), adsbmap::project(r.m.track[i].first, r.m.track[i].second), col, 2.f * gUi);
            }
        }
        for (const Radio& r : radios) if (&r != sel) drawBadge(dl, r, adsbmap::project(r.m.lat, r.m.lon), S.view.zoom, false);
        if (sel) drawBadge(dl, *sel, adsbmap::project(sel->m.lat, sel->m.lon), S.view.zoom, true);
        dl->PopClipRect();

        // clicks: the nearest badge, or empty map to clear
        ImVec2 click;
        if (adsbmap::clickedAt(click) && click.y - p0.y > 34.f * gUi && !inCard(click)) {
            const Radio* hit = nullptr; float best = 1e30f;
            for (const Radio& r : radios) {
                const ImVec2 c = adsbmap::project(r.m.lat, r.m.lon);
                const float d = std::hypot(click.x - c.x, click.y - c.y);
                if (d <= (badgeRadius(S.view.zoom) + 6.f) * gUi && d < best) { best = d; hit = &r; }
            }
            if (hit) { S.sel = hit->src; S.haveSel = true; sel = hit; }
            else { S.haveSel = false; S.sel = 0; sel = nullptr; }
        }

        // the buttons over the map
        ImGui::SetCursorScreenPos(ImVec2(p0.x + 8.f * gUi, p0.y + 8.f * gUi));
        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.06f, 0.07f, 0.08f, 0.85f));
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(4.f * gUi, 4.f * gUi));
        if (ImGui::Button("+", ImVec2(26 * gUi, 0))) S.view.zoom = std::min(adsbmap::kMaxZoom, S.view.zoom + 1);
        ImGui::SameLine();
        if (ImGui::Button("-", ImVec2(26 * gUi, 0))) S.view.zoom = std::max(adsbmap::kMinZoom, S.view.zoom - 1);
        ImGui::SameLine();
        if (ImGui::Button(tr("me"))) receiverLocation(S.view.lat, S.view.lon);
        ImGui::SameLine();
        if (ImGui::Button(S.unitMph ? "mph" : "km/h", ImVec2(46 * gUi, 0))) S.unitMph = !S.unitMph;
        ImGui::SameLine();
        adsbmap::tileControls("never the radio positions");
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();

        S.cardShown = false;
        if (sel) detailCard(*sel, adsbmap::project(sel->m.lat, sel->m.lon), p0, size);
    }
    ImGui::EndChild();
    ImGui::SameLine(0, 0);
    ImGui::InvisibleButton("##dmrgap", ImVec2(gap, avail.y));
    if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(0)) S.collapsed = !S.collapsed;
    ImGui::SameLine(0, 0);
    ImGui::PopStyleVar();
    ImGui::BeginChild("##dmrside", ImVec2(panelW, avail.y), ImGuiChildFlags_None);
    if (S.collapsed) collapsedStrip(radios.size());
    else sideList(radios);
    ImGui::EndChild();
    savePanelSetting();
}

void dmrTable(App& a) {
    initOnce();
    const bool live = a.rx.standard == 10;
    static const std::vector<dect2::DmrLocation> none;
    const std::vector<dect2::DmrLocation>& L = live ? a.rx.dmr.locations : none;
    static std::string msg;
    filterRow();
    const uint32_t srcF = parseId(S.srcBuf), tgF = parseId(S.tgBuf);
    const int minutes = kMinutes[S.lastIdx];
    const double now = wallNow();
    ImGui::SameLine();
    if (ImGui::SmallButton(tr("Export CSV"))) {
        std::tm tmv{}; const std::time_t t = std::time(nullptr);
#ifdef _WIN32
        localtime_s(&tmv, &t);
#else
        localtime_r(&t, &tmv);
#endif
        char nm[64]; std::strftime(nm, sizeof nm, "dmr_lrrp_%Y%m%d_%H%M%S.csv", &tmv);
        const std::string path = saveFileDialog(nm);
        if (!path.empty()) {
            dect2::SaveStream f(dect2::u8file(path), std::ios::binary);
            bool ok = (bool)f;
            if (ok) {
                f << "sec,src,tg,slot,lat,lon,speed_kph,heading_deg,age_s,type\n";
                for (const dect2::DmrLocation& l : L) {
                    if (!passes(l, srcF, tgF, minutes, now)) continue;
                    char b[256];
                    std::snprintf(b, sizeof b, "%.3f,%u,%u,%d,%.6f,%.6f,%.2f,%.0f,%.0f,%s\n", l.sec, l.src, l.dst, l.slot, l.lat, l.lon, speedKmh(l),
                                  l.hasHeading ? l.headingDeg : -1.0, std::max(0.0, now - l.unixSec), l.hasFix ? "fix" : l.resultCode == 16 ? "nofix" : "status");
                    f << b;
                }
                f.flush();
                ok = (bool)f;
            }
            msg = std::string(ok ? tr("saved") : tr("could not write")) + " " + path;
        }
    }
    if (!msg.empty()) { ImGui::SameLine(); ImGui::TextDisabled("%s", msg.c_str()); }

    const ImVec2 avail = ImGui::GetContentRegionAvail();
    if (!ImGui::BeginTable("##dmrloc", 10, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit,
                           ImVec2(0, avail.y)))
        return;
    struct Col { const char* name; float w; };
    const Col cols[10] = {{tr("Time"), 48}, {tr("Src"), 60}, {tr("TG"), 60}, {tr("Slot"), 34}, {tr("Lat"), 90}, {tr("Lon"), 90},
                          {unitName(), 54}, {tr("Heading"), 78}, {tr("Age"), 60}, {tr("Type"), 60}};
    for (const Col& c : cols) ImGui::TableSetupColumn(c.name, ImGuiTableColumnFlags_WidthFixed, c.w * gUi);
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableHeadersRow();
    for (size_t i = L.size(); i-- > 0;) {
        const dect2::DmrLocation& l = L[i];
        if (!passes(l, srcF, tgF, minutes, now)) continue;
        char b[48];
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        std::snprintf(b, sizeof b, "%d:%02d", (int)(l.sec / 60), (int)std::fmod(std::max(0.0, l.sec), 60.0));
        ImGui::TextUnformatted(b);
        ImGui::TableNextColumn(); ImGui::Text("%u", l.src);
        ImGui::TableNextColumn(); ImGui::Text("%u", l.dst);
        ImGui::TableNextColumn();
        if (l.slot) ImGui::Text("%d", l.slot); else ImGui::TextUnformatted("-");
        if (l.hasFix) {
            ImGui::TableNextColumn(); ImGui::Text("%.5f", l.lat);
            ImGui::TableNextColumn(); ImGui::Text("%.5f", l.lon);
            ImGui::TableNextColumn(); ImGui::Text("%.1f", l.hasSpeed ? unitSpeed(speedKmh(l)) : 0.0);
            ImGui::TableNextColumn();
            if (l.hasHeading) ImGui::Text("%d", (int)std::lround(l.headingDeg)); else ImGui::TextUnformatted("-");
        } else {
            for (int k = 0; k < 4; k++) { ImGui::TableNextColumn(); ImGui::TextUnformatted("-"); }
        }
        ImGui::TableNextColumn(); ImGui::TextUnformatted(dect2::ageText(std::max(0.0, now - l.unixSec)).c_str());
        ImGui::TableNextColumn(); ImGui::TextUnformatted(l.hasFix ? "fix" : l.resultCode == 16 ? "no fix" : "status");
    }
    ImGui::EndTable();
}
