// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "skywave_internal.h"
#include "../adsb/adsb_map.h"
#include "../panels/tx_api.h"
#include "../ui/view_switch.h"
#include "../ui/ui_common.h"
#include <array>
#include "../ui/kit/theme_tokens.h"
#include "dect2/geo/maidenhead.h"
#include "dect2/skywave/skywave_source.h"
#include "dect2/tx/tx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

namespace skyui {
namespace {

struct Row { std::string id, name, kind, mode; double hz, lat, lon, dbm, km, brg; bool onAir; double nextUnix = 0; bool upInRange = true; };

std::vector<Row> rows() {
    std::vector<Row> v;
    for (const auto& x : st().snap.stations) v.push_back({x.id, x.name, x.kind, x.mode, x.freqHz, x.lat, x.lon, x.signalDbm, x.distanceKm, x.bearingDeg, x.onAir, x.nextUnix, x.kind != "repeater" || x.upInRange});
    for (const auto& p : st().snap.players) {
        double km = 0, brg = 0;
        dect2::greatCircle(st().setup.lat, st().setup.lon, p.lat, p.lon, km, brg);
        v.push_back({p.callsign, p.callsign, "player", p.mode, p.freqHz, p.lat, p.lon, p.snrDb - 112, km, brg, p.onAir});
    }
    return v;
}
std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }
std::string sUnits(double dbm) {
    char b[16];
    if (dbm > -73) snprintf(b, sizeof b, "S9+%.0f", std::round((dbm + 73) / 5) * 5);
    else snprintf(b, sizeof b, "S%d", std::clamp((int)std::lround(9 + (dbm + 73) / 6), 0, 9));
    return b;
}
const char* kindName(const std::string& k) {
    return k == "broadcast" ? tr("Broadcast") : k == "time" ? tr("Time") : k == "beacon" ? tr("Beacon") : k == "utility" ? tr("Utility")
         : k == "bot" ? tr("Bot") : k == "player" ? tr("Player") : k == "satellite" ? tr("Satellite") : k == "repeater" ? tr("Repeater")
         : k == "net" ? tr("Net") : k.c_str();
}
std::string modeName(std::string m) {
    if (m == "linear") return "SSB";
    if (m.starts_with("hfdl")) return "HFDL";
    for (char& c : m) c = (char)std::toupper((unsigned char)c);
    return m;
}
std::string utc(int64_t ms, const char* fmt) {
    const std::time_t t = (std::time_t)(ms / 1000);
    const std::tm* tm = std::gmtime(&t);
    char b[32] = {};
    if (tm) std::strftime(b, sizeof b, fmt, tm);
    return b;
}

bool isMuted(const std::string& call) {
    const auto m = sw::Client::instance().muted();
    return std::find(m.begin(), m.end(), call) != m.end();
}

// right-click on a player's row
void playerMenu(const std::string& call) {
    if (!ImGui::BeginPopupContextItem("##player")) return;
    const bool on = isMuted(call);
    if (ImGui::MenuItem(on ? tr("Unmute") : tr("Mute"))) { sw::Client::instance().mute(call, !on); addLog((on ? "Unmuted " : "Muted ") + call); }
    ImGui::EndPopup();
}

// shown only while somebody is muted, whether they are on the list or not
void mutedList() {
    const auto m = sw::Client::instance().muted();
    if (m.empty()) return;
    char head[32];
    snprintf(head, sizeof head, tr("Muted: %d"), (int)m.size());
    ImGui::SetNextItemWidth(-1);
    if (!ImGui::BeginCombo("##skymuted", head)) return;
    for (const auto& call : m) {
        char b[48];
        snprintf(b, sizeof b, tr("Unmute %s"), call.c_str());
        if (ImGui::Selectable(b)) { sw::Client::instance().mute(call, false); addLog("Unmuted " + call); }
    }
    ImGui::EndCombo();
}

}  // namespace

void stationsPanel(App& a) {
    State& s = st();
    ImGui::SeparatorText(tr("Stations"));
    ImGui::SetNextItemWidth(-1);
    ImGui::InputTextWithHint("##skyfilter", tr("Search"), s.filter, sizeof s.filter);
    const char* kinds[] = {tr("All"), tr("Broadcast"), tr("Time"), tr("Beacons"), tr("Utility"), tr("Bots"), tr("Players"), tr("Satellites"), tr("Repeaters"), tr("Nets")};
    const char* ids[] = {"", "broadcast", "time", "beacon", "utility", "bot", "player", "satellite", "repeater", "net"};
    ImGui::SetNextItemWidth(-1);
    ImGui::Combo("##skykind", &s.kind, kinds, 10, 10);
    mutedList();
    std::vector<Row> v = rows();
    const std::string q = lower(s.filter);
    std::erase_if(v, [&](const Row& r) { return (s.kind && r.kind != ids[s.kind]) || (!q.empty() && lower(r.name).find(q) == std::string::npos); });
    if (!ImGui::BeginTable("##skylist", 4, ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_Sortable)) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    ImGui::TableSetupColumn(tr("Station"), ImGuiTableColumnFlags_WidthStretch);
    // the fixed columns fit their header (with the sort arrow) as well as their widest value
    const auto width = [](const char* head, const char* value) { return std::max(ImGui::CalcTextSize(head).x + ImGui::GetFontSize(), ImGui::CalcTextSize(value).x); };
    float modeW = width(tr("Mode"), "RTTY");
    for (const Row& r : v) modeW = std::max(modeW, ImGui::CalcTextSize(modeName(r.mode).c_str()).x);
    // a narrow list keeps its width for the names; the mode is then in the tooltip
    const bool narrow = ImGui::GetContentRegionAvail().x < 300 * gUi;
    ImGui::TableSetupColumn(tr("Mode"), ImGuiTableColumnFlags_WidthFixed | (narrow ? ImGuiTableColumnFlags_Disabled : 0), modeW);
    ImGui::TableSetupColumn("MHz", ImGuiTableColumnFlags_WidthFixed, width("MHz", "00000.000"));
    ImGui::TableSetupColumn(tr("Signal"), ImGuiTableColumnFlags_WidthFixed | ImGuiTableColumnFlags_DefaultSort | ImGuiTableColumnFlags_PreferSortDescending, width(tr("Signal"), "S9+30"));
    ImGui::TableHeadersRow();
    if (const ImGuiTableSortSpecs* sp = ImGui::TableGetSortSpecs(); sp && sp->SpecsCount) {
        const int col = sp->Specs[0].ColumnIndex;
        const bool up = sp->Specs[0].SortDirection == ImGuiSortDirection_Ascending;
        std::stable_sort(v.begin(), v.end(), [&](const Row& x, const Row& y) {
            if (col == 3 && x.onAir != y.onAir) return x.onAir;   // by signal: what can be heard now always comes first
            const Row& l = up ? x : y;
            const Row& r = up ? y : x;
            return col == 0 ? l.name < r.name : col == 1 ? l.mode < r.mode : col == 2 ? l.hz < r.hz : l.dbm < r.dbm;
        });
    }
    for (const Row& r : v) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::PushID(r.id.c_str());
        if (!r.onAir) ImGui::PushStyleColor(ImGuiCol_Text, kit::tokens().textDim);
        const char* label = r.id == "sat:geotv" ? tr("Satellite TV") : r.name.c_str();
        // one line per name; the whole of it is in the tooltip
        const float nameW = ImGui::GetContentRegionAvail().x;
        const ImVec2 at = ImGui::GetCursorScreenPos();
        const bool clicked = ImGui::Selectable("##row", s.selected == r.id, ImGuiSelectableFlags_SpanAllColumns, ImVec2(0, ImGui::GetTextLineHeight()));
        if (r.km > 0) ImGui::SetItemTooltip("%s\n%s, %s, %.0f km", label, kindName(r.kind), modeName(r.mode).c_str(), r.km);
        else ImGui::SetItemTooltip("%s\n%s, %s", label, kindName(r.kind), modeName(r.mode).c_str());
        const bool muted = r.kind == "player" && isMuted(r.name);
        if (r.kind == "player") playerMenu(r.name);
        const std::string shownName = muted ? std::string(label) + " (" + tr("Muted") + ")" : std::string(label);
        ImGui::GetWindowDrawList()->AddText(at, ImGui::GetColorU32(ImGuiCol_Text), ellipsize(shownName.c_str(), nameW).c_str());
        if (clicked) {
            s.selected = r.id;
            if (r.kind == "satellite" || r.kind == "repeater") {   // split: receive here, transmit on the input
                for (const auto& x : s.snap.stations) if (x.id == r.id) { workSatellite(a, x, 200e3, r.kind == "repeater" || x.mode == "fm" ? "fm" : "usb"); break; }
            } else {
                s.split = {};
                tune(a, r.hz, r.mode);
                char b[120];
                snprintf(b, sizeof b, "Tuned %.3f MHz %s", r.hz / 1e6, r.name.c_str());
                addLog(b);
            }
        }
        if (r.kind == "net") {
            const double wait = r.nextUnix - (double)std::time(nullptr);
            if (r.nextUnix <= 0) ImGui::TextColored(kit::tokens().ok, "%s", tr("on now"));
            else ImGui::TextDisabled(tr("starts in %.0f min"), std::max(1.0, std::ceil(wait / 60)));
        }
        if (!r.upInRange) {
            ImGui::TextDisabled("%s", ellipsize(tr("Out of range of its input"), nameW).c_str());
            ImGui::SetItemTooltip("%s", tr("Out of range of its input"));
        }
        ImGui::TableNextColumn(); ImGui::TextUnformatted(modeName(r.mode).c_str());
        ImGui::TableNextColumn(); ImGui::Text("%.3f", r.hz / 1e6);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(r.onAir ? sUnits(r.dbm).c_str() : "-");
        if (!r.onAir) ImGui::PopStyleColor();
        ImGui::PopID();
    }
    ImGui::EndTable();
}

namespace {

// the geostationary transponder's bandplan, kHz above the lower edge; a click works that spot
void bandplan(App& a, const sw::Station& sat) {
    struct Seg { float lo, hi; const char* name; const char* mode; };
    const Seg segs[] = {{5, 40, "CW", "cw"}, {40, 150, "Digi", "usb"}, {150, 495, "SSB", "usb"}};
    const kit::Tokens& t = kit::tokens();
    const float w = ImGui::GetContentRegionAvail().x, h = ImGui::GetTextLineHeight() + 6 * gUi;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const bool clicked = ImGui::InvisibleButton("##plan", ImVec2(w, h));
    // pixels against kHz, piecewise: a narrow segment is widened until its name fits
    const float at[] = {0, 5, 40, 150, 500};
    float px[] = {0, w * 5 / 500, 0, 0, w};
    px[2] = px[1] + std::max(w * 35 / 500, ImGui::CalcTextSize("CW").x + 8 * gUi);
    px[3] = px[2] + std::max(w * 110 / 500, ImGui::CalcTextSize("Digi").x + 8 * gUi);
    auto map = [](float v, const float* from, const float* to) {
        int i = 0;
        while (i < 3 && v > from[i + 1]) i++;
        return to[i] + (to[i + 1] - to[i]) * std::clamp((v - from[i]) / (from[i + 1] - from[i]), 0.f, 1.f);
    };
    const float khz = map(ImGui::GetIO().MousePos.x - p.x, px, at);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), kit::u32(t.bg2));
    for (const Seg& g : segs) {
        const ImVec2 q0(p.x + map(g.lo, at, px) + 1, p.y), q1(p.x + map(g.hi, at, px), p.y + h);
        const bool over = ImGui::IsItemHovered() && khz >= g.lo && khz < g.hi;
        dl->AddRectFilled(q0, q1, kit::u32(over ? t.accent : t.bg3));
        const ImVec2 n = ImGui::CalcTextSize(g.name);
        if (n.x < q1.x - q0.x) dl->AddText(ImVec2((q0.x + q1.x - n.x) / 2, p.y + 3 * gUi), kit::u32(over ? t.bg0 : t.text), g.name);
        if (clicked && over) workSatellite(a, sat, std::round(khz * 10) * 100, g.mode);
    }
    const Split& s = st().split;
    if (s.id == sat.id) {
        const float x = p.x + map((float)((dialHz(a) - s.downHz) / s.widthHz * 500), at, px);
        dl->AddLine(ImVec2(x, p.y - 2 * gUi), ImVec2(x, p.y + h + 2 * gUi), kit::u32(t.warn), 2 * gUi);
    }
}

}  // namespace

void satellitesPanel(App& a) {
    State& s = st();
    const kit::Tokens& t = kit::tokens();
    ImGui::SeparatorText(tr("Satellites"));
    const double now = (double)std::time(nullptr);
    bool any = false;
    for (const auto& x : s.snap.stations) {
        if (x.kind != "satellite" || x.uplinkHz <= 0) continue;
        any = true;
        const bool fm = x.mode == "fm", tv = x.id == "sat:geotv";
        ImGui::PushID(x.id.c_str());
        if (ImGui::Selectable(tv ? tr("Satellite TV") : fm ? tr("Low orbit, FM") : tr("Geostationary, linear"), s.split.id == x.id))
            workSatellite(a, x, 200e3, fm ? "fm" : "usb");
        ImGui::TextDisabled("%s", tr("Up")); ImGui::SameLine(); ImGui::Text("%.3f", x.uplinkHz / 1e6);
        ImGui::SameLine(0, 12 * gUi);
        ImGui::TextDisabled("%s", tr("Down")); ImGui::SameLine(); ImGui::Text("%.3f", x.freqHz / 1e6);
        const bool visible = x.elevationDeg > 0 && x.upElevationDeg > 0;
        if (visible) ImGui::TextColored(t.ok, tr("Visible, %.0f deg"), x.elevationDeg);
        else if (fm && x.passStartUnix > now) ImGui::TextDisabled(tr("Not visible, next pass in %.0f min"), std::ceil((x.passStartUnix - now) / 60));
        else ImGui::TextDisabled("%s", tr("Not visible"));
        if (fm) {
            if (x.passEndUnix <= now) ImGui::TextDisabled("%s", tr("No pass soon"));
            else {
                if (x.passStartUnix <= now) { ImGui::Text(tr("Pass ends in %.0f min"), std::ceil((x.passEndUnix - now) / 60)); ImGui::SameLine(); }
                ImGui::TextDisabled(tr("max %.0f deg"), x.maxElevationDeg);
            }
        } else if (!tv) bandplan(a, x);
        if (tv && ImGui::SmallButton(tr("Send TV"))) sendSatelliteTv(a, x);
        ImGui::PopID();
    }
    if (!any) ImGui::TextDisabled("-");
}

void mapPanel(App&, ImVec2 size) {
    State& s = st();
    const sw::Site* rx = site();
    const double rlat = rx ? rx->lat : s.setup.lat, rlon = rx ? rx->lon : s.setup.lon;
    static adsbmap::View view;
    static std::string shown = "?";
    const std::vector<Row> v = rows();
    const Row* sel = nullptr;
    for (const Row& r : v) if (r.id == s.selected) sel = &r;
    double km = 0, brg = 0;
    if (sel) dect2::greatCircle(rlat, rlon, sel->lat, sel->lon, km, brg);
    const std::string key = s.selected + (rx ? rx->id : "");
    if (shown != key) {   // a new choice frames the whole path
        shown = key;
        view.lat = rlat; view.lon = rlon; view.zoom = 3;
        if (sel) {
            view.lat = (rlat + sel->lat) / 2; view.lon = (rlon + sel->lon) / 2;
            view.zoom = km < 1500 ? 5 : km < 4000 ? 3 : 2;
        }
    }
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    adsbmap::draw(view, size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->PushClipRect(p0, ImVec2(p0.x + size.x, p0.y + size.y), true);
    const kit::Tokens& t = kit::tokens();
    if (sel) {   // great circle
        auto vec = [](double la, double lo) { const double k = 0.017453292519943295; return std::array<double, 3>{std::cos(la * k) * std::cos(lo * k), std::cos(la * k) * std::sin(lo * k), std::sin(la * k)}; };
        const auto A = vec(rlat, rlon), B = vec(sel->lat, sel->lon);
        const double w = std::acos(std::clamp(A[0] * B[0] + A[1] * B[1] + A[2] * B[2], -1.0, 1.0));
        ImVec2 prev{};
        for (int i = 0; i <= 64 && w > 1e-6; i++) {
            const double f = i / 64.0, x = std::sin((1 - f) * w), y = std::sin(f * w);
            const double X = x * A[0] + y * B[0], Y = x * A[1] + y * B[1], Z = x * A[2] + y * B[2];
            const ImVec2 q = adsbmap::project(std::atan2(Z, std::hypot(X, Y)) * 57.29577951308232, std::atan2(Y, X) * 57.29577951308232);
            if (i && std::fabs(q.x - prev.x) < size.x) dl->AddLine(prev, q, kit::u32(t.accent), 2 * gUi);
            prev = q;
        }
    }
    auto label = [&](ImVec2 q, const char* text) {
        const float line = ImGui::GetTextLineHeight();
        q.x = std::clamp(q.x, p0.x + 6 * gUi, std::max(p0.x + 6 * gUi, p0.x + size.x - ImGui::CalcTextSize(text).x - 6 * gUi));
        q.y = std::clamp(q.y, p0.y + 4 * gUi, std::max(p0.y + 4 * gUi, p0.y + size.y - 2 * line - 8 * gUi));
        adsbmap::mapLabel(dl, q, kit::u32(t.text), text);
    };
    for (const Row& r : v) {
        const ImVec2 q = adsbmap::project(r.lat, r.lon);
        const bool is = sel && r.id == sel->id;
        dl->AddCircleFilled(q, (is ? 6 : 3.5f) * gUi, kit::u32(is ? t.accent : r.kind == "player" ? t.ok : t.textDim));
        if (is) label(ImVec2(q.x + 9 * gUi, q.y - 7 * gUi), r.name.c_str());
    }
    for (const auto& x : s.snap.sites) {
        const ImVec2 q = adsbmap::project(x.lat, x.lon);
        const float r = 4.5f * gUi;
        dl->AddRect(ImVec2(q.x - r, q.y - r), ImVec2(q.x + r, q.y + r), kit::u32(rx && rx->id == x.id ? t.accent : t.text), 0, 0, 2 * gUi);
        if (ImVec2 c; adsbmap::clickedAt(c) && std::hypot(c.x - q.x, c.y - q.y) < 9 * gUi) setSite(x.id);
    }
    const ImVec2 me = adsbmap::project(s.setup.lat, s.setup.lon);
    dl->AddCircleFilled(me, 5 * gUi, kit::u32(t.warn));
    label(ImVec2(me.x + 8 * gUi, me.y - 7 * gUi), s.setup.callsign.c_str());
    if (sel) {
        char b[96];
        snprintf(b, sizeof b, tr("%.0f km, bearing %.0f"), km, brg);
        adsbmap::mapLabel(dl, ImVec2(p0.x + 8 * gUi, p0.y + 8 * gUi), kit::u32(t.text), b);
    }
    dl->PopClipRect();
}

void skyConditions(bool tight) {
    const sw::Sky& k = st().snap.sky;
    ImGui::SeparatorText(tr("Sky conditions"));
    if (tight) {
        auto item = [](const char* name, const char* fmt, auto value) {
            ImGui::TextDisabled("%s", name); ImGui::SameLine(); ImGui::Text(fmt, value);
        };
        item(tr("Solar flux"), "%.0f", k.sfi); ImGui::SameLine(0, 12 * gUi); item(tr("K index"), "%.0f", k.kIndex);
        item(tr("Highest usable"), "%.1f MHz", k.mufHz / 1e6);
        item(tr("X-ray"), "%s", k.xray.empty() ? "-" : k.xray.c_str());
        return;
    }
    if (!ImGui::BeginTable("##skycond", 2, ImGuiTableFlags_SizingStretchProp)) return;
    auto row = [](const char* name, const char* fmt, auto value) {
        ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextDisabled("%s", name);
        ImGui::TableNextColumn(); ImGui::Text(fmt, value);
    };
    row(tr("Solar flux"), "%.0f", k.sfi);
    row(tr("K index"), "%.0f", k.kIndex);
    row(tr("Highest usable"), "%.1f MHz", k.mufHz / 1e6);
    row(tr("X-ray"), "%s", k.xray.empty() ? "-" : k.xray.c_str());
    ImGui::EndTable();
}

// the user's own receive site always, and every other site that hears this station
static void heardAt(bool tight) {
    const State& s = st();
    if (s.snap.reach.list.empty()) return;
    std::string line = std::string(tr("Heard at")) + ": ";
    int n = 0;
    for (const auto& r : s.snap.reach.list) {
        const char* how = r.snrDb >= 10 ? tr("strong") : r.snrDb >= 0 ? tr("weak") : tr("not heard");
        if (r.snrDb < 0 && r.site != s.setup.rxSite) continue;
        std::string name = r.site;
        for (const auto& x : s.snap.sites) if (x.id == r.site) name = x.name;
        line += (n++ ? ", " : "") + name + " " + how;
    }
    if (!n) line += tr("not heard");
    if (tight) {
        ImGui::TextDisabled("%s", ellipsize(line, ImGui::GetContentRegionAvail().x).c_str());
        ImGui::SetItemTooltip("%s", line.c_str());
        return;
    }
    ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", line.c_str()); ImGui::PopTextWrapPos();
}

// one line while on the air
static void txMetersLine(App& a) {
    const double hz = txHz(a);
    const sw::TxMeters m = sw::txMeters(st().setup.antenna, hz, std::min(st().setup.powerW, sw::limitsFor(hz).maxPowerW));
    const kit::Tokens& t = kit::tokens();
    ImGui::TextColored(m.swr > 3 ? t.error : m.swr > 2 ? t.warn : t.text, tr("%.0f W, %.0f W back, SWR %.1f"), m.forwardW, m.reflectedW, m.swr);
    ImGui::SameLine(0, 4 * gUi);
    helpHint("", tr("Simulated. The antenna is cut for the amateur band you are on; outside the bands the SWR is high. It changes nothing that is sent."));
}

void txPanelBox(App& a, bool tight) {
    State& s = st();
    const kit::Tokens& t = kit::tokens();
    for (const auto& w : sw::Client::instance().wideSignals())
        if (dect2::txModeById(w.modeId) && dect2::skywave::wideRateNeeded(w, dialHz(a)) == 0) {
            ImGui::PushTextWrapPos(0);
            ImGui::TextColored(t.warn, tr("Wide signal from %s on %.3f MHz: tune there to receive it"), w.from.c_str(), w.freqHz / 1e6);
            ImGui::PopTextWrapPos();
        }
    ImGui::SeparatorText(tr("Transmit"));
    const char* why = s.demo ? nullptr : skyWhyNot(s.snap);
    const bool can = !why;
    if (why) { ImGui::PushTextWrapPos(0); ImGui::TextDisabled("%s", why); ImGui::PopTextWrapPos(); }
    ImGui::RadioButton(tr("Voice"), &s.txTab, 0); ImGui::SameLine();
    ImGui::RadioButton("CW", &s.txTab, 1);
    if (tight) ImGui::SameLine();   // the power slider shares the line
    const float maxW = (float)sw::limitsFor(txHz(a)).maxPowerW;
    float p = std::min((float)s.setup.powerW, maxW);
    ImGui::SetNextItemWidth(-1);
    if (ImGui::SliderFloat("##skypower", &p, 1, maxW, "%.0f W", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp)) s.setup.powerW = p;
    if (ImGui::IsItemDeactivatedAfterEdit()) { save(); if (!s.demo) sw::Client::instance().configure(s.setup); }
    // Space is the same as holding the button, from a fresh press outside a text field
    static bool space = false;
    if (ImGui::IsKeyPressed(ImGuiKey_Space, false) && !ImGui::GetIO().WantTextInput && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup)) space = true;
    if (!ImGui::IsKeyDown(ImGuiKey_Space)) space = false;
    const ImVec2 big(-1, ImGui::GetFrameHeight() * (tight ? 1.4f : 2.f));
    const bool on = transmitting() && (s.demo || s.snap.onAir);
    if (on) { ImGui::PushStyleColor(ImGuiCol_Button, t.error); ImGui::PushStyleColor(ImGuiCol_ButtonHovered, t.error); ImGui::PushStyleColor(ImGuiCol_ButtonActive, t.error); }
    ImGui::BeginDisabled(!can);
    const std::string label = std::string(on ? tr("ON AIR") : s.txTab == 0 ? tr("Hold to talk") : tr("Hold to key")) + "###skyptt";
    ImGui::Button(label.c_str(), big);
    const bool held = can && (ImGui::IsItemActive() || space);
    ImGui::EndDisabled();
    if (on) ImGui::PopStyleColor(3);
    if (on) txMetersLine(a);
    if (s.txTab == 0) {
        keyHold(a, false); pttHold(a, held);
        if (talking() || sendingFile()) ImGui::ProgressBar(std::sqrt(txLevel()), ImVec2(-1, 5 * gUi), "");
        if (sendingFile()) {
            ImGui::PushID("file");
            if (ImGui::Button(tr("Stop"), ImVec2(-1, 0))) stopTx();
            ImGui::PopID();
        } else {
            ImGui::BeginDisabled(!can || transmitting());
            if (ImGui::Button(tr("Send a file"), ImVec2(-1, 0))) sendFile(a, openFileDialog());
            ImGui::EndDisabled();
        }
    } else {
        pttHold(a, false); keyHold(a, held);
        ImGui::SetNextItemWidth(-1);
        const bool enter = ImGui::InputTextWithHint("##skycw", tr("Type and press Enter"), s.cwText, sizeof s.cwText, ImGuiInputTextFlags_EnterReturnsTrue);
        if (enter && can) { sendCw(a, s.cwText); s.cwText[0] = 0; }
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
        ImGui::SliderInt("##skywpm", &s.wpm, 8, 35, "%d WPM");
        if (ImGui::IsItemDeactivatedAfterEdit()) save();
        ImGui::SameLine();
        if (ImGui::Button(tr("Stop"), ImVec2(-1, 0))) stopTx();
    }
    if (!txMessage().empty()) { ImGui::PushTextWrapPos(0); ImGui::TextColored(t.error, "%s", tr(txMessage().c_str())); ImGui::PopTextWrapPos(); }
    heardAt(tight);
    ImGui::SetNextItemWidth(-1);
    if (ImGui::BeginCombo("##skymode", tr("Other modes in TX"), ImGuiComboFlags_HeightLarge)) {
        for (const auto& m : dect2::txModes())
            if (ImGui::Selectable(m.name)) {
                stopTx();
                txapi::selectMode(a, m.id);
                txapi::setFrequencyMhz(txHz(a) / 1e6);
                txOpenSkywave();
            }
        ImGui::EndCombo();
    }
}

void chatAndLog() {
    State& s = st();
    // GNU Radio and the like can transmit through the engine
    if (s.snap.externalTx) { ImGui::PushTextWrapPos(0); ImGui::TextColored(kit::tokens().error, "%s", tr("On air from another program")); ImGui::PopTextWrapPos(); }
    if (!ImGui::BeginTabBar("##skytabs")) return;
    if (ImGui::BeginTabItem(trw("Chat"))) {
        const float inputH = ImGui::GetFrameHeightWithSpacing();
        ImGui::BeginChild("##skychatlines", ImVec2(0, -inputH));
        for (const auto& c : s.snap.chat) {
            if (c.timeMs > 0) { ImGui::TextDisabled("%s", utc(c.timeMs, "%H:%M").c_str()); ImGui::SameLine(); }
            ImGui::TextColored(kit::tokens().accent, "%s", c.from.c_str());
            ImGui::SameLine();
            ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(c.text.c_str()); ImGui::PopTextWrapPos();
        }
        if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1);
        ImGui::EndChild();
        // offline the message stays in the box until it can be sent
        const bool online = s.demo || s.snap.link == sw::LinkState::Online;
        ImGui::BeginDisabled(!online);
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputTextWithHint("##skychat", online ? tr("Message") : tr("Not connected"), s.chat, sizeof s.chat, ImGuiInputTextFlags_EnterReturnsTrue) && s.chat[0] && online) {
            if (!s.demo) sw::Client::instance().sendChat("main", s.chat);
            s.chat[0] = 0;
        }
        ImGui::EndDisabled();
        if (!online && !s.snap.reason.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr(s.snap.reason.c_str()));
        ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem(trw("Log"))) {
        ImGui::BeginChild("##skyloglines");
        if (!s.contacts.empty()) {
            ImGui::SeparatorText(tr("Contacts"));
            for (auto it = s.contacts.rbegin(); it != s.contacts.rend(); ++it) {
                const sw::Contact& c = it->c;
                ImGui::BeginGroup();
                ImGui::TextDisabled("%s", utc(c.timeMs, "%H:%M").c_str()); ImGui::SameLine();
                ImGui::TextColored(kit::tokens().accent, "%s", c.call.c_str()); ImGui::SameLine();
                ImGui::PushTextWrapPos(0); ImGui::Text("%.3f %s %s/%s", c.freqHz / 1e6, modeName(c.mode).c_str(), c.rstSent.c_str(), c.rstRcvd.c_str()); ImGui::PopTextWrapPos();
                ImGui::EndGroup();
                ImGui::SetItemTooltip("%s UTC %s", utc(c.timeMs, "%Y-%m-%d %H:%M").c_str(), c.grid.c_str());
            }
            ImGui::SeparatorText(tr("Log"));
        }
        for (auto it = s.log.rbegin(); it != s.log.rend(); ++it) {
            ImGui::TextDisabled("%s", it->time.c_str()); ImGui::SameLine();
            ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(it->text.c_str()); ImGui::PopTextWrapPos();
        }
        ImGui::EndChild();
        ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
}

}  // namespace skyui
