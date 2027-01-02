// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Elektro-L N3 / N4 / N5 HRIT / LRIT screens: the same xRIT product list as GOES, with satellite and link presets.
#include "app.h"
#include "ui/ui_common.h"
#include "../goes/product_view.h"
#include "platform/platform.h"
#include "dect2/elektro/elektro_rx.h"
#include "dect2/elektro/elektro_tel.h"
#include "dect2/goes/goes_proto.h"
#include "state/per_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using dect2::ElektroTelemetry;
using dect2::GoesTelemetry;

const char* const kCraft[] = {"Elektro-L N3 (76°E)", "Elektro-L N4 (165.8°E)", "Elektro-L N5 (14.5°W)"};
const char* const kLink[] = {"HRIT 665.4 ksym/s", "HRIT 1.0 Msym/s", "LRIT 128 ksym/s", "LRIT 64 ksym/s", "GGAK 5 ksym/s (1693 MHz)", "LRIT 294 ksym/s", "HRIT 1.15 Msym/s OQPSK"};

struct State {
    bool loaded = false;
    int craft = 0, link = 0; PerRx<int> appliedCraft{-1}, appliedLink{-1};
};
State S;

productview::View gProducts({
    .key = "elektro", .folder = "elektro", .widgetPrefix = "el", .galleryName = "Elektro-L",
    .saveTip = N_("The product shown, into <data folder>/elektro/: images as PNG, pictures and ZIP files as they came, text as .txt"),
    .autoSaveTip = N_("Every product once it is complete, into <data folder>/elektro/"),
    .noaaFiles = true, .cropToReceived = false,
});

void loadState() {
    modeset::Load once(S.loaded);
    if (!once) return;
    gProducts.loadSettings();
    S.craft = std::clamp((int)plat::prefs().getI("elektroCraft", 0), 0, 2);
    S.link = std::clamp((int)plat::prefs().getI("elektroLink", 0), 0, 6);
}

bool live(const App& a) { return a.rx.standard == 81; }  // family 80 / stdMode 82

void ggakTab(App& a) {
    const dect2::GgakTelemetry& t = a.rx.elektro.ggak;
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", "GGAK is space-weather telemetry (magnetometer and particle detectors), not pictures. 5 ksym/s PCM/PM on 1693 MHz. Receive only.");
    ImGui::PopTextWrapPos();
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    ImGui::TextUnformatted(dect2::elektroSummary(a.rx.elektro).c_str());
    static bool logging = false;
    if (ImGui::Checkbox(tr("Log every frame to a file"), &logging)) a.engine.elektro().ggak().setLogFile(logging ? plat::dataDir() + "/elektro_ggak.csv" : std::string());
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("elektro_ggak.csv in the data folder: the time and the bytes of every frame, to work out the format from."));
    if (t.magOk) ImGui::Text(tr("B  %.0f  %.0f  %.0f nT   |B| %.0f nT  (first int16 triple after the header; unverified mapping)"), t.bx, t.by, t.bz, t.bmag);
    if (!ImGui::BeginTable("##ggakf", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollY)) return;
    ImGui::TableSetupColumn(tr("Marker"));
    ImGui::TableSetupColumn("Sub");
    ImGui::TableSetupColumn(tr("Timestamp"));
    ImGui::TableSetupColumn("CRC");
    ImGui::TableSetupColumn("B (nT)");
    ImGui::TableSetupScrollFreeze(0, 1);
    tablew::headersRow();
    for (const auto& f : t.frames) {
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::Text("%d", f.marker);
        ImGui::TableNextColumn(); ImGui::Text("%d", f.sub);
        ImGui::TableNextColumn(); ImGui::Text("%llu", (unsigned long long)f.timestamp);
        ImGui::TableNextColumn(); ImGui::TextUnformatted(f.crcOk ? "ok" : "bad");
        ImGui::TableNextColumn();
        if (f.magOk) ImGui::Text("%.0f %.0f %.0f", f.bx, f.by, f.bz);
        else ImGui::TextDisabled("—");
    }
    ImGui::EndTable();
}

void tab(App& a) {
    loadState();
    if (dect2::elektroIsGgak(S.link)) { ggakTab(a); return; }
    const GoesTelemetry& t = a.rx.elektro.hrit;
    const bool on = live(a);
    if (on) gProducts.saveNew(t.products);
    const auto sel = gProducts.toolbar(t.products, on);
    if (gProducts.toolbarEnd()) a.engine.elektro().clearProducts();
    if (!sel) {
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", !a.engine.running() ? "Start the receiver. Elektro-L HRIT needs a dish (about 1 m, or a 1.7 GHz grid antenna) pointed at N3, N4 or N5, with an LNA and filter at the feed. Receive only."
                                                      : on ? dect2::elektroSummary(a.rx.elektro).c_str() : "starting");
        ImGui::PopTextWrapPos();
        return;
    }
    gProducts.show(a, *sel);
}

void list(App& a) {
    loadState();
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    if (dect2::elektroIsGgak(S.link)) {
        const dect2::GgakTelemetry& t = a.rx.elektro.ggak;
        if (t.frames.empty()) { ImGui::TextDisabled(tr("no GGAK frames yet")); return; }
        for (const auto& f : t.frames) {
            ImGui::Text("m%d/%d %s", f.marker, f.sub, f.crcOk ? "crc" : "bad");
        }
        return;
    }
    const GoesTelemetry& t = a.rx.elektro.hrit;
    gProducts.list(t.products);
}

void receiver(App& a) {
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    const ElektroTelemetry& e = a.rx.elektro;
    if (dect2::elektroIsGgak(e.link)) {
        const dect2::GgakTelemetry& t = e.ggak;
        kvRow(a, "state", "%s", dect2::elektroSummary(e).c_str());
        kvRow(a, "satellite", "%s, %s", dect2::elektroCraftName(e.craft), dect2::elektroCraftPos(e.craft));
        kvRow(a, "link", "GGAK PCM/PM 5 ksym/s, 1693 MHz (receive only)");
        kvRow(a, "carrier", "offset %+.2f kHz, %s, lock %.2f, Es/N0 %.1f dB", t.cfoHz / 1e3, t.carrierLock ? "locked" : "searching", t.lockMetric, t.snrDb);
        kvRow(a, "frames", "%llu good CRC, %llu bad, last marker %d / sub %d", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad, t.lastMarker, t.lastSub);
        kvRow(a, N_("timestamp"), "%llu", (unsigned long long)t.lastTimestamp);
        if (t.magOk) kvRow(a, N_("B (unverified)"), "%.0f  %.0f  %.0f nT, |B| %.0f nT", t.bx, t.by, t.bz, t.bmag);
        kvRow(a, "input", "%.3f Msps, %.1f dBFS", t.inputRate / 1e6, t.levelDb);
        if (!t.log.empty()) {
            ImGui::Spacing(); ImGui::TextDisabled(tr("Log"));
            ImGui::PushFont(a.mono, 0);
            for (size_t i = 0; i < t.log.size() && i < 20; i++) { ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(t.log[i].c_str()); ImGui::PopTextWrapPos(); }
            ImGui::PopFont();
        }
        return;
    }
    const GoesTelemetry& t = e.hrit;
    kvRow(a, "state", "%s", dect2::elektroSummary(e).c_str());
    kvRow(a, "satellite", "%s, %s", dect2::elektroCraftName(e.craft), dect2::elektroCraftPos(e.craft));
    kvRow(a, "link", "%s", dect2::elektroLinkName(e.link));
    kvRow(a, "carrier", "offset %+.2f kHz, %s, lock %.2f, Es/N0 %.1f dB", t.cfoHz / 1e3, t.carrierLock ? "locked" : "searching", t.lockMetric, t.snrDb);
    const double want = dect2::elektroSymbolRate(e.link);
    kvRow(a, "symbol clock", "%.1f ksym/s (%+.0f ppm)", t.symbolRate / 1e3, (t.symbolRate / want - 1) * 1e6);
    kvRow(a, N_("code"), "K = 7, r = 1/2, second output %s", t.invertedG2 ? "inverted (CCSDS)" : "plain");
    kvRow(a, "frames", "%llu good, %llu failed RS, %llu bytes corrected (%.3f%% now)%s", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad,
          (unsigned long long)t.rsCorrected, t.rsByteErrors * 100, t.frameLock ? ", in sync" : "");
    if (t.scid >= 0) kvRow(a, "VCDU", "spacecraft %d, %llu VCDUs, %llu fill, %llu gaps", t.scid, (unsigned long long)t.vcdus, (unsigned long long)t.fillVcdus, (unsigned long long)t.vcduGaps);
    kvRow(a, "packets", "%llu, %llu CRC errors", (unsigned long long)t.packets, (unsigned long long)t.crcErrors);
    kvRow(a, "files", "%llu, %llu with errors, %zu products kept", (unsigned long long)t.files, (unsigned long long)t.fileErrors, t.products.size());
    kvRow(a, "input", "%.3f Msps, %.1f dBFS", t.inputRate / 1e6, t.levelDb);
    smart5GeoCard(a);   // round-5 smart checks (app/smart5, docs/SMART5-UI-3.9.md)
}

void panels(App& a) {
    const GoesTelemetry& t = dect2::elektroIsGgak(S.link) ? GoesTelemetry{} : a.rx.elektro.hrit;
    std::vector<cf32> pts;
    if (live(a) && dect2::elektroIsGgak(S.link)) pts = a.rx.elektro.ggak.constellation;
    else if (live(a)) pts = t.constellation;
    const float H = ImGui::GetContentRegionAvail().y;
    const float sz = std::max(50.f, H - ImGui::GetTextLineHeightWithSpacing() - 6);
    ImGui::BeginGroup();
    captionFit(sz, "Symbols");
    scatter("##elc", pts, ImVec2(sz, sz), 2.0, pal::okGreen());
    ImGui::EndGroup();
}

void status(App& a) {
    const bool on = live(a);
    const ElektroTelemetry& e = a.rx.elektro;
    StatusPanel panel;
    statusIqLamp(a);
    lamp("Carrier", !on ? 0 : e.hrit.state >= 1 ? 1 : 0); flowNext(10 * gUi);
    lamp("Frames", !on ? 0 : e.hrit.state >= 3 ? 1 : e.hrit.state == 2 ? 2 : 0); flowNext(10 * gUi);
    statusBarState(a, on, [&] { return dect2::elektroSummary(e); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = dect2::elektroCraftName(S.craft);
    if (live(a)) l2 = dect2::elektroSummary(a.rx.elektro);
}

void tick(App& a) {
    loadState();
    if (S.appliedCraft != S.craft) { a.engine.elektro().setCraft(S.craft); S.appliedCraft = S.craft; }
    if (S.appliedLink != S.link) { a.engine.elektro().setLink(S.link); S.appliedLink = S.link; }
    if (live(a)) gProducts.saveNew(a.rx.elektro.hrit.products);
    if (live(a)) gProducts.publishNew(a.rx.elektro.hrit.products);
}

void tuner(App& a, bool& retune) {
    loadState();
    ImGui::TextDisabled(tr("Satellite"));
    sameLineIf(90 * gUi, 5 * gUi);
    ImGui::SetNextItemWidth(220 * gUi);
    if (ImGui::Combo("##elcraft", &S.craft, kCraft, 3)) {
        plat::prefs().setI("elektroCraft", S.craft); plat::prefs().flush();
        a.engine.elektro().setCraft(S.craft); S.appliedCraft = S.craft;
        tuneFreq(a, dect2::elektroCraftMhz(S.craft)); retune = true;
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Elektro-L N3 at 76°E, N4 at 165.8°E, N5 at 14.5°W. All three send L-band HRIT around 1691 MHz."));
    flowNext(12 * gUi);
    ImGui::TextDisabled(tr("Link"));
    sameLineIf(90 * gUi, 5 * gUi);
    ImGui::SetNextItemWidth(180 * gUi);
    if (ImGui::Combo("##ellink", &S.link, kLink, 7)) {
        plat::prefs().setI("elektroLink", S.link); plat::prefs().flush();
        a.engine.elektro().setLink(S.link); S.appliedLink = S.link;
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("HRIT 665.4 ksym/s is the usual Elektro-L L-band broadcast. LRIT is slower (64 or 128 ksym/s), sometimes on 1693 MHz."));
    flowNext(12 * gUi);
    ImGui::TextDisabled(tr("Frequency"));
    sameLineIf(90 * gUi, 5 * gUi);
    if (ImGui::Button("1691 MHz")) { tuneFreq(a, 1691.0); retune = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("L-band HRIT (and often LRIT). Point a dish with an LNA at the satellite; receive only, nothing is transmitted."));
    flowNext(8 * gUi);
    if (ImGui::Button("1693 MHz")) { tuneFreq(a, 1693.0); retune = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Alternate LRIT listing for some Elektro-L spacecraft."));
    flowEnd();
}

void meters(const App& a, std::vector<ModeMeter>& out) {
    const GoesTelemetry& t = a.rx.elektro.hrit;
    out.push_back({"Es/N0  dB", "%.1f", t.snrDb, 0, 15, t.snrDb >= 6 ? 1 : t.snrDb >= 3 ? 2 : 3});
    const double fps = t.rateHist.empty() ? 0.0 : t.rateHist.back();
    out.push_back({"FRAMES/s", "%.0f", fps, 0, 60, t.state >= 3 ? 1 : 0});
}

} // namespace

extern const ModeUi kElektroUi;
const ModeUi kElektroUi = {
    .sideTitle = "PRODUCTS",
    .tabName = "Products",
    .tabIcon = Ic::Camera,
    .tab = tab,
    .receiver = receiver,
    .list = list,
    .panels = panels,
    .status = status,
    .summary = summary,
    .tuner = tuner,
    .tick = tick,
    .meters = meters,
};
