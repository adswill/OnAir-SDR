// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FengYun geostationary screens (FY-4A / FY-4B LRIT, FY-4A HRIT-II/III, FY-2 S-VISSR): the same product list and picture viewer as GOES and Elektro-L,
// the DVB-S2 / BPSK lock stages of the link, the bit error ratio of S-VISSR and a plain-text hint when nothing decodes.
#include "app.h"
#include "ui/ui_common.h"
#include "../goes/product_view.h"
#include "platform/platform.h"
#include "dect2/fygeo/fygeo_rx.h"
#include "dect2/fygeo/fygeo_tel.h"
#include "dect2/goes/goes_proto.h"
#include "state/per_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using dect2::FygeoTelemetry;

struct State {
    bool loaded = false;
    PerRx<int> appliedRate[3] = {-1, -1, -1};
    int sat = 0;                               // the LRIT mode's satellite: 0 FY-4A, 1 FY-4B
    PerRx<bool> satApplied{false};
    float symKsym[4] = {0, 0, 0, 0};          // custom symbol rate (ksym/s) a link; 0 = the link's own
};
State S;

productview::View gProducts({
    .key = "fygeo", .folder = "fengyun", .widgetPrefix = "fy", .galleryName = "FengYun",
    .saveTip = N_("The product shown, into <data folder>/fengyun/: images as PNG, other files as they came, text as .txt"),
    .autoSaveTip = N_("Every product once it is complete, into <data folder>/fengyun/"),
    .noaaFiles = false, .cropToReceived = true,
});

void loadState() {
    modeset::Load once(S.loaded);
    if (!once) return;
    S.satApplied.reset();
    gProducts.loadSettings();
    S.sat = std::clamp((int)plat::prefs().getI("fygeoSat", 0), 0, 1);
    for (int l = 0; l < 4; l++) S.symKsym[l] = (float)plat::prefs().getD(("fygeoSym" + std::to_string(l)).c_str(), 0.0);
}

// F: the mode (0 FY-4 LRIT, 1 FY-4A HRIT-II/III, 2 FY-2 S-VISSR; family 232 + F, active standard 233 + F). The link (the satellite of the LRIT mode) comes from the receiver.
template <int F> bool live(const App& a) { return a.rx.standard == 233 + F; }
template <int F> int linkNow(const App& a) { return F == 0 ? (live<F>(a) ? a.rx.fygeo.link : S.sat) : F == 1 ? dect2::kFy4aHrit : dect2::kFy2Svissr; }

const char* const kDish[4] = {
    "FY-4A LRIT (1697 MHz, DVB-S2 QPSK 2/5, 90 ksym/s) is a narrow signal: a dish of about 1 m with an LNA and a 1.7 GHz band-pass filter at the feed, pointed at 104.7°E.",
    "FY-4B LRIT (1697 MHz, DVB-S2 QPSK 8/9, 120 ksym/s): a dish of about 1 m with an LNA and a 1.7 GHz band-pass filter at the feed, pointed at FY-4B (its slot changes, check its current longitude).",
    "FY-4A HRIT-II/III (1679 MHz, DVB-S2 QPSK 5/6, 1 Msym/s) needs more gain: a dish of about 1.2 m or more with an LNA and a filter at the feed, pointed at 104.7°E.",
    "FY-2 S-VISSR (1687.5 MHz, BPSK 660 ksym/s) with a dish of about 1.2 m, an LNA and a filter at the feed, pointed at FY-2G (105°E) or FY-2H (79°E). A picture takes about 25 minutes to scan.",
};
const char* const kSat[4] = {"FY-4A, 104.7°E", "FY-4B", "FY-4A, 104.7°E", "FY-2G 105°E / FY-2H 79°E"};

template <int F> void tab(App& a) {
    loadState();
    const FygeoTelemetry& t = a.rx.fygeo;
    const bool on = live<F>(a);
    const int L = linkNow<F>(a);
    if (on) gProducts.saveNew(t.products);
    const auto sel = gProducts.toolbar(t.products, on);
    if (gProducts.toolbarEnd()) a.engine.fygeo().clearProducts();
    if (on && !t.hint.empty() && t.state < 3) {
        ImGui::PushTextWrapPos(0);
        ImGui::TextColored(pal::warnAmber(), "%s", t.hint.c_str());
        ImGui::PopTextWrapPos();
    }
    if (!sel) {
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", !a.engine.running() ? kDish[L] : on ? dect2::fygeoSummary(t).c_str() : "starting");
        ImGui::TextDisabled("%s", "Receive only: nothing is transmitted.");
        ImGui::PopTextWrapPos();
        return;
    }
    gProducts.show(a, *sel);
}

template <int F> void list(App& a) {
    loadState();
    if (!live<F>(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    const FygeoTelemetry& t = a.rx.fygeo;
    gProducts.list(t.products);
}

template <int F> void receiver(App& a) {
    if (!live<F>(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    const FygeoTelemetry& t = a.rx.fygeo;
    const int L = t.link;
    kvRow(a, "state", "%s", dect2::fygeoSummary(t).c_str());
    if (!t.hint.empty()) {
        ImGui::TextDisabled(tr("Why nothing decodes yet")); kvColumn(130 * gUi);
        ImGui::PushTextWrapPos(0); ImGui::TextColored(pal::warnAmber(), "%s", t.hint.c_str()); ImGui::PopTextWrapPos();
    }
    kvRow(a, "satellite", "%s", kSat[L]);
    kvRow(a, "link", "%s, %.4g MHz, %s", dect2::fygeoLinkName(L), dect2::fygeoMhz(L), dect2::fygeoModcodName(L));
    kvRow(a, "carrier", "offset %+.2f kHz, %s, Es/N0 %.1f dB (ideal threshold %.1f dB)", t.cfoHz / 1e3, t.carrierLock ? "locked" : "searching", t.snrDb, dect2::fygeoIdealEsN0(L));
    if (dect2::fygeoIsS2(L)) {
        kvRow(a, "DVB-S2", "%s", t.signalInfo.c_str());
        kvRow(a, N_("lock stages"), "spectrum %s, timing %s, carrier %s, frames %s, LDPC/BCH %s, TS %s", t.s2Spectrum ? "yes" : "no", t.s2Timing ? "yes" : "no", t.s2Carrier ? "yes" : "no",
              t.s2Frame ? "yes" : "no", t.s2Fec ? "yes" : "no", t.s2Ts ? "yes" : "no");
        kvRow(a, "quality", "MER %.1f dB, bit errors before the code %s", t.s2MerDb, t.s2PreFecBer >= 0 ? (std::to_string(t.s2PreFecBer)).c_str() : "-");
        kvRow(a, "frames", "%llu good, %llu failed", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad);
        kvRow(a, N_("transport"), "%llu TS packets, %llu CADUs%s", (unsigned long long)t.tsPackets, (unsigned long long)t.caduCount, t.pids.empty() ? "" : (", PID " + std::to_string(t.pids[0].first)).c_str());
        if (t.scid >= 0) kvRow(a, "VCDU", "spacecraft %d, %llu VCDUs, %llu fill, %llu gaps", t.scid, (unsigned long long)t.vcdus, (unsigned long long)t.fillVcdus, (unsigned long long)t.vcduGaps);
        kvRow(a, "files", "%llu, %llu with errors, %llu picture segments, %llu pictures complete, %llu encrypted", (unsigned long long)t.files, (unsigned long long)t.fileErrors,
              (unsigned long long)t.imageSegments, (unsigned long long)t.imagesDone, (unsigned long long)t.encryptedFiles);
    } else {
        kvRow(a, "symbol clock", "%.1f ksym/s (%+.0f ppm)", t.symbolRate / 1e3, (t.symbolRate / dect2::fygeoSymbolRate(L) - 1) * 1e6);
        kvRow(a, "frames", "%llu lines, %llu syncs (%llu refused), line counter %d, %d pictures", (unsigned long long)t.svFrames, (unsigned long long)t.svSyncs, (unsigned long long)t.svRejected, t.svLine, t.svImages);
        if (t.svPreambleBer >= 0) kvRow(a, "bit errors", "%.2e from the 10000 known preamble bits%s", t.svPreambleBer, t.svDataBer >= 0 ? (", " + std::to_string(t.svDataBer) + " from the zero fill of the frame").c_str() : "");
    }
    kvRow(a, "input", "%.3f Msps, %.1f dBFS", t.inputRate / 1e6, t.levelDb);
    if (!t.log.empty()) {
        ImGui::Spacing(); ImGui::TextDisabled(tr("Log"));
        ImGui::PushFont(a.mono, 0);
        for (size_t i = 0; i < t.log.size() && i < 20; i++) { ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(t.log[i].c_str()); ImGui::PopTextWrapPos(); }
        ImGui::PopFont();
    }
    smart5GeoCard(a);   // round-5 smart checks (app/smart5, docs/SMART5-UI-3.9.md)
}

template <int F> void panels(App& a) {
    std::vector<cf32> pts;
    if (live<F>(a)) pts = a.rx.fygeo.constellation;
    const float H = ImGui::GetContentRegionAvail().y;
    const float sz = std::max(50.f, H - ImGui::GetTextLineHeightWithSpacing() - 6);
    ImGui::BeginGroup();
    captionFit(sz, "Symbols");
    scatter("##fyc", pts, ImVec2(sz, sz), 2.0, pal::okGreen());
    ImGui::EndGroup();
}

template <int F> void status(App& a) {
    const bool on = live<F>(a);
    const FygeoTelemetry& t = a.rx.fygeo;
    statusIqLamp(a);
    lamp("Carrier", !on ? 0 : t.state >= 1 ? 1 : 0); flowNext(10 * gUi);
    lamp(F < 2 ? "DVB-S2" : "Sync", !on ? 0 : t.state >= 2 ? 1 : 0); flowNext(10 * gUi);
    lamp("Data", !on ? 0 : t.state >= 3 ? 1 : t.state == 2 ? 2 : 0); flowNext(10 * gUi);
    statusBarState(a, on, [&] { return dect2::fygeoSummary(t); });
}

template <int F> void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = dect2::fygeoLinkName(linkNow<F>(a));
    if (live<F>(a)) l2 = dect2::fygeoSummary(a.rx.fygeo);
}

template <int F> void tick(App& a) {
    loadState();
    if (F == 0 && !S.satApplied) { a.engine.fygeo().setLritSatellite(S.sat); a.tune.synth.modeOpt[0] = S.sat; S.satApplied = true; }
    const int L = linkNow<F>(a);
    if (S.appliedRate[F] != L * 1000000 + (int)(S.symKsym[L] * 10) + 1) {
        a.engine.fygeo().setSymbolRate((double)S.symKsym[L] * 1e3);
        S.appliedRate[F] = L * 1000000 + (int)(S.symKsym[L] * 10) + 1;
    }
    if (live<F>(a)) { gProducts.saveNew(a.rx.fygeo.products); gProducts.publishNew(a.rx.fygeo.products); }
}

template <int F> void tuner(App& a, bool& retune) {
    loadState();
    if (F == 0) {
        ImGui::TextDisabled(tr("Satellite"));
        sameLineIf(90 * gUi, 5 * gUi);
        ImGui::SetNextItemWidth(std::min(250 * gUi, ImGui::GetContentRegionAvail().x));
        const char* const sats[] = {"FY-4A (90 ksym/s, QPSK 2/5)", "FY-4B (120 ksym/s, QPSK 8/9)"};
        if (ImGui::Combo("##fysat", &S.sat, sats, 2)) {
            plat::prefs().setI("fygeoSat", S.sat); plat::prefs().flush();
            a.engine.fygeo().setLritSatellite(S.sat);
            a.tune.synth.modeOpt[0] = S.sat;       // the built-in test signal follows
            retune = true;
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("FY-4A sends LRIT as DVB-S2 QPSK 2/5 at 90 ksym/s, FY-4B as QPSK 8/9 at 120 ksym/s (both around 1697 MHz). The symbol rate follows the choice."));
        flowNext(12 * gUi);
    }
    const int L = linkNow<F>(a);
    ImGui::TextDisabled(tr("Frequency"));
    sameLineIf(90 * gUi, 5 * gUi);
    char lab[32];
    snprintf(lab, sizeof lab, "%.4g MHz", dect2::fygeoMhz(L));
    if (ImGui::Button(lab)) { tuneFreq(a, dect2::fygeoMhz(L)); retune = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", kDish[L]);
    if (F < 2) {
        flowNext(8 * gUi);
        if (ImGui::Button(F == 1 ? "1697 MHz (LRIT)" : "1679 MHz (HRIT)")) { tuneFreq(a, F == 1 ? 1697.0 : 1679.0); retune = true; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("FengYun-4 sends LRIT around 1697 MHz and HRIT around 1679 MHz"));
    }
    flowNext(12 * gUi);
    ImGui::TextDisabled(tr("Symbol rate"));
    sameLineIf(90 * gUi, 5 * gUi);
    ImGui::SetNextItemWidth(130 * gUi);
    char fmt[48];
    if (S.symKsym[L] > 0) snprintf(fmt, sizeof fmt, "%%.3f ksym/s");
    else snprintf(fmt, sizeof fmt, "auto (%.0f ksym/s)", dect2::fygeoSymbolRate(L) / 1e3);
    if (ImGui::InputFloat("##fysym", &S.symKsym[L], 0.f, 0.f, fmt)) {
        S.symKsym[L] = std::max(0.f, S.symKsym[L]);
        plat::prefs().setD(("fygeoSym" + std::to_string(L)).c_str(), S.symKsym[L]); plat::prefs().flush();
        a.engine.fygeo().setSymbolRate((double)S.symKsym[L] * 1e3); S.appliedRate[F] = L * 1000000 + (int)(S.symKsym[L] * 10) + 1;
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("0 = the link's own rate, found automatically. Type a rate in ksym/s only when a satellite changes it; there is no limit."));
    flowEnd();
}

template <int F> void meters(const App& a, std::vector<ModeMeter>& out) {
    const FygeoTelemetry& t = a.rx.fygeo;
    const int L = linkNow<F>(a);
    const double ideal = dect2::fygeoIdealEsN0(L);
    out.push_back({"Es/N0  dB", "%.1f", t.snrDb, -5, 20, t.snrDb >= ideal + 3 ? 1 : t.snrDb >= ideal ? 2 : 3});
    if (dect2::fygeoIsS2(L)) {
        const double fps = t.rateHist.empty() ? 0.0 : t.rateHist.back();
        out.push_back({"FRAMES/s", "%.0f", fps, 0, 60, t.state >= 3 ? 1 : 0});
    } else {
        out.push_back({"BER  %", "%.2f", std::max(0.0, t.svPreambleBer) * 100, 0, 25, t.svPreambleBer < 0 ? 0 : t.svPreambleBer < 0.01 ? 1 : t.svPreambleBer < 0.05 ? 2 : 3});
    }
}

} // namespace

#define FY_UI(NAME, F) \
    extern const ModeUi NAME; \
    const ModeUi NAME = { \
        .sideTitle = "PRODUCTS", \
        .tabName = "Products", \
        .tabIcon = Ic::Camera, \
        .tab = tab<F>, \
        .receiver = receiver<F>, \
        .list = list<F>, \
        .panels = panels<F>, \
        .status = status<F>, \
        .summary = summary<F>, \
        .tuner = tuner<F>, \
        .tick = tick<F>, \
        .meters = meters<F>, \
    }
FY_UI(kFy4LritUi, 0);
FY_UI(kFy4aHritUi, 1);
FY_UI(kFy2SvissrUi, 2);
