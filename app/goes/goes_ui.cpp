// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES HRIT screens: the product list (full disk, mesoscale, CONUS and relayed images, EMWIN text, admin messages) on the right; the
// selected product in the Products tab: an image that grows as its lines arrive (Rice and plain images; JPEG / GIF once complete) or
// its text (EMWIN ZIP files unpacked); Save, and Save automatically into <data folder>/goes/. The receiver's state and the constellation.
// A dish (about 1 m, or a grid) with an LNA at the feed is needed: a note says so while nothing is received.
#include "dect2/common/incognito.h"
#include "dect2/goes/emwin_parse.h"
#include "app.h"
#include "ui/ui_common.h"
#include "product_view.h"
#include "ease/ease_ui.h"
#include "map/wx_overlay.h"
#include "platform/platform.h"
#include "dect2/goes/goes_proto.h"
#include "dect2/goes/goes_rx.h"
#include "dect2/goes/goes_tel.h"
#include "state/per_rx.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <mutex>
#include <string>
#include <vector>

namespace {

using dect2::GoesTelemetry;
using dect2::goes::Product;

struct State {
    bool loaded = false, caduSet = false;
    bool saveCadu = false;                // write the good frames to <data folder>/goes/frames.cadu
    int link = 0; PerRx<int> appliedLink{-1};       // 0 GOES-R HRIT 927 ksym/s, 1 GOES-N / O / P LRIT 293.883 ksym/s
};
State S;

productview::View gProducts({
    .key = "goes", .folder = "goes", .widgetPrefix = "goes", .galleryName = "GOES HRIT",
    .saveTip = N_("The product shown, into <data folder>/goes/: images as PNG, pictures and ZIP files as they came, text as .txt"),
    .autoSaveTip = N_("Every product once it is complete, into <data folder>/goes/"),
    .noaaFiles = true, .cropToReceived = false,
});

void loadState() {
    modeset::Load once(S.loaded);
    if (!once) return;
    gProducts.loadSettings();
    S.saveCadu = plat::prefs().getB("goesSaveCadu", false);
    S.link = std::clamp((int)plat::prefs().getI("goesLink", 0), 0, 1);
}

// good frames as 1024 byte CADUs (sync word, then the derandomised 1020 bytes), the file other decoders write too: compare or feed it back
std::mutex gCaduMu;
dect2::SaveStream gCadu;
void setCaduSaving(App& a, bool on) {
    {
        std::lock_guard<std::mutex> lk(gCaduMu);
        if (gCadu.is_open()) gCadu.close();
        if (on) {
            const std::string path = plat::dataDir() + "/goes/frames.cadu";
            std::error_code ec;
            std::filesystem::create_directories(std::filesystem::path(reinterpret_cast<const char8_t*>((plat::dataDir() + "/goes").c_str())), ec);
            gCadu.open(std::filesystem::path(reinterpret_cast<const char8_t*>(path.c_str())), std::ios::binary | std::ios::app);
        }
    }
    a.engine.goes().setCaduCallback(on ? std::function<void(const uint8_t*)>([](const uint8_t* f) {
        std::lock_guard<std::mutex> lk(gCaduMu);
        if (gCadu.is_open()) gCadu.write((const char*)f, 1024);
    }) : std::function<void(const uint8_t*)>());
}

bool live(const App& a) { return a.rx.standard == 61; }   // the engine reports its standard code minus one

// the full disk on the map (Decode > Map), rows not received yet clear
void showOnMap(const App& a, const Product& p) {
    if (p.kind != dect2::goes::KFullDisk || p.w <= 0 || !wxoverlay::wanted(a, 10.0)) return;
    std::vector<uint32_t> px; int w = 0, hh = 0; uint64_t ver = 0;
    {
        std::lock_guard<std::mutex> lk(p.mu);
        const int step = std::max(1, (std::max(p.w, p.h) + 2047) / 2048);
        w = p.w / step; hh = p.h / step; ver = p.version;
        px.assign((size_t)w * hh, 0u);
        for (int y = 0; y < hh; y++) {
            const size_t sy = (size_t)y * step;
            if (sy >= p.rowDone.size() || !p.rowDone[sy]) continue;
            const uint8_t* r = p.pix.data() + sy * p.w;
            for (int x = 0; x < w; x++) { const uint32_t v = r[(size_t)x * step]; px[(size_t)y * w + x] = 0xFF000000u | v << 16 | v << 8 | v; }
        }
    }
    wxoverlay::setGeos(p.id, ver, p.name, w, hh, px);
}

// an NWS bulletin: what it is and where it applies
void bulletinHeader(const std::string& txt) {
    const dect2::EmwinBulletin b = dect2::emwinParse(txt);
    if (b.ok) {
        ImGui::Text("%s  %s", b.awips.empty() ? b.wmoHeader.c_str() : b.awips.c_str(), b.headline.c_str());
        if (!b.vtec.empty()) { ImGui::SameLine(); ImGui::TextColored(b.severity >= 3 ? ImVec4(1, 0.4f, 0.3f, 1) : ImVec4(0.9f, 0.75f, 0.3f, 1), "%s.%s %s", b.vtec[0].phenomenon.c_str(), b.vtec[0].significance.c_str(), b.vtec[0].action.c_str()); }
        if (!b.ugc.empty()) ImGui::TextDisabled("%zu %s, %zu %s", b.ugc.size(), tr("areas"), b.polygon.size(), tr("polygon points"));
    }
}

// ---------------------------------------------------------------- tabs
void tab(App& a) {
    loadState();
    if (!S.caduSet) { S.caduSet = true; if (S.saveCadu) setCaduSaving(a, true); }
    const GoesTelemetry& t = a.rx.goes;
    const bool on = live(a);
    if (on) gProducts.saveNew(t.products);
    const auto sel = gProducts.toolbar(t.products, on);
    if (ImGui::Checkbox(tr("Save CADU"), &S.saveCadu)) { plat::prefs().setB("goesSaveCadu", S.saveCadu); plat::prefs().flush(); setCaduSaving(a, S.saveCadu); }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Every frame Reed-Solomon passes, as 1024 byte CADUs into <data folder>/goes/frames.cadu (the same kind of file SatDump writes), to compare decoders"));
    flowNext(5 * gUi);
    if (ImGui::Button(tr("Open CADU"))) {
        const std::string f = plat::openFileDialog();
        if (!f.empty()) {
            std::ifstream in(std::filesystem::path(reinterpret_cast<const char8_t*>(f.c_str())), std::ios::binary);
            std::vector<uint8_t> d((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            if (d.size() >= 1024) { a.engine.goes().importCadu(std::move(d)); gProducts.msg = "CADU file read, decoding"; }
            else gProducts.msg = "not a CADU file";
        }
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Decode a .cadu file (1024 byte frames, from this program or SatDump) through Reed-Solomon, the packets and the files; GOES HRIT must be running"));
    flowNext(5 * gUi);
    if (gProducts.toolbarEnd()) a.engine.goes().clearProducts();
    if (!sel) {
        ImGui::Spacing();
        ImGui::PushTextWrapPos(0);
        ImGui::TextDisabled("%s", !a.engine.running() ? "Start the receiver. GOES HRIT needs a dish (about 1 m, or a 1.7 GHz grid antenna) pointed at the satellite, with an LNA and filter at the feed."
                                                      : on ? dect2::goesSummary(t).c_str() : "starting");
        ImGui::PopTextWrapPos();
        return;
    }
    showOnMap(a, *sel);
    gProducts.show(a, *sel, bulletinHeader);
}

void list(App& a) {
    loadState();
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    const GoesTelemetry& t = a.rx.goes;
    gProducts.list(t.products);
}

void receiver(App& a) {
    easeui::alignButton(a, "goes", a.rx.goes.snrDb, live(a) && a.rx.goes.snrDb > 0);
    if (!live(a)) { ImGui::TextDisabled("%s", a.engine.running() ? "starting" : "stopped"); return; }
    const GoesTelemetry& t = a.rx.goes;
    kvRow(a, "state", "%s", dect2::goesSummary(t).c_str());
    kvRow(a, "carrier", "offset %+.2f kHz, %s, lock %.2f, Es/N0 %.1f dB", t.cfoHz / 1e3, t.carrierLock ? "locked" : "searching", t.lockMetric, t.snrDb);
    kvRow(a, "symbol clock", "%.1f ksym/s (%+.0f ppm)", t.symbolRate / 1e3, (t.symbolRate / 927000.0 - 1) * 1e6);
    kvRow(a, "code", "K = 7, r = 1/2, second output %s; Reed-Solomon (255,223) x4, %s basis", t.invertedG2 ? "inverted (CCSDS)" : "plain", t.rsDualBasis ? "dual" : "conventional");
    kvRow(a, "frames", "%llu good, %llu failed RS, %llu bytes corrected (%.3f%% now)%s", (unsigned long long)t.blocksOk, (unsigned long long)t.blocksBad,
          (unsigned long long)t.rsCorrected, t.rsByteErrors * 100, t.frameLock ? ", in sync" : "");
    if (t.scid >= 0) kvRow(a, "VCDU", "spacecraft %d, %llu VCDUs, %llu fill, %llu gaps", t.scid, (unsigned long long)t.vcdus, (unsigned long long)t.fillVcdus, (unsigned long long)t.vcduGaps);
    if (!t.vcids.empty()) {
        std::string s;
        for (const auto& v : t.vcids) { if (!s.empty()) s += ", "; s += std::to_string(v.first) + ": " + std::to_string(v.second); }
        kvRow(a, N_("virtual channels"), "%s", s.c_str());
    }
    kvRow(a, "packets", "%llu, %llu CRC errors", (unsigned long long)t.packets, (unsigned long long)t.crcErrors);
    kvRow(a, "files", "%llu, %llu with errors, %zu products kept", (unsigned long long)t.files, (unsigned long long)t.fileErrors, t.products.size());
    kvRow(a, "input", "%.3f Msps, %.1f dBFS", t.inputRate / 1e6, t.levelDb);
    kvRow(a, "signal time", "%.1f s", t.timeSec);
    if (!t.log.empty()) {
        ImGui::Spacing();
        ImGui::TextDisabled(tr("Log"));
        ImGui::PushFont(a.mono, 0);
        for (size_t i = 0; i < t.log.size() && i < 40; i++) { ImGui::PushTextWrapPos(0); ImGui::TextUnformatted(t.log[i].c_str()); ImGui::PopTextWrapPos(); }
        ImGui::PopFont();
    }
    smart5GeoCard(a);   // round-5 smart checks (app/smart5, docs/SMART5-UI-3.9.md)
}

void panels(App& a) {
    const GoesTelemetry& t = a.rx.goes;
    const float H = ImGui::GetContentRegionAvail().y;
    const float sz = std::max(50.f, H - ImGui::GetTextLineHeightWithSpacing() - 6);
    ImGui::BeginGroup();
    captionFit(sz, "Symbols");
    std::vector<cf32> pts;
    if (live(a)) pts = t.constellation;
    scatter("##goesc", pts, ImVec2(sz, sz), 2.0, pal::okGreen());
    ImGui::EndGroup();
}

void status(App& a) {
    const bool on = live(a);
    const GoesTelemetry& t = a.rx.goes;
    StatusPanel panel;
    statusIqLamp(a);
    lamp("Carrier", !on ? 0 : t.state >= 1 ? 1 : 0); flowNext(10 * gUi);
    lamp("Frames", !on ? 0 : t.state >= 3 ? 1 : t.state == 2 ? 2 : 0); flowNext(10 * gUi);
    statusBarState(a, on, [&] { return dect2::goesSummary(t); });
}

void summary(const App& a, std::string& l1, std::string& l2) {
    l1 = "GOES HRIT";
    if (live(a)) l2 = dect2::goesSummary(a.rx.goes);
}

// The GOES-N / O / P LRIT broadcast (1691.0 MHz) uses the same CCSDS frames and LRIT files as the GOES-R HRIT, at 293.883 ksym/s
double linkSymbolRate(int link) { return link == 1 ? 293883.0 : 927000.0; }
double linkMhz(int link) { return link == 1 ? 1691.0 : 1694.1; }

void tick(App& a) {
    loadState();
    if (S.appliedLink != S.link) { a.engine.goes().setSymbolRate(linkSymbolRate(S.link)); S.appliedLink = S.link; }
    if (live(a)) gProducts.saveNew(a.rx.goes.products);
    if (live(a)) gProducts.publishNew(a.rx.goes.products);
}

void tuner(App& a, bool& retune) {
    ImGui::TextDisabled(tr("Frequency"));
    sameLineIf(90 * gUi, 5 * gUi);
    loadState();
    if (ImGui::Button(S.link == 1 ? "1691.0 MHz" : "1694.1 MHz")) { tuneFreq(a, linkMhz(S.link)); retune = true; }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", S.link == 1 ? tr("GOES-N / O / P LRIT (BPSK 293.883 ksym/s): the older series, now retired or stored; recordings and spare satellites.")
                                                                   : tr("GOES-16 / 18 / 19 HRIT and EMWIN (BPSK 927 ksym/s). Point a dish (about 1 m, or a grid antenna) at the satellite with an LNA and a 1.7 GHz filter at the feed; the signal is far below the noise of a plain antenna."));
    flowEnd();
    ImGui::TextDisabled("%s", tr("Link"));
    sameLineIf(90 * gUi, 5 * gUi);
    const char* links[2] = {tr("GOES-R HRIT, 927 ksym/s"), tr("GOES-N/O/P LRIT, 293.883 ksym/s")};
    ImGui::SetNextItemWidth(std::min(230 * gUi, ImGui::GetContentRegionAvail().x));
    if (ImGui::Combo("##goeslink", &S.link, links, 2)) {
        plat::prefs().setI("goesLink", S.link); plat::prefs().flush();
        a.engine.goes().setSymbolRate(linkSymbolRate(S.link)); S.appliedLink = S.link;
        tuneFreq(a, linkMhz(S.link)); retune = true;
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Both links carry the same CCSDS frames and LRIT files; only the symbol rate and the frequency differ."));
    flowEnd();
}

void meters(const App& a, std::vector<ModeMeter>& out) {
    const GoesTelemetry& t = a.rx.goes;
    out.push_back({"Es/N0  dB", "%.1f", t.snrDb, 0, 15, t.snrDb >= 6 ? 1 : t.snrDb >= 3 ? 2 : 3});
    const double fps = t.rateHist.empty() ? 0.0 : t.rateHist.back();
    out.push_back({"FRAMES/s", "%.0f", fps, 0, 60, t.state >= 3 ? 1 : 0});
}

} // namespace

extern const ModeUi kGoesUi;
const ModeUi kGoesUi = {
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
