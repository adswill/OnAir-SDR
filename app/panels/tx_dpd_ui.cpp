// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The DPD block of the transmit panel (docs/TX-DPD.md).
//   dpdSettingsPanel  Advanced > Predistortion: on / off, where the observation comes from (a second radio, the transmit radio's own receiver, or a simulated
//                     amplifier that needs no hardware), its rate and gain, the model, the adaptation.
//   dpdPrepare        called by startTx: hands the setup to the session (an error stops the start: nothing goes out without the predistortion that was asked for).
//   dpdMonitorPanel   in the preview: the spectra before the predistorter, after it, and at the amplifier output with and without it; MER, levels, PAPR,
//                     occupied bandwidth, adjacent-channel power, the alignment found, and the controls (train now, freeze, bypass, reset).
#include "../ui/kit/kit.h"
#include "../gfx/plot.h"
#include "tx_state.h"
#include "../ui/typography.h"
#include "dect2/engine/device_claims.h"
#include "dect2/tx/tx_measure.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace txui;

namespace {

const char* kSourceNames[] = {"A second radio (dual device)", "This radio's own receiver (full duplex)", "Simulated amplifier (no hardware)"};
const char* kAlgoNames[] = {"Least squares", "RLS", "LMS"};

bool observerCandidate(const DeviceInfo& d) {
    return d.kind == DeviceInfo::HackRF || d.kind == DeviceInfo::Soapy || d.kind == DeviceInfo::Native;
}

// "12.3 dB" for a figure that may be missing
void figure(char* b, size_t n, bool ok, double v, const char* unit = "dB") {
    if (ok) snprintf(b, n, "%.1f %s", v, unit); else snprintf(b, n, "-");
}

// a spectrum in dB per bin (DC in the middle) and the ACPR figures of the same power spectrum
void spectrumOf(const std::vector<cf32>& iq, double rate, double chanHz, std::vector<float>& db, double* lo, double* hi, bool* ok, double centerHz = 0) {
    db.clear();
    if (iq.size() < 4096 || rate <= 0) return;
    const txm::Psd p = txm::welchPsd(iq.data(), iq.size(), rate, 2048, 16);
    if (p.empty()) return;
    db.resize(p.pw.size());
    for (size_t i = 0; i < p.pw.size(); i++) db[i] = (float)(p.pw[i] > 1e-20 ? 10.0 * std::log10(p.pw[i]) : -200.0);
    if (lo && hi && ok && chanHz > 0) {
        const txm::Acpr ac = txm::acpr(p, chanHz, 1.25 * chanHz, centerHz);
        *lo = ac.lowerDb; *hi = ac.upperDb;
        *ok = ac.lowerValid && ac.upperValid;
    }
}

void blend(std::vector<float>& acc, const std::vector<float>& now, float k) {
    if (acc.size() != now.size()) { acc = now; return; }
    for (size_t i = 0; i < acc.size(); i++) acc[i] += k * (now[i] - acc[i]);
}

void saveBool(const char* k, bool v) { plat::basePrefs().setB(k, v); }

} // namespace

namespace txui {

void dpdLoadPrefs(TxUi& s) {
    DpdUi& d = s.dpd;
    if (d.loaded) return;
    d.loaded = true;
    plat::Prefs& p = plat::basePrefs();
    d.enabled = p.getB("tx.dpd.on", false);
    d.source = (int)std::max(0L, std::min(2L, p.getI("tx.dpd.source", 0)));
    d.obsKey = p.getS("tx.dpd.radio", "");
    d.obsRateMsps = p.getD("tx.dpd.rate", 2.4);
    d.obsGainDb = p.getD("tx.dpd.gain", 20);
    d.obsCenterMhz = p.getD("tx.dpd.center", 0);
    d.obsOffsetHz = p.getD("tx.dpd.offset", 0);
    d.lna = (int)p.getI("tx.dpd.lna", 16);
    d.vga = (int)p.getI("tx.dpd.vga", 20);
    d.amp = p.getB("tx.dpd.amp", false);
    d.bias = p.getB("tx.dpd.bias", false);
    d.sharedClock = p.getB("tx.dpd.shared", false);
    d.algo = (int)std::max(0L, std::min(2L, p.getI("tx.dpd.algo", 0)));
    d.adapt = (int)std::max(0L, std::min(1L, p.getI("tx.dpd.adapt", 0)));
    d.maxOrder = (int)p.getI("tx.dpd.order", 5);
    d.memory = (int)std::max(0L, std::min(8L, p.getI("tx.dpd.memory", 0)));
    d.burstSec = p.getD("tx.dpd.burst", 20);
    d.bwKhz = p.getD("tx.dpd.bw", 0);
    d.simSat = p.getD("tx.dpd.simsat", 0.6);
}

static void dpdSavePrefs(const DpdUi& d) {
    plat::Prefs& p = plat::basePrefs();
    p.setB("tx.dpd.on", d.enabled);
    p.setI("tx.dpd.source", d.source);
    p.setS("tx.dpd.radio", d.obsKey);
    p.setD("tx.dpd.rate", d.obsRateMsps);
    p.setD("tx.dpd.gain", d.obsGainDb);
    p.setD("tx.dpd.center", d.obsCenterMhz);
    p.setD("tx.dpd.offset", d.obsOffsetHz);
    p.setI("tx.dpd.lna", d.lna);
    p.setI("tx.dpd.vga", d.vga);
    saveBool("tx.dpd.amp", d.amp);
    saveBool("tx.dpd.bias", d.bias);
    saveBool("tx.dpd.shared", d.sharedClock);
    p.setI("tx.dpd.algo", d.algo);
    p.setI("tx.dpd.adapt", d.adapt);
    p.setI("tx.dpd.order", d.maxOrder);
    p.setI("tx.dpd.memory", d.memory);
    p.setD("tx.dpd.burst", d.burstSec);
    p.setD("tx.dpd.bw", d.bwKhz);
    p.setD("tx.dpd.simsat", d.simSat);
}

// ---- the settings ---------------------------------------------------------------------------------------------------------------------------------
void dpdSettingsPanel(App& a, TxUi& s, const DeviceInfo* radio, const TxModeSpec* mode, bool running) {
    dpdLoadPrefs(s);
    DpdUi& d = s.dpd;
    bool changed = false;
    ImGui::BeginDisabled(running);
    changed |= ImGui::Checkbox(tr("Predistort the signal (DPD)"), &d.enabled);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Corrects the nonlinearity of the power amplifier before the radio: a second receiver listens to the attenuated amplifier output and the predistorter is trained from it. Connect the observation receiver through an attenuator, never straight to the amplifier."));
    if (!d.enabled) { ImGui::EndDisabled(); if (changed) dpdSavePrefs(d); return; }
    if (mode && mode->id) {
        const dpd::ModeAdvice adv = dpd::adviceForMode(mode->id);
        if (adv.note && *adv.note) ImGui::TextDisabled("%s", adv.note);
    }
    ImGui::SetNextItemWidth(260 * gUi);
    if (ImGui::BeginCombo(tr("Observation"), tr(kSourceNames[d.source]))) {
        for (int i = 0; i < 3; i++) if (ImGui::Selectable(tr(kSourceNames[i]), d.source == i)) { d.source = i; changed = true; }
        ImGui::EndCombo();
    }
    if (d.source == 0) {
        std::string cur = tr("(choose a radio)");
        for (const auto& dv : a.devices) if (observerCandidate(dv) && deviceClaimKey(dv) == d.obsKey) cur = txRadioLabel(dv);
        ImGui::SetNextItemWidth(260 * gUi);
        if (ImGui::BeginCombo(tr("Observation radio"), cur.c_str())) {
            for (const auto& dv : a.devices) {
                if (!observerCandidate(dv)) continue;
                const std::string key = deviceClaimKey(dv);
                const bool same = radio && key == deviceClaimKey(*radio);   // the transmit radio cannot also be the second radio
                ImGui::BeginDisabled(same);
                if (ImGui::Selectable((txRadioLabel(dv) + (same ? tr(" (the transmitter)") : "")).c_str(), key == d.obsKey)) { d.obsKey = key; changed = true; }
                ImGui::EndDisabled();
            }
            ImGui::EndCombo();
        }
        ImGui::TextDisabled("%s", tr("A radio of its own, used for nothing else while the transmission runs: an RTL-SDR, an Airspy, a second HackRF."));
    } else if (d.source == 1) {
        ImGui::TextDisabled("%s", tr("The receive channel of the transmit radio is used for the observation. Its normal receiver cannot be used while the transmission runs."));
        if (radio && !radio->txFullDuplex && radio->kind != DeviceInfo::Soapy) ImGui::TextColored(pal::warnAmber(), "%s", tr("This radio cannot receive while it transmits."));
    }
    if (d.source == 2) {
        float sat = (float)d.simSat;
        ImGui::SetNextItemWidth(160 * gUi);
        if (ImGui::SliderFloat(tr("Saturation amplitude"), &sat, 0.25f, 1.0f, "%.2f")) { d.simSat = sat; changed = true; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The lower, the harder the simulated amplifier compresses the signal. It also has a little memory, AM/PM, a delay and a carrier offset, so every part of the alignment is exercised. Works with Test (dry run, no RF)."));
    } else {
        ImGui::SetNextItemWidth(110 * gUi);
        changed |= ImGui::InputDouble(tr("Observation rate (Msps)"), &d.obsRateMsps, 0.0, 0.0, "%.3f");
        d.obsRateMsps = std::max(0.1, std::min(61.44, d.obsRateMsps));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("2.048 to 2.4 Msps on an RTL-SDR. Third-order products are three times as wide as the signal and fifth-order five times: the observation sees what it covers."));
        ImGui::SetNextItemWidth(110 * gUi);
        changed |= ImGui::InputDouble(tr("Observation gain (dB)"), &d.obsGainDb, 0.0, 0.0, "%.1f");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Set it so the observation does not clip, and the noise floor stays far below the products to be corrected."));
        ImGui::SetNextItemWidth(110 * gUi);
        changed |= ImGui::InputDouble(tr("Observation centre (MHz, 0 = the transmit frequency)"), &d.obsCenterMhz, 0.0, 0.0, "%.6f");
        ImGui::SetNextItemWidth(110 * gUi);
        changed |= ImGui::InputDouble(tr("Known offset of the observation (Hz)"), &d.obsOffsetHz, 0.0, 0.0, "%.0f");
        changed |= ImGui::Checkbox(tr("Both radios share one reference clock (10 MHz)"), &d.sharedClock);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("With a common 10 MHz reference (the HackRF Pro clock output into the second receiver) the sample clocks and carriers do not drift apart: the alignment holds the drift at zero."));
    }
    ImGui::Spacing();
    ImGui::SetNextItemWidth(160 * gUi);
    if (ImGui::BeginCombo(tr("Algorithm"), tr(kAlgoNames[d.algo]))) {
        for (int i = 0; i < 3; i++) if (ImGui::Selectable(tr(kAlgoNames[i]), d.algo == i)) { d.algo = i; changed = true; }
        ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(160 * gUi);
    if (ImGui::BeginCombo(tr("Adaptation"), d.adapt == 0 ? tr("Training bursts") : tr("Continuous"))) {
        if (ImGui::Selectable(tr("Training bursts"), d.adapt == 0)) { d.adapt = 0; changed = true; }
        if (ImGui::Selectable(tr("Continuous"), d.adapt == 1)) { d.adapt = 1; changed = true; }
        ImGui::EndCombo();
    }
    if (d.adapt == 0) {
        ImGui::SetNextItemWidth(110 * gUi);
        changed |= ImGui::InputDouble(tr("Burst every (s)"), &d.burstSec, 0.0, 0.0, "%.0f");
        d.burstSec = std::max(1.0, std::min(3600.0, d.burstSec));
    }
    ImGui::SetNextItemWidth(110 * gUi);
    if (ImGui::BeginCombo(tr("Highest order"), std::to_string(d.maxOrder).c_str())) {
        for (int o : {3, 5, 7}) if (ImGui::Selectable(std::to_string(o).c_str(), d.maxOrder == o)) { d.maxOrder = o; changed = true; }
        ImGui::EndCombo();
    }
    ImGui::SetNextItemWidth(110 * gUi);
    changed |= ImGui::SliderInt(tr("Memory taps"), &d.memory, 0, 8, d.memory == 0 ? tr("Auto") : "%d");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Auto: 3 taps for a narrow signal up to 8 for one that fills a large part of the sample rate (DAB, DVB). A wide signal sees more of the linear memory of the amplifier and the cables."));
    ImGui::SetNextItemWidth(110 * gUi);
    changed |= ImGui::InputDouble(tr("Signal bandwidth (kHz, 0 = by the signal)"), &d.bwKhz, 0.0, 0.0, "%.1f");
    ImGui::EndDisabled();
    if (changed) dpdSavePrefs(d);
}

// ---- the start ------------------------------------------------------------------------------------------------------------------------------------
bool dpdPrepare(App& a, TxUi& s, const DeviceInfo* radio, const TxModeSpec& mode, std::string& err) {
    dpdLoadPrefs(s);
    const DpdUi& d = s.dpd;
    TxDpdSetup setup;                                    // cfg.enabled false: a session without DPD
    if (!d.enabled || s.destKind != 0) { s.session.setDpd(setup); return true; }
    if (s.dryRun && d.source != 2) {
        err = tr("DPD in a test (no RF) needs the simulated amplifier: choose it under Advanced > Predistortion, or turn DPD off.");
        return false;
    }
    if (d.source == 2 && !s.dryRun && radio) {
        err = tr("The simulated amplifier is for the test (no RF): a real radio needs a real observation receiver.");
        return false;
    }
    dpd::ObsSetup os;
    os.rateHz = d.obsRateMsps * 1e6;
    os.gainDb = d.obsGainDb; os.lnaDb = d.lna; os.vgaDb = d.vga; os.ampOn = d.amp; os.biasTee = d.bias;
    os.centerHz = d.obsCenterMhz * 1e6; os.offsetHz = d.obsOffsetHz;
    os.simSat = d.simSat;
    if (d.source == 0) {
        os.kind = dpd::ObsSetup::SecondRadio;
        const DeviceInfo* dev = nullptr;
        for (const auto& dv : a.devices) if (observerCandidate(dv) && deviceClaimKey(dv) == d.obsKey) dev = &dv;
        if (!dev) { err = tr("DPD: choose the observation radio (Advanced > Predistortion)."); return false; }
        if (radio && deviceClaimKey(*dev) == deviceClaimKey(*radio)) { err = tr("DPD: the observation radio must be a different radio than the transmitter."); return false; }
        os.device = *dev;
        const int h = deviceHolder(*dev);
        if (h != 0) { err = std::string(tr("DPD: the observation radio is in use by ")) + deviceHolderText(h) + "."; return false; }
    } else if (d.source == 1) {
        os.kind = dpd::ObsSetup::SameRadio;
    } else {
        os.kind = dpd::ObsSetup::Simulated;
    }
    setup.cfg.enabled = true;
    dpd::Config& c = setup.cfg;
    c.algo = (dpd::Algo)d.algo;
    c.adapt = d.adapt == 1 ? dpd::Adapt::Continuous : dpd::Adapt::Burst;
    c.burstIntervalSec = d.burstSec;
    c.model.orders.clear();
    for (int o = 1; o <= d.maxOrder; o += 2) c.model.orders.push_back(o);
    c.model.memory = d.memory;
    c.signalBwHz = d.bwKhz * 1e3;   // 0: the engine takes the mode's own width
    c.sharedClock = d.sharedClock;
    c.obsOffsetHz = d.obsOffsetHz;
    std::string why;
    if (c.model.memory > 0 && !c.model.valid(&why)) { err = "DPD: " + why; return false; }
    setup.makeObserver = dpd::makeObserverFactory(os);
    s.session.setDpd(std::move(setup));
    (void)mode;
    return true;
}

// ---- the monitor ----------------------------------------------------------------------------------------------------------------------------------
void dpdMonitorPanel(App& a, TxUi& s, bool running) {
    (void)a;
    dpdLoadPrefs(s);
    DpdUi& d = s.dpd;
    const bool live = running && s.session.dpdRunning();
    const dpd::Stats st = s.session.dpdStats();
    if (!d.enabled && !live && st.passes == 0) return;   // DPD is off: nothing to show

    typo::separatorText(tr("Predistortion (DPD)"));
    if (!live && st.passes == 0) { ImGui::TextDisabled("%s", tr("DPD is on: it starts with the transmission.")); return; }

    // ---- controls
    ImGui::BeginDisabled(!live);
    bool byp = st.bypass;
    if (ImGui::Checkbox(tr("Bypass"), &byp)) s.session.dpdSetBypass(byp);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Sends the signal without predistortion (a short cross-fade), to hear and see what the amplifier does on its own. The coefficients are kept."));
    ImGui::SameLine();
    bool frz = st.adapt == dpd::Adapt::Frozen;
    if (ImGui::Checkbox(tr("Freeze coefficients"), &frz)) s.session.dpdFreeze(frz);
    ImGui::SameLine();
    if (ImGui::Button(tr("Train now"))) s.session.dpdTrainNow();
    ImGui::SameLine();
    if (ImGui::Button(tr("Reset"))) s.session.dpdReset();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Back to no predistortion; the next training starts from the beginning."));
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::TextDisabled("%s", live ? st.state.c_str() : tr("stopped"));

    // ---- the data
    dpd::Monitor m;
    bool haveM = false;
    std::vector<cf32> lx, lv;
    if (live) {
        // the monitor window and the live signal before and after the predistorter: only through the session, which owns the engine
        haveM = s.session.dpdMonitor(m);
        s.session.dpdRecent(lx, lv, 16384);
    }
    if (haveM) { d.mon = m; d.haveMon = true; }
    const double rate = d.haveMon ? d.mon.rateHz : st.txRateHz;
    const double bwHint = d.bwKhz > 0 ? d.bwKhz * 1e3 : (d.haveMon ? dpd::traceStats(d.mon.x.data(), d.mon.x.size(), d.mon.rateHz).obwHz : 0);
    if (d.haveMon && d.mon.pass != d.shownPass) {   // a new measurement: its spectra and figures
        d.shownPass = d.mon.pass;
        d.rateHz = d.mon.rateHz;
        d.tsX = dpd::traceStats(d.mon.x.data(), d.mon.x.size(), d.rateHz);
        d.tsV = dpd::traceStats(d.mon.v.data(), d.mon.v.size(), d.rateHz);
        d.tsY = dpd::traceStats(d.mon.y.data(), d.mon.y.size(), d.rateHz);
        d.tsB = dpd::traceStats(d.mon.yBase.data(), d.mon.yBase.size(), d.rateHz);
        bool okY = false, okB = false, okX = false;
        spectrumOf(d.mon.y, d.rateHz, bwHint, d.dbY, &d.acprYLo, &d.acprYHi, &okY);
        spectrumOf(d.mon.yBase, d.rateHz, bwHint, d.dbB, &d.acprBLo, &d.acprBHi, &okB);
        std::vector<float> dummy;
        spectrumOf(d.mon.x, d.rateHz, bwHint, dummy, &d.acprXLo, &d.acprXHi, &okX);
        d.acprValid = okY && okX;
    }
    if (live && lx.size() >= 4096 && ImGui::GetTime() - d.lastUpdate > 0.08) {   // the live traces, smoothed over a few frames
        d.lastUpdate = ImGui::GetTime();
        std::vector<float> bx, bv;
        spectrumOf(lx, st.txRateHz, 0, bx, nullptr, nullptr, nullptr);
        spectrumOf(lv, st.txRateHz, 0, bv, nullptr, nullptr, nullptr);
        blend(d.dbX, bx, 0.35f); blend(d.dbV, bv, 0.35f);
        if (d.rateHz <= 0) d.rateHz = st.txRateHz;
    }
    const double plotRate = d.rateHz > 0 ? d.rateHz : rate;

    // ---- MER
    if (d.haveMon) {
        const double now = d.mon.merDb, base = d.mon.merBaseDb;
        char b[96];
        ImGui::TextDisabled("%s", tr("MER"));
        ImGui::SameLine(110 * gUi);
        ImGui::TextColored(pal::okGreen(), "%.1f dB", now);
        ImGui::SameLine();
        ImGui::TextDisabled(tr("(%.1f dB without the linear response)"), d.mon.merEqDb);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The same measurement after a 17-tap linear filter between the wanted signal and the output. The roll-off of the amplifier, cables and observation receiver is not distortion: what is left is the nonlinear error and the noise."));
        ImGui::SameLine();
        if (d.mon.baseValid) {
            snprintf(b, sizeof b, tr("  %.1f dB without DPD (%.1f without the linear response), %+.1f dB"), base, d.mon.merEqBaseDb, now - base);
            ImGui::TextDisabled("%s", b);
        } else ImGui::TextDisabled("%s", tr("  (the measurement without DPD comes from the first training; Bypass makes a new one)"));
        if (d.mon.yIsBase && !st.bypass) { ImGui::SameLine(); ImGui::TextDisabled("%s", tr("- measured before the first coefficients")); }
        if (d.mon.ageSec > 0) { ImGui::SameLine(); ImGui::TextDisabled(tr("(%.0f s ago)"), d.mon.ageSec); }
    } else {
        ImGui::TextDisabled("%s", tr("Waiting for the first measurement..."));
    }

    if (d.haveMon && d.tsX.valid && d.tsX.paprDb < 3)
        ImGui::TextColored(pal::warnAmber(), "%s", tr("The envelope of this signal is almost constant (PAPR below 3 dB): an amplifier distorts it very little and a predistorter gains little. DPD is for OFDM, QAM and similar signals."));
    // ---- the spectra
    {
        ImGui::Checkbox(tr("Before DPD"), &d.showX); ImGui::SameLine();
        ImGui::Checkbox(tr("After DPD (to the amplifier)"), &d.showV); ImGui::SameLine();
        ImGui::Checkbox(tr("Amplifier output"), &d.showY); ImGui::SameLine();
        ImGui::Checkbox(tr("Output without DPD"), &d.showBase);
        const float h = std::max(180.f * gUi, std::min(300.f * gUi, ImGui::GetContentRegionAvail().y * 0.5f));
        if (plt::BeginPlot("##dpdspec", ImVec2(-1, h), plt::Flags_NoTitle)) {
            plt::SetupAxes("kHz", "dB");
            const double half = plotRate > 0 ? plotRate / 2e3 : 1000;
            plt::SetupAxisLimits(plt::X1, -half, half, plt::Cond_Once);
            plt::SetupAxisLimits(plt::Y1, -130, -30, plt::Cond_Once);
            auto line = [&](const char* name, const std::vector<float>& db, ImVec4 col, float w) {
                if (db.size() < 8 || plotRate <= 0) return;
                std::vector<double> xs(db.size()), ys(db.size());
                const double bin = plotRate / (double)db.size();
                for (size_t i = 0; i < db.size(); i++) { xs[i] = ((double)i - (double)db.size() / 2.0) * bin / 1e3; ys[i] = db[i]; }
                plt::Spec sp; sp.LineColor = col; sp.LineWeight = w;
                plt::PlotLine(name, xs.data(), ys.data(), (int)xs.size(), sp);
            };
            if (d.showBase) line(tr("Output without DPD"), d.dbB, pal::badRed(), 1.2f);
            if (d.showY) line(tr("Amplifier output"), d.dbY, pal::okGreen(), 1.6f);
            if (d.showV) line(tr("After DPD (to the amplifier)"), d.dbV, pal::warnAmber(), 1.0f);
            if (d.showX) line(tr("Before DPD"), d.dbX, pal::accent(0.9f), 1.0f);
            plt::EndPlot();
        }
        ImGui::TextDisabled("%s", tr("Power per bin, 0 dB = full scale. The amplifier output is the observation normalised to the signal's own gain: it is where the products of the amplifier show."));
    }

    // ---- the figures
    if (d.haveMon && ImGui::BeginTable("##dpdfig", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
        ImGui::TableSetupColumn(tr("Signal")); ImGui::TableSetupColumn(tr("RMS")); ImGui::TableSetupColumn(tr("Peak")); ImGui::TableSetupColumn(tr("PAPR"));
        ImGui::TableSetupColumn(tr("PAPR 99.9 %")); ImGui::TableSetupColumn(tr("Occupied bw")); ImGui::TableSetupColumn(tr("ACPR low / high"));
        ImGui::TableHeadersRow();
        struct Row { const char* name; const dpd::TraceStats* t; double lo, hi; bool acprOk; };
        const Row rows[] = {
            {tr("Before DPD"), &d.tsX, d.acprXLo, d.acprXHi, d.acprValid},
            {tr("After DPD"), &d.tsV, 0, 0, false},
            {tr("Amplifier output"), &d.tsY, d.acprYLo, d.acprYHi, d.acprValid},
            {tr("Output without DPD"), &d.tsB, d.acprBLo, d.acprBHi, d.mon.baseValid && d.acprValid},
        };
        for (const Row& r : rows) {
            ImGui::TableNextRow();
            char b[64];
            ImGui::TableNextColumn(); ImGui::TextUnformatted(r.name);
            ImGui::TableNextColumn(); figure(b, sizeof b, r.t->valid, r.t->rmsDb, "dBFS"); ImGui::TextUnformatted(b);
            ImGui::TableNextColumn();
            figure(b, sizeof b, r.t->valid, r.t->peakDb, "dBFS");
            if (r.t->valid && r.t->peakDb > -0.9) ImGui::TextColored(kRed, "%s", b); else ImGui::TextUnformatted(b);
            ImGui::TableNextColumn(); figure(b, sizeof b, r.t->valid, r.t->paprDb); ImGui::TextUnformatted(b);
            ImGui::TableNextColumn(); figure(b, sizeof b, r.t->valid, r.t->papr999Db); ImGui::TextUnformatted(b);
            ImGui::TableNextColumn();
            if (r.t->valid && r.t->obwHz > 0) ImGui::Text("%.1f kHz", r.t->obwHz / 1e3); else ImGui::TextDisabled("-");
            ImGui::TableNextColumn();
            if (r.acprOk) ImGui::Text("%.1f / %.1f dB", r.lo, r.hi); else ImGui::TextDisabled("-");
        }
        ImGui::EndTable();
        ImGui::TextDisabled("%s", tr("ACPR: the adjacent channel, as wide as the signal, 1.25 widths away, in dB below the signal."));
    }

    // ---- the alignment and the engine
    if (ImGui::TreeNode(trw("Alignment and training"))) {
        ImGui::Text(tr("Passes %llu: %llu accepted, %llu rejected, %llu rolled back, %llu with gaps"), (unsigned long long)st.passes, (unsigned long long)st.accepted,
                    (unsigned long long)st.rejected, (unsigned long long)st.rollbacks, (unsigned long long)st.droppedCaptures);
        ImGui::Text(tr("Latency %.1f ms, clock drift %.2f ppm, carrier offset %.0f Hz"), st.latencyMs, st.driftPpm, st.cfoHz);
        ImGui::Text(tr("Chain gain %.1f dB, alignment %.3f, observation SNR %.1f dB"), st.gainDb, st.correlation, st.obsSnrDb);
        ImGui::Text(tr("Error %.1f dB (best %.1f), fit %.1f dB against %.1f dB without DPD"), st.errDb, st.bestErrDb, st.fitDb, st.fitIdentityDb);
        ImGui::Text(tr("Observation %.3f Msps (%.1f x the signal), transmit %.3f Msps, %llu observation samples lost"), st.obsRateHz / 1e6, st.obsCoverageX, st.txRateHz / 1e6, (unsigned long long)st.obsOverflows);
        if (st.shoulderValid) ImGui::Text(tr("Spectral shoulder %.1f dB (%.1f dB for the clean signal)"), st.shoulderDb, st.shoulderCleanDb);
        ImGui::TreePop();
    }
    if (!st.warning.empty()) ImGui::TextColored(pal::warnAmber(), "%s", st.warning.c_str());
    if (!st.lastNote.empty()) ImGui::TextDisabled("%s", st.lastNote.c_str());
}

} // namespace txui
