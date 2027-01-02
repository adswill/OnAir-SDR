// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/common/incognito.h"
#include "presets_app.h"
#include "preset_mode.h"
#include "../app.h"
#include "../platform/platform.h"
#include "dect2/engine/mode_tuning.h"
#include "rx_width.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <vector>

using namespace dect2::presets;

namespace presetsapp {
namespace {

std::vector<Provider>& providers() { static std::vector<Provider> v; return v; }
Provider* providerFor(const std::string& k) { for (auto& p : providers()) if (p.key == k) return &p; return nullptr; }

std::string storePath() { return plat::dataDir() + "/presets.json"; }

RadioCaps capsOf(const App& a) {
    RadioCaps c;
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size()) {
        const DeviceInfo& d = a.devices[a.devIdx];
        if (d.isRadio()) {
            if (d.maxRateHz > 0) { c.maxRate = d.maxRateHz; c.minRate = d.minRateHz; }
            if (d.gainMaxDb > d.gainMinDb) { c.minGainDb = d.gainMinDb; c.maxGainDb = d.gainMaxDb; }
            c.hasBiasTee = d.hasBiasTee;
        }
    }
    return c;
}

std::string subIdOf(const App& a) { const dect2::SubMode* s = curSub(a); return s ? s->id : ""; }

// A preset from Recent or Favourites can be for another mode: go there first. False: still not there (a recording runs, or no such mode).
bool enterMode(App& a, const std::string& presetMode) {
    const std::string key = dect2::liveModeId(presetMode);
    auto there = [&] { return presetFits(key, modeKey(a), subIdOf(a)); };
    if (there()) return true;
    int fam = 0, tvStd = -1;
    if (const dect2::SubMode* s = dect2::subModeById(key)) selectMode(a, s->stdMode - 2, s->id);
    else if (plainModeKey(key, fam, tvStd)) {
        selectMode(a, fam);
        if (a.family == 0 && tvStd >= 0 && a.stdMode != tvStd) {   // DVB-T or T2, as the Standard box sets it
            a.stdMode = tvStd; a.engine.setStandard(tvStd);
            if (a.engine.running()) a.engine.retune(a.tune);
            savePrefs(a);
        }
    } else if (const dect2::ModeTuning* t = dect2::modeTuningById(key)) selectMode(a, t->stdMode - 2);
    return there();
}

}  // namespace

void registerProvider(Provider p) {
    if (Provider* q = providerFor(p.key)) *q = std::move(p); else providers().push_back(std::move(p));
}

std::string modeKey(const App& a) {
    if (const dect2::ModeTuning* t = dect2::modeTuning(engineStd(a))) if (t->id && *t->id) return t->id;
    switch (engineStd(a)) {
    case 2: return "dvbt";
    case 1: return "dvbt2";
    case 3: return "atsc";
    case 4: return "dab";
    case 5: return "atsc3";
    case 6: return "isdbt";
    case 7: return "fm";
    default: return "mode" + std::to_string(engineStd(a));
    }
}

Preset capture(App& a, const std::string& name) {
    Preset p;
    const std::string sub = subIdOf(a);   // the protocol entry when one is selected: recalling the preset comes back to it
    p.name = name; p.mode = sub.empty() ? modeKey(a) : sub;
    p.values["freqMhz"] = Value::n(a.freqMhz);
    p.values["sampleRate"] = Value::n(a.tune.sampleRate);
    p.values["bandwidthMhz"] = Value::n(a.tune.bandwidthMhz);
    p.values["gainDb"] = Value::n(a.tune.gainDb);
    p.values["lnaDb"] = Value::n(a.tune.lnaDb);
    p.values["vgaDb"] = Value::n(a.tune.vgaDb);
    p.values["ampOn"] = Value::f(a.tune.ampOn);
    p.values["biasTee"] = Value::f(a.tune.biasTee);
    p.values["spec.avg"] = Value::n(std::lround(a.specAvgSec * 1000.f));   // milliseconds
    for (auto& pr : providers()) {
        Value v;
        if (pr.get && pr.get(a, v) && validate(pr.key, v).empty()) p.values[pr.key] = v;
    }
    // drop anything that would not pass validation (a value left over from another radio, say)
    for (auto it = p.values.begin(); it != p.values.end();) it = validate(it->first, it->second).empty() ? std::next(it) : p.values.erase(it);
    return p;
}

ApplyResult apply(App& a, const Preset& p) {
    ApplyResult r = applyPreset(p, capsOf(a));
    bool retune = false;
    std::map<std::string, Value> done;
    double rate = 0, width = 0;
    for (const auto& [k, v] : r.apply) {
        if (k == "sampleRate") { rate = v.num; continue; }
        if (k == "bandwidthMhz") { width = v.num; continue; }
        if (Provider* pr = providerFor(k)) { if (pr->set) pr->set(a, v); continue; }
        if (k == "freqMhz") { tuneFreq(a, v.num); retune = false; }   // tuneFreq retunes a running receiver itself
        else if (k == "gainDb" || k == "lnaDb" || k == "vgaDb" || k == "ampOn") continue;   // set below, after the rate
        else if (k == "biasTee") { a.tune.biasTee = v.flag; retune = true; }
        else if (k == "spec.avg") a.specAvgSec = (float)(v.num / 1000.0);
        else { r.notes.push_back("'" + k + "' is not used by this version of the program"); ++r.skipped; }
    }
    // rate and width go where the receiver's start reads them; set straight into `tune` they were lost there
    bool restart = false;
    if (rate > 0 || width > 0) {
        const double oldRate = a.tune.sampleRate, oldBw = a.tune.bandwidthMhz;
        if (rate > 0) saveSampleRate(a, rate);
        a.tune.centerHz = a.freqMhz * 1e6;
        if (width > 0) {
            const std::string mode = rateModeId(a), key = rxWidthKey(mode);
            const double saved = plat::prefs().getD(key.c_str(), 0);
            rxWidthSave(plat::prefs(), mode, false, saved);
            applyBandwidth(a);
            if (std::fabs(a.tune.bandwidthMhz - width) > 1e-6) { rxWidthSave(plat::prefs(), mode, true, width); applyBandwidth(a); }   // not the mode's own
            plat::prefs().flush();
        } else applyBandwidth(a);
        restart = a.tune.sampleRate != oldRate || a.tune.bandwidthMhz != oldBw;
    }
    for (const auto& [k, v] : r.apply) {
        if (k == "gainDb") a.tune.gainDb = v.num;
        else if (k == "lnaDb") a.tune.lnaDb = (int)v.num;
        else if (k == "vgaDb") a.tune.vgaDb = (int)v.num;
        else if (k == "ampOn") a.tune.ampOn = v.flag;
        else continue;
        a.agcOn = false;   // a gain from a preset is not Auto's to change
        retune = true;
    }
    if (a.engine.running()) {
        if (restart) startReceiver(a);   // the rate is read when the radio opens
        else if (retune) a.engine.retune(a.tune);
    }
    return r;
}

Store& store() {
    static Store s;
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        std::string err;
        if (!loadStoreFile(storePath(), s, err)) s = Store{};   // a damaged file: start empty (the file is only replaced on the next save)
    }
    return s;
}

void save() {
    std::string err;
    saveStoreFile(storePath(), store(), err);
}

void resetModeToDefaults(App& a) {
    const dect2::ModeTuning* t = dect2::modeTuning(engineStd(a));
    if (!t) return;
    Preset p; p.mode = modeKey(a); p.name = "defaults";
    p.values["freqMhz"] = Value::n(t->defMhz);
    p.values["sampleRate"] = Value::n(t->sampleRate);
    p.values["bandwidthMhz"] = Value::n(t->bandwidthMhz);
    apply(a, p);
}

void applyModeDefault(App& a) {
    Store& s = store();
    auto it = s.defaultFor.find(subIdOf(a));   // the protocol entry's own default, else the receiver's
    if (it == s.defaultFor.end()) it = s.defaultFor.find(modeKey(a));
    if (it == s.defaultFor.end()) return;
    if (const Preset* p = s.find(it->second)) { apply(a, *p); s.touch(p->id); }
}

void toolbarButton(App& a) {
    Store& s = store();
    static char name[64] = "";
    static std::string msg;
    static double msgUntil = 0;
    auto say = [&](const std::string& m) { msg = m; msgUntil = ImGui::GetTime() + 5; };
    if (ImGui::Button(tr("Presets"))) ImGui::OpenPopup("##presets");
    const ImVec2 under(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y);
    if (!ImGui::BeginPopup("##presets")) {
        if (!msg.empty() && ImGui::GetTime() < msgUntil) {   // a menu click closes the popup: the result shows under the button
            ImGui::SetNextWindowPos(under);
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30);
            ImGui::TextUnformatted(tr(msg.c_str()));
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
        return;
    }
    const std::string mode = modeKey(a), sub = subIdOf(a);
    auto run = [&](const Preset& p) {
        if (!enterMode(a, p.mode)) { say(tr("The preset's mode could not be opened (a recording keeps the mode)")); return; }
        const ApplyResult r = apply(a, p);
        s.touch(p.id); save();
        say(r.notes.empty() ? "" : r.notes.front() + (r.notes.size() > 1 ? " (+" + std::to_string(r.notes.size() - 1) + " more)" : ""));
    };
    ImGui::SetNextItemWidth(160 * gUi);
    ImGui::InputTextWithHint("##pname", tr("name"), name, sizeof name);
    ImGui::SameLine();
    if (ImGui::Button(tr("Save as...")) && name[0]) {
        s.add(capture(a, name)); save(); name[0] = 0; msg.clear();
    }
    auto here = s.forMode(mode);
    if (!sub.empty()) for (const Preset* p : s.forMode(sub)) here.push_back(p);
    auto isDefault = [&](const Preset& p) { auto d = s.defaultFor.find(p.mode); return d != s.defaultFor.end() && d->second == p.id; };
    if (ImGui::BeginMenu(tr("Presets for this mode"), !here.empty())) {
        for (const Preset* p : here) {
            std::string lbl = (s.isFavourite(p->id) ? "* " : "") + p->name + (isDefault(*p) ? std::string("  ") + tr("(default)") : std::string());
            if (ImGui::MenuItem(lbl.c_str())) run(*p);
        }
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("Recent"), !s.recent.empty())) {
        for (const auto& id : std::vector<std::string>(s.recent)) if (const Preset* p = s.find(id)) if (ImGui::MenuItem((p->name + "  [" + p->mode + "]").c_str())) run(*p);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("Favourites"), !s.favourite.empty())) {
        for (const Preset* p : s.favourites()) if (ImGui::MenuItem((p->name + "  [" + p->mode + "]").c_str())) run(*p);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu(tr("Manage"), !here.empty())) {
        for (const Preset* p : here) {
            if (!ImGui::BeginMenu(p->name.c_str())) continue;
            const bool fav = s.isFavourite(p->id);
            if (ImGui::MenuItem(fav ? tr("Remove from favourites") : tr("Add to favourites"))) { s.setFavourite(p->id, !fav); save(); }
            const bool isDef = isDefault(*p);
            if (ImGui::MenuItem(isDef ? tr("Not the default for this mode") : tr("Default for this mode"))) { s.setDefault(p->mode, isDef ? "" : p->id); save(); }
            if (!p->builtin) {
                if (ImGui::MenuItem(tr("Rename to the name above"), nullptr, false, name[0] != 0)) { if (s.rename(p->id, name)) { name[0] = 0; save(); } else say(tr("That name is taken")); }
                if (ImGui::MenuItem(tr("Update with the current settings"))) {
                    Preset np = capture(a, p->name); np.id = p->id; np.mode = p->mode; mergeUnknown(np, *p);
                    for (auto& q : s.user) if (q.id == p->id) q = np;
                    save();
                }
            }
            if (ImGui::MenuItem(tr("Copy as .onairpreset text"))) ImGui::SetClipboardText(exportText(*p).c_str());
            if (ImGui::MenuItem(tr("Copy with my location"))) ImGui::SetClipboardText(exportText(*p, ExportOptions{true}).c_str());
            if (ImGui::MenuItem(tr("Save as a file"))) {
                const std::string path = plat::dataDir() + "/" + suggestedFileName(*p);
                dect2::SaveStream f(path, std::ios::binary);
                f << exportText(*p);
                f.flush();
                say(std::string(f ? tr("Saved ") : tr("Could not write ")) + path);
            }
            if (!p->builtin && ImGui::MenuItem(tr("Delete"))) { const std::string id = p->id; ImGui::EndMenu(); s.remove(id); save(); break; }
            ImGui::EndMenu();
        }
        ImGui::EndMenu();
    }
    if (ImGui::MenuItem(tr("Import from the clipboard"))) {
        Preset p; std::string err;
        const char* t = ImGui::GetClipboardText();
        if (t && importText(t, p, err)) { s.add(p); save(); say(err.empty() ? tr("Imported") : err); }
        else say(err.empty() ? tr("Nothing to import") : err);
    }
    if (ImGui::MenuItem(tr("Reset mode to defaults"))) { resetModeToDefaults(a); msg.clear(); }
    if (!msg.empty()) ImGui::TextWrapped("%s", tr(msg.c_str()));
    ImGui::EndPopup();
}

}  // namespace presetsapp
