// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The app side of the plugin host: the Plugins window (installed list, store), the results screen of a plugin mode, the sound of the plugins,
// and the per-frame glue that starts and stops the running plugin mode. The host itself is core/src/plugin; docs/plugins.md explains the whole.
#include "../app.h"
#include "../pstore/store_ui.h"
#include "../ui/theme.h"
#include "dect2/audio/audioout.h"
#include "dect2/common/diag.h"
#include "dect2/common/incognito.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/plugin/host.h"
#include "platform/platform.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#else
#include <unistd.h>
#endif

namespace dp = dect2::plugin;
namespace fs = std::filesystem;

namespace {

// ---- process state ----
struct Tex { gfx::Image* img = nullptr; int w = 0, h = 0; uint64_t seq = ~0ull; };
struct PluginState {
    std::unique_ptr<dp::Manager> mgr;
    bool inited = false;
    std::mutex sinkMu;
    dp::Runner* runner = nullptr;
    std::string activeId, activeMode;
    std::atomic<double> centreHz{0};
    std::atomic<uint64_t> samples{0};
    std::string error;
    double lastTick = -1e9, lastRate = 0, lastCentre = 0, lastAsked = 0;
    std::string selected, installMsg;
    std::map<std::string, Tex> tex;
    int family = -1;
    bool startFailed = false, hostAvail = false;
    bool openStore = false;
    App* app = nullptr;
};
PluginState P;

std::string exeDir() {
    std::string full;
#ifdef _WIN32
    char b[MAX_PATH] = {0};
    const DWORD n = GetModuleFileNameA(nullptr, b, MAX_PATH);
    if (n > 0 && n < MAX_PATH) full.assign(b, n);
#elif defined(__APPLE__)
    char b[4096] = {0};
    uint32_t sz = sizeof b;
    if (_NSGetExecutablePath(b, &sz) == 0) full = b;
#else
    char b[4096] = {0};
    const ssize_t n = readlink("/proc/self/exe", b, sizeof b - 1);
    if (n > 0) full.assign(b, (size_t)n);
#endif
    const size_t cut = full.find_last_of("/\\");
    if (full.empty() || cut == std::string::npos) return ".";
    return full.substr(0, cut);
}

// ---- the sound of the plugins ----
struct SoundOut {
    std::mutex mu;
    dect2::AudioOut out;
    double rate = 0, pos = 0;
    float prev = 0;
    std::vector<float> work;
};
std::mutex gSoundMu;
std::map<std::string, std::shared_ptr<SoundOut>> gSounds;
std::atomic<float> gVolume{1.f};
std::atomic<bool> gMuted{false};

int playPluginSound(const std::string& id, const float* pcm, size_t n, double rate) {
    if (!pcm || n == 0 || !(rate >= 1000.0 && rate <= 400000.0)) return -1;
    std::shared_ptr<SoundOut> s;
    {
        std::lock_guard<std::mutex> lk(gSoundMu);
        auto it = gSounds.find(id);
        if (it != gSounds.end()) s = it->second;
    }
    if (!s) {
        auto fresh = std::make_shared<SoundOut>();
        if (!fresh->out.start(48000)) return -1;   // the device did not open: nothing is kept
        fresh->out.setStartThreshold(48000 / 5);
        std::lock_guard<std::mutex> lk(gSoundMu);
        auto ins = gSounds.emplace(id, fresh);
        s = ins.first->second;
    }
    std::lock_guard<std::mutex> lk(s->mu);
    s->out.setVolume(gVolume.load());
    s->out.setMuted(gMuted.load());
    auto x = [&](size_t i) { const float v = pcm[i]; return std::isfinite(v) ? v : 0.f; };
    if (rate != s->rate) { s->rate = rate; s->pos = 0; s->prev = x(0); }
    const double step = rate / 48000.0;
    const double last = (double)n - 1.0;
    s->work.clear();
    for (double t = s->pos; t <= last; t += step) {
        const double fl = std::floor(t);
        const float a = fl < 0 ? s->prev : x((size_t)fl);
        const size_t bi = fl + 1 > last ? n - 1 : (size_t)(fl + 1);
        const float b = x(bi);
        const float v = a + (b - a) * (float)(t - fl);
        s->work.push_back(v);
        s->work.push_back(v);
        s->pos = t + step;
    }
    s->pos -= (double)n;
    s->prev = x(n - 1);
    if (s->out.bufferedFrames() > 72000) s->out.flush();
    if (!s->work.empty()) s->out.write(s->work.data(), (int)(s->work.size() / 2));
    return 0;
}

void dropPluginSounds(const std::function<bool(const std::string&)>& keep) {
    std::vector<std::string> ids;
    {
        std::lock_guard<std::mutex> lk(gSoundMu);
        for (const auto& kv : gSounds) ids.push_back(kv.first);
    }
    std::vector<std::shared_ptr<SoundOut>> doomed;
    for (const auto& id : ids) {
        if (keep(id)) continue;
        std::lock_guard<std::mutex> lk(gSoundMu);
        auto it = gSounds.find(id);
        if (it == gSounds.end()) continue;
        doomed.push_back(it->second);
        gSounds.erase(it);
    }
    doomed.clear();   // the devices close here, outside the map lock
}
void stopPluginSound(const std::string& id) { dropPluginSounds([&](const std::string& k) { return k != id; }); }

// ---- small helpers ----
const char* permLabel(uint32_t bit) {
    switch (bit) {
    case dp::PermNetwork: return N_("Network: talk to other computers");
    case dp::PermFilesystem: return N_("Files: read and write its own data folder");
    case dp::PermAudioOut: return N_("Sound: play audio through the program");
    case dp::PermRecord: return N_("Recording: save audio or IQ");
    case dp::PermSpawn: return N_("Programs: start other programs");
    }
    return "";
}

void openPath(const std::string& p) {
    if (std::getenv("DECT2_NO_EXTERNAL")) return;
    std::string err;
#ifdef _WIN32
    plat::spawnProgram("explorer.exe", {p}, err);
#elif defined(__APPLE__)
    plat::spawnProgram("/usr/bin/open", {p}, err);
#else
    plat::spawnProgram("xdg-open", {p}, err);
#endif
}

bool firstExistingDir(const std::vector<std::string>& c, std::string& out) {
    std::error_code ec;
    for (const auto& d : c)
        if (fs::is_directory(d, ec)) { out = fs::path(d).lexically_normal().string(); return true; }
    return false;
}

void registerModes() {
    if (!P.mgr) return;
    dect2::registerPluginTuning(999 + 2, "plugins", "Plugins", 0.001, 6000, 100, 2e6, 1);
    for (const auto& r : P.mgr->modeRows()) {
        dp::Entry e;
        if (!P.mgr->find(r.pluginId, e)) continue;
        std::string blurb = e.m.description.empty() ? e.m.name : e.m.description;
        if (blurb.size() > 200) blurb.resize(200);
        addPluginModeRow(r.number, r.name, blurb, "Plugin: " + e.m.name);
        double rate = 2e6;
        if (!r.sampleRates.empty()) {
            const double hi = *std::max_element(r.sampleRates.begin(), r.sampleRates.end());
            if (hi < 2e6) rate = hi;
        }
        dect2::registerPluginTuning(r.number + 2, "plugin-" + r.pluginId + "-" + r.modeId, r.name, 0.001, 6000, r.defaultHz / 1e6, rate, r.bandwidthHz / 1e6);
    }
}

void init(App& a) {
    P.inited = true;
    dp::ManagerConfig c;
    const std::string dir = plat::dataDir();
    c.pluginsDir = dir + "/plugins";
    const std::string ex = exeDir();
    firstExistingDir({ex + "/plugins", ex + "/../Resources/plugins", ex + "/../lib/onair/plugins", ex + "/../plugins"}, c.bundledDir);
#ifdef _WIN32
    const char* helperName = "onair-plugin-host.exe";
#else
    const char* helperName = "onair-plugin-host";
#endif
    std::error_code ec;
    for (const std::string& d : {ex + "/", ex + "/../Resources/", ex + "/../lib/onair/"}) {
        const std::string f = d + helperName;
        if (fs::exists(f, ec)) { c.hostExe = fs::path(f).lexically_normal().string(); break; }
    }
    P.hostAvail = !c.hostExe.empty();
    c.hostVersion = ONAIR_VERSION;
    P.mgr = std::make_unique<dp::Manager>(c);
    P.mgr->setAudioSink(playPluginSound);
    P.mgr->scan();
    P.mgr->beginSession();
    if (plat::prefs().getB("pluginsSafeMode", false)) P.mgr->forceSafeMode(true);
    registerModes();
    P.mgr->attachAutomation();
    if (!P.mgr->safeMode()) P.mgr->startActions();
    a.engine.setPluginSink([](const float* iq, size_t n, double rate) {
        if (customModeSink(iq, n, rate)) return;
        std::lock_guard<std::mutex> lk(P.sinkMu);
        if (!P.runner) return;
        dp::IqMeta m;
        m.centreHz = P.centreHz.load();
        m.sampleRate = rate;
        m.timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        m.firstSample = P.samples.fetch_add(n);
        P.runner->feedIq(iq, n, m);
    });
}

void stopActive() {
    std::string id, mode;
    {
        std::lock_guard<std::mutex> lk(P.sinkMu);
        P.runner = nullptr;
        id = P.activeId;
        mode = P.activeMode;
    }
    if (!id.empty() && P.mgr) {
        P.mgr->stop(id, mode);
        stopPluginSound(id);
    }
    P.activeId.clear();
    P.activeMode.clear();
}

// ---- permission prompt ----
bool permissionPrompt(const dp::Entry& e) {
    if (!e.needsPrompt()) return false;
    static std::map<std::string, uint32_t> ticked;
    auto it = ticked.find(e.m.id);
    if (it == ticked.end()) it = ticked.emplace(e.m.id, e.m.permissions).first;
    uint32_t& mask = it->second;
    ImGui::PushStyleColor(ImGuiCol_Text, theme::warnAmber());
    ImGui::TextWrapped(tr("%s asks for these permissions:"), e.m.name.c_str());
    ImGui::PopStyleColor();
    for (uint32_t bit = 1; bit <= dp::PermSpawn; bit <<= 1) {
        if (!(e.m.permissions & bit)) continue;
        bool on = (mask & bit) != 0;
        if (ImGui::Checkbox((std::string(tr(permLabel(bit))) + "##perm" + std::to_string(bit)).c_str(), &on)) mask = on ? (mask | bit) : (mask & ~bit);
    }
    ImGui::TextDisabled("%s", tr("Permissions are what OnAir SDR hands the plugin. A plugin running inside OnAir SDR can still use the system itself: install plugins you trust, or run them in a helper process."));
    std::string err;
    if (ImGui::Button(tr("Allow"))) P.mgr->setGranted(e.m.id, mask, err);
    ImGui::SameLine();
    if (ImGui::Button(tr("Do not allow"))) P.mgr->setGranted(e.m.id, 0, err);
    return true;
}

// ---- settings widgets ----
void settingsWidgets(const dp::Entry& e) {
    auto vals = P.mgr->settings(e.m.id);
    if (!vals) return;
    for (const auto& d : e.m.settings) {
        ImGui::PushID(d.key.c_str());
        ImGui::TextUnformatted(d.label.empty() ? d.key.c_str() : d.label.c_str());
        if (d.type == "slider") {
            float v = (float)vals->number(d.key, d.def);
            ImGui::SetNextItemWidth(220 * gUi);
            if (ImGui::SliderFloat("##v", &v, (float)d.min, (float)d.max, "%.4g")) {
                char t[64];
                std::snprintf(t, sizeof t, "%.8g", (double)v);
                P.mgr->setSetting(e.m.id, d.key, t);
            }
        } else if (d.type == "checkbox") {
            bool v = vals->flag(d.key, d.defFlag);
            if (ImGui::Checkbox("##v", &v)) P.mgr->setSetting(e.m.id, d.key, v ? "1" : "0");
        } else if (d.type == "combo" && !d.options.empty()) {
            const int hi = (int)d.options.size() - 1;
            int cur = std::clamp((int)vals->number(d.key, 0), 0, hi);
            ImGui::SetNextItemWidth(220 * gUi);
            if (ImGui::BeginCombo("##v", d.options[(size_t)cur].c_str())) {
                for (int i = 0; i <= hi; i++)
                    if (ImGui::Selectable(d.options[(size_t)i].c_str(), i == cur)) P.mgr->setSetting(e.m.id, d.key, std::to_string(i));
                ImGui::EndCombo();
            }
        } else {
            char buf[512];
            std::snprintf(buf, sizeof buf, "%s", vals->text(d.key).c_str());
            ImGui::SetNextItemWidth(260 * gUi);
            if (ImGui::InputText("##v", buf, sizeof buf)) P.mgr->setSetting(e.m.id, d.key, buf);
        }
        ImGui::PopID();
    }
}

// ---- results screen ----
std::string cellText(const dp::Cell& c) {
    char b[96];
    switch (c.type) {
    case 1: return std::to_string(c.i);
    case 2: std::snprintf(b, sizeof b, "%.4g", c.d); return b;
    case 3:
        if (c.d >= 1e6) std::snprintf(b, sizeof b, "%.6f MHz", c.d / 1e6);
        else std::snprintf(b, sizeof b, "%.1f Hz", c.d);
        return b;
    case 4: {
        const std::time_t t = (std::time_t)c.d;
        std::tm tmv{};
#ifdef _WIN32
        gmtime_s(&tmv, &t);
#else
        gmtime_r(&t, &tmv);
#endif
        std::strftime(b, sizeof b, "%H:%M:%S", &tmv);
        return b;
    }
    case 5: return c.i != 0 ? "yes" : "no";
    }
    return c.s;
}

void drawPlot(const dp::Plot& p) {
    if (p.data.empty()) return;
    ImGui::TextDisabled("%s", p.title.c_str());
    const bool constel = p.kind == 2;
    if (!plt::BeginPlot(("##pp" + p.id).c_str(), ImVec2(-1, (constel ? 240 : 170) * gUi), plt::Flags_NoLegend)) return;
    if (constel) {
        plt::SetupAxes("I", "Q");
        const size_t pairs = std::min<size_t>(p.data.size() / 2, 4000);
        std::vector<float> xs(pairs), ys(pairs);
        for (size_t i = 0; i < pairs; i++) { xs[i] = p.data[2 * i]; ys[i] = p.data[2 * i + 1]; }
        if (pairs) plt::PlotScatter("c", xs.data(), ys.data(), (int)pairs);
    } else {
        plt::SetupAxes(p.kind == 0 ? "Hz" : "x", p.kind == 0 ? "dB" : "");
        const size_t n = p.data.size();
        const size_t grp = std::max<size_t>(1, n / 1500);
        std::vector<float> xs, ys;
        for (size_t i = 0; i < n; i += grp) {
            size_t best = i;
            for (size_t j = i; j < std::min(n, i + grp); j++)
                if (p.data[j] > p.data[best]) best = j;
            xs.push_back((float)(p.x0 + p.dx * (double)i));
            ys.push_back(p.data[best]);
        }
        plt::PlotLine("d", xs.data(), ys.data(), (int)xs.size());
    }
    plt::EndPlot();
}

void drawTable(const dp::Table& t) {
    ImGui::Spacing();
    ImGui::TextDisabled("%s (%llu)", t.title.c_str(), (unsigned long long)t.rowsTotal);
    if (t.cols.empty()) return;
    const float h = std::min(260 * gUi, ((float)t.rows.size() + 2) * ImGui::GetTextLineHeightWithSpacing() + 6);
    const int flags = ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_Resizable;
    if (!ImGui::BeginTable(("##pt" + t.id).c_str(), (int)t.cols.size(), flags, ImVec2(0, h))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    for (const auto& c : t.cols) ImGui::TableSetupColumn(c.name.c_str());
    ImGui::TableHeadersRow();
    for (size_t r = t.rows.size(); r-- > 0;) {
        ImGui::TableNextRow();
        const auto& row = t.rows[r];
        for (size_t c = 0; c < t.cols.size(); c++) {
            ImGui::TableSetColumnIndex((int)c);
            ImGui::TextUnformatted(c < row.size() ? cellText(row[c]).c_str() : "");
        }
    }
    ImGui::EndTable();
}

void drawImage(const std::string& key, const dp::Image& im, uint64_t seq) {
    int w = (int)im.w, h = (int)im.h;
    std::vector<uint32_t> px;
    const bool raw = im.format == 0;
    bool needPixels = false;
    auto it = P.tex.find(key);
    if (it == P.tex.end() || it->second.seq != seq) needPixels = true;
    if (!needPixels && it->second.img) {
        // nothing changed: draw what the texture holds
    } else if (raw) {
        if (w < 1 || h < 1 || w > 4096 || h > 4096 || im.bytes.size() < (size_t)w * (size_t)h * 4) return;
        px.resize((size_t)w * (size_t)h);
        std::memcpy(px.data(), im.bytes.data(), px.size() * 4);
    } else {
        const std::string path = plat::cacheDir() + "/plugin-image.png";
        FILE* f = dect2::saveFopen(path.c_str(), "wb");
        if (!f) return;
        std::fwrite(im.bytes.data(), 1, im.bytes.size(), f);
        std::fclose(f);
        if (!plat::decodeImage(path, w, h, px) || w < 1 || h < 1 || w > 4096 || h > 4096) return;
    }
    if (!gGfx) return;
    Tex& t = P.tex[key];
    if (!t.img || (needPixels && (t.w != w || t.h != h))) {
        delete t.img;
        t.img = gGfx->createImage(w, h, 0xFF000000u);
        t.w = w;
        t.h = h;
        t.seq = ~0ull;
    }
    if (!px.empty() && t.seq != seq) { t.img->update(0, 0, w, h, px.data()); t.seq = seq; }
    const float avail = ImGui::GetContentRegionAvail().x;
    const float sc = std::min(1.f, avail / (float)t.w);
    ImGui::Image(t.img->texture(), ImVec2((float)t.w * sc, (float)t.h * sc));
}

void drawResults(const std::string& pluginId, const std::string& modeId) {
    auto res = P.mgr->results(pluginId, modeId);
    if (!res) return;
    const dp::Snapshot s = res->snapshot();
    for (const auto& st : s.status) {
        lamp("", st.lamp);
        ImGui::SameLine();
        ImGui::TextDisabled("%s", st.key.c_str());
        ImGui::SameLine(140 * gUi);
        ImGui::PushFont(P.app->mono, 0);
        ImGui::TextUnformatted(st.text.c_str());
        ImGui::PopFont();
    }
    for (const auto& p : s.plots) drawPlot(p);
    for (const auto& t : s.tables) drawTable(t);
    for (const auto& im : s.images) drawImage(pluginId + "/" + modeId + "/" + im.id, im, s.seq);
    if (!s.points.empty()) {
        ImGui::Spacing();
        ImGui::TextDisabled("%s (%d)", tr("Map points"), (int)s.points.size());
        for (size_t i = 0; i < std::min<size_t>(12, s.points.size()); i++)
            ImGui::Text("%s  %.5f, %.5f", s.points[i].label.c_str(), s.points[i].lat, s.points[i].lon);
    }
    if (!s.log.empty()) {
        ImGui::Spacing();
        ImGui::TextDisabled("%s", tr("Log"));
        if (ImGui::BeginChild("##pplog", ImVec2(0, 130 * gUi), ImGuiChildFlags_Borders)) {
            const bool pinned = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4;
            ImGui::PushFont(P.app->mono, 0);
            for (const auto& l : s.log) ImGui::TextUnformatted(l.c_str());
            ImGui::PopFont();
            if (pinned) ImGui::SetScrollHereY(1.f);
        }
        ImGui::EndChild();
    }
    if (s.refused) ImGui::TextDisabled("%s %llu", tr("Results the plugin sent beyond the limits:"), (unsigned long long)s.refused);
}

// ---- manager panel ----
void reselectModes() { registerModes(); }

void managerPanel(App& a) {
    P.app = &a;
    if (!P.inited || !P.mgr) { ImGui::TextDisabled("%s", tr("Plugins are not available on this receiver.")); return; }
    dp::Manager& m = *P.mgr;
    if (m.safeMode()) {
        ImGui::PushStyleColor(ImGuiCol_Text, theme::warnAmber());
        ImGui::TextWrapped("%s %s", tr("Safe mode: all plugins are switched off."), m.safeModeReason().c_str());
        ImGui::PopStyleColor();
        if (ImGui::Button(tr("Try plugins again"))) {
            m.leaveSafeMode();
            plat::prefs().setB("pluginsSafeMode", false);
            plat::prefs().flush();
        }
        ImGui::Separator();
    }
    if (ImGui::Button(tr("Install from file..."))) {
        const std::string f = plat::openFileDialog();
        if (!f.empty()) {
            std::string id, err;
            if (m.installFile(f, id, err)) { P.installMsg = std::string(tr("Installed:")) + " " + id; P.selected = id; registerModes(); }
            else P.installMsg = std::string(tr("Not installed:")) + " " + err;
        }
    }
    ImGui::SameLine();
    if (ImGui::Button(tr("Open folder"))) {
        std::error_code ec;
        fs::create_directories(m.pluginsDir(), ec);
        openPath(m.pluginsDir());
    }
    ImGui::SameLine();
    if (ImGui::Button(tr("Refresh"))) { m.scan(); registerModes(); }
    ImGui::SameLine();
    if (ImGui::Button(tr("Community plugins"))) openPath("https://github.com/adswill/OnAir-SDR/wiki/Plugins");
    ImGui::SameLine();
    bool safe = m.safeMode();
    if (ImGui::Checkbox(tr("Safe mode (no plugins)"), &safe)) {
        plat::prefs().setB("pluginsSafeMode", safe);
        plat::prefs().flush();
        if (safe) m.forceSafeMode(true); else m.leaveSafeMode();
    }
    if (!P.installMsg.empty()) ImGui::TextDisabled("%s", P.installMsg.c_str());
    ImGui::Separator();
    const std::vector<dp::Entry> list = m.entries();
    if (list.empty()) {
        ImGui::TextWrapped("%s", tr("No plugins installed. Use Install from file, or copy a plugin folder into the plugins folder. A plugin is a .onairplugin file."));
        return;
    }
    ImGui::BeginChild("##pllist", ImVec2(250 * gUi, 0), ImGuiChildFlags_Borders);
    for (const auto& e : list) {
        std::string label = e.m.name + "  " + e.m.version;
        if (e.bundled) label += std::string("  ") + tr("(example)");
        if (ImGui::Selectable((label + "##sel" + e.m.id).c_str(), P.selected == e.m.id)) P.selected = e.m.id;
        if (!e.valid) { ImGui::SameLine(); ImGui::TextColored(theme::badRed(), "!"); }
        else if (e.enabled) { ImGui::SameLine(); ImGui::TextColored(theme::okGreen(), "*"); }
    }
    ImGui::EndChild();
    ImGui::SameLine();
    ImGui::BeginChild("##pldetail");
    dp::Entry e;
    if (P.selected.empty() || !m.find(P.selected, e)) { ImGui::TextDisabled("%s", tr("Select a plugin.")); ImGui::EndChild(); return; }
    ImGui::PushFont(P.app->mono, 0);
    ImGui::Text("%s %s", e.m.name.c_str(), e.m.version.c_str());
    ImGui::PopFont();
    ImGui::TextDisabled("%s %s  %s %s  %s %s", tr("Author:"), e.m.author.c_str(), tr("Licence:"), e.m.license.c_str(), tr("Kind:"), e.m.kind.c_str());
    if (!e.m.homepage.empty()) ImGui::TextUnformatted(e.m.homepage.c_str());
    if (!e.m.description.empty()) ImGui::TextWrapped("%s", e.m.description.c_str());
    if (!e.valid) {
        ImGui::TextColored(theme::badRed(), "%s", e.error.c_str());
        ImGui::EndChild();
        return;
    }
    if (e.m.permissions) {
        ImGui::TextUnformatted(tr("Asks for"));
        for (uint32_t bit = 1; bit <= dp::PermSpawn; bit <<= 1) {
            if (!(e.m.permissions & bit)) continue;
            std::string line = std::string("- ") + tr(permLabel(bit));
            if (e.permsAnswered) line += (e.granted & bit) ? std::string("  [") + tr("allowed") + "]" : std::string("  [") + tr("refused") + "]";
            ImGui::TextUnformatted(line.c_str());
        }
    } else {
        ImGui::TextDisabled("%s", tr("Asks for no permissions."));
    }
    if (permissionPrompt(e)) { ImGui::EndChild(); return; }
    bool on = e.enabled;
    if (ImGui::Checkbox(tr("Enabled"), &on)) {
        std::string err;
        m.setEnabled(e.m.id, on, err);
        if (on && e.m.kind == "action" && !m.safeMode()) m.startActions();
        if (!on) {
            if (P.activeId == e.m.id) stopActive();
            m.stop(e.m.id, std::string());
        }
        registerModes();
    }
    if (!e.m.modes.empty() || e.m.kind == "action") {
        bool oop = m.outOfProcess(e.m.id);
        if (!P.hostAvail) ImGui::BeginDisabled();
        if (ImGui::Checkbox(tr("Run in a helper process"), &oop)) m.setOutOfProcess(e.m.id, oop);
        if (!P.hostAvail) ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("A crash or a hang of the plugin then only ends its helper process. Takes effect the next time the plugin starts."));
    }
    if (!e.m.modes.empty()) {
        ImGui::TextUnformatted(tr("Modes (in the mode list, group PLUGINS)"));
        for (const auto& row : m.modeRows()) {
            if (row.pluginId != e.m.id) continue;
            ImGui::Text("- %s  (#%d)", row.name.c_str(), row.number);
            ImGui::SameLine();
            if (!row.available) ImGui::BeginDisabled();
            if (ImGui::SmallButton((std::string(tr("Open")) + "##open" + std::to_string(row.number)).c_str())) selectMode(*P.app, row.number, nullptr);
            if (!row.available) ImGui::EndDisabled();
        }
    }
    if (!e.m.settings.empty()) {
        ImGui::TextUnformatted(tr("Settings"));
        settingsWidgets(e);
    }
    for (const auto& row : m.modeRows()) {
        if (row.pluginId != e.m.id) continue;
        if (dp::Runner* r = m.running(e.m.id, row.modeId)) ImGui::Text("%s %s", tr("State:"), dp::runStateName(r->state()));
    }
    if (!e.bundled && ImGui::Button(tr("Remove"))) {
        if (P.activeId == e.m.id) stopActive();
        std::string err;
        if (m.remove(e.m.id, err)) { P.selected.clear(); registerModes(); }
        else P.installMsg = err;
    }
    if (!e.bundled) ImGui::SameLine();
    if (ImGui::Button(tr("Open its folder"))) openPath(e.dir);
    ImGui::TextUnformatted(tr("Plugin log"));
    ImGui::BeginChild("##plog", ImVec2(0, 0), ImGuiChildFlags_Borders);
    ImGui::PushFont(P.app->mono, 0);
    for (const auto& l : m.log(e.m.id, 200)) ImGui::TextUnformatted(l.c_str());
    ImGui::PopFont();
    ImGui::EndChild();
    ImGui::EndChild();
}

void managerTabs(App& a) {
    if (!ImGui::BeginTabBar("##plugtabs")) return;
    if (ImGui::BeginTabItem(tr("Installed"))) { managerPanel(a); ImGui::EndTabItem(); }
    const bool pick = P.openStore;
    P.openStore = false;
    if (ImGui::BeginTabItem(tr("Store"), nullptr, pick ? ImGuiTabItemFlags_SetSelected : 0)) {
        if (P.mgr && pluginStoreTab(a, *P.mgr, [](const std::string& id) { if (P.activeId == id) stopActive(); })) reselectModes();
        ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
}

// ---- the plugin mode tab ----
bool modeFromFamily(int family, std::string& pid, std::string& mid) { return P.mgr && P.mgr->modeFromNumber(family, pid, mid); }

void pluginTab(App& a) {
    P.app = &a;
    if (a.family == 999) { managerTabs(a); return; }
    std::string pid, mid;
    dp::Entry e;
    if (!modeFromFamily(a.family, pid, mid) || !P.mgr->find(pid, e)) { ImGui::TextDisabled("%s", tr("This plugin mode is not installed any more.")); return; }
    ImGui::PushFont(a.mono, 0);
    ImGui::Text("%s - %s", e.m.name.c_str(), e.m.version.c_str());
    ImGui::PopFont();
    ImGui::TextDisabled("%s %s", tr("by"), e.m.author.c_str());
    if (a.rxId != 1) { ImGui::TextDisabled("%s", tr("Plugin modes run on receiver 1.")); return; }
    if (P.mgr->safeMode()) {
        ImGui::PushStyleColor(ImGuiCol_Text, theme::warnAmber());
        ImGui::TextWrapped("%s", tr("Safe mode is on: plugins are switched off. Open the Plugins mode to leave it."));
        ImGui::PopStyleColor();
        return;
    }
    if (!e.valid) { ImGui::TextColored(theme::badRed(), "%s", e.error.c_str()); return; }
    if (permissionPrompt(e)) return;
    if (!e.enabled) {
        ImGui::TextDisabled("%s", tr("This plugin is off."));
        if (ImGui::Button(tr("Turn it on"))) { std::string err; P.mgr->setEnabled(pid, true, err); registerModes(); }
        return;
    }
    if (!P.error.empty()) ImGui::TextColored(theme::badRed(), "%s", P.error.c_str());
    else if (dp::Runner* r = P.mgr->running(pid, mid))
        ImGui::Text("%s %s    %s %llu    %s %llu", tr("State:"), dp::runStateName(r->state()), tr("blocks:"), (unsigned long long)r->processedBlocks(), tr("dropped:"), (unsigned long long)r->droppedBlocks());
    settingsWidgets(e);
    drawResults(pid, mid);
}

void pluginStatus(App&) {
    if (!P.inited) return;
    if (!P.error.empty()) ImGui::TextDisabled("%s", P.error.c_str());
    else ImGui::TextDisabled("%s", P.activeId.empty() ? tr("Plugin idle") : tr("Plugin running"));
}

void pluginSummary(const App& a, std::string& l1, std::string& l2) {
    if (a.family == 999) {
        l1 = "Plugins";
        if (P.inited && P.mgr) l2 = std::to_string(P.mgr->entries().size()) + " " + tr("installed");
        return;
    }
    std::string pid, mid;
    dp::Entry e;
    if (!modeFromFamily(a.family, pid, mid) || !P.mgr->find(pid, e)) return;
    l1 = e.m.name;
    l2 = e.m.version + (P.activeId == pid ? std::string("  ") + tr("running") : std::string());
}

}   // namespace

extern const ModeUi kPluginUi;
const ModeUi kPluginUi = {
    .sideTitle = "PLUGINS",
    .tabName = "Plugin",
    .tabIcon = Ic::Link,
    .tab = pluginTab,
    .status = pluginStatus,
    .summary = pluginSummary,
};

void pluginRegister(App& a) {
    P.app = &a;
    if (a.rxId == 1 && !P.inited) init(a);
}

void pluginFrame(App& a) {
    if (a.rxId != 1) return;
    pluginRegister(a);
    if (!P.mgr) return;
    gVolume.store(a.volume);
    gMuted.store(a.muted);
    const double now = ImGui::GetTime();
    if (now - P.lastTick >= 1.0) {
        P.lastTick = now;
        P.mgr->tick((double)std::time(nullptr));
        const std::string active = P.activeId;
        dropPluginSounds([&](const std::string& id) {
            if (id == active) return true;
            for (const auto& row : P.mgr->modeRows())
                if (row.pluginId == id && P.mgr->running(id, row.modeId)) return true;
            return false;
        });
        if (!active.empty() && !P.mgr->running(active, P.activeMode)) {
            P.error = "The plugin was switched off after a failure. See its log in the Plugins mode.";
            stopActive();
        }
    }
    P.centreHz.store(a.freqMhz * 1e6);
    const bool pluginMode = a.family >= dp::kFirstModeNumber && !isCustomFamily(a.family) && a.family != kCustomFamilyBase - 1;
    if (!pluginMode) { stopActive(); P.error.clear(); return; }
    std::string pid, mid;
    if (!modeFromFamily(a.family, pid, mid)) return;
    if (a.family != P.family) { stopActive(); P.error.clear(); P.startFailed = false; P.family = a.family; }
    if (!P.runner) {
        dp::Entry e;
        const bool startable = P.mgr->find(pid, e) && e.valid && e.enabled && !e.needsPrompt() && !P.mgr->safeMode();
        if (!startable) { P.startFailed = false; P.error.clear(); return; }
        if (P.startFailed) return;
        std::string err;
        dp::Runner* r = P.mgr->start(pid, mid, err);
        if (!r) {
            DIAG(412174, "The plugin could not start (%s), so it stays off until you switch it off and on again.", err.c_str());
            P.error = err;
            P.startFailed = true;
            return;
        }
        {
            std::lock_guard<std::mutex> lk(P.sinkMu);
            P.runner = r;
        }
        P.activeId = pid;
        P.activeMode = mid;
        P.lastRate = 0;
    }
    const double rate = a.engine.sampleRate(), centre = a.freqMhz * 1e6;
    if (rate != P.lastRate || std::fabs(centre - P.lastCentre) > 1.0) {
        P.lastRate = rate;
        P.lastCentre = centre;
        if (P.runner) P.runner->configure(centre, rate);
    }
    double hz = 0, wantRate = 0;
    if (P.mgr->wantedIq(pid, hz, wantRate) && hz > 0 && std::fabs(hz - P.lastAsked) > 1.0) {
        P.lastAsked = hz;
        tuneFreq(a, hz / 1e6);
    }
}

void pluginShutdown() {
    pluginStoreShutdown();
    if (!P.inited || !P.mgr) return;
    stopActive();
    P.mgr->stopAll();
    P.mgr->endSession();
    for (auto& kv : P.tex) delete kv.second.img;
    P.tex.clear();
}

void pluginStoreOpen(App& a) {
    a.pluginsOpen = true;
    P.openStore = true;
}

void pluginManagerWindow(App& a) {
    if (!a.pluginsOpen || a.rxId != 1) return;
    pluginRegister(a);
    firstWindowSize(820 * gUi, 520 * gUi);
    if (ImGui::Begin(tr("Plugins"), &a.pluginsOpen)) managerTabs(a);
    ImGui::End();
}
