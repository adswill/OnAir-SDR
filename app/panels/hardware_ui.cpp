// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Help > Hardware: this computer, the minimum requirements and how it measures up, every media codec / container / capture input with a
// tick or a cross, and the USB radio drivers (system part, driver libraries, every radio plugged in). "Copy to clipboard" gives the page
// as text. The lists and rules are in hardware_logic.h. The hardware encoders are tried on a worker thread (a few black pictures each, as the
// video generator does), so the window opens at once and fills in.
#include "../app.h"
#include "hardware_logic.h"
#include "../ui/icons.h"
#include "../ui/theme.h"
#include "dect2/tv/media_probe.h"
#include "dect2/tv/videogen_params.h"
#include "dect2/audio/videoin.h"
#include "dect2/audio/ac4_dec.h"
#include "dect2/tv/avsplus_dec.h"
#include "dect2/cdr/cdr_dra.h"
#include "dect2/dsp/gpu_ldpc.h"
#include "dect2/codec/optional_libs.h"
#include "dect2/source/usb_diag.h"
#include <cstdlib>
#include <filesystem>
#include <future>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#elif defined(__APPLE__)
#include <sys/sysctl.h>
#else
#include <unistd.h>
#endif

namespace {
using namespace hwinfo;
namespace fs = std::filesystem;

unsigned hostOs() {
#ifdef _WIN32
    return kWin;
#elif defined(__APPLE__)
    return kMac;
#else
    return kLinux;
#endif
}

uint64_t ramBytes() {
#ifdef _WIN32
    MEMORYSTATUSEX m{};
    m.dwLength = sizeof m;
    return GlobalMemoryStatusEx(&m) ? (uint64_t)m.ullTotalPhys : 0;
#elif defined(__APPLE__)
    uint64_t v = 0;
    size_t n = sizeof v;
    return sysctlbyname("hw.memsize", &v, &n, nullptr, 0) == 0 ? v : 0;
#else
    const long pages = sysconf(_SC_PHYS_PAGES), size = sysconf(_SC_PAGE_SIZE);
    return pages > 0 && size > 0 ? (uint64_t)pages * (uint64_t)size : 0;
#endif
}

std::string archName() {
#if defined(__x86_64__) || defined(_M_X64)
    return "x86-64";
#elif defined(__aarch64__) || defined(_M_ARM64)
    return "arm64";
#elif defined(__i386__) || defined(_M_IX86)
    return "x86 (32-bit)";
#elif defined(__arm__) || defined(_M_ARM)
    return "arm (32-bit)";
#else
    return "";
#endif
}

std::string glVersionText() {
    typedef const unsigned char* (*GetString)(unsigned);
    if (!glfwGetCurrentContext()) return "";
    auto gs = (GetString)glfwGetProcAddress("glGetString");
    const unsigned char* r = gs ? gs(0x1F02) : nullptr;
    return r ? std::string((const char*)r) : std::string();
}

Facts readFacts() {
    Facts f;
    systemInfoText(f.osText, f.cpuText, f.gpuText);
    f.os = parseOsText(f.osText, f.osMajor, f.osMinor, f.osBuild);
    f.is64bit = sizeof(void*) == 8;
    f.arch = archName();
    f.threads = (int)std::thread::hardware_concurrency();
#if (defined(__x86_64__) || defined(__i386__)) && (defined(__GNUC__) || defined(__clang__))
    f.x86 = true;
    f.avx2 = __builtin_cpu_supports("avx2");
    f.fma = __builtin_cpu_supports("fma");
#elif defined(_M_X64) || defined(_M_IX86)
    f.x86 = true;
#endif
#if defined(__aarch64__) || defined(_M_ARM64) || defined(__ARM_NEON)
    f.neon = true;
#endif
#ifdef DECT2_REQUIRES_AVX2
    f.avx2Build = true;
#endif
    f.ramBytes = ramBytes();
    f.glVersionText = glVersionText();
#ifdef __APPLE__
    f.metal = f.glVersionText.empty();
#endif
    if (!f.glVersionText.empty()) parseGlVersion(f.glVersionText, f.glMajor, f.glMinor, f.gles);
    auto& gpu = dect2::GpuLdpc::instance();
    f.gpuCompute = gpu.available();
#ifdef _WIN32
    const char* api = "Direct3D 11";
#elif defined(__APPLE__)
    const char* api = "Metal";
#else
    const char* api = "Vulkan";
#endif
    f.gpuComputeText = f.gpuCompute ? std::string(gpu.deviceName()) + " (" + api + ")" : std::string("none: ") + gpu.unavailableReason();
    return f;
}

MediaStatus videoEncoderStatus(const Media& m) {
    using dect2::media::FfKind;
    MediaStatus s;
    if (!dect2::media::ffmpegHas(FfKind::Encoder, m.name)) { s.note = "not in this FFmpeg"; return s; }
    for (const auto& e : dect2::vgen::videoEncoders()) {
        if (e.name != m.name) continue;
        s.ok = true;
        if (m.hardware && !e.hardware) s.note = "Windows software encoder (no graphics-card encoder)";
        return s;
    }
    for (const auto& p : dect2::vgen::videoEncoderProblems())
        if (p.name.rfind(m.name, 0) == 0) { s.note = p.reason; return s; }
    s.note = m.hardware ? "no hardware for it on this computer" : "does not open";
    return s;
}

MediaStatus audioEncoderStatus(const Media& m) {
    MediaStatus s;
    for (const auto& e : dect2::vgen::audioEncoders())
        if (e.name == m.name) { s.ok = true; return s; }
    s.note = dect2::media::ffmpegHas(dect2::media::FfKind::Encoder, m.name) ? "in this FFmpeg, but does not open" : "not in this FFmpeg";
    return s;
}

MediaStatus addOnStatus(const Media& m) {
    MediaStatus s;
    const std::string key = m.name;
    const std::string missing = "not installed (Help > Voice codecs)";
    if (key == "dra") {
        std::string path, problem;
        s.ok = dect2::cdr::draAvailable(&path, &problem);
        s.note = s.ok ? "loaded: " + path : (problem.empty() ? missing : problem);
        return s;
    }
    bool found = false, has = false;
    std::string path, msg;
    if (key == "ac4") { const auto i = dect2::ac4Library(); found = i.found; has = i.hasDecoder; path = i.path; msg = i.message; }
    else { const auto i = dect2::avsPlusLibrary(); found = i.found; has = i.hasDecoder; path = i.path; msg = i.message; }
    s.ok = has;
    s.note = has ? "loaded: " + path : (found ? msg : missing);
    return s;
}

std::vector<MediaLine> probeMedia() {
    using dect2::media::FfKind;
    std::vector<MediaLine> out;
    for (const Media* m : mediaFor(hostOs())) {
        MediaStatus s;
        switch (m->kind) {
            case MediaKind::VideoEncoder: s = videoEncoderStatus(*m); break;
            case MediaKind::AudioEncoder: s = audioEncoderStatus(*m); break;
            case MediaKind::Decoder: s.ok = dect2::media::ffmpegHas(FfKind::Decoder, m->name); break;
            case MediaKind::Muxer: s.ok = dect2::media::ffmpegHas(FfKind::Muxer, m->name); break;
            case MediaKind::Demuxer: s.ok = dect2::media::ffmpegHas(FfKind::Demuxer, m->name); break;
            case MediaKind::Capture: {
                const bool sup = dect2::videoInputSupported();
                const size_t n = sup ? dect2::listVideoInputs().size() : 0;
                s.ok = sup;
                s.note = sup ? std::to_string(n) + (n == 1 ? " device found" : " devices found") : "this build has no camera input (FFmpeg without libavdevice)";
                break;
            }
            case MediaKind::AddOn: s = addOnStatus(*m); break;
        }
        if (!s.ok && s.note.empty()) s.note = "not in this FFmpeg";
        out.push_back(MediaLine{m, s});
    }
    return out;
}

bool fileThere(const std::string& p) {
    std::error_code ec;
    return fs::exists(p, ec);
}

std::vector<UsbLine> systemUsbLines() {
    std::vector<UsbLine> v;
#ifdef _WIN32
    const char* root = std::getenv("SystemRoot");
    const std::string dll = std::string(root ? root : "C:\\Windows") + "\\System32\\winusb.dll";
    UsbLine l;
    l.group = UsbGroup::System;
    l.name = "WinUSB";
    l.usedFor = "RTL-SDR, HackRF, Airspy, RX888, USRP, bladeRF and the other libusb radios";
    l.ok = fileThere(dll);
    l.note = l.ok ? "part of Windows; give each radio the WinUSB driver once with Zadig (zadig.akeo.ie)" : dll + " is missing";
    v.push_back(l);
#elif defined(__APPLE__)
    UsbLine l;
    l.group = UsbGroup::System;
    l.name = "USB access";
    l.usedFor = "every USB radio";
    l.ok = true;
    l.note = "macOS needs no extra driver for USB radios";
    v.push_back(l);
#elif !defined(__ANDROID__)
    UsbLine l;
    l.group = UsbGroup::System;
    l.name = "udev rules (60-onair-sdr.rules)";
    l.usedFor = "opening USB radios without root";
    l.note = "install the .deb, or run install-udev-rules.sh from the portable folder, then replug the radio";
    for (const char* p : {"/etc/udev/rules.d/60-onair-sdr.rules", "/usr/lib/udev/rules.d/60-onair-sdr.rules", "/lib/udev/rules.d/60-onair-sdr.rules"})
        if (fileThere(p)) { l.ok = true; l.note = p; break; }
    v.push_back(l);
    struct Bl { const char* file; const char* name; const char* usedFor; const char* module; const char* what; };
    for (const Bl& b : {Bl{"onair-rtlsdr-blacklist.conf", "RTL-SDR TV driver blacklist", "RTL-SDR dongles", "dvb_usb_rtl28xxu", "RTL-SDR dongles as TV sticks"},
                        Bl{"onair-sdrplay-blacklist.conf", "SDRplay Mirics driver blacklist", "SDRplay RSP radios", "msi2500", "SDRplay RSPs"}}) {
        UsbLine k;
        k.group = UsbGroup::System;
        k.name = b.name;
        k.usedFor = b.usedFor;
        k.optional = true;
        const std::string path = std::string("/etc/modprobe.d/") + b.file;
        k.ok = fileThere(path);
        if (k.ok) k.note = path;
        else {
            k.note = "the .deb or install-udev-rules.sh installs it";
            if (fileThere(std::string("/sys/module/") + b.module)) k.note += std::string("; the kernel driver ") + b.module + " is loaded and takes " + b.what;
        }
        v.push_back(k);
    }
#endif
    return v;
}

std::vector<UsbLine> probeUsb() {
    std::vector<UsbLine> v = systemUsbLines();
    for (const auto& o : dect2::codec::optionalLibraries()) {
        if (o.group != "Radio drivers" || o.id == "hamlib") continue;
        UsbLine l;
        l.group = UsbGroup::Library;
        l.name = o.name;
        l.usedFor = o.usedFor;
        l.ok = o.found;
        l.optional = true;
        l.note = o.found ? o.foundPath : "get it from " + o.source;
        v.push_back(l);
    }
    std::vector<UsbRadioSeen> radios;
    for (const auto& r : dect2::usbRadiosPresent()) radios.push_back(UsbRadioSeen{r.radio, r.vid, r.pid, r.problem});
    std::vector<std::string> hints = dect2::usbRadioHints();
    for (const auto& h : {dect2::sdrplayApiHints(), dect2::spectranApiHints(), dect2::rsaApiHints(), dect2::signalHoundApiHints(), dect2::limeLibraryHints()})
        hints.insert(hints.end(), h.begin(), h.end());
    for (auto& l : usbRadioLines(radios, hints)) v.push_back(std::move(l));
    return v;
}

struct Probe {
    std::vector<MediaLine> media;
    std::vector<UsbLine> usb;
};

Probe probeAll() { return Probe{probeMedia(), probeUsb()}; }

struct State {
    bool init = false;
    Facts facts;
    std::vector<Check> checks;
    std::string ffVersion;
    std::future<Probe> fut;
    std::vector<MediaLine> media;
    std::vector<UsbLine> usb;
    bool probed = false;
    double copiedAt = -1, usbCopiedAt = -1;
};

State& st() {
    static State s;
    return s;
}

void refresh(State& s) {
    s.facts = readFacts();
    s.checks = evaluate(s.facts);
    s.ffVersion = dect2::media::ffmpegVersion();
    if (!s.fut.valid()) {
        s.probed = false;
        s.fut = std::async(std::launch::async, probeAll);
    }
    s.init = true;
}

// A status icon the height of the text line, at the cursor.
void mark(Verdict v) {
    const float h = ImGui::GetTextLineHeight();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImVec4 col = pal::warnAmber();
    Ic ic = Ic::Warning;
    if (v == Verdict::Pass) { ic = Ic::Check; col = pal::okGreen(); }
    else if (v == Verdict::Fail) { ic = Ic::Cross; col = pal::badRed(); }
    icons::draw(ic, ImVec2(p.x + h * 0.5f, p.y + h * 0.5f), h * 0.85f, ImGui::GetColorU32(col));
    ImGui::Dummy(ImVec2(h, h));
}

void wrapped(const std::string& s) {
    ImGui::PushTextWrapPos(0);
    ImGui::TextUnformatted(s.c_str());
    ImGui::PopTextWrapPos();
}

void wrappedDim(const char* s) {
    ImGui::PushTextWrapPos(0);
    ImGui::TextDisabled("%s", s);
    ImGui::PopTextWrapPos();
}

void sectionThisComputer(const State& s) {
    const Facts& f = s.facts;
    if (!ImGui::BeginTable("##hwsys", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV)) return;
    ImGui::TableSetupColumn("##k", ImGuiTableColumnFlags_WidthFixed, 150 * gUi);
    ImGui::TableSetupColumn("##v", ImGuiTableColumnFlags_WidthStretch);
    const auto row = [](const char* key, const std::string& val) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextDisabled("%s", key);
        ImGui::TableSetColumnIndex(1);
        wrapped(val);
    };
    row(tr("Operating system"), f.osText);
    row(tr("Processor"), f.cpuText + (f.arch.empty() ? "" : ", " + f.arch));
    std::string ins;
    if (f.x86) ins = std::string("SSE2") + (f.avx2 ? ", AVX2" : ", no AVX2") + (f.fma ? ", FMA" : ", no FMA");
    else if (f.neon) ins = "NEON";
    if (!ins.empty()) row(tr("Instructions"), ins);
    row(tr("Memory (RAM)"), f.ramBytes ? gbText(f.ramBytes) : std::string(tr("unknown")));
    row(tr("Graphics card"), f.gpuText);
    row(tr("Graphics API"), f.metal ? std::string("Metal") : (f.glVersionText.empty() ? std::string(tr("unknown")) : (f.gles ? "" : "OpenGL ") + f.glVersionText));
    row(tr("GPU computing"), f.gpuComputeText);
    row(tr("FFmpeg"), s.ffVersion);
    ImGui::EndTable();
}

void sectionRequirements(const State& s) {
    const Verdict ov = overall(s.checks);
    mark(ov);
    ImGui::SameLine();
    wrapped(tr(overallText(ov)));
    if (ImGui::BeginTable("##hwreq", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable)) {
        ImGui::TableSetupColumn("##s", ImGuiTableColumnFlags_WidthFixed, ImGui::GetTextLineHeight() + 4 * gUi);
        ImGui::TableSetupColumn(tr("Item"));
        ImGui::TableSetupColumn(tr("Minimum"));
        ImGui::TableSetupColumn(tr("Recommended"));
        ImGui::TableSetupColumn(tr("This computer"));
        ImGui::TableHeadersRow();
        for (const Check& c : s.checks) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            mark(c.verdict);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr(verdictWord(c.verdict)));
            ImGui::TableSetColumnIndex(1);
            wrapped(tr(c.item.c_str()));
            ImGui::TableSetColumnIndex(2);
            wrapped(c.minimum);
            ImGui::TableSetColumnIndex(3);
            wrapped(c.recommended);
            ImGui::TableSetColumnIndex(4);
            wrapped(c.found);
        }
        ImGui::EndTable();
    }
    wrappedDim(tr("Green: OK. Amber: works, below the recommended. Red: below the minimum."));
}

void sectionMedia(const State& s) {
    if (!s.probed) { ImGui::TextDisabled("%s", tr("Trying the encoders of this computer...")); return; }
    int works = 0;
    for (const MediaLine& m : s.media) works += m.s.ok;
    ImGui::Text("%d / %d %s", works, (int)s.media.size(), tr("work on this computer"));
    wrappedDim(tr("A red cross on an optional line is not a problem: OnAir SDR uses another encoder, or the add-on is only for some countries."));
    if (!ImGui::BeginTable("##hwmedia", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable)) return;
    ImGui::TableSetupColumn("##s", ImGuiTableColumnFlags_WidthFixed, ImGui::GetTextLineHeight() + 4 * gUi);
    ImGui::TableSetupColumn(tr("Media"));
    ImGui::TableSetupColumn(tr("FFmpeg name"));
    ImGui::TableSetupColumn(tr("Used for"));
    ImGui::TableSetupColumn(tr("Status"));
    ImGui::TableHeadersRow();
    bool first = true;
    MediaKind prev = MediaKind::VideoEncoder;
    int id = 0;
    for (const MediaLine& m : s.media) {
        if (first || m.m->kind != prev) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(1);
            ImGui::TextColored(pal::heading(), "%s", tr(kindTitle(m.m->kind)));
        }
        first = false;
        prev = m.m->kind;
        ImGui::PushID(id++);
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        mark(m.s.ok ? Verdict::Pass : Verdict::Fail);
        ImGui::TableSetColumnIndex(1);
        wrapped(tr(m.m->label));
        ImGui::TableSetColumnIndex(2);
        ImGui::TextDisabled("%s", m.m->name);
        ImGui::TableSetColumnIndex(3);
        wrapped(tr(m.m->usedFor));
        ImGui::TableSetColumnIndex(4);
        std::string word = m.s.ok ? tr("works") : (m.m->optional ? tr("missing (optional)") : tr("missing"));
        if (!m.s.note.empty()) word += ": " + m.s.note;
        wrapped(word);
        ImGui::PopID();
    }
    ImGui::EndTable();
}

void sectionUsb(State& s) {
    if (!s.probed) { ImGui::TextDisabled("%s", tr("Looking for the radio drivers and the radios plugged in...")); return; }
    if (ImGui::Button(tr("Copy to clipboard##usb"))) {
        ImGui::SetClipboardText(usbReportText(s.usb).c_str());
        s.usbCopiedAt = ImGui::GetTime();
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Copies the USB radio drivers list as text"));
    if (s.usbCopiedAt >= 0 && ImGui::GetTime() - s.usbCopiedAt < 2.5) {
        ImGui::SameLine();
        ImGui::TextColored(pal::okGreen(), "%s", tr("Copied"));
    }
    wrappedDim(tr("A driver library is only needed for its own radio. A radio with a red cross is plugged in but cannot be opened: the line says why."));
    if (!ImGui::BeginTable("##hwusb", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable)) return;
    ImGui::TableSetupColumn("##s", ImGuiTableColumnFlags_WidthFixed, ImGui::GetTextLineHeight() + 4 * gUi);
    ImGui::TableSetupColumn(tr("Driver or radio"));
    ImGui::TableSetupColumn(tr("Used for"));
    ImGui::TableSetupColumn(tr("Status"));
    ImGui::TableHeadersRow();
    int id = 0;
    for (UsbGroup g : {UsbGroup::System, UsbGroup::Library, UsbGroup::Radio}) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(1);
        ImGui::TextColored(pal::heading(), "%s", tr(usbGroupTitle(g)));
        bool any = false;
        for (const UsbLine& l : s.usb) {
            if (l.group != g) continue;
            any = true;
            ImGui::PushID(id++);
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(0);
            mark(l.ok ? Verdict::Pass : Verdict::Fail);
            ImGui::TableSetColumnIndex(1);
            wrapped(l.name);
            ImGui::TableSetColumnIndex(2);
            wrapped(l.usedFor);
            ImGui::TableSetColumnIndex(3);
            const char* word = l.ok ? (g == UsbGroup::Radio ? tr("ready") : tr("installed"))
                                    : (l.optional ? tr("missing (optional)") : (g == UsbGroup::Radio ? tr("cannot be opened") : tr("missing")));
            wrapped(std::string(word) + (l.note.empty() ? "" : ": " + l.note));
            ImGui::PopID();
        }
        if (g == UsbGroup::Radio && !any) {
            ImGui::TableNextRow();
            ImGui::TableSetColumnIndex(1);
            ImGui::TextDisabled("%s", tr("No radio OnAir SDR knows is plugged in."));
        }
    }
    ImGui::EndTable();
}

}  // namespace

void hardwareWindow(App& a) {
    State& s = st();
    if (!a.hardwareOpen) { s.init = false; return; }
    if (!s.init) refresh(s);
    if (!s.probed && s.fut.valid() && s.fut.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
        Probe p = s.fut.get();
        s.media = std::move(p.media);
        s.usb = std::move(p.usb);
        s.probed = true;
    }
    firstWindowSize(860 * gUi, 620 * gUi);
    if (!ImGui::Begin(trw("Hardware"), &a.hardwareOpen)) { ImGui::End(); return; }
    ImGui::BeginDisabled(!s.probed);
    if (ImGui::Button(tr("Copy to clipboard"))) {
        ImGui::SetClipboardText(reportText(ONAIR_VERSION, s.facts, s.checks, s.media, s.ffVersion, s.usb).c_str());
        s.copiedAt = ImGui::GetTime();
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", tr("Copies everything on this page as text, for a bug report or a forum post"));
    ImGui::SameLine();
    if (ImGui::Button(tr("Look again"))) s.init = false;
    if (s.copiedAt >= 0 && ImGui::GetTime() - s.copiedAt < 2.5) {
        ImGui::SameLine();
        ImGui::TextColored(pal::okGreen(), "%s", tr("Copied"));
    }
    ImGui::Separator();
    if (ImGui::BeginChild("##hwbody")) {
        if (ImGui::CollapsingHeader(trw("This computer"), ImGuiTreeNodeFlags_DefaultOpen)) sectionThisComputer(s);
        if (ImGui::CollapsingHeader(trw("Minimum requirements"), ImGuiTreeNodeFlags_DefaultOpen)) sectionRequirements(s);
        if (ImGui::CollapsingHeader(trw("Media support"), ImGuiTreeNodeFlags_DefaultOpen)) sectionMedia(s);
        if (ImGui::CollapsingHeader(trw("USB radio drivers"), ImGuiTreeNodeFlags_DefaultOpen)) sectionUsb(s);
    }
    ImGui::EndChild();
    ImGui::End();
}
