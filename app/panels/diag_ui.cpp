// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radio problems where the user looks: the listing error, a failed start, a frequency the radio cannot tune and the USB hints, all under the
// radio picker, plus a "Copy diagnostics" button that puts what a bug report needs on the clipboard.
#include "dect2/audio/clip_min.h"
#include "dect2/common/incognito.h"
#include "dect2/common/u8file.h"
#include "dect2/source/gain.h"
#include "dect2/audio/audio_rec.h"
#include "dect2/atv/atv_rec.h"
#include "dect2/audio/audio_monitor.h"
#include "dect2/audio/audioout.h"
#include "dect2/audio/hf_demod.h"
#include "dect2/audio/mp3_enc.h"
#include "dect2/source/iq_record.h"
#include "../app.h"
#include "automation_internal.h"
#include "../transcribe/transcribe_app.h"
#include "../clips/clips_ui.h"
#include "dect2/source/converter.h"
#include "dect2/source/portapack.h"
#include "dect2/engine/updater.h"
#include "dect2/hfdig/hfdig_freedv.h"
#include "fixit.h"
#include "dect2/engine/crash_report.h"
#include "bugreport_logic.h"
#include "dect2/voicekeys/key_guard.h"
#include "../ui/panel_layout.h"
#include "../ui/ease_logic.h"
#include <fstream>
#include <iterator>
#include <cstring>
#include <filesystem>
#include <cctype>
#include <thread>
#include <future>
#include "dect2/common/version.h"
#ifdef __APPLE__
#include <sys/sysctl.h>
#endif
#if (defined(__linux__) || defined(__APPLE__) || defined(__FreeBSD__)) && !defined(__EMSCRIPTEN__)
#include <sys/utsname.h>
#endif
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#if (defined(__x86_64__) || defined(__i386__)) && !defined(__APPLE__) && defined(__GNUC__)
#include <cpuid.h>
#endif

namespace {

std::string fmt(const char* f, ...) {
    char b[512];
    va_list ap; va_start(ap, f); vsnprintf(b, sizeof b, f, ap); va_end(ap);
    return b;
}

std::string trim(std::string s) {
    while (!s.empty() && isspace((unsigned char)s.back())) s.pop_back();
    size_t i = 0;
    while (i < s.size() && isspace((unsigned char)s[i])) i++;
    return s.substr(i);
}

bool hasWord(const std::string& line, const char* w) {
    std::string l = line;
    for (auto& c : l) c = (char)tolower((unsigned char)c);
    return l.find(w) != std::string::npos;
}

std::string rangeText(double lo, double hi, double scale, const char* unit) {
    if (lo <= 0 && hi <= 0) return "unknown";
    return fmt("%.6g-%.6g %s", lo / scale, hi / scale, unit);
}

std::string osName() {
#if defined(__APPLE__)
    char v[64] = ""; size_t n = sizeof v;
    sysctlbyname("kern.osproductversion", v, &n, nullptr, 0);
    return std::string("macOS ") + v;
#elif defined(__EMSCRIPTEN__)
    return "Browser (WebAssembly)";   // the page's own browser, no operating system to name
#elif defined(_WIN32)
    typedef LONG (WINAPI* RtlGetVersionFn)(OSVERSIONINFOW*);
    OSVERSIONINFOW vi; memset(&vi, 0, sizeof vi); vi.dwOSVersionInfoSize = sizeof vi;
    HMODULE nt = GetModuleHandleA("ntdll.dll");
    auto fn = nt ? (RtlGetVersionFn)(void*)GetProcAddress(nt, "RtlGetVersion") : nullptr;   // GetVersionEx lies on newer Windows
    if (fn && fn(&vi) == 0) return fmt("Windows %lu.%lu build %lu", (unsigned long)vi.dwMajorVersion, (unsigned long)vi.dwMinorVersion, (unsigned long)vi.dwBuildNumber);
    return "Windows";
#else
    std::string pretty;
    if (FILE* f = fopen("/etc/os-release", "r")) {
        char l[256];
        while (fgets(l, sizeof l, f)) {
            if (strncmp(l, "PRETTY_NAME=", 12) == 0) { pretty = trim(l + 12); if (pretty.size() > 1 && pretty.front() == '"') pretty = pretty.substr(1, pretty.size() - 2); }
        }
        fclose(f);
    }
    struct utsname u;
    const bool known = uname(&u) == 0;
    const std::string kernel = known ? std::string(" (kernel ") + u.release + ")" : "";
    return (!pretty.empty() ? pretty : known ? u.sysname : "Linux") + kernel;
#endif
}

std::string cpuName() {
    std::string name;
#if defined(__APPLE__)
    char v[128] = ""; size_t n = sizeof v;
    if (sysctlbyname("machdep.cpu.brand_string", v, &n, nullptr, 0) == 0) name = v;
#elif (defined(__x86_64__) || defined(__i386__)) && defined(__GNUC__)
    unsigned r[12] = {};
    if (__get_cpuid_max(0x80000000u, nullptr) >= 0x80000004u) {
        for (unsigned i = 0; i < 3; i++) __get_cpuid(0x80000002u + i, &r[i * 4], &r[i * 4 + 1], &r[i * 4 + 2], &r[i * 4 + 3]);
        name = std::string((const char*)r, strnlen((const char*)r, sizeof r));
    }
#endif
#if defined(__linux__)
    if (trim(name).empty()) {
        if (FILE* f = fopen("/proc/cpuinfo", "r")) {
            char l[256];
            while (name.empty() && fgets(l, sizeof l, f)) {
                if (strncmp(l, "model name", 10) == 0 || strncmp(l, "Hardware", 8) == 0 || strncmp(l, "Model", 5) == 0) { const char* c = strchr(l, ':'); if (c) name = c + 1; }
            }
            fclose(f);
        }
    }
#endif
    name = trim(name);
    if (name.empty()) name = "unknown";
    return name + fmt(" (%u threads)", std::thread::hardware_concurrency());
}

// The OpenGL renderer when the window uses OpenGL; the Metal back end has no such string
std::string gpuName() {
    if (const char* r = gGfx ? gGfx->glText(0x1F01 /* GL_RENDERER */) : nullptr) return r;
#ifdef __APPLE__
    return "Metal";
#else
    return "unknown";
#endif
}

// "Record IQ": saves the radio's raw samples for a bug report. Idle: a button (and the format); recording: a red "Stop 12.3 s 98 MB";
// after it: "Show recording" opens the folder.
std::string sizeText(uint64_t bytes) {
    char b[32];
    if (bytes >= 1000000000ull) snprintf(b, sizeof b, "%.2f GB", bytes / 1e9);
    else snprintf(b, sizeof b, "%.0f MB", bytes / 1e6);
    return b;
}

// the second column of the record rows: the format boxes start at the same x in the IQ and the audio row
float recordColX() { return std::max(panel::dotButtonW("Record IQ"), panel::dotButtonW("Record audio")) + 8 * gUi; }
void toRecordCol(float x0) {
    const float want = x0 + recordColX();
    if (ImGui::GetItemRectMax().x - ImGui::GetWindowPos().x + ImGui::GetScrollX() + 6 * gUi < want) ImGui::SameLine(want); else flowNext(6 * gUi);
}

// part 0: the whole row; 1: the button and the format; 2: the SigMF switch (the Record group puts it with Rewind and Library)
void recordUi(App& a, int part = 0) {
    const RecordingStats rs = a.engine.recordingStats();
    const bool isFile = a.devices[a.devIdx].kind == DeviceInfo::File;
    const float rowX0 = ImGui::GetCursorPosX();
    if (part != 2) {
    if (rs.active) {
        char b[96];
        // ### keeps the button id still while the seconds and the size change. Without it the click is lost and the recording only ends when the radio is stopped.
        snprintf(b, sizeof b, "Stop  %.1f s  %s###recstop", rs.seconds, sizeText(rs.bytes).c_str());
        ImGui::PushStyleColor(ImGuiCol_Text, pal::badRed());
        if (ImGui::SmallButton(b)) a.engine.stopRecording();
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Stops the recording"));
        if (rs.segment > 1) {   // one file is capped at 4 GiB: the recording carries on in the next numbered file
            flowNext(4 * gUi);
            ImGui::TextDisabled(tr("continued in file %d"), rs.segment);
            if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("A file holds at most 4 GiB, so the recording carries on in a new numbered file. Now writing %s"), rs.currentPath.c_str());
        }
        if (rs.droppedSamples) {
            flowNext(4 * gUi);
            ImGui::TextColored(pal::warnAmber(), tr("· dropped"));
            if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("The disk was too slow: some samples are missing from the recording. Record to a faster drive or use the 8-bit format."));
        }
    } else {
        const bool can = a.engine.running() && !isFile;
        ImGui::BeginDisabled(!can || !dect2::incognito::maySave());
        if (panel::dotButton(tr("Record IQ"), can)) toggleIqRecording(a);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tr(isFile ? "Recordings of a file are not needed" : !can ? "Start the radio first" : "Saves the radio's raw samples to a file, for a bug report"));
    }
    toRecordCol(rowX0);
    ImGui::BeginDisabled(rs.active);
    ImGui::SetNextItemWidth(std::min(ImGui::CalcTextSize("X-Midas BLUE").x + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x + 4 * gUi, std::max(60.f * gUi, ImGui::GetContentRegionAvail().x)));   // never wider than the panel
    if (ImGui::BeginCombo("##recfmt", a.recFormat == 2 ? "X-Midas BLUE" : a.recFormat == 1 ? "float" : a.recFormat == 3 ? tr("16-bit") : "8-bit")) {
        if (ImGui::Selectable("8-bit", a.recFormat == 0)) { a.recFormat = 0; plat::prefs().setI("recFormat", 0); }
        if (ImGui::Selectable(tr("16-bit"), a.recFormat == 3)) { a.recFormat = 3; plat::prefs().setI("recFormat", 3); }
        if (ImGui::Selectable("float", a.recFormat == 1)) { a.recFormat = 1; plat::prefs().setI("recFormat", 1); }
        if (ImGui::Selectable("X-Midas BLUE (.tmp)", a.recFormat == 2)) { a.recFormat = 2; plat::prefs().setI("recFormat", 2); }
        ImGui::EndCombo();
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip(tr("8-bit: 2 bytes per sample, small. Float: 8 bytes per sample, exact. X-Midas BLUE: float samples in a .tmp file with the rate and centre frequency in its header (for X-Midas, SigPlot and other BLUE tools)."));
    }   // part != 2
    if (part != 1) {
    ImGui::BeginDisabled(rs.active);
    if (ImGui::Checkbox("SigMF", &a.recSigmf)) { plat::prefs().setB("recSigmf", a.recSigmf); a.engine.setRecordSigmf(a.recSigmf); }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip(tr("Writes a .sigmf-meta file (sample rate, data type, centre frequency, time) next to the recording, and the same data under a .sigmf-data name, so the recording opens in IQEngine (iqengine.org) and other SigMF tools."));
    }   // part != 1
    if (part != 2 && !a.recDonePath.empty() && !rs.active) {
        flowNext(6 * gUi);
        if (ImGui::SmallButton(tr("Show recording##iq"))) dect2::openUrl(a.recDonePath.substr(0, a.recDonePath.find_last_of("/\\")));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", a.recDonePath.c_str());
    }
    flowEnd();
}

// "Record audio": the sound you hear, from any mode (a tap in AudioOut, before the volume). Idle: a button, the format and three switches;
// recording: a red "Stop 12.3 s 1.2 MB". Stops by itself on a mode change or a retune unless "Keep going" is on.
// part 0: the whole row; 1: the button, the format, Show recording; 2: the switches (Only audio, Split, Keep going)
void audioRecordUi(App& a, int part = 0) {
    dect2::AudioRecorder& rec = dect2::AudioRecorder::instance();
    const dect2::AudioRecStats rs = rec.stats();
    const float rowX0 = ImGui::GetCursorPosX();
    if (part != 2) {
    if (rs.active) {
        char b[96];
        snprintf(b, sizeof b, "%s  %.1f s  %.1f MB%s###audiorecstop", tr("Stop"), rs.seconds, rs.bytes / 1e6, a.audioRecGate && !rs.gateOpen ? "  (waiting)" : "");
        ImGui::PushStyleColor(ImGuiCol_Text, pal::badRed());
        if (ImGui::SmallButton(b)) rec.stop();
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", rs.path.c_str());
    } else {
        const bool can = a.engine.running();
        ImGui::BeginDisabled(!can || !dect2::incognito::maySave());
        if (panel::dotButton(tr("Record audio"), can)) toggleAudioRecording(a);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tr(!can ? "Start the radio first" : "Saves the sound you hear, in any mode, to a file (before the volume slider, so the level does not depend on it)"));
    }
    toRecordCol(rowX0);
    ImGui::BeginDisabled(rs.active);
    static const char* const fm[] = {"WAV", "FLAC", "MP3"};
    ImGui::SetNextItemWidth(ImGui::CalcTextSize("FLAC").x + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x + 4 * gUi);
    if (ImGui::BeginCombo("##audiorecfmt", fm[a.audioRecFmt])) {
        for (int i = 0; i < 3; i++) {
            const bool off = i == 2 && !dect2::Mp3Enc::available();
            ImGui::BeginDisabled(off);
            if (ImGui::Selectable(fm[i], a.audioRecFmt == i)) { a.audioRecFmt = i; plat::prefs().setI("audioRecFmt", i); }
            ImGui::EndDisabled();
            if (off && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("MP3 needs the LAME library (libmp3lame), which is not installed"));
        }
        ImGui::EndCombo();
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("WAV: 16-bit, large. FLAC: lossless, about half the size. MP3: small (needs libmp3lame). FM stereo is kept as stereo."));
    }   // part != 2
    if (part != 1) {
    ImGui::BeginDisabled(rs.active);
    if (ImGui::Checkbox(tr("Skip silence"), &a.audioRecGate)) plat::prefs().setB("audioRecGate", a.audioRecGate);
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("Audio recording writes to the file only while there is sound, like a squelch: the silent parts are left out, with a short lead-in and tail kept around each burst of sound."));
    if (a.audioRecGate) {
        flowNext(6 * gUi);
        ImGui::BeginDisabled(rs.active);
        if (ImGui::Checkbox(tr("Split"), &a.audioRecSplit)) plat::prefs().setB("audioRecSplit", a.audioRecSplit);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) ImGui::SetTooltip("%s", tr("One file per transmission: a new file starts after 3 s of silence"));
    }
    flowNext(6 * gUi);
    {
        float sec = (float)dect2::clipmin::seconds();
        ImGui::SetNextItemWidth(ImGui::CalcTextSize("000.0 s").x + 2 * ImGui::GetStyle().FramePadding.x);
        if (ImGui::DragFloat("##clipmin", &sec, 0.1f, 0.f, 600.f, sec > 0 ? "%.1f s" : tr("off"), ImGuiSliderFlags_AlwaysClamp)) dect2::clipmin::setSeconds(sec);
        if (ImGui::IsItemDeactivatedAfterEdit()) plat::prefs().setD("clipMinSec", dect2::clipmin::seconds());
        ImGui::SameLine(); ImGui::TextUnformatted(tr("Delete short clips"));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Audio clips OnAir SDR makes by itself, one per transmission, are deleted when the transmission was shorter than this. A recording you start and stop yourself as one file is kept. 0: keep everything."));
    }
    flowNext(6 * gUi);
    if (ImGui::Checkbox(tr("Keep recording"), &a.audioRecKeep)) plat::prefs().setB("audioRecKeep", a.audioRecKeep);
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Audio recording carries on when you change the mode or the frequency, or stop the receiver. Off: it stops by itself then. The Stop button always works."));
    }   // part != 1
    if (part != 2 && !a.audioRecDonePath.empty() && !rs.active) {
        flowNext(6 * gUi);
        if (ImGui::SmallButton(tr("Show recording##aud"))) dect2::openUrl(a.audioRecDonePath.substr(0, a.audioRecDonePath.find_last_of("/\\")));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", a.audioRecDonePath.c_str());
        if (!rs.error.empty()) { flowNext(4 * gUi); ImGui::TextColored(pal::warnAmber(), "%s", rs.error.c_str()); }
    }
    flowEnd();
}

// "Monitor audio": hear the tuned channel of any mode (also the ones without sound of their own), USB / LSB / NFM / AM; the outputs (two devices, a
// local TCP stream for other programs) are in the "Audio..." pop-up. It stays silent while the mode plays its own sound.
static void saveMonitorPrefs(const App& a) {
    auto& d = plat::prefs();
    d.setB("monOn", a.monOn); d.setI("monDemod", a.monDemod); d.setD("monVol", a.monVol); d.setD("monVol2", a.monVol2); d.setI("monLatency", a.monLatency);
    d.setB("monYield", a.monYield); d.setS("monDev", a.monDev); d.setS("monDev2", a.monDev2); d.setB("monOut2", a.monOut2); d.setB("monNet", a.monNet);
    d.setI("monPort", a.monPort); d.setB("monBindAll", a.monBindAll); d.setB("monWav", a.monWav);
}


void audioMonitorUi(App& a) {
    dect2::AudioMonitor& mon = a.engine.monitor();
    auto save = [&] { saveMonitorPrefs(a); };
    if (ImGui::Checkbox(tr("Hear this channel"), &a.monOn)) save();
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Play the tuned channel through the speakers in any mode, to recognise a signal: the radio's samples are demodulated as USB, LSB, narrow FM or AM. Stays silent while the mode plays its own sound."));
    const dect2::MonitorStats ms = mon.stats();
    if (a.monOn) {
        flowNext(6 * gUi);
        ImGui::SetNextItemWidth(ImGui::CalcTextSize("Auto").x + ImGui::GetFrameHeight() + 2 * ImGui::GetStyle().FramePadding.x + 4 * gUi);
        if (ImGui::BeginCombo("##mondemod", dect2::hfDemodName(a.monDemod))) {
            for (int i = 0; i < dect2::HfDemodCount; i++) if (ImGui::Selectable(dect2::hfDemodName(i), a.monDemod == i)) { a.monDemod = i; save(); }
            ImGui::EndCombo();
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Auto: USB below 30 MHz, narrow FM above"));
        flowNext(6 * gUi);
        ImGui::SetNextItemWidth(70 * gUi);
        if (ImGui::SliderFloat("##monvol", &a.monVol, 0.f, 1.f, "%.2f")) save();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Volume of the monitor"));
        flowNext(6 * gUi);
        ImGui::SetNextItemWidth(70 * gUi);
        float off = (float)a.monOffset;
        if (ImGui::InputFloat("Hz##monoff", &off, 0, 0, "%.0f")) { a.monOffset = off; }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Fine tuning from the tuned frequency, in Hz (an SSB signal is heard 1 to 2 kHz above or below its carrier)"));
        flowNext(6 * gUi);
        if (ms.yielded) ImGui::TextDisabled("%s", tr("(the mode plays)"));
        else ImGui::TextDisabled("%.0f dB", ms.levelDb);
    }
    flowNext(6 * gUi);
    if (ImGui::SmallButton(tr("Outputs..."))) ImGui::OpenPopup("##audioout");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Where \"Hear this channel\" plays: the output device, a second output (for example a virtual audio cable for fldigi or WSJT-X) and a local network stream"));
    if (ImGui::BeginPopup("##audioout")) {
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 380 * gUi);
        static std::vector<std::string> devs;
        if (ImGui::IsWindowAppearing()) devs = dect2::AudioOut::devices();
        auto devCombo = [&](const char* id, std::string& cur) {
            ImGui::SetNextItemWidth(260 * gUi);
            if (ImGui::BeginCombo(id, cur.empty() ? tr("System default") : cur.c_str())) {
                if (ImGui::Selectable(tr("System default"), cur.empty())) { cur.clear(); save(); }
                for (const std::string& d : devs) if (ImGui::Selectable(d.c_str(), cur == d)) { cur = d; save(); }
                ImGui::EndCombo();
            }
        };
        ImGui::TextUnformatted(tr("Output 1"));
        devCombo("##mondev1", a.monDev);
        if (ImGui::Checkbox(tr("Output 2"), &a.monOut2)) save();
        if (a.monOut2) { devCombo("##mondev2", a.monDev2); ImGui::SetNextItemWidth(120 * gUi); if (ImGui::SliderFloat("##monvol2", &a.monVol2, 0.f, 1.f, "%.2f")) save(); }
        ImGui::SetNextItemWidth(120 * gUi);
        if (ImGui::SliderInt(tr("Delay (ms)"), &a.monLatency, 20, 1000)) save();
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("Audio queued before it starts playing: lower is quicker, higher survives a busy computer"));
        if (ImGui::Checkbox(tr("Stay silent while the mode plays"), &a.monYield)) save();
        ImGui::Separator();
        if (ImGui::Checkbox(tr("Network audio stream"), &a.monNet)) save();
        if (a.monNet) {
            ImGui::SetNextItemWidth(100 * gUi);
            if (ImGui::InputInt(tr("Port##monport"), &a.monPort, 0, 0)) { a.monPort = std::max(1024, std::min(65535, a.monPort)); save(); }
            if (ImGui::Checkbox(tr("WAV header"), &a.monWav)) save();
            if (ImGui::Checkbox(tr("Allow other computers"), &a.monBindAll)) save();
            ImGui::TextDisabled(a.monBindAll ? "0.0.0.0:%d" : "127.0.0.1:%d", a.monPort);
            ImGui::TextDisabled("%s", tr("16-bit stereo, 48 kHz. ffplay -f s16le -ar 48000 -ac 2 tcp://127.0.0.1:PORT, or a WAV player with the header on. Security: anyone who can reach the port can listen; leave 'Allow other computers' off unless you need it."));
            ImGui::TextDisabled("%s %d", tr("Listeners:"), ms.clients);
        }
        if (!ms.error.empty()) ImGui::TextColored(pal::warnAmber(), "%s", ms.error.c_str());
        ImGui::PopTextWrapPos();
        ImGui::EndPopup();
    }
    flowEnd();
}

} // namespace

// the "Hear the signal" button beside the volume (5.4): the same switch as "Hear this channel" below, in sight in every mode again (5.3 had
// moved it into the sound pop-up's Listen tab, where it was not found)
void audioMonitorToggle(App& a) { a.monOn = !a.monOn; saveMonitorPrefs(a); }

void systemInfoText(std::string& os, std::string& cpu, std::string& gpu) {
    os = osName();
    cpu = cpuName();
    gpu = gpuName();
}

std::string radioRangeWarning(const DeviceInfo& d, double freqMhz, const std::map<std::string, std::string>* radio) {
    if (!d.isRadio() || d.minFreqHz <= 0 || d.maxFreqHz <= 0) return "";
    double hz = freqMhz * 1e6;
    const dect2::Converter c = radio ? dect2::converterFromRadio(*radio, hz) : dect2::Converter();
    if (c.active) {   // the radio is tuned to the converter's output
        hz = c.rfToIf(hz);
        if (hz >= d.minFreqHz && hz <= d.maxFreqHz) return "";
        return fmt("%.3f MHz at the antenna is %.3f MHz at the radio, outside what this radio is specified for (%.6g-%.6g MHz); OnAir SDR still asks for it, but the driver may not reach it or the signal may be weak or absent", freqMhz, hz / 1e6, d.minFreqHz / 1e6, d.maxFreqHz / 1e6);
    }
    if (hz >= d.minFreqHz && hz <= d.maxFreqHz) return "";
    return fmt("%.3f MHz is outside what this radio is specified for (%.6g-%.6g MHz); OnAir SDR still asks for it, but the driver may not reach it or the signal may be weak or absent", freqMhz, d.minFreqHz / 1e6, d.maxFreqHz / 1e6);
}

std::vector<RadioMsg> radioMessages(const App& a) {
    std::vector<RadioMsg> m;
    if (!a.hackrfErr.empty() && !a.hackrfErrHidden) m.push_back({0, a.hackrfErr});
    if (!a.startErr.empty()) m.push_back({1, a.startErr});
    bool srcNoted = false;
    if (a.engine.running()) {   // what the radio's driver noted at the start or the last retune (a lower rate, a frequency it does not cover, ...)
        const std::string n = a.engine.sourceNote();
        if (!n.empty()) m.push_back({2, n});
        srcNoted = n.find("weak or absent") != std::string::npos;   // the driver already said so: not twice
    }
    if (a.devIdx >= 0 && a.devIdx < (int)a.devices.size()) {
        const std::string w = srcNoted ? std::string() : radioRangeWarning(a.devices[a.devIdx], a.freqMhz, &a.tune.radio);
        if (!w.empty()) m.push_back({2, w});
    }
    for (auto& h : a.usbHints) m.push_back({3, h});
    return m;
}


namespace {
// A zip file with the entries stored (not compressed): enough for a few text logs, and it opens everywhere.
uint32_t crc32z(const std::string& d) {
    static uint32_t t[256]; static bool init = false;
    if (!init) { for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1; t[i] = c; } init = true; }
    uint32_t c = 0xFFFFFFFFu;
    for (unsigned char ch : d) c = t[(c ^ ch) & 255] ^ (c >> 8);
    return ~c;
}
void put16(std::string& o, uint32_t v) { o.push_back((char)(v & 255)); o.push_back((char)((v >> 8) & 255)); }
void put32(std::string& o, uint32_t v) { put16(o, v & 0xFFFF); put16(o, v >> 16); }
bool writeZip(const std::string& path, const std::vector<std::pair<std::string, std::string>>& files) {
    std::string out, dir;
    uint32_t nEntries = 0;
    for (const auto& f : files) {
        if (dect2::voicekeys::isKeyMaterialPath(f.first)) continue;   // a voice key file never goes into a zip (key_guard.h)
        nEntries++;
        const uint32_t crc = crc32z(f.second), off = (uint32_t)out.size(), n = (uint32_t)f.second.size();
        put32(out, 0x04034b50); put16(out, 20); put16(out, 0x0800); put16(out, 0); put16(out, 0); put16(out, 0x21);
        put32(out, crc); put32(out, n); put32(out, n); put16(out, (uint32_t)f.first.size()); put16(out, 0);
        out += f.first; out += f.second;
        put32(dir, 0x02014b50); put16(dir, 20); put16(dir, 20); put16(dir, 0x0800); put16(dir, 0); put16(dir, 0); put16(dir, 0x21);
        put32(dir, crc); put32(dir, n); put32(dir, n); put16(dir, (uint32_t)f.first.size()); put16(dir, 0); put16(dir, 0); put16(dir, 0); put16(dir, 0);
        put32(dir, 0); put32(dir, off); dir += f.first;
    }
    const uint32_t dirOff = (uint32_t)out.size();
    out += dir;
    put32(out, 0x06054b50); put16(out, 0); put16(out, 0); put16(out, nEntries); put16(out, nEntries);
    put32(out, (uint32_t)dir.size()); put32(out, dirOff); put16(out, 0);
    dect2::SaveStream o(std::filesystem::path(std::u8string(reinterpret_cast<const char8_t*>(path.data()), path.size())), std::ios::binary);
    o.write(out.data(), (std::streamsize)out.size());
    return (bool)o;
}
}

bool writeZipFile(const std::string& path, const std::vector<std::pair<std::string, std::string>>& files) { return writeZip(path, files); }

std::string buildDiagnostics(const DiagInput& in) {
    std::string s = "OnAir SDR diagnostics\n";
    s += "Version: " + in.version + "\n";
    s += "OS: " + in.os + "\n";
    s += "CPU: " + in.cpu + "\n";
    s += "Graphics: " + in.gpu + "\n\n";
    s += fmt("Radios (%zu):\n", in.radios.size());
    if (in.radios.empty()) s += "  none found\n";
    for (auto& d : in.radios)
        s += "  " + d.name + " | board: " + (d.board.empty() ? "-" : d.board) + " | serial: " + (d.serial.empty() ? "-" : d.serial) +
             " | rate: " + rangeText(d.minRateHz, d.maxRateHz, 1e6, "Msps") + " | frequency: " + rangeText(d.minFreqHz, d.maxFreqHz, 1e6, "MHz") +
             " | gain: " + rangeText(d.gainMinDb, d.gainMaxDb, 1, "dB") + "\n";
    s += "\nMessages shown:\n";
    if (in.messages.empty()) s += "  none\n";
    for (auto& l : in.messages) s += "  " + l + "\n";
    // the log can be thousands of lines: only the ones about radios, libraries and failures, newest last
    std::vector<const std::string*> pick;
    for (auto& l : in.log)
        if (hasWord(l, "radio") || hasWord(l, "library") || hasWord(l, "error") || hasWord(l, "failed")) pick.push_back(&l);
    const size_t from = pick.size() > 60 ? pick.size() - 60 : 0;
    s += fmt("\nLog (last %zu matching lines):\n", pick.size() - from);
    for (size_t i = from; i < pick.size(); i++) s += *pick[i] + "\n";
    if (!in.mapServer.empty()) s += in.mapServer;
    return s;
}

std::string diagnosticsText(App& a) {
    DiagInput in;
    in.version = ONAIR_VERSION;
    in.os = osName();
    in.cpu = cpuName();
    in.gpu = gpuName();
    for (auto& d : a.devices) if (d.isRadio()) in.radios.push_back(d);
    for (auto& m : radioMessages(a)) in.messages.push_back(m.text);
    size_t total = 0;
    in.log = a.engine.logSnapshot(total);
    in.mapServer = mapSendDiagnosticsBlock(a);
    return buildDiagnostics(in);
}

// A failed start or retune only reaches the engine log: pick the newest such line up from there (a few times a second is plenty)
static void pollStartError(App& a) {
#ifdef __EMSCRIPTEN__
    a.engine.webSourceCheck();   // the browser opens a USB radio on a worker: its failure arrives after the start
#endif
    const bool run = a.engine.running();
    if (run && !a.diagWasRunning) a.startErr.clear();   // a successful start ends the message
    a.diagWasRunning = run;
    const double now = ImGui::GetTime();
    if (now - a.diagPollAt < 0.25) return;
    a.diagPollAt = now;
    size_t total = 0;
    const auto lines = a.engine.logSnapshot(total);
    static const char* tags[] = {"source start failed: ", "retune failed: "};
    for (size_t i = lines.size(); i-- > 0;) {
        for (const char* t : tags) {
            const size_t p = lines[i].find(t);
            if (p == std::string::npos) continue;
            if (lines[i] != a.startErrKey) {
                a.startErrKey = lines[i];
                const bool start = t == tags[0];
                a.startErr = std::string(start ? "Could not start the radio: " : "Could not change the radio setting: ") + lines[i].substr(p + strlen(t));
            }
            return;
        }
    }
}

// The small "How to fix" button and its popup: what it means, numbered steps for this OS, and the buttons that help (fixit.h)
void fixitUi(App& a, const fixit::Entry* e, const char* idKey) {
    if (!e) return;
    ImGui::PushID(idKey);
    if (ImGui::SmallButton(tr("How to fix"))) ImGui::OpenPopup("##fixit");
    ImGui::SetNextWindowSizeConstraints(ImVec2(340 * gUi, 0), ImVec2(520 * gUi, 600 * gUi));
    if (ImGui::BeginPopup("##fixit")) {
        ImGui::PushTextWrapPos(500 * gUi);
        ImGui::TextColored(pal::accent(), "%s", tr(e->title));
        ImGui::Spacing();
        ImGui::TextUnformatted(tr(e->why));
        ImGui::Spacing();
        int n = 1;
        for (const char* st : fixit::stepsFor(*e, fixit::currentOs())) { ImGui::Text("%d.", n++); ImGui::SameLine(); ImGui::TextUnformatted(tr(st)); }
        ImGui::Spacing();
        bool first = true;
        for (int b = 0; b < 3 && e->buttons[b].label; b++) {
            const fixit::Button& bt = e->buttons[b];
            if (!(bt.os & fixit::currentOs())) continue;
            if (!first) ImGui::SameLine();
            first = false;
            if (ImGui::Button(tr(bt.label))) {
                switch (bt.act) {
                case fixit::Act::OpenUrl: dect2::openUrl(bt.arg); break;
                case fixit::Act::CopyText: ImGui::SetClipboardText(bt.arg); break;
                case fixit::Act::OpenDiagnostics: ImGui::SetClipboardText(diagnosticsText(a).c_str()); a.diagCopiedAt = ImGui::GetTime(); break;
                case fixit::Act::OpenCodecs: {
                    const auto d = dect2::codecFolderList();
                    if (!d.empty()) { std::error_code ec; std::filesystem::create_directories(dect2::u8file(d[0]), ec); dect2::openUrl(d[0]); }
                    break;
                }
                }
            }
            if (bt.act == fixit::Act::CopyText && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", bt.arg);
        }
        ImGui::PopTextWrapPos();
        ImGui::EndPopup();
    }
    ImGui::PopID();
}

// every frame, whatever is on screen: the end of a recording is noted, an audio recording ends at a retune, the monitor follows its settings
void recordTick(App& a) {
    {
        const RecordingStats rs = a.engine.recordingStats();
        if (rs.active) a.recWasActive = true;
        else if (a.recWasActive) {   // it ended: stopped here, with the radio, at the size limit or on a disk error
            a.recWasActive = false;
            a.recDonePath = rs.path;
            char b[64];
            snprintf(b, sizeof b, "recorded %.1f s (%s) to ", rs.seconds, sizeText(rs.bytes).c_str());
            a.engine.log(std::string(b) + rs.path);
            if (rs.segment > 1) a.engine.log("the recording continued in " + std::to_string(rs.segment) + " files (the last is " + rs.currentPath + ")");
            if (!rs.error.empty()) a.engine.log("recording stopped: " + rs.error);
            if (rs.droppedSamples) a.engine.log("the disk was too slow: some samples are missing from the recording");
            // running again already: a setting restarted the radio, which the user did not ask to end the recording (a plain Stop says nothing)
            if (rs.endedWithRadio && a.engine.running())
                automationapp::alertNow(a, "OnAir SDR", std::string(tr("IQ recording ended: the radio was restarted")) + " (" + rs.path + ")", false);
        }
    }
    if (a.audioRecWasActive) {   // a recording this receiver started; the ones of the scheduler, the scanner and the automation end by their own rules
        dect2::AudioRecorder& rec = dect2::AudioRecorder::instance();
        const dect2::AudioRecStats rs = rec.stats();
        if (rs.active) {
            const bool moved = !isGeneralFamily(a.family) && std::fabs(a.freqMhz - a.audioRecFreq) > 1e-6;   // the General receiver records what you tune through
            if (!a.audioRecKeep && (!a.engine.running() || a.engine.standardMode() != a.audioRecMode || moved)) rec.stop();
        } else {
            a.audioRecWasActive = false;
            a.audioRecDonePath = rs.path;
            tx::captionsRecordStop(rs.path);   // name.srt / name.vtt next to the recording when auto subtitles ran
            char b[96];
            snprintf(b, sizeof b, "audio recorded: %.1f s in %d file(s), %s, to ", rs.seconds, rs.files, sizeText(rs.bytes).c_str());
            if (rs.files > 0) a.engine.log(std::string(b) + rs.path);
            if (!rs.error.empty()) a.engine.log("audio recording stopped: " + rs.error);
            if (rs.dropped) a.engine.log("the disk was too slow: some audio is missing from the recording");
        }
    }
    if (a.atvRecWasActive) {   // the TV recording ends at a retune or a mode change, like an audio recording does
        dect2::AtvRecorder& rec = dect2::AtvRecorder::instance();
        const dect2::AtvRecStats rs = rec.stats();
        if (rs.active) {
            if (!a.engine.running() || a.engine.standardMode() != a.atvRecMode || std::fabs(a.freqMhz - a.atvRecFreq) > 1e-6) rec.stop();
        } else {
            a.atvRecWasActive = false;
            if (!rs.paths.empty()) a.atvRecDonePath = rs.paths.front();
            char b[128];
            snprintf(b, sizeof b, "TV recorded: %.1f s, %llu pictures, %s, to ", rs.seconds, (unsigned long long)rs.frames, sizeText(rs.bytes).c_str());
            std::string files;
            for (const std::string& f : rs.paths) files += (files.empty() ? "" : ", ") + f;
            if (!rs.paths.empty()) a.engine.log(std::string(b) + files);
            if (!rs.error.empty()) a.engine.log("TV recording stopped: " + rs.error);
            if (rs.dropped) a.engine.log("the encoder was too slow: some pictures are missing from the recording");
        }
    }
    dect2::AudioMonitor& mon = a.engine.monitor();
    dect2::MonitorConfig c;
    c.on = a.monOn; c.demod = dect2::monitorDemodResolve(a.monDemod, a.freqMhz, a.family); c.volume = a.monVol; c.device = a.monDev; c.out2 = a.monOut2; c.device2 = a.monDev2;
    c.volume2 = a.monVol2; c.latencyMs = a.monLatency; c.yield = a.monYield; c.net = a.monNet; c.port = a.monPort; c.bindAll = a.monBindAll; c.wav = a.monWav;
    char key[512];
    snprintf(key, sizeof key, "%d|%d|%.3f|%s|%d|%s|%.3f|%d|%d|%d|%d|%d|%d", c.on, c.demod, c.volume, c.device.c_str(), c.out2, c.device2.c_str(), c.volume2, c.latencyMs, c.yield, c.net, c.port, c.bindAll, c.wav);
    if (key != a.monKey) { a.monKey = key; mon.configure(c); }
    a.engine.setMonitorOffsetHz(a.monOffset);
}

void toggleAudioRecording(App& a) {
    dect2::AudioRecorder& rec = dect2::AudioRecorder::instance();
    if (rec.active()) { rec.stop(); return; }
    if (!a.engine.running()) { a.engine.log("Record audio: start the radio first"); return; }
    if (!dect2::incognito::maySave()) return;
    dect2::AudioRecOptions o;
    o.format = (dect2::AudioRecFormat)a.audioRecFmt; o.gated = a.audioRecGate; o.split = a.audioRecGate && a.audioRecSplit;
    const int m = a.engine.standardMode();
    const double hz = isGeneralFamily(a.family) ? generalListenHz(a) : a.freqMhz * 1e6;
    char tag[96]; snprintf(tag, sizeof tag, "OnAir SDR %s %.3f MHz", dect2::recordingModeId(m).c_str(), hz / 1e6);
    o.tag = tag;
    const std::string path = recordingsDir() + "/" + dect2::AudioRecorder::fileName(dect2::recordingModeId(m), hz, o.format);
    std::string err;
    if (rec.start(path, o, err)) { tx::captionsRecordStart(); a.audioRecDonePath.clear(); a.audioRecWasActive = true; a.audioRecMode = m; a.audioRecFreq = a.freqMhz; }
    else a.engine.log("audio recording failed: " + err);
}

static void toggleAtvRecording(App& a) {
    dect2::AtvRecorder& rec = dect2::AtvRecorder::instance();
    if (rec.active()) { rec.stop(); return; }
    if (!a.engine.running()) { a.engine.log("Record TV: start the radio first"); return; }
    if (!dect2::incognito::maySave() || (!a.atvRecPic && !a.atvRecSnd)) return;
    dect2::AtvRecOptions o;
    o.picture = a.atvRecPic; o.sound = a.atvRecSnd; o.oneFile = a.atvRecOne;
    o.flac = a.audioRecFmt != 0;   // the record format of the sound: WAV, or FLAC (MP3 is not used for TV)
    const int m = a.engine.standardMode();
    const std::string base = recordingsDir() + "/" + dect2::AtvRecorder::baseName(dect2::recordingModeId(m), a.freqMhz * 1e6);
    std::string err;
    if (rec.start(base, o, err)) { a.atvRecDonePath.clear(); a.atvRecWasActive = true; a.atvRecMode = m; a.atvRecFreq = a.freqMhz; }
    else a.engine.log("TV recording failed: " + err);
}

// "Record TV": the decoded picture and the sound of Analog TV, as one .mkv or as a picture .mkv and a sound file (the format beside "Record audio")
static void atvRecordUi(App& a) {
    dect2::AtvRecorder& rec = dect2::AtvRecorder::instance();
    const dect2::AtvRecStats rs = rec.stats();
    if (rs.active) {
        char b[96];
        snprintf(b, sizeof b, "%s  %.1f s  %s###atvrecstop", tr("Stop"), rs.seconds, sizeText(rs.bytes).c_str());
        ImGui::PushStyleColor(ImGuiCol_Text, pal::badRed());
        if (ImGui::SmallButton(b)) rec.stop();
        ImGui::PopStyleColor();
        if (ImGui::IsItemHovered() && !rs.paths.empty()) ImGui::SetTooltip("%s", rs.paths.front().c_str());
    } else {
        const bool can = a.engine.running() && (a.atvRecPic || a.atvRecSnd);
        ImGui::BeginDisabled(!can || !dect2::incognito::maySave());
        if (panel::dotButton(tr("Record TV"), can)) toggleAtvRecording(a);
        ImGui::EndDisabled();
        if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            ImGui::SetTooltip("%s", tr(!a.engine.running() ? "Start the radio first" : "Saves the picture and the sound you receive. The picture is MPEG-2 in an .mkv file; the sound is WAV or FLAC as chosen beside Record audio."));
    }
    flowNext(6 * gUi);
    ImGui::BeginDisabled(rs.active);
    if (ImGui::Checkbox(tr("Picture"), &a.atvRecPic)) plat::prefs().setB("atvRecPic", a.atvRecPic);
    flowNext(6 * gUi);
    if (ImGui::Checkbox(tr("Sound"), &a.atvRecSnd)) plat::prefs().setB("atvRecSnd", a.atvRecSnd);
    flowNext(6 * gUi);
    ImGui::BeginDisabled(!(a.atvRecPic && a.atvRecSnd));
    if (ImGui::RadioButton(tr("Separate files"), !a.atvRecOne)) { a.atvRecOne = false; plat::prefs().setB("atvRecOne", false); }
    flowNext(6 * gUi);
    if (ImGui::RadioButton(tr("One file with both"), a.atvRecOne)) { a.atvRecOne = true; plat::prefs().setB("atvRecOne", true); }
    ImGui::EndDisabled();
    ImGui::EndDisabled();
    if (!a.atvRecDonePath.empty() && !rs.active) {
        flowNext(6 * gUi);
        if (ImGui::SmallButton(tr("Open folder##atv"))) dect2::openUrl(a.atvRecDonePath.substr(0, a.atvRecDonePath.find_last_of("/\\")));
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", a.atvRecDonePath.c_str());
    }
    flowEnd();
}

namespace {
// what the record button shows: "1:23" of the recording that runs (the radio's samples before the sound), empty when none does
std::string recordTimeText(const App& a) {
    const RecordingStats iq = a.engine.recordingStats();
    const bool tv = !iq.active && dect2::AtvRecorder::instance().active();
    const bool audio = !iq.active && !tv && dect2::AudioRecorder::instance().active();
    if (!iq.active && !audio && !tv) return "";
    const int t = (int)(iq.active ? iq.seconds : tv ? dect2::AtvRecorder::instance().stats().seconds : dect2::AudioRecorder::instance().stats().seconds);
    char b[32];
    if (t >= 3600) snprintf(b, sizeof b, "%d:%02d:%02d", t / 3600, t / 60 % 60, t % 60); else snprintf(b, sizeof b, "%d:%02d", t / 60, t % 60);
    return b;
}
}  // namespace

float recordButtonWidth(const App& a) {
    const std::string t = recordTimeText(a);
    return std::floor(ImGui::GetFontSize() + 24 * gUi + ImGui::CalcTextSize(t.empty() ? tr("Record") : t.c_str()).x);
}

// The one record button, beside the volume in every mode. Idle: a red dot and the word, a click opens what to record (the sound, the radio's samples, the
// format); recording: a square with the time, a click stops it, a right click opens the same choices.
void recordButton(App& a) {
    const std::string t = recordTimeText(a);
    const bool on = !t.empty();
    const float h = ImGui::GetFrameHeight(), w = recordButtonWidth(a);
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImGui::PushID("recordctl");
    const bool hit = ImGui::InvisibleButton("##recbtn", ImVec2(w, h));
    const bool hov = ImGui::IsItemHovered(), menu = ImGui::IsItemClicked(ImGuiMouseButton_Right);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImGuiID id = ImGui::GetItemID();
    const ImU32 rest = ImGui::GetColorU32(anim::colour(id, on ? pal::onAirFill() : ImGui::GetStyleColorVec4(ImGuiCol_Button)));
    dl->AddRectFilled(p, ImVec2(p.x + w, p.y + h), anim::controlCol(id, rest, hov && !on ? ImGui::GetColorU32(ImGuiCol_ButtonHovered) : rest, hov));
    dl->AddRect(p, ImVec2(p.x + w, p.y + h), ImGui::GetColorU32(ImGuiCol_Border));
    const float r = std::floor(ImGui::GetFontSize() * 0.36f);
    const ImVec2 c(std::floor(p.x + 9 * gUi + r), std::floor(p.y + h * 0.5f));
    // the dot turns into the square of "stop"; while it records the square breathes
    const float square = anim::state(id, on);
    ImVec4 red = pal::badRed();
    if (on && anim::on()) red.w *= pal::pulse(ImGui::GetTime(), 3.2f, 0.55f);
    if (square <= 0.f) dl->AddCircleFilled(c, r, ImGui::GetColorU32(red));
    else dl->AddRectFilled(ImVec2(c.x - r, c.y - r), ImVec2(c.x + r, c.y + r), ImGui::GetColorU32(red), r * (1.f - square));
    dl->AddText(ImVec2(c.x + r + 6 * gUi, p.y + std::floor((h - ImGui::GetFontSize()) * 0.5f)), ImGui::GetColorU32(ImGuiCol_Text), on ? t.c_str() : tr("Record"));
    if (hit && on) {
        if (a.engine.recordingStats().active) a.engine.stopRecording();
        if (dect2::AudioRecorder::instance().active()) dect2::AudioRecorder::instance().stop();
        if (dect2::AtvRecorder::instance().active()) dect2::AtvRecorder::instance().stop();
    } else if (hit || menu) ImGui::OpenPopup("##recpop");
    if (hov) ImGui::SetTooltip("%s", on ? tr("Stop recording") : tr("Record"));
    ImGui::SetNextWindowPos(ImVec2(p.x + w, p.y + h + 2 * gUi), ImGuiCond_Appearing, ImVec2(1.f, 0.f));
    ImGui::SetNextWindowSizeConstraints(ImVec2(380 * gUi, 0), ImVec2(520 * gUi, 700 * gUi));
    if (ImGui::BeginPopup("##recpop")) { recordGroupUi(a); ImGui::EndPopup(); }
    ImGui::PopID();
}

// Under the PortaPack hint: the button that switches it to HackRF mode. A worker sends the command and waits for the radio to come back.
static void portapackSwitchUi() {
    using dect2::portapack::Result;
    struct Done { Result r; std::string err; };
    static std::future<Done> job;
    static Done last{Result::Ok, ""};
    if (job.valid()) {
        if (job.wait_for(std::chrono::seconds(0)) != std::future_status::ready) { ImGui::TextDisabled("%s", tr("Switching to HackRF mode...")); return; }
        last = job.get();
        if (last.r == Result::Ok) { for (App* o : receiversAll()) refreshDevices(*o); return; }
    }
    if (ImGui::SmallButton(tr("Switch to HackRF mode"))) {
        last = {Result::Ok, ""};
        job = std::async(std::launch::async, [] { Done d{Result::Ok, ""}; d.r = dect2::portapack::toHackrf(d.err); return d; });
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tr("The PortaPack's screen says HackRF mode. To get its own menu back, press its reset button."));
    if (last.r == Result::Ok) return;
    ImGui::PushTextWrapPos(0.0f);
    if (last.r == Result::NoAccess) ImGui::TextDisabled(tr("OnAir SDR may not use the PortaPack's USB port (%s). Close other programs that use it, or tap HackRF on its own screen."), last.err.c_str());
    else ImGui::TextDisabled("%s", tr("The PortaPack did not switch. Tap HackRF on its own screen, then press the refresh button next to the radio list."));
    ImGui::PopTextWrapPos();
}

void radioMessagesUi(App& a, bool vertical) {
    pollStartError(a);
    const auto msgs = radioMessages(a);
    if (!vertical) {   // the one-line top bar has no room for text: a mark with the messages as its tooltip
        if (msgs.empty()) return;
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.95f, 0.4f, 0.35f, 1), "(!)");
        if (ImGui::IsItemHovered()) { ImGui::BeginTooltip(); ImGui::PushTextWrapPos(420 * gUi); for (auto& m : msgs) ImGui::TextWrapped("%s", m.text.c_str()); ImGui::PopTextWrapPos(); ImGui::EndTooltip(); }
        return;
    }
    for (size_t i = 0; i < msgs.size(); i++) {
        const RadioMsg& m = msgs[i];
        const ImVec4 col = m.kind <= 1 ? ImVec4(0.95f, 0.4f, 0.35f, 1) : m.kind == 2 ? ImVec4(0.95f, 0.78f, 0.25f, 1) : ImVec4(0.62f, 0.66f, 0.72f, 1);
        ImGui::PushID((int)i);
        if (m.kind <= 1) {   // errors can be dismissed; the range and the hints go away by themselves
            if (ImGui::SmallButton("x")) { if (m.kind == 0) a.hackrfErrHidden = true; else a.startErr.clear(); }
            if (ImGui::IsItemHovered()) ImGui::SetTooltip(tr("Dismiss"));
            ImGui::SameLine();
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col);
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextUnformatted(m.text.c_str());
        ImGui::PopTextWrapPos();
        ImGui::PopStyleColor();
        fixitUi(a, fixit::lookup(m.text), "fix");
        if (m.kind == 3 && m.text == dect2::portapack::hint()) portapackSwitchUi();
        ImGui::PopID();
    }
    if (a.devices.size() <= 2) {   // nothing listed: say so and say what helps
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", tr("No radio found"));
        ImGui::SameLine();
        fixitUi(a, fixit::byId("no_radio"), "fixnone");
    }
}

// what the record button opens, also the Workspace layout's Recorder block (app/canvas) and a page of the touch More sheet
void recordGroupUi(App& a) {
    recordUi(a, 1);              // [dot] Record IQ     [8-bit]
    flowEnd();
    recordUi(a, 2);              // SigMF  Rewind  Recordings
    flowNext(6 * gUi);
    timeMachineUi(a);
    flowNext(6 * gUi);
    if (ImGui::SmallButton(tr("Recordings..."))) a.recmgrOpen = true;
    flowEnd();
    audioRecordUi(a, 1);         // [dot] Record audio  [WAV]
    flowNext(6 * gUi);
    clipsui::button(a);
    flowEnd();
    audioRecordUi(a, 2);         // Skip silence  Split  Keep recording: they belong to the audio recording
    flowEnd();
    if (a.family == 8) { flowNext(6 * gUi); atvRecordUi(a); }   // Analog TV: Record TV  Picture  Sound  Separate files / One file
}

// the Listen tab of the sound pop-up (the monitor: Hear this channel, its demodulator and volume, the output devices)
void listenGroupUi(App& a) {
    audioMonitorUi(a);           // Hear this channel  [demod]  volume  Outputs...
}
