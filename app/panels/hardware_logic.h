// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Help > Hardware, the parts that need no ImGui and no FFmpeg: the list of media (codecs, containers, capture) OnAir asks for, the minimum
// requirements and how this computer measures up, the USB radio lines, and the plain text "Copy to clipboard" gives. The window is
// hardware_ui.cpp; the FFmpeg lookups live in dect2/tv/media_probe.h. Tested in tests/app/test_hardware_logic.cpp.
#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace hwinfo {

// ---- Media ----------------------------------------------------------------------------------------------------------------------------

enum class MediaKind { VideoEncoder, AudioEncoder, Decoder, Muxer, Demuxer, Capture, AddOn };

enum OsMask : unsigned { kWin = 1, kMac = 2, kLinux = 4, kAllOs = 7 };

// name: the FFmpeg name (encoder, decoder, muxer, demuxer); for Capture and AddOn a fixed key (see media_probe.h).
// hardware: a graphics-card or OS encoder, whose tick means "it encodes on this computer", not just "it is in FFmpeg".
// optional: OnAir works without it.
struct Media {
    MediaKind kind;
    const char* name;
    const char* label;
    const char* usedFor;
    unsigned os;
    bool hardware;
    bool optional;
};

inline const std::vector<Media>& mediaTable() {
    static const std::vector<Media> t = {
        // video encoders
        {MediaKind::VideoEncoder, "mpeg2video", "MPEG-2 video", "Video generator, DVB-T / ATSC transmit", kAllOs, false, false},
        {MediaKind::VideoEncoder, "libx264", "H.264 (x264)", "Video generator, ATSC 3.0 test content", kAllOs, false, false},
        {MediaKind::VideoEncoder, "libopenh264", "H.264 (OpenH264)", "Video generator (when x264 is missing)", kAllOs, false, true},
        {MediaKind::VideoEncoder, "h264_nvenc", "H.264 NVIDIA NVENC", "Video generator, hardware", kWin | kLinux, true, true},
        {MediaKind::VideoEncoder, "h264_qsv", "H.264 Intel Quick Sync", "Video generator, hardware", kWin | kLinux, true, true},
        {MediaKind::VideoEncoder, "h264_amf", "H.264 AMD AMF", "Video generator, hardware", kWin | kLinux, true, true},
        {MediaKind::VideoEncoder, "h264_vaapi", "H.264 VA-API", "Video generator, hardware", kLinux, true, true},
        {MediaKind::VideoEncoder, "h264_mf", "H.264 Media Foundation", "Video generator, Windows encoder", kWin, true, true},
        {MediaKind::VideoEncoder, "h264_videotoolbox", "H.264 VideoToolbox", "Video generator, hardware", kMac, true, true},
        {MediaKind::VideoEncoder, "libx265", "H.265 / HEVC (x265)", "Video generator, ATSC 3.0 test content", kAllOs, false, false},
        {MediaKind::VideoEncoder, "hevc_nvenc", "H.265 NVIDIA NVENC", "Video generator, hardware", kWin | kLinux, true, true},
        {MediaKind::VideoEncoder, "hevc_qsv", "H.265 Intel Quick Sync", "Video generator, hardware", kWin | kLinux, true, true},
        {MediaKind::VideoEncoder, "hevc_amf", "H.265 AMD AMF", "Video generator, hardware", kWin | kLinux, true, true},
        {MediaKind::VideoEncoder, "hevc_vaapi", "H.265 VA-API", "Video generator, hardware", kLinux, true, true},
        {MediaKind::VideoEncoder, "hevc_mf", "H.265 Media Foundation", "Video generator (needs the HEVC Video Extensions)", kWin, true, true},
        {MediaKind::VideoEncoder, "hevc_videotoolbox", "H.265 VideoToolbox", "Video generator, hardware", kMac, true, true},
        // audio encoders
        {MediaKind::AudioEncoder, "aac", "AAC", "Video generator sound, DAB+ / DRM test signals", kAllOs, false, false},
        {MediaKind::AudioEncoder, "mp2", "MPEG-1 Layer II", "Video generator sound, DAB test signal", kAllOs, false, false},
        {MediaKind::AudioEncoder, "ac3", "AC-3 (Dolby Digital)", "Video generator sound", kAllOs, false, true},
        // decoders
        {MediaKind::Decoder, "mpeg2video", "MPEG-2 video", "TV player (DVB-T, DVB-S, ATSC)", kAllOs, false, false},
        {MediaKind::Decoder, "h264", "H.264 / AVC", "TV player (DVB-T2, DVB-S2, ISDB-T)", kAllOs, false, false},
        {MediaKind::Decoder, "hevc", "H.265 / HEVC", "TV player (DVB-T2 HD, ATSC 3.0)", kAllOs, false, false},
        {MediaKind::Decoder, "cavs", "AVS (Chinese AVS1)", "TV player (DTMB)", kAllOs, false, true},
        {MediaKind::Decoder, "aac", "AAC / HE-AAC", "DAB+, DRM, TV sound", kAllOs, false, false},
        {MediaKind::Decoder, "mp2", "MPEG-1 Layer II", "DAB, TV sound", kAllOs, false, false},
        {MediaKind::Decoder, "mp3", "MP3", "Audio files, HLS sound", kAllOs, false, false},
        {MediaKind::Decoder, "ac3", "AC-3 (Dolby Digital)", "TV sound", kAllOs, false, false},
        {MediaKind::Decoder, "eac3", "E-AC-3 (Dolby Digital Plus)", "TV sound (DVB-T2, ATSC)", kAllOs, false, false},
        {MediaKind::Decoder, "dvbsub", "DVB subtitles", "TV player subtitles", kAllOs, false, false},
        {MediaKind::Decoder, "mjpeg", "JPEG pictures", "DAB slideshow", kAllOs, false, false},
        {MediaKind::Decoder, "gif", "GIF pictures", "DAB slideshow", kAllOs, false, true},
        {MediaKind::Decoder, "bmp", "BMP pictures", "DAB slideshow", kAllOs, false, true},
        // containers, write
        {MediaKind::Muxer, "mpegts", "MPEG transport stream (write)", "Video generator, TV transmit, recordings", kAllOs, false, false},
        {MediaKind::Muxer, "mp4", "MP4 (write)", "ATSC 3.0 test content, DAB+ recordings", kAllOs, false, false},
        {MediaKind::Muxer, "hls", "HLS (write)", "TV to the browser (web share)", kAllOs, false, true},
        // containers, read
        {MediaKind::Demuxer, "mpegts", "MPEG transport stream (read)", "TV player, TS files", kAllOs, false, false},
        {MediaKind::Demuxer, "mov", "MP4 / MOV (read)", "ATSC 3.0 (ROUTE / DASH), video files", kAllOs, false, false},
        {MediaKind::Demuxer, "flv", "FLV (read)", "Video generator RTMP input (OBS Studio)", kAllOs, false, true},
        // capture
        {MediaKind::Capture, "camera", "Cameras and capture cards", "Video generator, analog TV transmit", kAllOs, false, true},
        // add-ons: patented codecs the user installs (Help > Voice codecs)
        {MediaKind::AddOn, "ac4", "AC-4 sound (add-on)", "ATSC 3.0 and DVB sound", kAllOs, false, true},
        {MediaKind::AddOn, "avsplus", "AVS+ video (add-on)", "DTMB TV in China", kAllOs, false, true},
        {MediaKind::AddOn, "dra", "DRA / DRA+ sound (add-on)", "CDR radio, DTMB TV sound", kAllOs, false, true},
    };
    return t;
}

inline const char* kindTitle(MediaKind k) {
    switch (k) {
        case MediaKind::VideoEncoder: return "Video encoders";
        case MediaKind::AudioEncoder: return "Audio encoders";
        case MediaKind::Decoder: return "Decoders";
        case MediaKind::Muxer: return "Containers (write)";
        case MediaKind::Demuxer: return "Containers (read)";
        case MediaKind::Capture: return "Capture";
        case MediaKind::AddOn: return "Add-ons";
    }
    return "";
}

inline std::vector<const Media*> mediaFor(unsigned os) {
    std::vector<const Media*> out;
    for (const Media& m : mediaTable())
        if (m.os & os) out.push_back(&m);
    return out;
}

// ---- System facts and requirements ----------------------------------------------------------------------------------------------------

// note: why not (a hardware encoder's error, "not in this FFmpeg"), or where an add-on was loaded from.
struct MediaStatus {
    bool ok = false;
    std::string note;
};

enum class OsFamily { Windows, MacOS, Linux, Other };

struct Facts {
    OsFamily os = OsFamily::Other;
    std::string osText;                       // "Windows 10.0 build 22631", "Ubuntu 26.04 LTS (kernel 7.0.0)"
    int osMajor = 0, osMinor = 0, osBuild = 0;  // Windows 10.0.22631, macOS 15.1; 0 = unknown; Linux unused
    bool is64bit = false;
    std::string arch;                         // "x86-64", "arm64"
    std::string cpuText;                      // brand with thread count
    int threads = 0;
    bool x86 = false, avx2 = false, fma = false;  // x86 only
    bool neon = false;                        // arm only
    bool avx2Build = false;                   // built requiring AVX2: AVX2 + FMA is then a must
    uint64_t ramBytes = 0;                    // 0 = unknown
    std::string gpuText;                      // GL_RENDERER or "Metal"
    std::string glVersionText;                // GL_VERSION
    int glMajor = 0, glMinor = 0;             // 0 = unknown
    bool gles = false, metal = false;
    std::string gpuComputeText;               // GPU compute device for the error correction, or why none
    bool gpuCompute = false;
};

enum class Verdict { Pass, Warn, Fail, Unknown };

struct Check {
    std::string item, minimum, recommended, found;
    Verdict verdict = Verdict::Unknown;
};

// First "digits.digits" pair in the text; es when the text says "OpenGL ES". A lone number is skipped and the scan goes on.
inline bool parseGlVersion(const std::string& s, int& major, int& minor, bool& es) {
    es = s.find("OpenGL ES") != std::string::npos;
    const auto isDigit = [](char c) { return c >= '0' && c <= '9'; };
    for (size_t i = 0; i < s.size(); i++) {
        if (!isDigit(s[i]) || (i > 0 && isDigit(s[i - 1]))) continue;
        size_t j = i;
        int a = 0;
        while (j < s.size() && isDigit(s[j])) a = a * 10 + (s[j++] - '0');
        if (j + 1 < s.size() && s[j] == '.' && isDigit(s[j + 1])) {
            int b = 0;
            size_t k = j + 1;
            while (k < s.size() && isDigit(s[k])) b = b * 10 + (s[k++] - '0');
            major = a;
            minor = b;
            return true;
        }
    }
    return false;
}

// "Windows 10.0 build 22631" -> Windows 10, 0, 22631; "macOS 15.1" -> MacOS 15, 1; any other text is Linux; empty is Other.
inline OsFamily parseOsText(const std::string& s, int& major, int& minor, int& build) {
    major = minor = build = 0;
    if (s.empty()) return OsFamily::Other;
    OsFamily f = OsFamily::Linux;
    size_t i = 0;
    if (s.rfind("Windows", 0) == 0) { f = OsFamily::Windows; i = 7; }
    else if (s.rfind("macOS", 0) == 0) { f = OsFamily::MacOS; i = 5; }
    else return f;
    const auto isDigit = [](char c) { return c >= '0' && c <= '9'; };
    const auto number = [&](int& out) {
        while (i < s.size() && isDigit(s[i])) out = out * 10 + (s[i++] - '0');
    };
    while (i < s.size() && s[i] == ' ') i++;
    if (i >= s.size() || !isDigit(s[i])) return f;
    number(major);
    if (i < s.size() && s[i] == '.') {
        i++;
        number(minor);
    }
    if (s.compare(i, 7, " build ") == 0 && i + 7 < s.size() && isDigit(s[i + 7])) {
        i += 7;
        number(build);
    }
    return f;
}

inline std::string gbText(uint64_t bytes) {
    char b[48];
    std::snprintf(b, sizeof b, "%.1f GB", (double)bytes / (double)(1ull << 30));
    return b;
}

constexpr int kMinThreads = 2;
constexpr int kRecThreads = 4;
constexpr uint64_t kGiB = 1ull << 30;
constexpr uint64_t kMinRam = 4 * kGiB;
constexpr uint64_t kRecRam = 8 * kGiB;
// A "4 GB" computer reports less: 90 % of the figure counts.
constexpr uint64_t ramSlack(uint64_t v) { return v / 10 * 9; }

inline std::vector<Check> evaluate(const Facts& f) {
    std::vector<Check> out;

    {   // operating system
        Check c{"Operating system", "Windows 10 64-bit, macOS 15, Linux 64-bit", "Windows 11, macOS 15 or later, a current Linux", f.osText, Verdict::Unknown};
        switch (f.os) {
            case OsFamily::Windows:
                if (f.osMajor == 0) c.verdict = Verdict::Unknown;
                else if (f.osMajor >= 10) c.verdict = f.osBuild >= 22000 ? Verdict::Pass : Verdict::Warn;
                else c.verdict = Verdict::Fail;
                if (f.osMajor >= 10 && f.osBuild > 0 && f.osBuild < 22000) c.found += " (Windows 10)";
                break;
            case OsFamily::MacOS:
                c.verdict = f.osMajor == 0 ? Verdict::Unknown : (f.osMajor >= 15 ? Verdict::Pass : Verdict::Fail);
                break;
            case OsFamily::Linux: c.verdict = Verdict::Pass; break;
            case OsFamily::Other: c.verdict = Verdict::Unknown; break;
        }
        out.push_back(c);
    }
    {   // 64-bit
        Check c{"64-bit", "64-bit processor and system", "x86-64 or arm64", "", f.is64bit ? Verdict::Pass : Verdict::Fail};
        c.found = !f.arch.empty() ? f.arch : (f.is64bit ? "64-bit" : "32-bit");
        out.push_back(c);
    }
    {   // threads
        Check c{"Processor threads", "2", "4 or more", f.threads > 0 ? std::to_string(f.threads) : "unknown", Verdict::Unknown};
        if (f.threads > 0) c.verdict = f.threads < kMinThreads ? Verdict::Fail : (f.threads < kRecThreads ? Verdict::Warn : Verdict::Pass);
        out.push_back(c);
    }
    if (f.x86) {   // instructions
        const bool fast = f.avx2 && f.fma;
        Check c{"Processor instructions", f.avx2Build ? "AVX2 + FMA (this build)" : "x86-64 (SSE2)", "AVX2 + FMA (Intel / AMD from about 2013)", "", Verdict::Unknown};
        c.found = fast ? "SSE2, AVX2 + FMA" : (f.avx2 ? "SSE2, AVX2, no FMA" : "SSE2, no AVX2 + FMA");
        c.verdict = f.avx2Build ? (fast ? Verdict::Pass : Verdict::Fail) : (fast ? Verdict::Pass : Verdict::Warn);
        out.push_back(c);
    } else if (!f.arch.empty() && f.arch.find("arm") != std::string::npos) {
        Check c{"Processor instructions", "NEON", "NEON (arm64)", f.neon ? "NEON" : "no NEON", f.neon ? Verdict::Pass : Verdict::Fail};
        out.push_back(c);
    }
    {   // memory
        Check c{"Memory (RAM)", "4 GB", "8 GB or more", f.ramBytes ? gbText(f.ramBytes) : "unknown", Verdict::Unknown};
        if (f.ramBytes) c.verdict = f.ramBytes < ramSlack(kMinRam) ? Verdict::Fail : (f.ramBytes < ramSlack(kRecRam) ? Verdict::Warn : Verdict::Pass);
        out.push_back(c);
    }
    {   // graphics
        Check c{"Graphics", "OpenGL 3.0 or OpenGL ES 3.0 (macOS: Metal)", "OpenGL 3.2 or later", "", Verdict::Unknown};
        if (f.metal) c.found = "Metal";
        else if (f.glVersionText.empty()) c.found = "unknown";
        else c.found = (f.gles ? "" : "OpenGL ") + f.glVersionText;
        if (f.metal) c.verdict = Verdict::Pass;
        else if (f.glMajor > 0) {
            const int v = f.glMajor * 10 + f.glMinor;
            c.verdict = v < 30 ? Verdict::Fail : ((!f.gles && v >= 32) ? Verdict::Pass : Verdict::Warn);
        }
        out.push_back(c);
    }
    {   // GPU computing
        Check c{"GPU computing", "not needed (the CPU does all)", "Vulkan, Direct3D 11 or Metal: faster TV error correction",
                f.gpuComputeText.empty() ? "unknown" : f.gpuComputeText, f.gpuCompute ? Verdict::Pass : Verdict::Warn};
        out.push_back(c);
    }
    return out;
}

inline Verdict overall(const std::vector<Check>& cs) {
    bool warn = false;
    for (const Check& c : cs) {
        if (c.verdict == Verdict::Fail) return Verdict::Fail;
        if (c.verdict == Verdict::Warn || c.verdict == Verdict::Unknown) warn = true;
    }
    return warn ? Verdict::Warn : Verdict::Pass;
}

// ---- Words, USB lines, clipboard text -------------------------------------------------------------------------------------------------

inline const char* verdictWord(Verdict v) {
    switch (v) {
        case Verdict::Pass: return "OK";
        case Verdict::Warn: return "below recommended";
        case Verdict::Fail: return "below minimum";
        case Verdict::Unknown: return "unknown";
    }
    return "";
}

inline const char* overallText(Verdict v) {
    switch (v) {
        case Verdict::Pass: return "This computer meets the recommended requirements.";
        case Verdict::Warn: return "This computer meets the minimum requirements; some parts are below the recommended ones.";
        case Verdict::Fail: return "This computer is below the minimum requirements: OnAir SDR may not start or may be too slow.";
        case Verdict::Unknown: return "";
    }
    return "";
}

enum class UsbGroup { System, Library, Radio };

// optional: only needed for some radios. note: where found, or what to do.
struct UsbLine {
    UsbGroup group = UsbGroup::System;
    std::string name, usedFor;
    bool ok = false;
    bool optional = false;
    std::string note;
};

inline const char* usbGroupTitle(UsbGroup g) {
    switch (g) {
        case UsbGroup::System: return "Operating system";
        case UsbGroup::Library: return "Radio driver libraries";
        case UsbGroup::Radio: return "Radios plugged in";
    }
    return "";
}

// radio: name from dect2/source/usb_diag.h ("RTL-SDR", "HackRF Jawbreaker"); problem: from the bus scan, empty when fine.
struct UsbRadioSeen {
    std::string radio;
    uint16_t vid = 0, pid = 0;
    std::string problem;
};

inline std::string usbIdText(uint16_t vid, uint16_t pid) {
    char b[16];
    std::snprintf(b, sizeof b, "%04x:%04x", (unsigned)vid, (unsigned)pid);
    return b;
}

inline std::vector<UsbLine> usbRadioLines(const std::vector<UsbRadioSeen>& radios, const std::vector<std::string>& hints) {
    std::vector<UsbLine> lines;
    for (const UsbRadioSeen& r : radios) {
        UsbLine l;
        l.group = UsbGroup::Radio;
        l.name = r.radio + " (" + usbIdText(r.vid, r.pid) + ")";
        l.usedFor = "plugged in";
        l.ok = r.problem.empty();
        l.note = r.problem;
        lines.push_back(l);
    }
    for (const std::string& h : hints) {
        // the longest radio name inside the hint wins, so a "HackRF Jawbreaker" hint does not count for "HackRF"
        size_t best = 0;
        for (const UsbRadioSeen& r : radios)
            if (!r.radio.empty() && h.find(r.radio) != std::string::npos) best = std::max(best, r.radio.size());
        if (best == 0) {
            UsbLine l;
            l.group = UsbGroup::Radio;
            l.name = "USB device";
            l.usedFor = "plugged in";
            l.note = h;
            lines.push_back(l);
            continue;
        }
        for (size_t i = 0; i < radios.size(); i++) {
            if (radios[i].radio.size() != best || h.find(radios[i].radio) == std::string::npos) continue;
            UsbLine& l = lines[i];
            l.ok = false;
            if (l.note.find(h) != std::string::npos) continue;
            if (!l.note.empty()) l.note += "; ";
            l.note += h;
        }
    }
    return lines;
}

struct MediaLine {
    const Media* m;
    MediaStatus s;
};

inline std::string usbReportText(const std::vector<UsbLine>& usb) {
    std::string t = "USB radio drivers ([x] works, [ ] missing)\n";
    bool anyRadio = false;
    for (UsbGroup g : {UsbGroup::System, UsbGroup::Library, UsbGroup::Radio}) {
        t += std::string("  ") + usbGroupTitle(g) + "\n";
        for (const UsbLine& l : usb) {
            if (l.group != g) continue;
            if (g == UsbGroup::Radio) anyRadio = true;
            t += std::string(l.ok ? "    [x] " : "    [ ] ") + l.name;
            if (!l.note.empty()) t += ": " + l.note;
            t += "\n";
        }
    }
    if (!anyRadio) t += "    none of the radios OnAir SDR knows\n";
    return t;
}

// English only: it goes into bug reports.
inline std::string reportText(const std::string& version, const Facts& f, const std::vector<Check>& checks, const std::vector<MediaLine>& media,
                              const std::string& ffmpegVersion, const std::vector<UsbLine>& usb) {
    std::string t = "OnAir SDR " + version + " - hardware\n\nSystem\n";
    t += "  OS:        " + f.osText + "\n";
    t += "  Processor: " + f.cpuText + (f.arch.empty() ? "" : ", " + f.arch) + "\n";
    t += "  Memory:    " + (f.ramBytes ? gbText(f.ramBytes) : std::string("unknown")) + "\n";
    t += "  Graphics:  " + f.gpuText + (f.glVersionText.empty() ? "" : " (" + f.glVersionText + ")") + "\n";
    t += "  GPU compute: " + f.gpuComputeText + "\n";
    t += "  FFmpeg:    " + ffmpegVersion + "\n\n";
    t += std::string("Requirements: ") + overallText(overall(checks)) + "\n";
    for (const Check& c : checks) {
        const char* mark = c.verdict == Verdict::Pass ? "  [x] " : (c.verdict == Verdict::Fail ? "  [!] " : "  [~] ");
        t += mark + c.item + ": " + c.found + " (minimum " + c.minimum + "; recommended " + c.recommended + ") - " + verdictWord(c.verdict) + "\n";
    }
    t += "\nMedia support ([x] works, [ ] missing)\n";
    bool first = true;
    MediaKind prev = MediaKind::VideoEncoder;
    for (const MediaLine& ml : media) {
        if (first || ml.m->kind != prev) t += std::string("  ") + kindTitle(ml.m->kind) + "\n";
        first = false;
        prev = ml.m->kind;
        t += std::string(ml.s.ok ? "    [x] " : "    [ ] ") + ml.m->label + " (" + ml.m->name + ")";
        if (!ml.s.note.empty()) t += ": " + ml.s.note;
        t += "\n";
    }
    t += "\n" + usbReportText(usb);
    return t;
}

}  // namespace hwinfo
