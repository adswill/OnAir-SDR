// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// xHE-AAC for the DRM transmitter through a user-installed exhale (see drm_xhe_enc.h). Not shipped, not linked.
#include "dect2/drm/drm_xhe_enc.h"
#include "../source/native_common.h"
#include "dect2/common/diag.h"
#include "dect2/common/incognito.h"
#include "dect2/net/netgate.h"
#include "dect2/drm/drm_defs.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <mutex>
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/channel_layout.h>
#include <libavutil/opt.h>
#include <libswresample/swresample.h>
}

namespace dect2 {

namespace {
std::string s8(const std::u8string& u) { return std::string(u.begin(), u.end()); }   // C++20: u8string() is char8_t
}

// ---------------------------------------------------------------- AudioSpecificConfig -> DRM static config

namespace {
struct Bits {
    const uint8_t* d; size_t n; size_t pos = 0; bool bad = false;
    Bits(const uint8_t* p, size_t len) : d(p), n(len * 8) {}
    uint32_t get(int k) {
        uint32_t v = 0;
        for (int i = 0; i < k; i++) {
            if (pos >= n) { bad = true; return 0; }
            v = (v << 1) | ((d[pos >> 3] >> (7 - (pos & 7))) & 1u);
            pos++;
        }
        return v;
    }
    uint32_t escaped(int a, int b, int c) {   // escapedValue() of ISO/IEC 23003-3
        uint32_t v = get(a);
        if (v == (1u << a) - 1) { const uint32_t v2 = get(b); v += v2; if (c && v2 == (1u << b) - 1) v += get(c); }
        return v;
    }
};
struct Out {
    std::vector<uint8_t> b; int n = 0;
    void put(uint32_t v, int k) { for (int i = k - 1; i >= 0; i--) { if (n % 8 == 0) b.push_back(0); if ((v >> i) & 1) b.back() |= (uint8_t)(0x80 >> (n % 8)); n++; } }
    void escaped(uint32_t v, int a, int b2, int c) {
        const uint32_t m1 = (1u << a) - 1;
        if (v < m1) { put(v, a); return; }
        put(m1, a); v -= m1;
        const uint32_t m2 = (1u << b2) - 1;
        if (!c || v < m2) { put(v, b2); return; }
        put(m2, b2); put(v - m2, c);
    }
};
const int kUsacRates[32] = {96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050, 16000, 12000, 11025, 8000, 7350, 0, 0, 57600,
                            51200, 40000, 38400, 34150, 28800, 25600, 20000, 19200, 17075, 14400, 12800, 9600, 0, 0, 0, 0};
} // namespace

bool drmXheConfigFromAsc(const std::vector<uint8_t>& asc, std::vector<uint8_t>& cfg, int& rateHz, int& channels, std::string& why, bool* preRollFirst) {
    cfg.clear(); rateHz = 0; channels = 0;
    if (preRollFirst) *preRollFirst = false;
    Bits in(asc.data(), asc.size());
    uint32_t aot = in.get(5);
    if (aot == 31) aot = 32 + in.get(6);
    if (aot != 42) { why = "not a USAC (xHE-AAC) stream: audio object type " + std::to_string(aot); return false; }
    if (in.get(4) == 15) in.get(24);                   // samplingFrequencyIndex of the ASC (the UsacConfig repeats it)
    in.get(4);                                         // channelConfiguration
    const uint32_t ri = in.get(5);
    const int rate = ri == 31 ? (int)in.get(24) : kUsacRates[ri];
    const uint32_t coreIdx = in.get(3);
    const uint32_t chIdx = in.get(5);
    if (in.bad) { why = "the configuration is cut short"; return false; }
    static const int drmRates[8] = {9600, 12000, 16000, 19200, 24000, 32000, 38400, 48000};
    if (std::find(drmRates, drmRates + 8, rate) == drmRates + 8) { why = "DRM has no code for " + std::to_string(rate) + " Hz"; return false; }
    if (coreIdx < 1 || coreIdx > 4) { why = coreIdx == 0 ? "768 samples per frame (DRM takes 1024 or 2048)" : "a frame length DRM does not have"; return false; }
    if (chIdx != 1 && chIdx != 2) { why = "only mono and stereo go on DRM"; return false; }
    const int sbrRatio = coreIdx == 2 ? 2 : coreIdx == 3 ? 3 : coreIdx == 4 ? 1 : 0;
    const uint32_t numEl = in.escaped(4, 8, 16) + 1;
    Out o;
    o.put(coreIdx - 1, 2);                             // coreSbrFrameLengthIndexDrm
    bool audio = false;
    Out ext;                                           // the extension elements, for DRM's list after the audio element
    uint32_t numExt = 0;
    for (uint32_t e = 0; e < numEl && !in.bad; e++) {
        const uint32_t type = in.get(2);
        if (type == 0 || type == 1) {                  // SCE / CPE
            if (audio) { why = "more than one audio element"; return false; }
            if (numExt) { why = "an extension element before the audio element"; return false; }
            if ((type == 1) != (chIdx == 2)) { why = "the element does not match the channel count"; return false; }
            audio = true;
            in.get(1);                                 // tw_mdct (DRM: 0)
            o.put(in.get(1), 1);                       // noiseFilling
            if (sbrRatio > 0) {
                o.put(in.get(1), 1); o.put(in.get(1), 1); o.put(in.get(1), 1);   // harmonicSBR, bs_interTes, bs_pvc
                o.put(in.get(4), 4); o.put(in.get(4), 4);                         // dflt_start_freq, dflt_stop_freq
                const uint32_t e1 = in.get(1), e2 = in.get(1);
                o.put(e1, 1); o.put(e2, 1);
                if (e1) { o.put(in.get(2), 2); o.put(in.get(1), 1); o.put(in.get(2), 2); }
                if (e2) { o.put(in.get(2), 2); o.put(in.get(2), 2); o.put(in.get(1), 1); o.put(in.get(1), 1); }
                if (type == 1) {
                    const uint32_t sci = in.get(2);
                    if (sci != 0) { why = "MPEG Surround stereo (the DRM transmitter sends plain stereo only)"; return false; }
                    o.put(0, 2);
                }
            }
        } else if (type == 3) {                        // extension element: kept, in DRM's list after the audio element
            const uint32_t t = in.escaped(4, 8, 16), len = in.escaped(4, 8, 16);
            const uint32_t dlp = in.get(1);
            const uint32_t dl = dlp ? in.escaped(8, 16, 0) : 0;
            const uint32_t frag = in.get(1);
            if (!audio) {
                // exhale's AudioPreRoll (type 3) comes first; DRM's config lists the audio element first, so the pre-roll is cut out of the config here
                // and out of every access unit (xheStripPreRoll)
                if (t == 3 && len == 0 && !dlp && !frag && preRollFirst && !*preRollFirst && e == 0) { *preRollFirst = true; continue; }
                why = "an extension element before the audio element"; return false;
            }
            ext.escaped(t, 4, 8, 16); ext.escaped(len, 4, 8, 16); ext.put(dlp, 1);
            if (dlp) ext.escaped(dl, 8, 16, 0);
            ext.put(frag, 1);
            for (uint32_t k = 0; k < len && !in.bad; k++) ext.put(in.get(8), 8);
            numExt++;
        } else { why = "an LFE element"; return false; }
    }
    if (in.bad || !audio) { why = in.bad ? "the configuration is cut short" : "no audio element"; return false; }
    o.escaped(numExt, 2, 4, 8);
    for (int i = 0; i < ext.n; i++) o.put((ext.b[(size_t)i / 8] >> (7 - i % 8)) & 1, 1);
    cfg = o.b;
    rateHz = rate; channels = (int)chIdx;
    return true;
}

// The access unit without the AudioPreRoll element that exhale writes before the audio element (UsacExtElement: present, use default
// length 0, payload length as escapedValue(8, 16, 0), the payload bytes, no fragmentation): the independency flag, then the audio element's bits.
bool xheStripPreRoll(const std::vector<uint8_t>& in, std::vector<uint8_t>& out) {
    if (in.empty()) return false;
    Bits b(in.data(), in.size());
    const uint32_t indep = b.get(1);
    if (b.get(1)) {                                   // usacExtElementPresent
        if (b.get(1)) return false;                   // usacExtElementUseDefaultLength: the config has no default length
        const uint32_t len = b.escaped(8, 16, 0);
        for (uint32_t i = 0; i < len && !b.bad; i++) b.get(8);
    }
    if (b.bad) return false;
    Out o;
    o.put(indep, 1);
    const size_t total = in.size() * 8;
    while (b.pos < total) { const size_t k = std::min<size_t>(24, total - b.pos); o.put(b.get((int)k), (int)k); }
    out.swap(o.b);
    return true;
}

// ---------------------------------------------------------------- finding exhale

namespace {
struct ExhaleApi {
    typedef void* (*CreateFn)(int32_t*, unsigned char*, unsigned, unsigned, unsigned, unsigned, unsigned, bool, bool);
    typedef unsigned (*DeleteFn)(void*);
    typedef unsigned (*InitFn)(void*, unsigned char*, uint32_t*);
    typedef unsigned (*StepFn)(void*);
    CreateFn create = nullptr; DeleteFn del = nullptr; InitFn init = nullptr; StepFn lookahead = nullptr, frame = nullptr;
    bool ok() const { return create && del && init && lookahead && frame; }
};
std::mutex gMu;
bool gScanned = false;
XheEncoderStatus gStatus;
ExhaleApi gApi;

bool isFile(const std::string& p) { try { std::error_code ec; return std::filesystem::is_regular_file(std::filesystem::u8path(p), ec); } catch (const std::exception&) { return false; } }
std::string lower(std::string s) { std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return (char)std::tolower(c); }); return s; }

std::vector<std::string> libCandidates() {
    std::vector<std::string> v;
    if (const char* e = std::getenv("DECT2_EXHALE_LIB")) if (*e) v.push_back(e);
    for (const std::string& dir : native::codecFolders()) {
        std::error_code ec;
        try {
            std::vector<std::string> found;
            for (const auto& f : std::filesystem::directory_iterator(std::filesystem::u8path(dir), ec)) {
                const std::string n = s8(f.path().filename().u8string()), l = lower(n);
                if (l.find("exhale") == std::string::npos) continue;
                if (l.find(".dll") != std::string::npos || l.find(".dylib") != std::string::npos || l.find(".so") != std::string::npos) found.push_back(dir + n);
            }
            std::sort(found.begin(), found.end());
            v.insert(v.end(), found.begin(), found.end());
        } catch (const std::exception&) {}
    }
#ifdef _WIN32
    for (const char* n : {"exhaleLib.dll", "exhale.dll", "libexhale.dll"}) v.push_back(n);
#elif defined(__APPLE__)
    for (const char* n : {"libexhaleLib.dylib", "libexhale.dylib", "/opt/homebrew/lib/libexhaleLib.dylib", "/usr/local/lib/libexhaleLib.dylib"}) v.push_back(n);
#else
    for (const char* n : {"libexhaleLib.so", "libexhale.so", "libexhale.so.1"}) v.push_back(n);
#endif
    return v;
}

std::string findExe() {
    std::vector<std::string> v;
    if (const char* e = std::getenv("DECT2_EXHALE")) if (*e) v.push_back(e);
#ifdef _WIN32
    const char* names[] = {"exhale.exe"};
    const char sep = ';';
#else
    const char* names[] = {"exhale"};
    const char sep = ':';
#endif
    for (const std::string& dir : native::codecFolders()) for (const char* n : names) v.push_back(dir + n);
    if (const char* p = std::getenv("PATH")) {
        std::string s = p;
        size_t a = 0;
        while (a <= s.size()) {
            size_t b = s.find(sep, a);
            if (b == std::string::npos) b = s.size();
            std::string d = s.substr(a, b - a);
            if (!d.empty()) { if (d.back() != '/' && d.back() != '\\') d += '/'; for (const char* n : names) v.push_back(d + n); }
            a = b + 1;
        }
    }
#ifdef __APPLE__
    v.push_back("/opt/homebrew/bin/exhale"); v.push_back("/usr/local/bin/exhale");
#endif
    for (const std::string& c : v) if (isFile(c)) return c;
    return {};
}

void scanLocked() {
    if (gScanned) return;
    gScanned = true;
    gStatus = XheEncoderStatus();
    gApi = ExhaleApi();
    for (const std::string& n : libCandidates()) {
        const bool full = n.find('/') != std::string::npos || n.find('\\') != std::string::npos;
        if (full && !isFile(n)) continue;
#ifdef _WIN32
        std::wstring wn = std::filesystem::u8path(n).wstring();
        HMODULE h = full ? LoadLibraryExW(wn.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH) : LoadLibraryW(wn.c_str());
        if (!h) { if (full) gStatus.failed.push_back(n + ": Windows error " + std::to_string((unsigned long)GetLastError())); continue; }
        auto sym = [&](const char* s) -> void* { return (void*)GetProcAddress(h, s); };
#else
        void* h = dlopen(n.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (!h) { if (full) { const char* e = dlerror(); gStatus.failed.push_back(n + ": " + (e ? e : "cannot be loaded")); } continue; }
        auto sym = [&](const char* s) -> void* { return dlsym(h, s); };
#endif
        ExhaleApi a;
        a.create = (ExhaleApi::CreateFn)sym("exhaleCreate");
        a.del = (ExhaleApi::DeleteFn)sym("exhaleDelete");
        a.init = (ExhaleApi::InitFn)sym("exhaleInitEncoder");
        a.lookahead = (ExhaleApi::StepFn)sym("exhaleEncodeLookahead");
        a.frame = (ExhaleApi::StepFn)sym("exhaleEncodeFrame");
        if (!a.ok()) { gStatus.failed.push_back(n + ": loaded, but it has no exhaleCreate ... exhaleEncodeFrame (an exhale build without the library functions)"); continue; }
        gApi = a;
        gStatus.lib = n;
        break;   // the handle stays open for the life of the program
    }
    gStatus.exe = findExe();
    if (!gStatus.any()) DIAG_DEBUG(204871, "No exhale encoder was found (library or program), so DRM transmit codes AAC only.");
}
} // namespace

XheEncoderStatus xheEncoderStatus() { std::lock_guard<std::mutex> lk(gMu); scanLocked(); return gStatus; }
void xheEncoderRescan() { std::lock_guard<std::mutex> lk(gMu); gScanned = false; }
const char* xheEncoderGetUrl() { return "https://github.com/dtseto/exhale/releases"; }

double xhePresetKbps(int preset, int channels) { return (18.0 + 6.0 * preset) * (channels == 2 ? 2 : 1); }
int xhePresetFor(double kbps, int channels) {
    for (int p = 6; p >= 0; p--) if (xhePresetKbps(p, channels) * 1.05 <= kbps) return p;   // CVBR: 5 % margin; the transmitter's queue absorbs loud passages and drops to the next independent frame when it overflows
    return -1;
}

double drmXheCapacityKbps(const DrmTxConfig& tc0) {
    DrmTxConfig tc = tc0;
    tc.audioCoding = 3; tc.audioRateHz = 48000; tc.audioMode = 0; tc.audioXheConfig = {0x00};
    DrmTransmitter t(tc, nullptr);
    if (!t.ok()) return 0;
    const double secs = tc.mode == drm::kModeE ? 0.2 : 0.4;   // one audio super frame
    const int bytes = t.audioPayload() - 2 - 2 * (tc.mode == drm::kModeE ? 5 : 10);
    return std::max(0.0, bytes * 8.0 / secs / 1000.0);
}

// ---------------------------------------------------------------- the encoder (library)

namespace {
constexpr int kFrame = 2048;          // output samples per access unit (eSBR 2:1)
constexpr double kAuSeconds = kFrame / 48000.0;

class ExhaleSession {
public:
    ExhaleSession(const ExhaleApi& a, int channels, int preset) : api_(a), ch_(channels) {
        pcm_.assign((size_t)kFrame * 2 * (size_t)ch_, 0);
        out_.assign((size_t)6144 * (size_t)ch_, 0);
        const unsigned indep = 12;    // an independent frame every 12 (0.51 s): a receiver that tunes in starts quickly
        h_ = api_.create(pcm_.data(), out_.data(), 48000, (unsigned)ch_, (unsigned)kFrame, indep, (unsigned)preset, true, false);
    }
    ~ExhaleSession() { if (h_) api_.del(h_); }
    // fill(pcm, n) writes n interleaved frames (24 bit range) of the next sound
    bool start(const std::function<void(int32_t*, int)>& fill, std::vector<uint8_t>& asc) {
        if (!h_) return false;
        // the priming of exhale's own program (FULL_FRM_LOOKAHEAD, no zero delay): 1982 samples of silence, then the first 66 of the sound
        const int pad = (2 * kFrame - (kFrame * 25 >> 4)) + (kFrame - 962);
        std::fill(pcm_.begin(), pcm_.end(), 0);
        fill(pcm_.data() + (size_t)pad * (size_t)ch_, kFrame - pad);
        out_[0] = 1;
        uint32_t bw = 0;
        if (api_.init(h_, out_.data(), &bw) != 0 || bw == 0 || bw > 108) return false;
        asc.assign(out_.begin(), out_.begin() + bw);
        if (api_.lookahead(h_) < 3) return false;
        return true;
    }
    bool next(const std::function<void(int32_t*, int)>& fill, std::vector<uint8_t>& au) {
        fill(pcm_.data(), kFrame);
        const unsigned n = api_.frame(h_);
        if (n < 3 || n > out_.size()) return false;
        au.assign(out_.begin(), out_.begin() + n);
        return true;
    }
private:
    ExhaleApi api_;
    int ch_;
    std::vector<int32_t> pcm_;
    std::vector<uint8_t> out_;
    void* h_ = nullptr;
};

inline int32_t to24(float v) { v = std::max(-1.f, std::min(1.f, v)); return (int32_t)std::lrint(v * 8388607.f); }

// sends the access units in real time: accessUnitSeconds() tells the transmitter to take one per 2048 samples of 48 kHz
class XheRealTimeSource : public DrmAudioSource {
public:
    void nextSuperFrame(int, int, std::vector<std::vector<uint8_t>>&, std::vector<uint8_t>&) override {}
    double accessUnitSeconds() const override { return kAuSeconds; }
};

class XheLiveSource : public XheRealTimeSource {
public:
    XheLiveSource(std::unique_ptr<ExhaleSession> s, std::function<int(float*, int)> pull, int ch, std::string what) : s_(std::move(s)), pull_(std::move(pull)), ch_(ch), what_(std::move(what)) {}
    bool start(std::vector<uint8_t>& asc) { return s_->start([this](int32_t* p, int n) { fill(p, n); }, asc); }
    bool strip = false;
    bool nextAccessUnit(std::vector<uint8_t>& au) override {
        if (!s_->next([this](int32_t* p, int n) { fill(p, n); }, au)) return false;
        if (strip) { std::vector<uint8_t> o; if (!xheStripPreRoll(au, o)) return false; au.swap(o); }
        return true;
    }
    std::string describe() const override { return what_; }
private:
    void fill(int32_t* p, int n) {
        st_.assign((size_t)n * 2, 0.f);
        const int got = pull_ ? std::max(0, std::min(n, pull_(st_.data(), n))) : 0;
        std::fill(st_.begin() + 2 * (size_t)got, st_.end(), 0.f);
        for (int i = 0; i < n; i++) {
            const float l = st_[2 * (size_t)i], r = st_[2 * (size_t)i + 1];
            if (ch_ == 1) p[i] = to24(0.5f * (l + r));
            else { p[2 * i] = to24(l); p[2 * i + 1] = to24(r); }
        }
    }
    std::unique_ptr<ExhaleSession> s_;
    std::function<int(float*, int)> pull_;
    int ch_;
    std::string what_;
    std::vector<float> st_;
};

class XheLoopSource : public XheRealTimeSource {
public:
    XheLoopSource(std::vector<std::vector<uint8_t>> u, std::string what) : u_(std::move(u)), what_(std::move(what)) {}
    bool nextAccessUnit(std::vector<uint8_t>& au) override { if (u_.empty()) return false; au = u_[i_++ % u_.size()]; return true; }
    std::string describe() const override { return what_; }
private:
    std::vector<std::vector<uint8_t>> u_;
    size_t i_ = 0;
    std::string what_;
};

bool stripAll(std::vector<std::vector<uint8_t>>& units, bool strip) {
    if (!strip) return true;
    for (auto& u : units) { std::vector<uint8_t> o; if (!xheStripPreRoll(u, o)) return false; u.swap(o); }
    return true;
}

bool setTc(DrmTxConfig& tc, const std::vector<uint8_t>& asc, std::string& err, bool& strip) {
    std::vector<uint8_t> cfg;
    int rate = 0, ch = 0;
    if (!drmXheConfigFromAsc(asc, cfg, rate, ch, err, &strip)) { err = "the xHE-AAC stream cannot go on DRM: " + err; return false; }
    tc.audioCoding = 3; tc.audioRateHz = rate; tc.audioMode = ch == 2 ? 2 : 0; tc.audioSbr = 0; tc.audioXheConfig = cfg;
    return true;
}

// the whole file as 48 kHz interleaved float with `ch` channels (FFmpeg reads it)
bool decodeFile(const std::string& path, int ch, double maxSec, std::vector<float>& out, std::string& err) {
    out.clear();
    AVFormatContext* fmt = nullptr;
    AVCodecContext* ctx = nullptr;
    SwrContext* swr = nullptr;
    AVPacket* pk = av_packet_alloc();
    AVFrame* fr = av_frame_alloc();
    AVChannelLayout outL;
    av_channel_layout_default(&outL, ch);
    bool ok = false;
    const size_t cap = (size_t)(maxSec * 48000) * (size_t)ch;
    do {
        if (avformat_open_input(&fmt, path.c_str(), nullptr, nullptr) < 0) { fmt = nullptr; err = "the file cannot be opened"; break; }
        if (avformat_find_stream_info(fmt, nullptr) < 0) { err = "the file has no readable streams"; break; }
        const int si = av_find_best_stream(fmt, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
        if (si < 0) { err = "the file has no sound"; break; }
        const AVCodec* codec = avcodec_find_decoder(fmt->streams[si]->codecpar->codec_id);
        if (!codec || !(ctx = avcodec_alloc_context3(codec)) || avcodec_parameters_to_context(ctx, fmt->streams[si]->codecpar) < 0 || avcodec_open2(ctx, codec, nullptr) < 0) { err = "no decoder for its sound"; break; }
        if (swr_alloc_set_opts2(&swr, &outL, AV_SAMPLE_FMT_FLT, 48000, &ctx->ch_layout, ctx->sample_fmt, ctx->sample_rate, 0, nullptr) < 0 || swr_init(swr) < 0) { err = "the sound cannot be resampled"; break; }
        std::vector<float> buf;
        auto take = [&](AVFrame* f) {
            const int room = swr_get_out_samples(swr, f ? f->nb_samples : 0);
            if (room <= 0) return;
            buf.resize((size_t)room * (size_t)ch);
            uint8_t* o = reinterpret_cast<uint8_t*>(buf.data());
            const int n = swr_convert(swr, &o, room, f ? (const uint8_t**)f->extended_data : nullptr, f ? f->nb_samples : 0);
            if (n > 0) out.insert(out.end(), buf.begin(), buf.begin() + (size_t)n * (size_t)ch);
        };
        while (out.size() < cap && av_read_frame(fmt, pk) >= 0) {
            if (pk->stream_index == si && avcodec_send_packet(ctx, pk) >= 0)
                while (avcodec_receive_frame(ctx, fr) >= 0) take(fr);
            av_packet_unref(pk);
        }
        avcodec_send_packet(ctx, nullptr);
        while (avcodec_receive_frame(ctx, fr) >= 0) take(fr);
        take(nullptr);
        if (out.size() > cap) out.resize(cap);
        ok = !out.empty();
        if (!ok) err = "the file has no sound";
    } while (false);
    av_channel_layout_uninit(&outL);
    av_frame_free(&fr);
    av_packet_free(&pk);
    if (swr) swr_free(&swr);
    if (ctx) avcodec_free_context(&ctx);
    if (fmt) avformat_close_input(&fmt);
    return ok;
}

bool writeWav24(const std::string& path, const std::vector<float>& s, int ch) {
    FILE* f = saveFopen(path.c_str(), "wb");
    if (!f) return false;
    const uint32_t frames = (uint32_t)(s.size() / (size_t)ch), data = frames * (uint32_t)ch * 3;
    auto u32 = [&](uint32_t v) { uint8_t b[4] = {(uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)}; std::fwrite(b, 1, 4, f); };
    auto u16 = [&](uint16_t v) { uint8_t b[2] = {(uint8_t)v, (uint8_t)(v >> 8)}; std::fwrite(b, 1, 2, f); };
    std::fwrite("RIFF", 1, 4, f); u32(36 + data); std::fwrite("WAVEfmt ", 1, 8, f); u32(16); u16(1); u16((uint16_t)ch); u32(48000); u32(48000u * (uint32_t)ch * 3); u16((uint16_t)(ch * 3)); u16(24);
    std::fwrite("data", 1, 4, f); u32(data);
    std::vector<uint8_t> b(s.size() * 3);
    for (size_t i = 0; i < s.size(); i++) { const int32_t v = to24(s[i]); b[3 * i] = (uint8_t)v; b[3 * i + 1] = (uint8_t)(v >> 8); b[3 * i + 2] = (uint8_t)(v >> 16); }
    const bool ok = std::fwrite(b.data(), 1, b.size(), f) == b.size();
    return std::fclose(f) == 0 && ok;
}

// runs exe with args and waits; the exit code, -1 when it could not start
int runProgram(const std::string& exe, const std::vector<std::string>& args) {
    if (!netgate::programAllowed()) return -2;   // incognito starts no other program
#ifdef _WIN32
    auto q = [](const std::string& s) { return "\"" + s + "\""; };
    std::string cl = q(exe);
    for (const auto& a : args) cl += " " + q(a);
    std::wstring w = std::filesystem::u8path(cl).wstring();
    STARTUPINFOW si{}; si.cb = sizeof si;
    PROCESS_INFORMATION pi{};
    if (!CreateProcessW(nullptr, w.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) return -1;
    WaitForSingleObject(pi.hProcess, INFINITE);
    DWORD code = 1;
    GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread); CloseHandle(pi.hProcess);
    return (int)code;
#else
    std::vector<char*> av;
    av.push_back(const_cast<char*>(exe.c_str()));
    for (const auto& a : args) av.push_back(const_cast<char*>(a.c_str()));
    av.push_back(nullptr);
    posix_spawn_file_actions_t fa;
    posix_spawn_file_actions_init(&fa);
    posix_spawn_file_actions_addopen(&fa, 1, "/dev/null", O_WRONLY, 0);
    posix_spawn_file_actions_addopen(&fa, 2, "/dev/null", O_WRONLY, 0);
    pid_t pid = 0;
    const int e = posix_spawn(&pid, exe.c_str(), &fa, nullptr, av.data(), environ);
    posix_spawn_file_actions_destroy(&fa);
    if (e != 0) return -1;
    int st = 0;
    if (waitpid(pid, &st, 0) < 0) return -1;
    return WIFEXITED(st) ? WEXITSTATUS(st) : -1;
#endif
}

// the ASC and the access units of an .m4a (FFmpeg's demuxer: extradata is the AudioSpecificConfig, every packet one access unit)
bool readM4a(const std::string& path, std::vector<uint8_t>& asc, std::vector<std::vector<uint8_t>>& units, std::string& err) {
    AVFormatContext* fmt = nullptr;
    if (avformat_open_input(&fmt, path.c_str(), nullptr, nullptr) < 0) { err = "the coded file cannot be opened"; return false; }
    bool ok = false;
    if (avformat_find_stream_info(fmt, nullptr) >= 0) {
        const int si = av_find_best_stream(fmt, AVMEDIA_TYPE_AUDIO, -1, -1, nullptr, 0);
        if (si >= 0 && fmt->streams[si]->codecpar->extradata_size > 0) {
            const AVCodecParameters* cp = fmt->streams[si]->codecpar;
            asc.assign(cp->extradata, cp->extradata + cp->extradata_size);
            AVPacket* pk = av_packet_alloc();
            while (av_read_frame(fmt, pk) >= 0) {
                if (pk->stream_index == si && pk->size > 0) units.emplace_back(pk->data, pk->data + pk->size);
                av_packet_unref(pk);
            }
            av_packet_free(&pk);
            ok = !units.empty();
        }
        if (!ok) err = "the coded file holds no xHE-AAC sound";
    } else err = "the coded file cannot be read";
    avformat_close_input(&fmt);
    return ok;
}
} // namespace

std::unique_ptr<DrmAudioSource> makeDrmXheLiveSource(DrmTxConfig& tc, std::function<int(float*, int)> pull48k, int preset, int channels, std::string& err) {
    ExhaleApi api;
    { std::lock_guard<std::mutex> lk(gMu); scanLocked(); api = gApi; }
    if (!api.ok()) { err = "live xHE-AAC needs the exhale library (exhaleLib), not found"; return nullptr; }
    channels = channels == 2 ? 2 : 1;
    preset = std::max(0, std::min(6, preset));
    auto s = std::make_unique<XheLiveSource>(std::make_unique<ExhaleSession>(api, channels, preset), std::move(pull48k), channels,
                                             std::string("xHE-AAC (exhale ") + (char)('a' + preset) + ") 48 kHz " + (channels == 2 ? "stereo" : "mono") + ", live sound");
    std::vector<uint8_t> asc;
    if (!s->start(asc)) { err = "the exhale library refused the settings"; return nullptr; }
    if (!setTc(tc, asc, err, s->strip)) return nullptr;
    return s;
}

std::unique_ptr<DrmAudioSource> makeDrmXheM4aSource(DrmTxConfig& tc, const std::string& m4aFile, std::string& err) {
    std::vector<uint8_t> asc;
    std::vector<std::vector<uint8_t>> units;
    bool strip = false;
    if (!readM4a(m4aFile, asc, units, err)) return nullptr;
    if (!setTc(tc, asc, err, strip)) return nullptr;
    if (!stripAll(units, strip)) { err = "an access unit of the file could not be read"; return nullptr; }
    return std::make_unique<XheLoopSource>(std::move(units), "xHE-AAC from " + s8(std::filesystem::u8path(m4aFile).filename().u8string()));
}

std::unique_ptr<DrmAudioSource> makeDrmXheFileEncoded(DrmTxConfig& tc, const std::string& audioFile, int preset, int channels, std::string& err, double maxSeconds) {
    const XheEncoderStatus st = xheEncoderStatus();
    if (!st.any()) { err = "no exhale encoder found"; return nullptr; }
    channels = channels == 2 ? 2 : 1;
    preset = std::max(0, std::min(6, preset));
    std::vector<float> pcm;
    if (!decodeFile(audioFile, channels, maxSeconds, pcm, err)) { err = "the sound file: " + err; return nullptr; }
    const std::string what = std::string("xHE-AAC (exhale ") + (char)('a' + preset) + ") 48 kHz " + (channels == 2 ? "stereo" : "mono") + " of " +
                             s8(std::filesystem::u8path(audioFile).filename().u8string());
    if (st.live()) {   // the library: in this process
        ExhaleApi api;
        { std::lock_guard<std::mutex> lk(gMu); api = gApi; }
        ExhaleSession s(api, channels, preset);
        size_t pos = 0;
        const size_t frames = pcm.size() / (size_t)channels;
        auto fill = [&](int32_t* p, int n) {
            for (int i = 0; i < n; i++, pos++) for (int c = 0; c < channels; c++) p[i * channels + c] = pos < frames ? to24(pcm[pos * (size_t)channels + (size_t)c]) : 0;
        };
        std::vector<uint8_t> asc;
        bool strip = false;
        if (!s.start(fill, asc)) { err = "the exhale library refused the settings"; return nullptr; }
        if (!setTc(tc, asc, err, strip)) return nullptr;
        std::vector<std::vector<uint8_t>> units;
        std::vector<uint8_t> au;
        while (pos < frames + (size_t)kFrame) { if (!s.next(fill, au)) { err = "the exhale library failed while coding"; return nullptr; } units.push_back(au); }
        if (!stripAll(units, strip)) { err = "an access unit could not be read"; return nullptr; }
        return std::make_unique<XheLoopSource>(std::move(units), what);
    }
    // the program: a 24 bit WAV in, an .m4a out, both in the temporary folder
    std::error_code ec;
    const std::filesystem::path dir = std::filesystem::temp_directory_path(ec) / ("onair-xhe-" + std::to_string((unsigned long long)std::hash<std::string>()(audioFile + std::to_string(std::rand()))));
    std::filesystem::create_directories(dir, ec);
    const std::string wav = s8((dir / "in.wav").u8string()), m4a = s8((dir / "out.m4a").u8string());
    std::unique_ptr<DrmAudioSource> src;
    if (!writeWav24(wav, pcm, channels)) err = "the sound could not be written for exhale (" + s8(dir.u8string()) + ")";
    else {
        const int rc = runProgram(st.exe, {std::string(1, (char)('a' + preset)), wav, m4a});
        if (rc != 0) err = rc == -2 ? std::string(netgate::kNoProgram) : rc < 0 ? "exhale (" + st.exe + ") could not be started" : "exhale stopped with error " + std::to_string(rc);
        else {
            std::vector<uint8_t> asc;
            std::vector<std::vector<uint8_t>> units;
            bool strip = false;
            if (readM4a(m4a, asc, units, err) && setTc(tc, asc, err, strip) && stripAll(units, strip)) src = std::make_unique<XheLoopSource>(std::move(units), what);
        }
    }
    saveRemoveAll(dir, ec);
    return src;
}

} // namespace dect2
