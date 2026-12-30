// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Finding and calling the user's fdk-aac with HDC (see hdr_hdc_enc.h). The declarations below are the few of the fdk-aac encoder's public C
// interface that are needed; the library itself is neither included nor linked.
#include "dect2/hdr/hdr_hdc_enc.h"
#include "dect2/hdr/hdr_hdc.h"
#include "../source/native_common.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <mutex>

#define DECT2_FDKHDC_STEM "fdk-aac-hdc"
#define DECT2_FDKHDC_SO {".2", ".1"}
#define DECT2_FDKHDC_WIN {"libfdk-aac-hdc.dll", "fdk-aac-hdc.dll"}

namespace dect2 { namespace hdr {

namespace {
// ---- the encoder's C interface
using Handle = void*;
struct BufDesc { int numBufs; void** bufs; int* ids; int* sizes; int* elSizes; };
struct InArgs { int numInSamples, numAncBytes; };
struct OutArgs { int numOutBytes, numInSamples, numAncBytes; };
struct Info {
    unsigned maxOutBufBytes, maxAncBytes, inBufFillLevel, inputChannels, frameLength, encoderDelay;
    unsigned char confBuf[64];
    unsigned confSize;
    unsigned char spare[64];        // newer releases have more fields here
};
constexpr int kInAudio = 0, kOutBitstream = 3;
constexpr int kAot = 0x0100, kBitrate = 0x0101, kSampleRate = 0x0103, kChannelMode = 0x0106, kChannelOrder = 0x0107,
              kAfterburner = 0x0200, kPeakBitrate = 0x0207, kTransmux = 0x0300;
constexpr unsigned kAotHdc = 127, kAdts = 2;

struct Api {
    native::DynLib lib;
    bool ok = false;
    std::string problem;
    int (*open)(Handle*, unsigned, unsigned) = nullptr;
    int (*close)(Handle*) = nullptr;
    int (*encode)(Handle, const BufDesc*, const BufDesc*, const InArgs*, OutArgs*) = nullptr;
    int (*info)(Handle, Info*) = nullptr;
    int (*setParam)(Handle, int, unsigned) = nullptr;
};

// An encoder that is ready to code, or nullptr. HDC sends the right channel first. The library turns the two round by itself since 2026-12-25, but only in
// the WAV channel order (1): in the MPEG order (0) every version sends them as they are given, and push() gives the right one first.
Handle openHdc(const Api& a, int bitrate, int channels, Info& info, std::string* why = nullptr) {
    Handle h = nullptr;
    auto fail = [&](const char* w) { if (why) *why = w; if (h) a.close(&h); return (Handle) nullptr; };
    if (a.open(&h, 0, (unsigned)channels) != 0 || !h) { h = nullptr; return fail("it does not start"); }
    if (a.setParam(h, kAot, kAotHdc) != 0) return fail("it is the plain fdk-aac, not the build with the HDC encoder");
    const struct { int key; unsigned value; } need[] = {
        {kSampleRate, 44100}, {kChannelMode, (unsigned)channels}, {kChannelOrder, 0}, {kBitrate, (unsigned)bitrate}, {kTransmux, kAdts}, {kAfterburner, 1}};
    for (const auto& p : need) if (a.setParam(h, p.key, p.value) != 0) return fail("it refuses the settings of HD Radio");
    a.setParam(h, kPeakBitrate, (unsigned)bitrate);      // packets of even length: an L1 frame has no room for a peak
    info = Info{};
    if (a.encode(h, nullptr, nullptr, nullptr, nullptr) != 0 || a.info(h, &info) != 0) return fail("it refuses the settings of HD Radio");
    if (info.frameLength != (unsigned)kHdcFrameSamples || info.maxOutBufBytes == 0 || info.maxOutBufBytes > (1u << 20))
        return fail("its frames are not those of HD Radio");
    return h;
}

std::vector<std::string> candidates() { return native::codecLibNames(DECT2_FDKHDC_STEM, DECT2_FDKHDC_SO, DECT2_FDKHDC_WIN); }

const Api* scan() {
    Api* r = new Api;       // kept for the life of the program: a running encoder holds it
    std::vector<std::string> names;
    if (const char* e = getenv("DECT2_HDC_ENC_PATH")) if (*e) names.push_back(e);
    if (names.empty()) names = candidates();
    if (!r->lib.open(names)) return r;
    native::DynLib& l = r->lib;
    if (!l.opt(r->open, "aacEncOpen") || !l.opt(r->close, "aacEncClose") || !l.opt(r->encode, "aacEncEncode") || !l.opt(r->info, "aacEncInfo") ||
        !l.opt(r->setParam, "aacEncoder_SetParam")) { r->problem = "this library is not an fdk-aac encoder"; return r; }
    Info info;
    Handle h = openHdc(*r, 32000, 2, info, &r->problem);
    if (!h) return r;
    r->close(&h);
    r->ok = true;
    return r;
}

std::mutex gMu;
std::atomic<const Api*> gApi{nullptr};
const Api& api() {
    if (const Api* a = gApi.load(std::memory_order_acquire)) return *a;
    std::lock_guard<std::mutex> lk(gMu);
    if (!gApi.load()) gApi.store(scan(), std::memory_order_release);
    return *gApi.load();
}
} // namespace

bool hdcEncoderAvailable(std::string* path, std::string* problem) {
    const Api& a = api();
    if (path && a.lib.h) *path = a.lib.path;
    if (problem) *problem = a.problem;
    return a.ok;
}

bool hdcEncoderRescan() {
    if (api().ok) return true;
    std::lock_guard<std::mutex> lk(gMu);
    gApi.store(scan(), std::memory_order_release);
    return gApi.load()->ok;
}

// ------------------------------------------------------------------ one programme

struct HdcFeed::Impl {
    const Api* a = nullptr;
    Handle h = nullptr;
    int channels = 2;
    std::vector<int16_t> pcm;
    std::vector<uint8_t> out;
};

HdcFeed::HdcFeed(int bitrate, int channels) : p_(new Impl) {
    const Api& a = api();
    p_->channels = channels == 1 ? 1 : 2;
    maxBytes_ = (int)std::ceil(bitrate * (kHdcFrameSamples / kHdcRate) / 8) + 2;
    if (!a.ok) return;
    Info info;
    p_->a = &a;
    p_->h = openHdc(a, bitrate, p_->channels, info);
    if (!p_->h) return;
    p_->out.resize(info.maxOutBufBytes);
    const std::vector<float> lead((size_t)kHdcFrameSamples * 2 * 2, 0.f);      // two packets in hand: a block may end a sample short of one
    push(lead.data(), lead.size() / 2);
}
HdcFeed::~HdcFeed() { if (p_->h) p_->a->close(&p_->h); }
bool HdcFeed::ok() const { return p_->h != nullptr; }

void HdcFeed::push(const float* st, size_t frames) {
    if (!p_->h) return;
    auto s16 = [](float v) { return (int16_t)std::lround(std::max(-1.f, std::min(1.f, v)) * 32767.f); };
    for (size_t i = 0; i < frames; i++) {
        if (p_->channels == 2) { p_->pcm.push_back(s16(st[2 * i + 1])); p_->pcm.push_back(s16(st[2 * i])); }
        else p_->pcm.push_back(s16(0.5f * (st[2 * i] + st[2 * i + 1])));
        if (p_->pcm.size() == (size_t)kHdcFrameSamples * (size_t)p_->channels) encode();
    }
}

void HdcFeed::encode() {
    void* in = p_->pcm.data();
    void* out = p_->out.data();
    int inId = kInAudio, inEl = 2, inSize = (int)p_->pcm.size() * 2, outId = kOutBitstream, outEl = 1, outSize = (int)p_->out.size();
    const BufDesc ib{1, &in, &inId, &inSize, &inEl}, ob{1, &out, &outId, &outSize, &outEl};
    const InArgs ia{(int)p_->pcm.size(), 0};
    OutArgs oa{};
    const int r = p_->a->encode(p_->h, &ib, &ob, &ia, &oa);
    p_->pcm.clear();
    if (r != 0 || oa.numOutBytes <= 7 || oa.numOutBytes > outSize) return;       // nothing yet: the encoder fills its own buffer first
    const uint8_t* d = p_->out.data();
    if (d[0] != 0xFF || (d[1] & 0xF0) != 0xF0) return;
    const int head = (d[1] & 1) ? 7 : 9, total = ((d[3] & 3) << 11) | (d[4] << 3) | (d[5] >> 5);   // the ADTS header goes, HDC packets have none
    if (total <= head || total > oa.numOutBytes) return;
    queue_.emplace_back(d + head, d + total);
}

std::vector<uint8_t> HdcFeed::take() {
    const std::vector<float> zero((size_t)kHdcFrameSamples * 2, 0.f);
    for (int i = 0; i < 8 && queue_.empty() && ok(); i++) push(zero.data(), zero.size() / 2);
    if (queue_.empty()) return std::vector<uint8_t>(1, 0);
    std::vector<uint8_t> v = std::move(queue_.front());
    queue_.pop_front();
    return v;
}

}} // namespace dect2::hdr
