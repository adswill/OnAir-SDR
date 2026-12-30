// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Finding and calling the user's DRA+ encoder add-on (cdr_dra_enc.h). The same search as the decoder add-on (cdr_dra.cpp).
#include "dect2/cdr/cdr_dra_enc.h"
#include "dect2/dsp/resampler.h"
#include "../source/native_common.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <mutex>

#define DECT2_DRAENC_STEM "onair_draenc"
#define DECT2_DRAENC_SO {}
#define DECT2_DRAENC_WIN {"onair_draenc.dll", "libonair_draenc.dll"}

namespace dect2 { namespace cdr {

namespace {

struct EncApi {
    void* (*create)(int, int, int) = nullptr;
    int (*frameSize)(void*) = nullptr;
    int (*encode)(void*, const short*, int, unsigned char*, int) = nullptr;
    void (*destroy)(void*) = nullptr;
};

struct Lib {
    native::DynLib lib;
    bool ok = false;
    std::string problem;
    EncApi api;
};

constexpr int kOutCap = 8192;      // a DRA+ frame is far shorter

std::vector<std::string> candidates() { return native::codecLibNames(DECT2_DRAENC_STEM, DECT2_DRAENC_SO, DECT2_DRAENC_WIN); }

const Lib* scan() {
    Lib* r = new Lib;   // kept for the life of the program: a running encoder holds the functions it started with
    std::vector<std::string> names;
    if (const char* e = getenv("DECT2_DRAENC_PATH")) if (*e) names.push_back(e);
    if (names.empty()) names = candidates();
    if (!r->lib.open(names)) return r;     // not found: problem stays empty
    native::DynLib& l = r->lib;
    if (!l.opt(r->api.create, "DRAEncCreate") || !l.opt(r->api.frameSize, "DRAEncFrameSize") || !l.opt(r->api.encode, "DRAEncEncode") ||
        !l.opt(r->api.destroy, "DRAEncDestroy")) {
        r->problem = "this library is not a DRA+ encoder add-on (DRAEncCreate / DRAEncFrameSize / DRAEncEncode / DRAEncDestroy are missing)";
        r->api = EncApi();
        return r;
    }
    void* h = r->api.create(48000, 2, 64000);     // the canary: an encoder must be made
    if (!h) { r->problem = "DRAEncCreate gave no encoder"; r->api = EncApi(); return r; }
    const int fs = r->api.frameSize(h);
    r->api.destroy(h);
    if (fs <= 0 || fs > 8192) { r->problem = "DRAEncFrameSize gave no usable frame size"; r->api = EncApi(); return r; }
    r->ok = true;
    return r;
}

std::mutex gMu;
std::atomic<const Lib*> gLib{nullptr};

const Lib& lib() {
    if (const Lib* a = gLib.load(std::memory_order_acquire)) return *a;
    std::lock_guard<std::mutex> lk(gMu);
    if (!gLib.load()) gLib.store(scan(), std::memory_order_release);
    return *gLib.load();
}

// The length of the DRA frame at the start of `p` (0x7FFF sync, then the header's frame size in 32-bit words); 0 if it is not one or does not fit in n.
size_t frameBytes(const uint8_t* p, size_t n) {
    if (n < 6 || p[0] != 0x7F || p[1] != 0xFF) return 0;
    const uint32_t v = (uint32_t)p[2] << 24 | (uint32_t)p[3] << 16 | (uint32_t)p[4] << 8 | p[5];
    const size_t words = (v >> 31) ? (v >> 17) & 0x1FFF : (v >> 21) & 0x3FF;
    const size_t bytes = words * 4;
    return words >= 2 && bytes <= n ? bytes : 0;
}
} // namespace

bool draEncAvailable(std::string* path, std::string* problem) {
    const Lib& a = lib();
    if (path && a.lib.h) *path = a.lib.path;
    if (problem) *problem = a.problem;
    return a.ok;
}

bool draEncRescan() {
    if (lib().ok) return true;
    std::lock_guard<std::mutex> lk(gMu);
    gLib.store(scan(), std::memory_order_release);   // the old one stays allocated: an encoder may still hold it
    return gLib.load()->ok;
}

std::vector<std::string> draEncFileNames() { return native::codecFileNames(DECT2_DRAENC_STEM, DECT2_DRAENC_SO, DECT2_DRAENC_WIN); }

// ------------------------------------------------------------------ one programme

struct DraFeed::Impl {
    const Lib* a = nullptr;
    void* h = nullptr;
    int channels = 2, frame = 0;
    RationalResampler rs;
    bool resample = false;
    std::vector<std::complex<float>> rin, rout;     // stereo pair as one complex sample: L real, R imaginary
    std::vector<int16_t> pcm;                       // the frame being filled
    std::vector<uint8_t> out;
};

DraFeed::DraFeed(int sampleRate, int channels, int bitrate) : p_(new Impl) {
    p_->channels = channels == 1 ? 1 : 2;
    const Lib& a = lib();
    if (!a.ok) {
        problem_ = a.problem.empty() ? "the DRA+ encoder add-on is not installed" : a.problem;
        return;
    }
    if (sampleRate != 24000 && sampleRate != 32000 && sampleRate != 48000) { problem_ = "DRA+ sound needs a sample rate of 24, 32 or 48 kHz"; return; }
    p_->a = &a;
    p_->h = a.api.create(sampleRate, p_->channels, bitrate);
    if (!p_->h) { problem_ = "the DRA+ encoder add-on does not start with these settings"; return; }
    p_->frame = a.api.frameSize(p_->h);
    if (p_->frame <= 0 || p_->frame > 8192) { fail("the DRA+ encoder add-on gave no usable frame size"); return; }
    if (sampleRate != kInRate) {
        p_->resample = true;
        if (!p_->rs.configure(kInRate, sampleRate)) { fail("the sound cannot be brought to this sample rate"); return; }
    }
    p_->out.resize(kOutCap);
    p_->pcm.reserve((size_t)p_->frame * p_->channels);
}

DraFeed::~DraFeed() { if (p_->h) p_->a->api.destroy(p_->h); }
bool DraFeed::ok() const { return p_->h != nullptr; }
int DraFeed::frameSamples() const { return p_->h ? p_->frame : 0; }

void DraFeed::fail(const char* why) {      // the encoder is gone and nothing of it is kept: the caller sees !ok() and builds a new feed
    if (p_->h) p_->a->api.destroy(p_->h);
    p_->h = nullptr;
    p_->pcm.clear();
    p_->rin.clear();
    p_->rout.clear();
    queue_.clear();
    problem_ = why;
}

void DraFeed::push(const float* st, size_t frames) {
    if (!p_->h || !st) return;
    auto s16 = [](float v) { return (int16_t)std::lround(std::max(-1.f, std::min(1.f, v)) * 32767.f); };
    auto put = [&](float l, float r) {
        if (p_->channels == 2) { p_->pcm.push_back(s16(l)); p_->pcm.push_back(s16(r)); }
        else p_->pcm.push_back(s16(0.5f * (l + r)));
        if (p_->pcm.size() == (size_t)p_->frame * (size_t)p_->channels) encode();
    };
    if (!p_->resample) {
        for (size_t i = 0; i < frames && p_->h; i++) put(st[2 * i], st[2 * i + 1]);
        return;
    }
    // in slices, so the resampler's output stays small however long the block is
    for (size_t at = 0; at < frames && p_->h; ) {
        const size_t n = std::min<size_t>(frames - at, 4096);
        p_->rin.resize(n);
        for (size_t i = 0; i < n; i++) p_->rin[i] = {st[2 * (at + i)], st[2 * (at + i) + 1]};
        p_->rout.clear();
        p_->rs.process(p_->rin.data(), n, p_->rout);
        for (size_t i = 0; i < p_->rout.size() && p_->h; i++) put(p_->rout[i].real(), p_->rout[i].imag());
        at += n;
    }
}

void DraFeed::encode() {
    const int r = p_->a->api.encode(p_->h, p_->pcm.data(), p_->frame, p_->out.data(), (int)p_->out.size());
    p_->pcm.clear();
    if (r == 0) return;                                         // no unit yet: the encoder's own start-up delay
    if (r < 0 || r > (int)p_->out.size()) { fail("the DRA+ encoder add-on failed while coding"); return; }
    const uint8_t* d = p_->out.data();
    if (frameBytes(d, (size_t)r) == 0) { fail("the DRA+ encoder add-on gave a unit that is not a DRA+ frame"); return; }
    if (queue_.size() >= kMaxQueued) { queue_.pop_front(); dropped_++; }
    queue_.emplace_back(d, d + r);
}

bool DraFeed::take(std::vector<uint8_t>& unit) {
    if (queue_.empty()) return false;
    unit = std::move(queue_.front());
    queue_.pop_front();
    return true;
}

}} // namespace dect2::cdr
