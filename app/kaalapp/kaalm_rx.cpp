// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_rx.h"
#include "kaalm_tx.h"
#include "dect2/audio/audioout.h"
#include "dect2/common/window.h"
#include "dect2/common/incognito.h"
#include "dect2/dsp/resampler.h"
#include "dect2/kaalm/receiver.h"
#include "dect2/kaalm/rxprof.h"
#include "lock_debug.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <ctime>
#include <deque>
#include <mutex>
#include <thread>

namespace kaalapp {

using dect2::kaalm::KaalmReceiver;
using dect2::kaalm::ProfileId;

// ---- WAV ----
static void le32(unsigned char* p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (unsigned char)(v >> (8 * i)); }
static void le16(unsigned char* p, uint16_t v) { p[0] = (unsigned char)v; p[1] = (unsigned char)(v >> 8); }

bool WavWriter::open(const std::string& path, int channels, int rate) {
    close();
    f_ = dect2::saveFopen(path.c_str(), "wb");
    if (!f_) return false;
    ch_ = channels; frames_ = 0;
    unsigned char h[44] = {'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E', 'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0};
    le16(h + 22, (uint16_t)channels); le32(h + 24, (uint32_t)rate); le32(h + 28, (uint32_t)(rate * channels * 2));
    le16(h + 32, (uint16_t)(channels * 2)); le16(h + 34, 16);
    std::memcpy(h + 36, "data", 4);
    std::fwrite(h, 1, 44, f_);
    return true;
}

void WavWriter::write(const float* x, size_t n) {
    if (!f_) return;
    std::vector<unsigned char> b(n * 2);
    for (size_t i = 0; i < n; i++) {
        const long v = std::lround(std::max(-1.f, std::min(1.f, x[i])) * 32767.f);
        le16(&b[2 * i], (uint16_t)(int16_t)v);
    }
    std::fwrite(b.data(), 1, b.size(), f_);
    frames_ += n / (size_t)ch_;
}

void WavWriter::close() {
    if (!f_) return;
    unsigned char t[4];
    const uint32_t bytes = (uint32_t)(frames_ * (uint64_t)ch_ * 2);
    std::fseek(f_, 4, SEEK_SET); le32(t, 36 + bytes); std::fwrite(t, 1, 4, f_);
    std::fseek(f_, 40, SEEK_SET); le32(t, bytes); std::fwrite(t, 1, 4, f_);
    std::fclose(f_);
    f_ = nullptr;
}

// ---- the engine adapter: the only place that knows the receiver class ----
namespace {
struct Engine {
    std::unique_ptr<KaalmReceiver> rx;
    explicit Engine(ProfileId id) : rx(new KaalmReceiver(id)) {}
    void select(int s) { rx->selectSlot(s); }
    void retuned(double d) { rx->retuned(d); }
    double channelHz() const { return rx->profile().channelHz(); }
    void feedBaseband(const std::complex<float>* iq, size_t n) { rx->feedBaseband(iq, n); }
    std::vector<float> audio() { return rx->takeAudio(); }
    int channels() const { return rx->audioChannels(); }
    const dect2::kaalm::KaalmStatus& status() const { return rx->status(); }
    dect2::kaalm::StationMetadata metadata() const { return rx->metadata(); }
    dect2::kaalm::StationMetadata metadata(int slot) const { return rx->metadata(slot); }
    std::vector<dect2::kaalm::Picture> pictures() const { return rx->pictures(); }
    dect2::kaalm::GuideView guide(int slot) const { return rx->guide(slot); }
    const dect2::kaalm::BroadcastProfile& profile() const { return rx->profile(); }
};

// "2 x 24 kbit/s, 18.75 kHz wide, 48 kHz rate": the width and the rate come from the profile table
std::string trimmed(double v) {
    char b[32];
    std::snprintf(b, sizeof b, "%.2f", v);
    std::string t = b;
    while (!t.empty() && t.back() == '0') t.pop_back();
    if (!t.empty() && t.back() == '.') t.pop_back();
    return t;
}
std::string profileText(const dect2::kaalm::BroadcastProfile& p) {
    if (p.autoLayers) {
        const double a = dect2::kaalm::profileInfo(dect2::kaalm::codecConfigFor(p, 1)).groupBytes * 0.2;
        char b[96];
        std::snprintf(b, sizeof b, "%.1f kbit/s speech, ", a);
        return std::string(b) + trimmed(p.widthHz() / 1000.0) + " kHz wide, " + trimmed(p.sampleRate / 1000.0) + " kHz rate";
    }
    const std::string kbit = trimmed(p.netKbps > 0 ? p.netKbps : 6.5);
    const std::string tail = ", " + trimmed(p.widthHz() / 1000.0) + " kHz wide, " + trimmed(p.sampleRate / 1000.0) + " kHz rate";
    return (p.slots > 1 ? std::to_string(p.slots) + " x " : std::string()) + kbit + " kbit/s" + tail;
}
// The base threshold the view quotes: measured, else the estimate for a width variant (strong 14 dB, weak 10 dB).
int needBaseDb(const dect2::kaalm::BroadcastProfile& p) {
    if (p.baseThresholdDb > 0) return p.baseThresholdDb;
    return p.variantProfile ? (p.variant == dect2::kaalm::SignalVariant::Strong ? 14 : 10) : 0;
}
}  // namespace

namespace {
// The channel filter at the profile rate: the receiver sees the whole profile band (+-24 / 48 / 96 kHz) although the signal fills only its own width, so a strong
// neighbour inside that span (a narrow station 20..60 kHz away) filled the cyclic prefix correlation's energy and the AGC with something that is not ours. A linear
// phase low-pass keeps the width plus the carrier offset range (kGuardHz, the search is +-5 kHz) and stops what lies beyond (65 dB). Off (taps empty) when the band
// fills the profile span anyway: the resampler's own low-pass is the channel filter then.
struct ChannelFilter {
    static constexpr double kGuardHz = 5300;
    std::vector<float> h, hr, hi;   // taps; the history of the last taps-1 samples (split I / Q)
    std::vector<float> xr, xi, yr, yi;
    bool active() const { return !h.empty(); }
    void design(double rate, double widthHz) {
        h.clear(); hr.clear(); hi.clear();
        const double fp = 0.5 * widthHz + kGuardHz, trans = std::max(2500.0, 0.2 * 0.5 * widthHz), fs = fp + trans;
        if (fs > 0.8 * 0.5 * rate) return;
        const double fc = 0.5 * (fp + fs) / rate;   // cycles per sample
        const double A = 65.0, beta = 0.1102 * (A - 8.7);
        int T = (int)std::ceil((A - 7.95) / (2.285 * 2 * M_PI * trans / rate)) + 1;
        if (T % 2 == 0) T++;
        h.resize((size_t)T);
        const double i0b = dect2::window::besselI0(beta);
        double sum = 0;
        for (int k = 0; k < T; k++) {
            const double x = k - 0.5 * (T - 1), r = 2.0 * k / (T - 1) - 1.0;
            const double sinc = std::fabs(x) < 1e-12 ? 2 * fc : std::sin(2 * M_PI * fc * x) / (M_PI * x);
            h[(size_t)k] = (float)(sinc * dect2::window::besselI0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0b);
            sum += h[(size_t)k];
        }
        for (float& v : h) v = (float)(v / sum);
        reset();
    }
    void reset() { hr.assign(h.size() > 0 ? h.size() - 1 : 0, 0.f); hi = hr; }
    // in place; the output is delayed by (taps-1)/2 samples
    void process(std::vector<dect2::cf32>& b) {
        if (!active() || b.empty()) return;
        const size_t T = h.size(), n = b.size(), hl = T - 1;
        xr.resize(hl + n); xi.resize(hl + n);
        std::copy(hr.begin(), hr.end(), xr.begin()); std::copy(hi.begin(), hi.end(), xi.begin());
        for (size_t i = 0; i < n; i++) { xr[hl + i] = b[i].real(); xi[hl + i] = b[i].imag(); }
        yr.assign(n, 0.f); yi.assign(n, 0.f);
        for (size_t k = 0; k < T; k++) {
            const float c = h[k];
            const float* ar = xr.data() + k; const float* ai = xi.data() + k;
            float* oy = yr.data(); float* oz = yi.data();
            for (size_t i = 0; i < n; i++) { oy[i] += c * ar[i]; oz[i] += c * ai[i]; }
        }
        for (size_t i = 0; i < n; i++) b[i] = dect2::cf32(yr[i], yi[i]);
        std::copy(xr.end() - (long)hl, xr.end(), hr.begin()); std::copy(xi.end() - (long)hl, xi.end(), hi.begin());
    }
};
}  // namespace

struct KaalmRx::Impl {
    mutable std::mutex mu;          // guards the snapshot and the pending commands
    KaalmRxView v;
    std::chrono::steady_clock::time_point guideAt;   // when v.guide was taken
    std::vector<std::chrono::steady_clock::time_point> slotGuideAt;   // the same for every slot's own guide (v.slotInfo[i].guide)
    ProfileId profile;
    std::unique_ptr<Engine> eng;
    dect2::RationalResampler rs;
    double inRate = 250000;
    std::vector<dect2::cf32> bProf;   // the input at the profile rate
    ChannelFilter chan;
    // commands from the UI thread
    int wantSlot = 0;
    std::atomic<float> volume{0.8f};
    std::atomic<bool> muted{false}, silent{false}, recWanted{false}, inactive{false};
    std::atomic<double> fedSec{0}, firstAudio{-1}, firstAudible{-1}, lastAudible{-1};
    bool loggedLock = false, loggedGood = false, loggedIq = false;
    bool profileChanged = false, resetWanted = false, retunePending = false;
    double pendingRetune = 0;
    std::string recDir;
    std::function<void(const int16_t*, size_t)> tap;
    // feed-thread state
    std::unique_ptr<dect2::AudioOut> out;
    WavWriter wav;
    double cpuSmooth = 0;
    size_t picCount = 0;
    int appliedSlot = -1;
    std::vector<float> tmp, held;
    int heldCh = 0;
    bool goodSeen = false;
    // async mode: feed() queues blocks, the worker runs feedNow() on them
    struct Block { std::vector<dect2::cf32> iq; double retune = 0; bool isRetune = false; };
    std::mutex qmu;
    std::condition_variable qcv, qdone;
    std::deque<Block> queue;
    size_t queuedSamples = 0;
    bool busy = false, stopWorker = false;
    std::thread worker;
    std::atomic<bool> async{false};
    std::atomic<uint64_t> drops{0};

    explicit Impl(ProfileId id) : profile(id) { build(); }
    ~Impl() { stopAsync(); }
    void stopAsync() {
        if (!worker.joinable()) return;
        { std::lock_guard<std::mutex> lk(qmu); stopWorker = true; }
        qcv.notify_all();
        worker.join();
        async = false;
    }
    void run(KaalmRx* self);
    void feedNow(const dect2::cf32* iq, size_t n);   // the blocking receive of one block (the whole of feed() in inline mode)
    std::atomic<double> chanHz{20000.0};
    void build() {
        eng.reset(new Engine(profile));
        const auto& p = eng->profile();
        chanHz = p.channelHz();
        v.profileName = p.name; v.profileText = profileText(p); v.baseNeedDb = needBaseDb(p); v.fullNeedDb = p.fullThresholdDb; v.bandwidthHz = p.widthHz(); v.sampleRateHz = p.sampleRate; v.slots = p.slots; v.speech = p.autoLayers;
        v.needDb = p.baseThresholdDb > 0 ? p.baseThresholdDb : needBaseDb(p);
        v.audioLayersTotal = p.audioLayers; v.slotInfo.assign((size_t)p.slots, KaalmSlotView()); slotGuideAt.assign((size_t)p.slots, std::chrono::steady_clock::now());
        v.pictures.clear(); v.pictureSeq++; picCount = 0; appliedSlot = -1;
        fedSec = 0; firstAudio = -1; firstAudible = -1; lastAudible = -1; loggedLock = loggedGood = loggedIq = false; goodSeen = false; held.clear();
        if (wantSlot >= p.slots) wantSlot = 0;
    }
    // each profile receiver is fed at its own OFDM rate (48 / 96 / 192 kHz): the input is brought to that, not to 48 kHz
    void rebuildResampler() { rs.configure(inRate, (double)eng->profile().sampleRate); rs.reset(); chan.design((double)eng->profile().sampleRate, eng->profile().widthHz()); }

    std::string newWavPath() const {
        const std::time_t t = std::time(nullptr);
        char n[64];
        std::strftime(n, sizeof n, "kaalm-%Y%m%d-%H%M%S.wav", std::localtime(&t));
        return recDir.empty() ? std::string(n) : recDir + "/" + n;
    }
    void play(const std::vector<float>& a, int ch) {
        if (!recWanted.load() && wav.isOpen()) {
            wav.close();
            std::lock_guard<std::mutex> lk(mu);
            v.recording = false;
        }
        if (a.empty() || ch <= 0) return;
        float peak = 0;
        for (float x : a) peak = std::max(peak, std::fabs(x));
        { std::lock_guard<std::mutex> lk(mu); v.level = peak; }
        if (recWanted.load()) {
            if (!wav.isOpen()) {
                const std::string path = newWavPath();
                if (wav.open(path, ch, 48000)) { std::lock_guard<std::mutex> lk(mu); v.recordPath = path; v.recording = true; }
            }
            wav.write(a.data(), a.size());
        }
        if (inactive.load()) {
            // not the picked receiver (yet): keep the newest audio, so the first superframe is heard when this one is picked
            held.insert(held.end(), a.begin(), a.end());
            heldCh = ch;
            const size_t cap = (size_t)ch * 48000 * 5;
            if (held.size() > cap) held.erase(held.begin(), held.begin() + (long)(held.size() - cap));
            return;
        }
        if (tap) {
            std::vector<int16_t> m(a.size() / (size_t)ch);
            for (size_t i = 0; i < m.size(); i++) m[i] = (int16_t)std::lround(std::max(-1.f, std::min(1.f, a[i * (size_t)ch])) * 32767.f);
            tap(m.data(), m.size());
        }
        if (firstAudio.load() < 0) { firstAudio = fedSec.load(); lockLog(v.profileName.c_str(), fedSec.load(), "first audio delivered"); }
        if (firstAudible.load() < 0 && peak > 0.02f) { firstAudible = fedSec.load(); lockLog(v.profileName.c_str(), fedSec.load(), "first audible audio delivered"); }
        if (peak > 0.02f) lastAudible = fedSec.load();
        if (silent.load()) return;
        if (!out) { out = std::make_unique<dect2::AudioOut>(); out->start(48000); out->setStartThreshold(4800); }
        const size_t frames = a.size() / (size_t)ch;
        tmp.resize(frames * 2);
        for (size_t i = 0; i < frames; i++) {
            tmp[2 * i] = a[i * (size_t)ch];
            tmp[2 * i + 1] = a[i * (size_t)ch + (size_t)(ch > 1 ? 1 : 0)];
        }
        out->setVolume(volume.load());
        out->setMuted(muted.load());
        if (out->bufferedFrames() > 48000 * 6) out->flush();   // the audio arrives in 2.4 s superframes; flush only a real backlog
        out->write(tmp.data(), (int)frames);
    }

    void snapshot() {
        const auto& st = eng->status();
        const int sel = std::min(st.selectedSlot, (int)st.slots.size() - 1);
        const auto md = eng->metadata();
        const auto pics = eng->pictures();
        std::lock_guard<std::mutex> lk(mu);
        if (st.locked && !loggedLock) { loggedLock = true; lockLog(v.profileName.c_str(), fedSec.load(), "signal found, frame sync (cfo %.0f Hz)", st.cfoHz); }
        if (!loggedGood && !st.slots.empty() && (st.slots[(size_t)std::max(0, sel)].superframesDecoded > 0 || st.slots[(size_t)std::max(0, sel)].controlOk)) { loggedGood = true; goodSeen = true; lockLog(v.profileName.c_str(), fedSec.load(), "first good superframe"); }
        bool anyCtl = false;
        for (const auto& s : st.slots) anyCtl = anyCtl || s.controlOk;
        v.syncing = st.locked; v.locked = st.locked && anyCtl; v.searching = !v.locked;
        v.snrDb = st.snrDb; v.cfoHz = st.cfoHz; v.selected = st.selectedSlot;
        v.superframes = st.superframes; v.lostSuperframes = st.lostSuperframes;
        for (size_t i = 0; i < st.slots.size() && i < v.slotInfo.size(); i++) {
            KaalmSlotView& sv = v.slotInfo[i];
            sv.name = st.slots[i].name; sv.callsign = st.slots[i].callsign; sv.controlOk = st.slots[i].controlOk;
            const auto m = eng->metadata((int)i);   // every slot's control stream is decoded, so its name, song and guide are known without selecting it
            sv.stationName = m.stationName; sv.nowPlaying = m.nowPlaying; sv.bio = m.bio; sv.country = m.country; sv.language = m.language;
            dect2::kaalm::GuideView g = st.locked ? eng->guide((int)i) : dect2::kaalm::GuideView();
            if (!g.valid) sv.guide = g;
            else if (!sv.guide.valid || g.superframe != sv.guide.superframe || g.counter != sv.guide.counter) { sv.guide = g; slotGuideAt[i] = std::chrono::steady_clock::now(); }
        }
        if (sel >= 0) {
            const auto& s = st.slots[(size_t)sel];
            v.audioLayersOk = st.locked ? s.audioLayersOk : 0;
            v.levelOk.assign(s.levelOk, s.levelOk + std::max(0, s.levels));
            v.groupsConcealed = s.groupsConcealed; v.frameErrors = s.superframesFailed;
        }
        v.audioChannels = eng->channels();
        const int tot = v.audioLayersTotal, ok = v.audioLayersOk;
        v.quality = st.locked && ok > 0 && v.speech ? "Speech" : !st.locked || ok <= 0 ? "No audio" : ok <= 1 ? "Mono base only" : ok >= tot ? "Full" : "Stereo";
        {
            dect2::kaalm::GuideView g = sel >= 0 && st.locked ? eng->guide(sel) : dect2::kaalm::GuideView();
            if (!g.valid) v.guide = g;
            else if (!v.guide.valid || g.superframe != v.guide.superframe || g.counter != v.guide.counter) { v.guide = g; guideAt = std::chrono::steady_clock::now(); }
        }
        v.stationName = md.stationName; v.callsign = md.callsign; v.nowPlaying = md.nowPlaying; v.bio = md.bio; v.country = md.country; v.language = md.language;
        if (pics.size() != picCount) {
            picCount = pics.size();
            v.pictures.clear();
            for (const auto& p : pics) { KaalmPicture k; k.id = p.id; k.title = p.title; k.jpeg = p.data; v.pictures.push_back(std::move(k)); }
            v.pictureSeq++;
        }
    }
};

KaalmRx::KaalmRx(ProfileId id) : p_(new Impl(id)) { p_->rebuildResampler(); }
KaalmRx::~KaalmRx() = default;

void KaalmRx::configure(double r) { std::lock_guard<std::mutex> lk(p_->mu); p_->inRate = r; p_->rebuildResampler(); }
void KaalmRx::retuned(double d) {
    Impl& m = *p_;
    if (m.async.load()) {   // in order with the queued blocks; a hard retune drops the ones of the old station
        std::lock_guard<std::mutex> lk(m.qmu);
        if (std::fabs(d) >= m.chanHz.load()) { m.queue.clear(); m.queuedSamples = 0; }
        Impl::Block b; b.isRetune = true; b.retune = d;
        m.queue.push_back(std::move(b));
        m.qcv.notify_one();
        return;
    }
    std::lock_guard<std::mutex> lk(m.mu); m.pendingRetune += d; m.retunePending = true;
}
void KaalmRx::reset() { std::lock_guard<std::mutex> lk(p_->mu); p_->resetWanted = true; }
void KaalmRx::setPlaySlot(int s) { std::lock_guard<std::mutex> lk(p_->mu); p_->wantSlot = std::max(0, s); }
void KaalmRx::setVolume(float v) { p_->volume = std::max(0.f, std::min(1.f, v)); }
void KaalmRx::setMuted(bool m) { p_->muted = m; }
void KaalmRx::setSilent(bool s) { p_->silent = s; }
void KaalmRx::setActive(bool a) { p_->inactive = !a; }
double KaalmRx::firstAudioSec() const { return p_->firstAudio.load(); }
double KaalmRx::firstAudibleSec() const { return p_->firstAudible.load(); }
double KaalmRx::lastAudibleSec() const { return p_->lastAudible.load(); }
double KaalmRx::streamSec() const { return p_->fedSec.load(); }
void KaalmRx::setAudioTap(std::function<void(const int16_t*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->tap = std::move(cb); }
void KaalmRx::setProfile(ProfileId id) { std::lock_guard<std::mutex> lk(p_->mu); if (id != p_->profile) { p_->profile = id; p_->profileChanged = true; } }
void KaalmRx::setRecordDir(const std::string& d) { std::lock_guard<std::mutex> lk(p_->mu); p_->recDir = d; }
void KaalmRx::setRecording(bool on) { p_->recWanted = on; }
KaalmRxView KaalmRx::view() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    KaalmRxView v = p_->v;
    v.decodeDrops = p_->drops.load();
    const auto now = std::chrono::steady_clock::now();
    if (v.guide.valid) v.guide.advance(std::chrono::duration<double>(now - p_->guideAt).count());   // between control blocks the clock runs on
    for (size_t i = 0; i < v.slotInfo.size() && i < p_->slotGuideAt.size(); i++)
        if (v.slotInfo[i].guide.valid) v.slotInfo[i].guide.advance(std::chrono::duration<double>(now - p_->slotGuideAt[i]).count());
    v.decodeDrops = p_->drops.load();
    return v;
}
bool KaalmRx::streamLocked() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->v.locked; }
bool KaalmRx::lockInfo(float& snr) const { std::lock_guard<std::mutex> lk(p_->mu); snr = p_->v.snrDb; return p_->v.locked && p_->goodSeen; }   // locked and a CRC-good superframe seen: a false sync on noise never counts
int KaalmRx::slotCount() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->v.slots; }

std::vector<dect2::KaalSlotInfo> KaalmRx::slots() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    std::vector<dect2::KaalSlotInfo> r;
    for (size_t i = 0; i < p_->v.slotInfo.size(); i++) {
        dect2::KaalSlotInfo k;
        k.index = (int)i; k.profile = "music"; k.talker = p_->v.slotInfo[i].name; k.voice = false; k.playing = (int)i == p_->v.selected;
        r.push_back(k);
    }
    return r;
}

bool KaalmRx::status(dect2::KaalDecoderStatus& o) {
    std::lock_guard<std::mutex> lk(p_->mu);
    const KaalmRxView& v = p_->v;
    o = dect2::KaalDecoderStatus();
    o.state = v.locked ? 2 : 1; o.snrDb = v.snrDb; o.cfoHz = v.cfoHz;
    o.framesOk = v.superframes > v.lostSuperframes ? v.superframes - v.lostSuperframes : 0; o.framesBad = v.lostSuperframes;
    o.text = v.nowPlaying; o.summary = v.profileText;
    return true;
}

void KaalmRx::Impl::feedNow(const dect2::cf32* iq, size_t n) {
    Impl& m = *this;
    int slot;
    {
        std::unique_lock<std::mutex> lk(m.mu);
        if (m.profileChanged || m.resetWanted) { m.profileChanged = false; m.resetWanted = false; m.build(); m.rebuildResampler(); }
        slot = m.wantSlot;
        if (m.retunePending) {
            m.retunePending = false;
            const double d = m.pendingRetune;
            m.pendingRetune = 0;
            lk.unlock();
            m.eng->retuned(d);
            if (std::fabs(d) >= m.eng->channelHz()) {   // another station: nothing of the old one is kept or played
                m.rs.reset(); m.chan.reset(); m.held.clear(); m.goodSeen = false; m.loggedLock = m.loggedGood = false;
                if (m.out) m.out->flush();
                lockLog(m.v.profileName.c_str(), m.fedSec.load(), "retuned by %.0f Hz: lock dropped", d);
            }
            lk.lock();
        }
    }
    if (!m.loggedIq) { m.loggedIq = true; lockLog("KAAL-M", 0, "first IQ received (%s)", m.v.profileName.c_str()); }
    if (!m.inactive.load() && !m.held.empty()) { std::vector<float> h; h.swap(m.held); m.fedSec = m.fedSec.load() + (double)n / m.inRate; m.play(h, m.heldCh); m.fedSec = m.fedSec.load() - (double)n / m.inRate; }
    m.fedSec = m.fedSec.load() + (double)n / m.inRate;
    const auto t0 = std::chrono::steady_clock::now();
    if (slot != m.appliedSlot) { m.eng->select(slot); m.appliedSlot = slot; }
    m.bProf.clear();
    { dect2::kaalm::rxprof::RxStage st(dect2::kaalm::rxprof::Resample); m.rs.process(iq, n, m.bProf); m.chan.process(m.bProf); }
    if (!m.bProf.empty()) m.eng->feedBaseband(m.bProf.data(), m.bProf.size());
    const std::vector<float> a = m.eng->audio();
    const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const double dur = (double)n / m.inRate;
    if (dur > 0) m.cpuSmooth = 0.9 * m.cpuSmooth + 0.1 * (wall / dur);
    m.snapshot();
    { std::lock_guard<std::mutex> lk(m.mu); m.v.cpu = (float)m.cpuSmooth; }
    m.play(a, m.eng->channels());
}


// ---- async mode ----
void KaalmRx::Impl::run(KaalmRx*) {
    for (;;) {
        Block b;
        {
            std::unique_lock<std::mutex> lk(qmu);
            busy = false;
            qdone.notify_all();
            qcv.wait(lk, [&] { return stopWorker || !queue.empty(); });
            if (queue.empty()) return;   // stop requested and nothing left
            b = std::move(queue.front());
            queue.pop_front();
            if (!b.isRetune) queuedSamples -= b.iq.size();
            busy = true;
        }
        if (b.isRetune) { std::lock_guard<std::mutex> lk(mu); pendingRetune += b.retune; retunePending = true; }
        else feedNow(b.iq.data(), b.iq.size());
    }
}

void KaalmRx::setAsync(bool on) {
    Impl& m = *p_;
    if (on) {
        if (m.worker.joinable()) return;
        { std::lock_guard<std::mutex> lk(m.qmu); m.stopWorker = false; }
        m.async = true;
        m.worker = std::thread([this] { p_->run(this); });
        return;
    }
    if (!m.worker.joinable()) return;
    flush();
    m.stopAsync();
}

void KaalmRx::flush() {
    Impl& m = *p_;
    if (!m.worker.joinable()) return;
    std::unique_lock<std::mutex> lk(m.qmu);
    m.qdone.wait(lk, [&] { return m.queue.empty() && !m.busy; });
}

void KaalmRx::feed(const dect2::cf32* iq, size_t n) {
    Impl& m = *p_;
    if (!m.async.load()) { m.feedNow(iq, n); return; }
    Impl::Block b;
    b.iq.assign(iq, iq + n);
    {
        std::lock_guard<std::mutex> lk(m.qmu);
        m.queue.push_back(std::move(b));
        m.queuedSamples += n;
        const size_t cap = (size_t)(12.0 * m.inRate);
        while (m.queuedSamples > cap) {   // the worker lags by more than the limit: the oldest block goes (counted)
            auto it = m.queue.begin();
            while (it != m.queue.end() && it->isRetune) ++it;
            if (it == m.queue.end()) break;
            m.queuedSamples -= it->iq.size();
            m.queue.erase(it);
            m.drops++;
        }
    }
    m.qcv.notify_one();
}

}  // namespace kaalapp
