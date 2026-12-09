// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "kaalm_tx.h"
#include "dect2/audio/audioin.h"
#include "dect2/common/incognito.h"
#include "dect2/dsp/resampler.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>

#ifdef __APPLE__
#include <pthread.h>
#endif
namespace kaalapp {
namespace {
// the transmit threads must not be starved by the window or other programs
void raiseThreadPriority() {
#ifdef __APPLE__
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INITIATED, 0);
#endif
}
}  // namespace

using dect2::kaalm::ProfileId;

// ---- the file source ------------------------------------------------------------------------------------------------
struct FileAudioSource::Impl { dect2::AudioIn in; };
FileAudioSource::FileAudioSource() : p_(new Impl) {}
FileAudioSource::~FileAudioSource() = default;
bool FileAudioSource::open(const std::string& path, std::string& err) {
    if (path.empty()) { err = "no audio file was chosen"; return false; }
    return p_->in.start(dect2::AudioIn::File, 48000, path, 0, err);
}
double FileAudioSource::seconds() const { return p_->in.fileSeconds(); }
size_t FileAudioSource::read(float* x, size_t frames) { return (size_t)p_->in.read(x, (int)frames); }

// ---- the profile table (docs/KAAL-M.md section 8: base layer, AWGN) ---------------------------------------------------
const std::vector<KaalmProfileInfo>& kaalmProfileInfos() {
    using dect2::kaalm::profileById;
    static const std::vector<KaalmProfileInfo> v = {
        {ProfileId::Layered2x24, "2 x 24 kbit/s music, layered (default)", profileById(ProfileId::Layered2x24).channelHz(), (double)profileById(ProfileId::Layered2x24).baseThresholdDb, "two slots, three layers, pictures"},
        {ProfileId::Strong2x32, "2 x 22 kbit/s music (clearer signal)", profileById(ProfileId::Strong2x32).channelHz(), (double)profileById(ProfileId::Strong2x32).baseThresholdDb, "two slots, three layers, about 16 dB for full quality"},
        {ProfileId::Stereo1x72, "1 x 54 kbit/s stereo", profileById(ProfileId::Stereo1x72).channelHz(), (double)profileById(ProfileId::Stereo1x72).baseThresholdDb, "one slot, about 18 dB for full quality"},
        {ProfileId::Narrow1x32, "1 x 22 kbit/s at 10 kHz", profileById(ProfileId::Narrow1x32).channelHz(), (double)profileById(ProfileId::Narrow1x32).baseThresholdDb, "one slot, narrow channel, about 15 dB for full quality"},
        {ProfileId::Narrow1x16, "1 x 11 kbit/s at 5 kHz", profileById(ProfileId::Narrow1x16).channelHz(), (double)profileById(ProfileId::Narrow1x16).baseThresholdDb, "one slot, very narrow channel, about 15 dB for full quality"},
        {ProfileId::Ssb1x6, "1 x 8 kbit/s data in an SSB channel", profileById(ProfileId::Ssb1x6).channelHz(), 5, "one slot, 2.7 kHz voice channel"},
        {ProfileId::Audio1x12, "Narrow speech, about 4 kHz", profileById(ProfileId::Audio1x12).channelHz(), 4, "9.8 kbit/s, speech and light music"},
        {ProfileId::Audio1x8, "Narrow speech, 2.7 kHz (SSB)", profileById(ProfileId::Audio1x8).channelHz(), 6, "6.8 kbit/s, speech only"},
        {ProfileId::Audio1x6, "Narrow speech, 2 kHz", profileById(ProfileId::Audio1x6).channelHz(), 8, "5.6 kbit/s, speech only"},
        {ProfileId::Audio1x4, "Narrow speech, 1.5 kHz", profileById(ProfileId::Audio1x4).channelHz(), 6, "4 kbit/s, speech only"},
        {ProfileId::Audio1x2, "Narrow speech, 1 kHz", profileById(ProfileId::Audio1x2).channelHz(), 6, "2.8 kbit/s, speech only"},
    };
    return v;
}
namespace {
int variantStations(int id) {
    for (int st = 1; st <= kKaalmMaxUiStations; st++)
        for (dect2::kaalm::ProfileId i : dect2::kaalm::profileList(st)) if ((int)i == id) return st;
    return 0;
}
}  // namespace

bool kaalmIsVariant(int id) { return variantStations(id) > 0; }
int kaalmStationsOf(int id) { const int st = variantStations(id); return st > 0 ? st : 1; }

double kaalmLinkCarriesHz(double linkRateHz) { return kKaalmLinkFill * linkRateHz; }
double kaalmLinkMinRateHz(double widthHz) { return widthHz / kKaalmLinkFill; }
bool kaalmLinkFits(double widthHz, double linkRateHz) { return widthHz <= kaalmLinkCarriesHz(linkRateHz) + 1e-6; }

double kaalmMatchRateHz(double widthHz) {
    static const double usual[] = {48000, 96000, 192000, 384000, 768000, 1000000};
    for (double r : usual) if (kaalmLinkFits(widthHz, r)) return r;
    return usual[5];
}

double kaalmLinkRateFor(bool match, double chosenHz, double widthHz) { return match ? kaalmMatchRateHz(widthHz) : chosenHz; }

std::string kaalmLinkMessage(const dect2::kaalm::BroadcastProfile& p, double linkRateHz) {
    if (kaalmLinkFits(p.widthHz(), linkRateHz)) return "";
    char b[256];
    snprintf(b, sizeof b, "Part of this signal will be cut off at this link rate. Raise the link rate on the SimTX link tab to at least %.0f kHz for the whole signal.",
             std::ceil(kaalmLinkMinRateHz(p.widthHz()) / 1000));
    return b;
}

std::vector<KaalmRow> kaalmRows(int stations, bool strong, double linkRateHz) {
    using namespace dect2::kaalm;
    std::vector<KaalmRow> rows;
    for (ProfileId id : profileList(stations)) {
        const BroadcastProfile& p = profileById(id);
        if ((p.variant == SignalVariant::Strong) != strong) continue;
        KaalmRow r;
        r.id = id; r.kbps = p.netKbps; r.stations = p.slots; r.strong = strong;
        r.ok = true;
        r.widthHz = p.widthHz();
        r.needDb = p.baseThresholdDb;
        if (linkRateHz > 0 && r.ok && !kaalmLinkFits(p.widthHz(), linkRateHz)) {
            char lb[96];
            snprintf(lb, sizeof lb, "needs a link rate of %.0f kHz or more", std::ceil(kaalmLinkMinRateHz(p.widthHz()) / 1000));
            r.linkReason = lb;
        }
        char b[160], need[40];
        if (r.needDb > 0) snprintf(need, sizeof need, "needs about %d dB", r.needDb); else snprintf(need, sizeof need, "needs: not measured yet");
        snprintf(b, sizeof b, "%d kbit/s x %d %s - %.*f kHz - %s", r.kbps, r.stations, r.stations == 1 ? "station" : "stations", r.widthHz >= 9950 ? 0 : 1, r.widthHz / 1000, need);
        r.text = b;
        rows.push_back(r);
    }
    return rows;
}

dect2::kaalm::ProfileId kaalmWithStations(int id, int stations) {
    using namespace dect2::kaalm;
    if (!kaalmIsVariant(id)) return (ProfileId)id;
    const BroadcastProfile& cur = profileById((ProfileId)id);
    const auto& list = profileList(stations);
    for (ProfileId i : list) { const BroadcastProfile& p = profileById(i); if (p.netKbps == cur.netKbps && p.variant == cur.variant) return i; }
    return list.empty() ? (ProfileId)id : list.front();
}

int kaalmMigrateProfile(int legacyProfile) { return (int)dect2::kaalm::migrateProfileId(legacyProfile); }

double kaalmNeedDb(const dect2::kaalm::BroadcastProfile& p) {
    if (p.baseThresholdDb > 0) return p.baseThresholdDb;
    return p.variantProfile ? (p.variant == dect2::kaalm::SignalVariant::Strong ? 14 : 10) : 15;   // the estimate until the table has a measurement
}
const KaalmProfileInfo& kaalmProfileInfo(ProfileId id) {
    for (const auto& i : kaalmProfileInfos()) if (i.id == id) return i;
    const auto& p = dect2::kaalm::profileById(id);
    if (p.variantProfile) {   // a width variant: the row comes from the profile table (width, rate, threshold), made once
        static std::mutex mu;
        static std::vector<std::unique_ptr<KaalmProfileInfo>> made;
        std::lock_guard<std::mutex> l(mu);
        for (const auto& i : made) if (i->id == id) return *i;
        made.emplace_back(new KaalmProfileInfo{id, p.name, p.widthHz(), kaalmNeedDb(p), "width variant"});
        return *made.back();
    }
    return kaalmProfileInfos().front();
}

// ---- WAV writer (16-bit mono, streamed, header patched at the end) -----------------------------------------------------
namespace {
class WavWriter {
public:
    ~WavWriter() { close(); }
    bool open(const std::string& path, int rate, std::string& err) {
        f_ = dect2::saveFopen(path.c_str(), "wb");
        if (!f_) { err = "cannot write " + path; return false; }
        rate_ = rate;
        header();
        return true;
    }
    void write(const float* x, size_t n, float scale) {
        std::vector<int16_t> b(n);
        for (size_t i = 0; i < n; i++) b[i] = (int16_t)std::lrintf(std::max(-1.f, std::min(1.f, x[i] * scale)) * 32767.f);
        fwrite(b.data(), 2, n, f_);
        n_ += n;
    }
    void close() {
        if (!f_) return;
        fseek(f_, 0, SEEK_SET);
        header();
        fclose(f_);
        f_ = nullptr;
    }
private:
    void u32(uint32_t v) { for (int i = 0; i < 4; i++) fputc((int)((v >> (8 * i)) & 255), f_); }
    void u16(uint16_t v) { fputc(v & 255, f_); fputc(v >> 8, f_); }
    void header() {
        fwrite("RIFF", 1, 4, f_); u32(36 + (uint32_t)(n_ * 2)); fwrite("WAVEfmt ", 1, 8, f_);
        u32(16); u16(1); u16(1); u32((uint32_t)rate_); u32((uint32_t)rate_ * 2); u16(2); u16(16);
        fwrite("data", 1, 4, f_); u32((uint32_t)(n_ * 2));
    }
    FILE* f_ = nullptr;
    int rate_ = 48000;
    size_t n_ = 0;
};

// a source's frames as `ch` channels at 48 kHz (linear interpolation when the source runs at another rate)
std::vector<float> pull(IAudioSource& s, size_t frames48, int ch) {
    const int sc = std::max(1, s.channels());
    const double ratio = s.sampleRate() > 0 ? s.sampleRate() / 48000.0 : 1.0;
    const size_t nIn = (size_t)std::ceil(frames48 * ratio) + 2;
    std::vector<float> in(nIn * sc, 0.f);
    s.read(in.data(), nIn);
    std::vector<float> out(frames48 * ch);
    for (size_t t = 0; t < frames48; t++) {
        const double pos = t * ratio;
        const size_t i0 = std::min(nIn - 2, (size_t)pos);
        const float fr = (float)(pos - i0);
        auto at = [&](size_t i, int c) { return in[i * sc + std::min(c, sc - 1)] * (1 - fr) + in[(i + 1) * sc + std::min(c, sc - 1)] * fr; };
        if (ch == 1) {
            float m = 0;
            for (int c = 0; c < sc; c++) m += at(i0, c);
            out[t] = m / sc;
        } else {
            for (int c = 0; c < ch; c++) out[t * ch + c] = at(i0, c);
        }
    }
    return out;
}
}  // namespace

// ---- the link throughput watch ----------------------------------------------------------------------------------------
void LinkThroughputWatch::reset(double rateHz, double nowSec) {
    std::lock_guard<std::mutex> l(mu_);
    rate_ = rateHz; total_ = 0; winStart_ = nowSec; winTotal_ = 0; measured_ = rateHz; slowSince_ = okSince_ = -1; slow_ = false;
}
void LinkThroughputWatch::note(double nowSec, double totalSamples) {
    std::lock_guard<std::mutex> l(mu_);
    total_ = totalSamples;
    evaluate(nowSec);
}
LinkThroughputWatch::State LinkThroughputWatch::state(double nowSec) {
    std::lock_guard<std::mutex> l(mu_);
    evaluate(nowSec);
    return {slow_, measured_, rate_};
}
void LinkThroughputWatch::evaluate(double nowSec) {
    if (rate_ <= 0 || nowSec - winStart_ < kWindowSec) return;
    const double window = (total_ - winTotal_) / (nowSec - winStart_);
    const double from = winStart_, fromTotal = winTotal_;
    winStart_ = nowSec; winTotal_ = total_;
    if (window < kShare * rate_) {
        okSince_ = -1;
        if (slowSince_ < 0) { slowSince_ = from; slowTotal_ = fromTotal; }
        measured_ = (total_ - slowTotal_) / (nowSec - slowSince_);   // the average of the slow stretch: one window of a slow link can hold no whole block at all
        if (nowSec - slowSince_ >= kSlowSec - 0.05) slow_ = true;
    } else {
        measured_ = window;
        slowSince_ = -1;
        if (slow_) {
            if (okSince_ < 0) okSince_ = from;
            if (nowSec - okSince_ >= kClearSec - 0.05) { slow_ = false; okSince_ = -1; }
        }
    }
}
std::string kaalmSlowLinkMessage(double measuredHz, double rateHz) {
    char b[256];
    snprintf(b, sizeof b, "SimTX is taking the signal slower than it is sent (about %.0f of %.0f samples per second). Check the SimTX connection or lower the link rate.", measuredHz, rateHz);
    return b;
}

namespace {
double steadySec() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
}
LinkThroughputWatch::State KaalmTxController::linkThroughput() { return watch_.state(steadySec()); }

// ---- the controller ----------------------------------------------------------------------------------------------------
std::string KaalmTxController::status() const { std::lock_guard<std::mutex> l(mu_); return status_; }
std::string KaalmTxController::lastError() const { std::lock_guard<std::mutex> l(mu_); return err_; }

void KaalmTxController::setPictures(const std::vector<std::vector<uint8_t>>& jpegs) {
    std::vector<dect2::kaalm::Picture> p;
    for (size_t i = 0; i < jpegs.size() && i < 64; i++) {
        dect2::kaalm::Picture pic;
        pic.id = (uint16_t)(i + 1);
        pic.data = jpegs[i];
        p.push_back(std::move(pic));
    }
    std::lock_guard<std::mutex> l(mu_);
    pics_ = std::move(p);
}

void KaalmTxController::fail(const std::string& why) {
    { std::lock_guard<std::mutex> l(mu_); err_ = why; status_ = why; }
    stopReq_ = true;
    cv_.notify_all();
}

void KaalmTxController::stopAsync() {
    if (!running()) return;
    stopReq_ = true;
    setStatus("stopping");
    cv_.notify_all();
}

void KaalmTxController::setSlotGuide(int slot, const dect2::kaalm::GuideSchedule& g) {
    if (slot < 0 || slot > 7) return;
    std::lock_guard<std::mutex> l(mu_);
    guide_[slot] = g;
}

bool KaalmTxController::start(const KaalmTxConfig& c, std::string& err) {
    if (running_) { err = "already sending"; return false; }
    if (prodAlive_) { err = "the last broadcast is still ending, try again in a moment"; return false; }
    stop();
    const auto& p = dect2::kaalm::profileById(c.profile);
    bool any = false;
    for (int i = 0; i < p.slots && i < 8; i++) any = any || (c.slot[i].source && (i == 0 || c.slotB));
    if (!any) { err = "choose an audio file for slot A"; return false; }
    if (c.toWav && c.wavPath.empty()) { err = "choose where to save the WAV file"; return false; }
    if (c.toWav && c.seconds <= 0) { err = "a WAV file needs a length in seconds"; return false; }
    // the generator runs at the profile's own OFDM rate (48 / 96 / 192 kHz) and the output is resampled to the link rate: a link that is too
    // narrow cuts the signal's edges (the panel says so) but never stops Start
    const double genRate = (double)p.sampleRate;
    const double linkRate = c.toWav ? genRate : (c.sinkFactory ? c.sampleRateHz : dect2::txListenerRate(c.sampleRateHz, genRate));
    stopReq_ = false; prodDone_ = false; running_ = true; prodAlive_ = true; maxGapMs_ = 0;
    carouselSf_ = startSf_.load(); underruns_ = 0; sentSamples_ = 0; cpu_ = 0; produced_ = 0; peak_ = 0;
    occupiedHz_ = p.widthHz();
    rate_ = linkRate;
    { std::lock_guard<std::mutex> l(mu_); queue_.clear(); err_.clear(); status_ = c.toWav ? "preparing" : "connecting"; }
    prod_ = std::thread([this, c] { produce(c); });
    cons_ = std::thread([this, c] { consume(c); });
    return true;
}

void KaalmTxController::stop() {
    stopReq_ = true;
    cv_.notify_all();
    if (prod_.joinable()) prod_.join();
    if (cons_.joinable()) cons_.join();
}

void KaalmTxController::produce(KaalmTxConfig c) {
    raiseThreadPriority();
    try {
        // the resample to the link rate, the level and the clip are done here, never on the sender's thread: the sender only copies
        dect2::RationalResampler rs;
        const double linkRate = rate_.load();
        if (!c.toWav && linkRate != (double)dect2::kaalm::profileById(c.profile).sampleRate && !rs.configure((double)dect2::kaalm::profileById(c.profile).sampleRate, linkRate)) {
            fail("this sample rate cannot be made");
            prodDone_ = true; prodAlive_ = false; cv_.notify_all();
            return;
        }
        std::vector<dect2::cf32> resampled;
        const auto& prof = dect2::kaalm::profileById(c.profile);
        const size_t sfFrames = (size_t)std::llround(prof.superframeSeconds() * 48000);
        const size_t frames = sfFrames * (size_t)std::max(1, c.segmentSuperframes);
        const int ch = prof.variantProfile ? (prof.stereo ? 2 : 1) : (c.profile == ProfileId::Stereo1x72 ? 2 : 1);   // the old ids keep their layout
        double elapsed = 0;
        const uint32_t utc0 = (uint32_t)std::time(nullptr);
        while (!stopReq_ && (c.seconds <= 0 || elapsed < c.seconds)) {
            {   // room for two more (the sender holds the one it plays): a slow render has two segments (4.8 s) to catch up before a gap
                std::unique_lock<std::mutex> l(mu_);
                cv_.wait(l, [&] { return stopReq_.load() || queue_.size() < 2; });
                if (stopReq_) break;
            }
            if (c.beforeSegment) c.beforeSegment(elapsed);
            dect2::kaalm::Generator g;
            g.setProfile(c.profile);
            for (int i = 0; i < prof.slots && i < 8; i++) {
                dect2::kaalm::SlotInput in;
                in.channels = ch;
                in.callsign = c.slot[i].callsign;
                if (c.slot[i].source && (i == 0 || c.slotB)) in.pcm = pull(*c.slot[i].source, frames, ch);
                else in.pcm.assign(frames * ch, 0.f);
                in.name = c.slot[i].nameFn ? c.slot[i].nameFn() : c.slot[i].name;   // after the pull: the track that fills the segment
                g.setSlot(i, in);
            }
            dect2::kaalm::StationMetadata meta = c.meta;
            if (c.nowPlayingFn) meta.nowPlaying = c.nowPlayingFn();
            g.setMetadata(meta);
            for (int i = 0; i < prof.slots && i < 8; i++) {   // each slot's control stream carries that slot's own station name, callsign and now-playing text
                dect2::kaalm::StationMetadata m = meta;
                if (!c.slot[i].name.empty()) m.stationName = c.slot[i].name;
                if (!c.slot[i].callsign.empty()) m.callsign = c.slot[i].callsign;
                if (c.slot[i].nowPlayingFn) m.nowPlaying = c.slot[i].nowPlayingFn();
                g.setSlotMetadata(i, m);
            }
            if (c.sendGuide) {
                for (int i = 0; i < prof.slots; i++) {
                    dect2::kaalm::GuideSchedule gs;
                    if (c.slot[i].guideFn && c.slot[i].source && (i == 0 || c.slotB)) gs = c.slot[i].guideFn();
                    else { std::lock_guard<std::mutex> l(mu_); gs = guide_[i]; }
                    if (!gs.tracks.empty()) g.setSlotGuide(i, gs);
                }
            }
            // the carousels and the UTC clock continue over the segments: every segment is a new generator that starts at the run's superframe count
            g.setCarouselPosition(carouselSf_.load());
            g.setUtcStart(utc0);
            const uint64_t segSf = (uint64_t)g.superframes();
            { std::lock_guard<std::mutex> l(mu_); g.setPictures(pics_); }
            Segment seg;
            const auto t0 = std::chrono::steady_clock::now();
            if (c.toWav) seg.real = g.render();
            else seg.iq = g.renderBaseband();
            const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            const size_t n = c.toWav ? seg.real.size() : seg.iq.size();
            const double sec = (double)n / (double)prof.sampleRate;
            const double load = sec > 0 ? wall / sec : 0;
            cpu_ = cpu_.load() > 0 ? 0.7 * cpu_.load() + 0.3 * load : load;
            if (!c.toWav) {
                std::vector<dect2::cf32>* v = &seg.iq;
                if (!rs.passthrough()) { resampled.clear(); rs.process(seg.iq.data(), seg.iq.size(), resampled); seg.iq.swap(resampled); }
                for (auto& x : *v) {
                    x *= c.level;
                    x = dect2::cf32(std::max(-1.f, std::min(1.f, x.real())), std::max(-1.f, std::min(1.f, x.imag())));   // saturate, never wrap
                }
            }
            elapsed += sec;
            produced_ = elapsed;
            carouselSf_ += segSf;
            {
                std::lock_guard<std::mutex> l(mu_);
                queue_.push_back(std::move(seg));
            }
            cv_.notify_all();
        }
    } catch (const std::exception& e) {
        fail(std::string("the music encoder stopped: ") + e.what());
    }
    prodDone_ = true;
    prodAlive_ = false;
    cv_.notify_all();
}

void KaalmTxController::consume(KaalmTxConfig c) {
    raiseThreadPriority();
    std::unique_ptr<dect2::TxSink> sink;
    WavWriter wav;
    std::string err;
    const double rate = rate_.load();
    const double genRate = (double)dect2::kaalm::profileById(c.profile).sampleRate;
    bool realtime = false;
    if (c.toWav) {
        if (!wav.open(c.wavPath, (int)genRate, err)) { fail(err); running_ = false; return; }
        setStatus("writing " + c.wavPath);
    } else {
        c.net.cancel = &stopReq_;   // a write that waits on a stalled link ends when Stop is pressed
        sink = c.sinkFactory ? c.sinkFactory() : dect2::makeNetTxSink(c.net);
        dect2::TxTune tune;
        tune.sampleRate = rate;
        if (!sink->open(tune, err)) { fail(err); running_ = false; return; }
        realtime = sink->realtime();
        setStatus("sending at " + std::to_string((long)rate) + " Hz");
    }
    const size_t limit = c.seconds > 0 ? (size_t)std::llround(c.seconds * rate) : (size_t)-1;
    size_t sent = 0;
    std::vector<dect2::cf32> block;
    const size_t B = 4096;
    if (realtime) {   // do not send the first sample before the buffer is full (two finished segments): a late start costs nothing, a gap on the air does
        setStatus("buffering");
        std::unique_lock<std::mutex> l(mu_);
        cv_.wait(l, [&] { return stopReq_.load() || queue_.size() >= 2 || prodDone_.load(); });
        l.unlock();
        if (!stopReq_) setStatus("sending at " + std::to_string((long)rate) + " Hz");
    }
    double written = 0;   // samples the sink has taken (silence blocks too): the link's throughput is this per wall second
    watch_.reset(rate, steadySec());
    auto lastWrite = std::chrono::steady_clock::time_point{};
    auto noteWrite = [&] {   // the gap between two sink writes: the number that shows on the spectrum when it is long
        const auto now = std::chrono::steady_clock::now();
        if (lastWrite.time_since_epoch().count() != 0) {
            const double ms = std::chrono::duration<double, std::milli>(now - lastWrite).count();
            if (ms > maxGapMs_.load()) maxGapMs_ = ms;
        }
        lastWrite = now;
    };
    const auto dbgT0 = std::chrono::steady_clock::now();
    auto wallNow = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - dbgT0).count(); };
    size_t qLeft = 0;
    bool inUnderrun = true;   // the wait for the first segment is the start-up, not an underrun
    const bool dbg = getenv("KAAL_TX_DEBUG") && getenv("KAAL_TX_DEBUG")[0] == '1';
    dect2::cf32 prev(0, 0);   // last sample sent: the step to the next one is the click meter
    float maxStep = 0;
    while (!stopReq_ && sent < limit) {
        Segment seg;
        bool have = false;
        {
            std::unique_lock<std::mutex> l(mu_);
            if (queue_.empty() && realtime && !prodDone_) {
                // the sink is paced by its clock: do not wait, keep it fed with silence and count the gap once
                if (!inUnderrun) {
                    underruns_++; inUnderrun = true;
                    if (dbg) fprintf(stderr, "[kaal-tx] underrun %llu at %.2f s sent\n", (unsigned long long)underruns_.load(), (double)sent / rate);
                }
            } else {
                cv_.wait(l, [&] { return stopReq_.load() || !queue_.empty() || prodDone_.load(); });
            }
            if (!queue_.empty()) { seg = std::move(queue_.front()); queue_.erase(queue_.begin()); have = true; inUnderrun = false; }
            qLeft = queue_.size();
        }
        cv_.notify_all();
        if (stopReq_) break;
        if (!have) {
            if (prodDone_) break;
            if (realtime) {   // silence for one block
                if (dbg) fprintf(stderr, "[kaal-tx] %.3f s ZERO-FILLED block (queue empty) at %.2f s sent\n", wallNow(), (double)sent / rate);
                block.assign(B, dect2::cf32(0, 0));
                noteWrite();
                if (!sink->write(block.data(), block.size(), err)) { if (!stopReq_) fail(err); break; }
                sentSamples_ = sentSamples_.load() + (double)B;
                written += (double)B; watch_.note(steadySec(), written);
            }
            continue;
        }
        if (c.toWav) {
            const size_t n = std::min(seg.real.size(), limit - sent);
            wav.write(seg.real.data(), n, c.level);
            float pk = 0;
            for (size_t i = 0; i < n; i++) pk = std::max(pk, std::fabs(seg.real[i] * c.level));
            peak_ = pk;
            sent += n;
            sentSamples_ = (double)sent;
            continue;
        }
        // the segment is finished (link rate, level, clip): copy it to the sink in blocks, nothing else
        if (dbg) { size_t z = 0; for (const auto& v : seg.iq) { if (v.real() == 0.f && v.imag() == 0.f) z++; else break; } fprintf(stderr, "[kaal-tx] %.3f s segment join at %.2f s sent, %zu samples, queue left %zu, %zu leading zeros\n", wallNow(), (double)sent / rate, seg.iq.size(), qLeft, z); }
        const std::vector<dect2::cf32>& src = seg.iq;
        for (size_t o = 0; o < src.size() && !stopReq_ && sent < limit; o += B) {
            const size_t n = std::min({B, src.size() - o, limit - sent});
            const dect2::cf32* b = src.data() + o;
            float pk = 0;
            for (size_t i = 0; i < n; i++) {
                pk = std::max(pk, std::max(std::fabs(b[i].real()), std::fabs(b[i].imag())));
                if (dbg) { maxStep = std::max(maxStep, std::abs(b[i] - prev)); prev = b[i]; }
            }
            peak_ = pk;
            noteWrite();
            const auto tw = std::chrono::steady_clock::now();
            if (!sink->write(b, n, err)) { if (!stopReq_) fail(err); break; }
            if (dbg) {   // a write takes its own pace time (n / rate); report the excess
                const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tw).count();
                const double own = 1000.0 * (double)n / rate;
                if (took > own + 20) fprintf(stderr, "[kaal-tx] %.3f s slow write: %.1f ms (own pace %.1f ms) at %.2f s sent\n", wallNow(), took, own, (double)sent / rate);
            }
            sent += n;
            sentSamples_ = (double)sent;
            written += (double)n; watch_.note(steadySec(), written);
        }
    }
    if (dbg) fprintf(stderr, "[kaal-tx] %.1f s sent, %llu underruns, largest sample-to-sample step %.4f, longest gap between writes %.1f ms\n", (double)sent / rate, (unsigned long long)underruns_.load(), maxStep, maxGapMs_.load());
    if (sink) sink->close();
    wav.close();
    stopReq_ = true;   // the producer ends too
    cv_.notify_all();
    peak_ = 0;
    if (lastError().empty()) setStatus("stopped");
    running_ = false;
}

}  // namespace kaalapp
