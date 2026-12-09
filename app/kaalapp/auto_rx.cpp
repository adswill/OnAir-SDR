// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "auto_rx.h"
#include "width_detect.h"
#include <atomic>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace kaalapp {

using dect2::kaalm::ProfileId;

namespace {
// The thresholds come from the measured profile table (BroadcastProfile::baseThresholdDb / fullThresholdDb).
std::string qualityText(const KaalmRxView& k) {
    const int base = k.baseNeedDb, full = k.fullNeedDb;
    if (k.speech && k.audioLayersOk > 0) return "Speech";
    char b[96];
    if (k.audioLayersOk >= k.audioLayersTotal && k.audioLayersTotal > 0) return "Full quality";
    if (k.audioLayersOk <= 0) {
        if (base) std::snprintf(b, sizeof b, "Needs about %d dB, you have %.0f dB", base, (double)k.snrDb); else return "Signal too weak for this quality";
        return b;
    }
    const char* head = k.audioLayersOk <= 1 ? "Mono" : "Stereo";
    if (full) { std::snprintf(b, sizeof b, "%s, full quality needs %d dB", head, full); return b; }
    return head;
}
constexpr double kHoldLost = 3.0;      // the shown receiver may be unlocked this long before the view says "Searching"
constexpr double kNeedLocked = 0.0;    // picked on the first CRC-good superframe (the receiver reports locked only after one); the hysteresis is for switching away
constexpr double kBetterFor = 3.0;     // another receiver must be clearly better for this long to take over
constexpr float kBetterDb = 3.f;
constexpr double kSteadyFor = 2.0;     // the picked receiver has been locked this long without a break: the others stop being fed
constexpr double kProbePeriod = 10.0;  // ... except for a probe window once in this many seconds of stream,
constexpr double kProbeLen = 4.0;      // this long (a superframe is 2.4 s: a better receiver needs one whole frame to lock, then kBetterFor)
const ProfileId kLegacy[] = {ProfileId::Layered2x24, ProfileId::Strong2x32, ProfileId::Stereo1x72, ProfileId::Narrow1x32, ProfileId::Narrow1x16,
                             ProfileId::Audio1x12, ProfileId::Audio1x8, ProfileId::Audio1x6, ProfileId::Audio1x4, ProfileId::Audio1x2};
constexpr double kDropAfter = 30.0;    // a width-variant receiver that is not a candidate any more and sees no lock is released after this long
constexpr double kWideAfter = 6.0;     // no receiver picked this long: every variant within [0.5x, 2x] of the measured width gets a receiver (at most kWideMax)
constexpr int kWideMax = 10;
constexpr double kRotateAfter = 10.0;  // ... and after this long every variant is tried in turn, a few at a time
constexpr int kRotateGroup = 3;
constexpr double kRotateSlot = 5.0;
constexpr double kFreezeAfter = 5.0;   // the shown receiver has held its lock this long: the variant receivers are not needed
}  // namespace

// Runs the voice decoder's feed() on its own thread in async mode (its frequency sweep takes ~100 ms): the blocks are queued in order, flush() waits for them.
struct VoiceWorker {
    std::mutex m;
    std::condition_variable cv, idle;
    std::deque<std::vector<dect2::cf32>> q;
    size_t queued = 0, cap = 0;
    bool busy = false, stop = false;
    std::thread th;
    void start(dect2::KaalDecoder* d, size_t capSamples) {
        cap = capSamples;
        th = std::thread([this, d] {
            for (;;) {
                std::vector<dect2::cf32> b;
                {
                    std::unique_lock<std::mutex> lk(m);
                    busy = false; idle.notify_all();
                    cv.wait(lk, [&] { return stop || !q.empty(); });
                    if (q.empty()) return;
                    b = std::move(q.front()); q.pop_front(); queued -= b.size(); busy = true;
                }
                d->feed(b.data(), b.size());
            }
        });
    }
    void push(const dect2::cf32* iq, size_t n) {
        { std::lock_guard<std::mutex> lk(m); q.emplace_back(iq, iq + n); queued += n; while (queued > cap && q.size() > 1) { queued -= q.front().size(); q.pop_front(); } }
        cv.notify_one();
    }
    void flush() { if (!th.joinable()) return; std::unique_lock<std::mutex> lk(m); idle.wait(lk, [&] { return q.empty() && !busy; }); }
    void join() { if (!th.joinable()) return; { std::lock_guard<std::mutex> lk(m); stop = true; } cv.notify_all(); th.join(); }
    ~VoiceWorker() { join(); }
};

// The music receivers: the ten old profiles run all the time (unchanged); the width variants get a receiver only while the detector names them
// as candidates (cyclic-prefix peak at their sample-rate class plus a matching occupied width), so 26 variants never run in parallel.
struct AutoReceiver::Impl {
    mutable std::mutex mu;
    VoiceWorker vw;
    bool async = false, asyncWanted = false;
    std::unique_ptr<dect2::KaalDecoder> voice;
    struct Music { ProfileId id; bool variant = false; std::unique_ptr<KaalmRx> rx; double idleFor = 0; bool hold = false; };
    std::vector<Music> music;               // legacy first, then every width variant (receiver null while not a candidate)
    std::vector<double> lockedFor;          // index 0 = voice, 1.. = music
    WidthDetector det;
    uint64_t seenSeq = 0;
    dect2::KaalDecoderStatus voiceSt;
    double searchFor = 0;                   // stream seconds with no receiver picked
    double inRate = 250000, lostFor = 0, betterFor = 0, streamSec = 0;
    int active = -1, betterIdx = -1, slot = 0;    // 0 = voice, 1.. = music
    float volume = 0.8f;
    bool muted = false, silent = false, rec = false;
    std::atomic<int> activeA{-1};   // active, readable from the voice decoder's thread
    std::string recDir;
    std::function<void(const int16_t*, size_t)> tap;
    std::function<void(const int16_t*, size_t, int)> ratedTap;
    mutable std::mutex vmu;   // guards snap only, held for a pointer copy: the window thread never waits on mu (feed() holds it while it asks the receivers)
    std::shared_ptr<const AutoView> snap = std::make_shared<const AutoView>();

    Impl() {
        voice = dect2::makeKaalVoiceDecoder();
        for (ProfileId id : kLegacy) { Music m; m.id = id; m.rx = std::make_unique<KaalmRx>(id); music.push_back(std::move(m)); }
        for (int st = 1; st <= dect2::kaalm::kMaxVariantStations; st++)
            for (ProfileId id : dect2::kaalm::profileList(st)) { Music m; m.id = id; m.variant = true; music.push_back(std::move(m)); }
        lockedFor.assign(music.size() + 1, 0.0);
        det.configure(inRate);
        applyAudio();
    }
    int variantIndex(ProfileId id) const {
        for (size_t i = 0; i < music.size(); i++) if (music[i].variant && music[i].id == id) return (int)i;
        return -1;
    }
    int variantReceivers() const {
        int n = 0;
        for (const auto& m : music) if (m.variant && m.rx) n++;
        return n;
    }
    void applyAudio() {
        activeA = active;
        voice->setSilent(silent || active != 0); voice->setVolume(volume); voice->setMuted(muted);
        for (size_t i = 0; i < music.size(); i++) {
            if (!music[i].rx) continue;
            const int a = (int)i + 1;
            music[i].rx->setSilent(silent); music[i].rx->setActive(active == a); music[i].rx->setVolume(volume); music[i].rx->setMuted(muted);
            music[i].rx->setRecordDir(recDir); music[i].rx->setRecording(rec && active == a);
            music[i].rx->setPlaySlot(slot);
        }
    }
    void start(size_t i) {
        Music& m = music[i];
        if (m.rx) return;
        m.rx = std::make_unique<KaalmRx>(m.id);
        m.rx->configure(inRate);
        if (ratedTap) { auto cb = ratedTap; m.rx->setAudioTap([cb](const int16_t* p, size_t n) { cb(p, n, 48000); }); }
        else if (tap) m.rx->setAudioTap(tap);
        m.idleFor = 0;
        applyAudio();
    }
    void release(size_t i) {
        music[i].rx.reset();
        lockedFor[i + 1] = 0;
    }
    // Starts the receivers the detector names, releases the ones nobody asks for any more.
    void updateVariants(double dt) {
        const bool frozen = active > 0 && lostFor <= 0 && lockedFor[(size_t)active] >= kFreezeAfter;
        searchFor = active < 0 ? searchFor + dt : 0;
        std::vector<char> want(music.size(), 0);   // receivers a long search asks for besides the detector's candidates
        if (!frozen && searchFor > kWideAfter) {
            const double w = det.result().widthHz;
            if (w > 0) {
                std::vector<std::pair<double, size_t>> near;
                for (size_t i = 0; i < music.size(); i++) {
                    if (!music[i].variant) continue;
                    const double pw = dect2::kaalm::profileById(music[i].id).widthHz();
                    if (pw >= 0.5 * w && pw <= 2.0 * w) near.push_back({std::fabs(pw - w), i});
                }
                std::sort(near.begin(), near.end());
                for (size_t k = 0; k < near.size() && k < (size_t)kWideMax; k++) want[near[k].second] = 1;
            }
            if (searchFor > kRotateAfter) {
                std::vector<size_t> all;
                for (size_t i = 0; i < music.size(); i++) if (music[i].variant) all.push_back(i);
                const size_t groups = (all.size() + kRotateGroup - 1) / kRotateGroup;
                const size_t g = groups ? (size_t)((searchFor - kRotateAfter) / kRotateSlot) % groups : 0;
                for (size_t k = g * kRotateGroup; k < all.size() && k < (g + 1) * kRotateGroup; k++) want[all[k]] = 1;
            }
            for (size_t i = 0; i < music.size(); i++)
                if (want[i] && !music[i].rx) { start(i); music[i].hold = true; }
        }
        const WidthResult& r = det.result();
        if (r.seq != seenSeq) {
            seenSeq = r.seq;
            if (!frozen)
                for (ProfileId id : r.candidates) {
                    const int i = variantIndex(id);
                    if (i < 0) continue;
                    if (!music[(size_t)i].rx) start((size_t)i);
                    music[(size_t)i].idleFor = 0; music[(size_t)i].hold = false;
                }
        }
        for (size_t i = 0; i < music.size(); i++) {
            Music& m = music[i];
            if (!m.variant || !m.rx) continue;
            if (active == (int)i + 1) { m.idleFor = 0; m.hold = false; continue; }
            if (m.hold && !want[i]) { release(i); m.hold = false; continue; }   // a long-search receiver goes when its turn is over
            if (frozen) { release(i); continue; }
            float snr = 0;
            if (m.rx->lockInfo(snr)) m.idleFor = 0; else m.idleFor += dt;
            if (m.idleFor > kDropAfter) release(i);
        }
    }
};

AutoReceiver::AutoReceiver() : p_(new Impl) {}
AutoReceiver::~AutoReceiver() = default;

int AutoReceiver::choose(int active, const std::vector<Cand>& c, double lostFor, double& betterFor, int& betterIdx, double dt) {
    int best = -1;
    for (size_t i = 0; i < c.size(); i++)
        if (c[i].locked && c[i].lockedFor >= kNeedLocked && (best < 0 || c[i].snr > c[(size_t)best].snr)) best = (int)i;
    if (active < 0) { betterFor = 0; betterIdx = -1; return best; }
    if (lostFor > kHoldLost) { betterFor = 0; betterIdx = -1; return best; }
    if (best >= 0 && best != active && (!c[(size_t)active].locked || c[(size_t)best].snr > c[(size_t)active].snr + kBetterDb)) {
        betterFor = betterIdx == best ? betterFor + dt : dt; betterIdx = best;
        if (betterFor >= kBetterFor) { betterFor = 0; betterIdx = -1; return best; }
    } else { betterFor = 0; betterIdx = -1; }
    return active;
}

void AutoReceiver::configure(double r) {
    Impl& m = *p_;
    m.vw.flush();
    std::lock_guard<std::mutex> lk(m.mu);
    m.inRate = r;
    m.voice->reset(); m.voice->configure(r);
    for (auto& k : m.music) if (k.rx) k.rx->configure(r);
    m.det.configure(r);
}
void AutoReceiver::reset() {
    Impl& m = *p_;
    m.vw.flush();
    std::lock_guard<std::mutex> lk(m.mu);
    m.voice->reset();
    for (size_t i = 0; i < m.music.size(); i++) {
        if (m.music[i].variant) m.release(i); else m.music[i].rx->reset();
    }
    m.det.reset();
    m.active = -1; m.lostFor = 0; m.betterFor = 0; m.betterIdx = -1; m.searchFor = 0;
    for (double& d : m.lockedFor) d = 0;
}

void AutoReceiver::feed(const dect2::cf32* iq, size_t n) {
    Impl& m = *p_;
    // Steady state: the picked receiver is locked and the stream carries one signal, so the others (an OFDM acquisition search each, and the voice
    // decoder's sweep) only burn CPU. They are fed again in a short probe window every kProbePeriod, and at once when the lock is lost or the radio retunes.
    bool steady;
    int act;
    {
        std::lock_guard<std::mutex> lk(m.mu);
        act = m.active;
        steady = act >= 0 && m.lostFor == 0 && m.lockedFor[(size_t)act] >= kSteadyFor && std::fmod(m.streamSec, kProbePeriod) >= kProbeLen;
    }
    if (!steady || act == 0) { if (m.async) m.vw.push(iq, n); else m.voice->feed(iq, n); }
    m.det.feed(iq, n);
    for (size_t i = 0; i < m.music.size(); i++)
        if (m.music[i].rx && (!steady || act == (int)i + 1)) m.music[i].rx->feed(iq, n);
    std::lock_guard<std::mutex> lk(m.mu);
    const double dt = (double)n / m.inRate;
    m.streamSec += dt;
    if (steady) {   // only the picked receiver ran: its lock time and the view still advance, the switching rule has nothing new to compare
        dect2::KaalDecoderStatus vs;
        if (act == 0 && m.voice->status(vs)) m.voiceSt = vs;
        float s = 0;
        const bool locked = act == 0 ? m.voiceSt.state == 2 : m.music[(size_t)act - 1].rx->lockInfo(s);
        m.lockedFor[(size_t)act] = locked ? m.lockedFor[(size_t)act] + dt : 0;
        m.lostFor = locked ? 0 : m.lostFor + dt;
    }
    if (!steady) {
        dect2::KaalDecoderStatus vs;
        if (m.voice->status(vs)) m.voiceSt = vs;
        std::vector<Cand> c(m.music.size() + 1);
        c[0].locked = m.voiceSt.state == 2; c[0].snr = m.voiceSt.snrDb;
        for (size_t i = 0; i < m.music.size(); i++) { float s = 0; c[i + 1].locked = m.music[i].rx && m.music[i].rx->lockInfo(s); c[i + 1].snr = s; }
        for (size_t i = 0; i < c.size(); i++) { m.lockedFor[i] = c[i].locked ? m.lockedFor[i] + dt : 0; c[i].lockedFor = m.lockedFor[i]; }
        m.lostFor = m.active >= 0 && !c[(size_t)m.active].locked ? m.lostFor + dt : 0;
        const int pick = choose(m.active, c, m.lostFor, m.betterFor, m.betterIdx, dt);
        if (pick != m.active) { m.active = pick; m.lostFor = 0; m.applyAudio(); }
    }
    m.updateVariants(dt);
    AutoView v;
    if (m.active > 0 && m.lostFor <= kHoldLost) {
        const KaalmRxView k = m.music[(size_t)m.active - 1].rx->view();
        v.kind = AutoKind::Music; v.profileText = k.profileText; v.stationName = k.stationName; v.callsign = k.callsign;
        v.nowPlaying = k.nowPlaying; v.bio = k.bio; v.country = k.country; v.language = k.language;
        v.quality = qualityText(k);
        v.snrDb = k.snrDb; v.concealed = k.groupsConcealed; v.bandwidthHz = k.bandwidthHz; v.needDb = k.needDb; v.level = k.level;
        v.selected = k.selected;
        if (k.slots > 1) for (int i = 0; i < k.slots; i++) {
            const KaalmSlotView& sv = k.slotInfo[(size_t)i];
            AutoStationTab t;
            t.name = sv.name; t.live = sv.controlOk;
            t.callsign = sv.callsign; t.nowPlaying = sv.nowPlaying; t.bio = sv.bio; t.guide = sv.guide;
            if (!sv.stationName.empty()) t.name = sv.stationName;
            v.stations.push_back(std::move(t));
        }
        v.guide = k.guide;
        v.pictures = k.pictures; v.pictureSeq = k.pictureSeq + (uint64_t)m.active * 1000000ull;
        v.recording = k.recording; v.recordPath = k.recordPath;
    } else if (m.active == 0 && m.lostFor <= kHoldLost) {
        v.kind = AutoKind::VoiceData; v.profileText = m.voiceSt.summary; v.callsign = m.voiceSt.callsign; v.stationName = m.voiceSt.callsign;
        v.nowPlaying = m.voiceSt.text; v.quality = "Voice and data"; v.snrDb = m.voiceSt.snrDb; v.bandwidthHz = 10000;
    }
    if (v.kind == AutoKind::Searching) {
        int cand = 0;
        float best = 0;
        for (size_t i = 0; i < m.music.size(); i++) {
            if (!m.music[i].rx) continue;
            const KaalmRxView k = m.music[i].rx->view();
            if (k.syncing) { cand++; best = std::max(best, k.snrDb); }
        }
        char t[96];
        std::snprintf(t, sizeof t, "Sync candidates: %d, best SNR seen: %.0f dB", cand, (double)best);
        v.searchNote = t;
        bool sync = false;
        for (size_t i = 0; i < m.music.size(); i++) sync = sync || (m.music[i].rx && m.music[i].rx->streamLocked());
        v.status = sync ? "Found signal, syncing..." : "Searching...";
        if (!sync && m.det.result().fillsSpan && m.det.result().candidates.empty()) {
            char w[128];
            std::snprintf(w, sizeof w, "This signal is wider than this radio can show (%.0f kHz). Use a wider radio to receive all of it.", m.inRate / 1000.0);
            v.status = w;
        }
    } else if (v.kind == AutoKind::Music && m.music[(size_t)m.active - 1].rx->lastAudibleSec() < 0) v.status = "Locked, buffering...";
    v.detectedWidthHz = m.det.result().widthHz;
    v.signal = v.kind == AutoKind::Searching ? 0.f : std::max(0.f, std::min(1.f, v.snrDb / 30.f));
    auto sp = std::make_shared<const AutoView>(std::move(v));
    std::lock_guard<std::mutex> vl(m.vmu);
    m.snap = std::move(sp);
}

bool AutoReceiver::status(dect2::KaalDecoderStatus& o) {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    o = dect2::KaalDecoderStatus();
    if (m.active == 0) { o = m.voiceSt; return true; }
    if (m.active > 0) { m.music[(size_t)m.active - 1].rx->status(o); return true; }
    o.state = 1;
    return true;
}
std::vector<dect2::KaalSlotInfo> AutoReceiver::slots() const {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    if (m.active == 0) return m.voice->slots();
    if (m.active > 0) return m.music[(size_t)m.active - 1].rx->slots();
    return {};
}
int AutoReceiver::slotCount() const { return (int)slots().size(); }
void AutoReceiver::setPlaySlot(int s) { std::lock_guard<std::mutex> lk(p_->mu); p_->slot = std::max(0, s); p_->voice->setPlaySlot(s); p_->applyAudio(); }
void AutoReceiver::setVolume(float v) { std::lock_guard<std::mutex> lk(p_->mu); p_->volume = v; p_->applyAudio(); }
void AutoReceiver::setMuted(bool mu) { std::lock_guard<std::mutex> lk(p_->mu); p_->muted = mu; p_->applyAudio(); }
void AutoReceiver::setSilent(bool s) { std::lock_guard<std::mutex> lk(p_->mu); p_->silent = s; p_->applyAudio(); }
void AutoReceiver::setAudioTap(std::function<void(const int16_t*, size_t)> cb) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->voice->setAudioTap(cb);
    p_->tap = cb;
    for (auto& k : p_->music) if (k.rx) k.rx->setAudioTap(cb);
}
void AutoReceiver::setRatedTap(std::function<void(const int16_t*, size_t, int)> cb) {
    Impl* m = p_.get();
    std::lock_guard<std::mutex> lk(m->mu);
    m->voice->setAudioTap([m, cb](const int16_t* p, size_t n) { if (m->activeA.load() == 0) cb(p, n, 16000); });   // the voice decoder talks all the time
    m->ratedTap = cb;
    for (auto& k : m->music) if (k.rx) k.rx->setAudioTap([cb](const int16_t* p, size_t n) { cb(p, n, 48000); });
}
void AutoReceiver::setRecordDir(const std::string& d) { std::lock_guard<std::mutex> lk(p_->mu); p_->recDir = d; p_->applyAudio(); }
void AutoReceiver::setRecording(bool on) { std::lock_guard<std::mutex> lk(p_->mu); p_->rec = on; p_->applyAudio(); }
double AutoReceiver::firstAudioSec() const {
    double r = -1;
    for (auto& k : p_->music) if (k.rx) { const double t = k.rx->firstAudioSec(); if (t >= 0 && (r < 0 || t < r)) r = t; }
    return r;
}
double AutoReceiver::lastAudibleSec() const {
    double r = -1;
    for (auto& k : p_->music) if (k.rx) r = std::max(r, k.rx->lastAudibleSec());
    return r;
}
void AutoReceiver::retuned(double d) {
    Impl& m = *p_;
    for (auto& k : m.music) if (k.rx) k.rx->retuned(d);
    if (std::fabs(d) < 20000.0) return;   // within the widest box: the shown receiver keeps its lock
    std::lock_guard<std::mutex> lk(m.mu);   // another station: pick again on its first good superframe
    m.active = -1; m.lostFor = 0; m.betterFor = 0; m.betterIdx = -1; m.searchFor = 0;
    for (double& l : m.lockedFor) l = 0;
    m.applyAudio();
}
double AutoReceiver::firstAudibleSec() const {
    double r = -1;
    for (auto& k : p_->music) if (k.rx) { const double t = k.rx->firstAudibleSec(); if (t >= 0 && (r < 0 || t < r)) r = t; }
    return r;
}
int AutoReceiver::variantReceivers() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->variantReceivers(); }
std::vector<dect2::kaalm::ProfileId> AutoReceiver::detectorCandidates() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->det.result().candidates; }
void AutoReceiver::setAsync(bool on) {
    Impl& m = *p_;
    m.asyncWanted = on;
    for (auto& k : m.music) if (k.rx) k.rx->setAsync(on);
    if (on && !m.async) { m.async = true; m.vw.start(m.voice.get(), (size_t)(12.0 * m.inRate)); }
    if (!on && m.async) { m.vw.join(); m.async = false; }
}
void AutoReceiver::flush() { p_->vw.flush(); for (auto& k : p_->music) if (k.rx) k.rx->flush(); }
std::shared_ptr<const AutoView> AutoReceiver::viewShared() const { std::lock_guard<std::mutex> lk(p_->vmu); return p_->snap; }
std::vector<AutoStationTab> channelTabs(const AutoView& v) {
    if (v.stations.size() > 1) return v.stations;
    AutoStationTab t;
    t.name = !v.stationName.empty() ? v.stationName : v.callsign;
    t.live = v.kind != AutoKind::Searching;
    t.callsign = v.callsign; t.nowPlaying = v.nowPlaying; t.bio = v.bio; t.guide = v.guide;
    return {t};
}

AutoView AutoReceiver::view() const { return *viewShared(); }

}  // namespace kaalapp
