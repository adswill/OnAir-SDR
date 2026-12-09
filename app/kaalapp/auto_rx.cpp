// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "auto_rx.h"
#include "width_detect.h"
#include <algorithm>
#include <cstdio>
#include <mutex>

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
constexpr double kNeedLocked = 1.0;    // a receiver must hold its lock this long before it is picked
constexpr double kBetterFor = 3.0;     // another receiver must be clearly better for this long to take over
constexpr float kBetterDb = 3.f;
const ProfileId kLegacy[] = {ProfileId::Layered2x24, ProfileId::Strong2x32, ProfileId::Stereo1x72, ProfileId::Narrow1x32, ProfileId::Narrow1x16,
                             ProfileId::Audio1x12, ProfileId::Audio1x8, ProfileId::Audio1x6, ProfileId::Audio1x4, ProfileId::Audio1x2};
constexpr double kDropAfter = 30.0;    // a width-variant receiver that is not a candidate any more and sees no lock is released after this long
constexpr double kFreezeAfter = 5.0;   // the shown receiver has held its lock this long: the variant receivers are not needed
}  // namespace

// The music receivers: the ten old profiles run all the time (unchanged); the width variants get a receiver only while the detector names them
// as candidates (cyclic-prefix peak at their sample-rate class plus a matching occupied width), so 26 variants never run in parallel.
struct AutoReceiver::Impl {
    mutable std::mutex mu;
    std::unique_ptr<dect2::KaalDecoder> voice;
    struct Music { ProfileId id; bool variant = false; std::unique_ptr<KaalmRx> rx; double idleFor = 0; };
    std::vector<Music> music;               // legacy first, then every width variant (receiver null while not a candidate)
    std::vector<double> lockedFor;          // index 0 = voice, 1.. = music
    WidthDetector det;
    uint64_t seenSeq = 0;
    dect2::KaalDecoderStatus voiceSt;
    double inRate = 250000, lostFor = 0, betterFor = 0;
    int active = -1, betterIdx = -1, slot = 0;    // 0 = voice, 1.. = music
    float volume = 0.8f;
    bool muted = false, silent = false, rec = false;
    std::string recDir;
    std::function<void(const int16_t*, size_t)> tap;
    AutoView last;

    Impl() {
        voice = dect2::makeKaalVoiceDecoder();
        for (ProfileId id : kLegacy) { Music m; m.id = id; m.rx = std::make_unique<KaalmRx>(id); music.push_back(std::move(m)); }
        for (int st = 1; st <= dect2::kaalm::kMaxVariantStations; st++)
            for (ProfileId id : dect2::kaalm::profileList(st)) if (dect2::kaalm::profileById(id).available) { Music m; m.id = id; m.variant = true; music.push_back(std::move(m)); }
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
        voice->setSilent(silent || active != 0); voice->setVolume(volume); voice->setMuted(muted);
        for (size_t i = 0; i < music.size(); i++) {
            if (!music[i].rx) continue;
            const int a = (int)i + 1;
            music[i].rx->setSilent(silent || active != a); music[i].rx->setVolume(volume); music[i].rx->setMuted(muted);
            music[i].rx->setRecordDir(recDir); music[i].rx->setRecording(rec && active == a);
            music[i].rx->setPlaySlot(slot);
        }
    }
    void start(size_t i) {
        Music& m = music[i];
        if (m.rx) return;
        m.rx = std::make_unique<KaalmRx>(m.id);
        m.rx->configure(inRate);
        if (tap) m.rx->setAudioTap(tap);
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
        const WidthResult& r = det.result();
        if (r.seq != seenSeq) {
            seenSeq = r.seq;
            if (!frozen)
                for (ProfileId id : r.candidates) {
                    const int i = variantIndex(id);
                    if (i < 0) continue;
                    if (!music[(size_t)i].rx) start((size_t)i);
                    music[(size_t)i].idleFor = 0;
                }
        }
        for (size_t i = 0; i < music.size(); i++) {
            Music& m = music[i];
            if (!m.variant || !m.rx) continue;
            if (active == (int)i + 1) { m.idleFor = 0; continue; }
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
    std::lock_guard<std::mutex> lk(m.mu);
    m.inRate = r;
    m.voice->reset(); m.voice->configure(r);
    for (auto& k : m.music) if (k.rx) k.rx->configure(r);
    m.det.configure(r);
}
void AutoReceiver::reset() {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    m.voice->reset();
    for (size_t i = 0; i < m.music.size(); i++) {
        if (m.music[i].variant) m.release(i); else m.music[i].rx->reset();
    }
    m.det.reset();
    m.active = -1; m.lostFor = 0; m.betterFor = 0; m.betterIdx = -1;
    for (double& d : m.lockedFor) d = 0;
}

void AutoReceiver::feed(const dect2::cf32* iq, size_t n) {
    Impl& m = *p_;
    m.voice->feed(iq, n);
    m.det.feed(iq, n);
    for (auto& k : m.music) if (k.rx) k.rx->feed(iq, n);
    std::lock_guard<std::mutex> lk(m.mu);
    const double dt = (double)n / m.inRate;
    dect2::KaalDecoderStatus vs;
    if (m.voice->status(vs)) m.voiceSt = vs;
    std::vector<Cand> c(m.music.size() + 1);
    c[0].locked = m.voiceSt.state == 2; c[0].snr = m.voiceSt.snrDb;
    for (size_t i = 0; i < m.music.size(); i++) { float s = 0; c[i + 1].locked = m.music[i].rx && m.music[i].rx->lockInfo(s); c[i + 1].snr = s; }
    for (size_t i = 0; i < c.size(); i++) { m.lockedFor[i] = c[i].locked ? m.lockedFor[i] + dt : 0; c[i].lockedFor = m.lockedFor[i]; }
    m.lostFor = m.active >= 0 && !c[(size_t)m.active].locked ? m.lostFor + dt : 0;
    const int pick = choose(m.active, c, m.lostFor, m.betterFor, m.betterIdx, dt);
    if (pick != m.active) { m.active = pick; m.lostFor = 0; m.applyAudio(); }
    m.updateVariants(dt);
    AutoView v;
    if (m.active > 0 && m.lostFor <= kHoldLost) {
        const KaalmRxView k = m.music[(size_t)m.active - 1].rx->view();
        v.kind = AutoKind::Music; v.profileText = k.profileText; v.stationName = k.stationName; v.callsign = k.callsign;
        v.nowPlaying = k.nowPlaying; v.bio = k.bio; v.country = k.country; v.language = k.language;
        v.quality = qualityText(k);
        v.snrDb = k.snrDb; v.concealed = k.groupsConcealed; v.bandwidthHz = k.bandwidthHz; v.needDb = k.needDb; v.level = k.level;
        v.selected = k.selected;
        if (k.slots > 1) for (int i = 0; i < k.slots; i++) v.stations.push_back({k.slotInfo[(size_t)i].name, k.slotInfo[(size_t)i].controlOk});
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
    }
    v.signal = v.kind == AutoKind::Searching ? 0.f : std::max(0.f, std::min(1.f, v.snrDb / 30.f));
    m.last = std::move(v);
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
void AutoReceiver::setRecordDir(const std::string& d) { std::lock_guard<std::mutex> lk(p_->mu); p_->recDir = d; p_->applyAudio(); }
void AutoReceiver::setRecording(bool on) { std::lock_guard<std::mutex> lk(p_->mu); p_->rec = on; p_->applyAudio(); }
int AutoReceiver::variantReceivers() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->variantReceivers(); }
std::vector<dect2::kaalm::ProfileId> AutoReceiver::detectorCandidates() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->det.result().candidates; }
AutoView AutoReceiver::view() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->last; }

}  // namespace kaalapp
