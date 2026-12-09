// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "multi_rx.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <thread>

namespace kaalapp {

using dect2::cf32;

// ---------------------------------------------------------------- detection

std::vector<Detection> detectSignals(const std::vector<float>& psd, double spanHz, float thresholdDb) {
    std::vector<Detection> out;
    const int n = (int)psd.size();
    if (n < 16 || spanHz <= 0) return out;
    const double binHz = spanHz / n;
    std::vector<float> sm((size_t)n);
    for (int i = 0; i < n; i++) sm[(size_t)i] = (psd[(size_t)std::max(0, i - 1)] + psd[(size_t)i] + psd[(size_t)std::min(n - 1, i + 1)]) / 3.f;
    std::vector<float> srt(sm);
    std::nth_element(srt.begin(), srt.begin() + n / 2, srt.end());
    const float floorDb = srt[(size_t)n / 2], thr = floorDb + thresholdDb;
    const int gap = 2;   // bins of dip bridged inside one signal
    int i = 0;
    while (i < n) {
        if (sm[(size_t)i] <= thr) { i++; continue; }
        int a = i, b = i, below = 0;
        for (int k = i + 1; k < n; k++) {
            if (sm[(size_t)k] > thr) { b = k; below = 0; } else if (++below > gap) break;
        }
        i = b + 1;
        const double raw = (b - a + 1) * binHz;
        if (raw < 5000 || raw > 90000) continue;
        double wsum = 0, csum = 0, lvl = 0;
        for (int k = a; k <= b; k++) {
            const double w = std::max(0.0, std::pow(10.0, (psd[(size_t)k] - floorDb) / 10.0) - 1.0);
            wsum += w; csum += w * k; lvl += psd[(size_t)k];
        }
        if (wsum <= 0) continue;
        const float snr = (float)(lvl / (b - a + 1) - floorDb);
        const double centre = ((csum / wsum) - n / 2.0 + 0.5) * binHz;   // DC bin n/2 sits at 0 Hz; +0.5: the bin's centre
        if (raw <= 32000) {
            Detection d;
            d.offsetHz = centre; d.rawBwHz = raw; d.bwHz = raw < 14000 ? 10e3 : 20e3; d.snrDb = snr;
            out.push_back(d);
        } else {   // adjacent signals: 20 kHz blocks
            const int parts = std::max(2, (int)std::lround(raw / 22000.0));
            const double lo = (a - n / 2.0) * binHz;
            for (int p = 0; p < parts; p++) {
                Detection d;
                d.rawBwHz = raw / parts; d.bwHz = 20e3; d.snrDb = snr;
                d.offsetHz = lo + (p + 0.5) * raw / parts;
                out.push_back(d);
            }
        }
    }
    return out;
}

// ---------------------------------------------------------------- station table

Station* StationTable::find(int id) {
    for (auto& s : s_) if (s.id == id) return &s;
    return nullptr;
}
int StationTable::startedCount() const {
    int c = 0;
    for (auto& s : s_) if (started(s)) c++;
    return c;
}
void StationTable::remove(size_t i) {
    removed_.push_back(s_[i].id);
    s_.erase(s_.begin() + (long)i);
}
void StationTable::drop(int id) {
    for (size_t i = 0; i < s_.size(); i++) if (s_[i].id == id) { remove(i); return; }
}
void StationTable::clear() {
    for (auto& s : s_) removed_.push_back(s.id);
    s_.clear();
    block_.clear();
}
void StationTable::touchAll(double now) {
    for (auto& s : s_) { s.lastSeen = now; if (s.locked) s.lastLockedSeen = now; }
}
std::vector<int> StationTable::takeRemoved() {
    std::vector<int> r;
    r.swap(removed_);
    return r;
}
bool StationTable::evictWeakest() {
    if (s_.empty()) return false;
    size_t w = 0;
    auto score = [](const Station& s) { return s.snrDb + (s.locked ? 100.f : s.confirmed ? 50.f : 0.f); };
    for (size_t i = 1; i < s_.size(); i++) if (score(s_[i]) < score(s_[w])) w = i;
    remove(w);
    return true;
}

std::vector<int> StationTable::observe(const std::vector<Detection>& det, double centreHz, double now) {
    std::vector<int> fresh;
    std::vector<int> seen;
    block_.erase(std::remove_if(block_.begin(), block_.end(), [&](const Block& b) { return b.until <= now; }), block_.end());
    for (const Detection& d : det) {
        const double hz = centreHz + d.offsetHz;
        bool blocked = false;
        for (auto& b : block_) if (std::fabs(b.hz - hz) < p_.matchHz) blocked = true;
        if (blocked) continue;
        Station* best = nullptr;
        for (auto& s : s_) if (std::fabs(s.freqHz - hz) < p_.matchHz && (!best || std::fabs(s.freqHz - hz) < std::fabs(best->freqHz - hz))) best = &s;
        if (best) {
            if (!best->locked) best->freqHz = 0.5 * best->freqHz + 0.5 * hz;   // a locked station's frequency comes from its decoder (refine)
            best->bwHz = d.bwHz;
            if (!best->locked) best->snrDb = 0.7f * best->snrDb + 0.3f * d.snrDb;
            best->lastSeen = now;
            if (std::find(seen.begin(), seen.end(), best->id) == seen.end()) { best->hits++; seen.push_back(best->id); }
            continue;
        }
        if ((int)s_.size() >= p_.maxStations) {   // full: the newcomer replaces the weakest one that is not locked, if it is stronger
            size_t w = s_.size();
            for (size_t i = 0; i < s_.size(); i++) if (!s_[i].locked && !s_[i].confirmed && (w == s_.size() || s_[i].snrDb < s_[w].snrDb)) w = i;
            if (w == s_.size() || s_[w].snrDb >= d.snrDb) continue;
            remove(w);
        }
        Station s;
        s.id = nextId_++;
        s.freqHz = hz; s.bwHz = d.bwHz; s.snrDb = d.snrDb;
        s.firstSeen = s.lastSeen = now; s.hits = 1;
        s_.push_back(s);
        seen.push_back(s.id);
    }
    for (auto& s : s_) if (!started(s) && s.hits >= p_.probeHits && startedCount() < p_.maxStations) { s.probeStart = now; fresh.push_back(s.id); }
    return fresh;
}

void StationTable::setState(int id, int st, float snrDb, double now) {
    Station* s = find(id);
    if (!s) return;
    s->state = st;
    if (st == 2) {
        if (!s->locked) s->lockedSince = now;
        s->locked = s->confirmed = true;
        s->lastLockedSeen = s->lastSeen = now;
        if (snrDb > -50.f) s->snrDb = snrDb;
    } else if (s->locked && now - s->lastLockedSeen > 2.0) s->locked = false;   // hysteresis: a short loss of lock is not shown
}

void StationTable::refine(int id, double freqHz) {
    Station* s = find(id);
    if (!s) return;
    s->freqHz = freqHz;
    for (size_t i = 0; i < s_.size(); i++) {
        if (s_[i].id == id || std::fabs(s_[i].freqHz - freqHz) >= p_.matchHz * 0.5) continue;
        // two entries for one signal: the locked / older one stays
        Station& o = s_[i];
        const bool keepOther = (o.locked && !s->locked) || (o.locked == s->locked && o.id < s->id);
        if (keepOther) { o.hits += s->hits; o.confirmed = o.confirmed || s->confirmed; remove((size_t)(s - &s_[0])); }
        else { s->hits += o.hits; s->confirmed = s->confirmed || o.confirmed; remove(i); }
        return;
    }
}

void StationTable::expire(double now) {
    for (size_t i = 0; i < s_.size();) {
        Station& s = s_[i];
        bool drop = false;
        if (!s.confirmed && s.probeStart >= 0 && now - s.probeStart > p_.probeTimeoutSec) {   // probed, never locked: not a KAAL signal
            block_.push_back({s.freqHz, now + p_.blockSec});
            drop = true;
        } else if (!s.locked && now - s.lastSeen > (s.confirmed ? p_.holdLockedSec : p_.holdUnlockedSec)) drop = true;
        if (drop) remove(i); else i++;
    }
}

// ---------------------------------------------------------------- channelizer

Channelizer::Channelizer(double inRateHz, int decim, double offsetHz, double cutoffHz) : inRate_(inRateHz), offset_(offsetHz), decim_(std::max(1, decim)) {
    int T = (int)(6.0 * inRateHz / 60e3);
    T = std::max(31, std::min(401, T)) | 1;
    taps_.resize((size_t)T);
    const double fc = std::min(cutoffHz, 0.45 * inRateHz) / inRateHz, pi = 3.14159265358979323846;
    double sum = 0;
    for (int i = 0; i < T; i++) {
        const double m = i - (T - 1) / 2.0;
        const double sinc = m == 0 ? 2 * fc : std::sin(2 * pi * fc * m) / (pi * m);
        const double w = 0.54 - 0.46 * std::cos(2 * pi * i / (T - 1));
        taps_[(size_t)i] = (float)(sinc * w);
        sum += sinc * w;
    }
    for (auto& t : taps_) t = (float)(t / sum);
    hist_.assign((size_t)T - 1, cf32(0, 0));
}

void Channelizer::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    const size_t T = taps_.size(), H = hist_.size();
    buf_.resize(H + n);
    std::copy(hist_.begin(), hist_.end(), buf_.begin());
    const double dph = -2 * 3.14159265358979323846 * offset_ / inRate_;
    const cf32 step((float)std::cos(dph), (float)std::sin(dph));
    cf32 w(1, 0);
    for (size_t i = 0; i < n; i++) {
        if ((i & 1023) == 0) {   // restart the phasor from the exact phase every 1024 samples
            const double ph = phase_ + dph * (double)i;
            w = cf32((float)std::cos(ph), (float)std::sin(ph));
        }
        buf_[H + i] = x[i] * w;
        w *= step;
    }
    phase_ = std::fmod(phase_ + dph * (double)n, 2 * 3.14159265358979323846);
    const size_t L = H + n;
    size_t k = skip_;
    const float* t = taps_.data();
    for (; k + T <= L; k += (size_t)decim_) {
        float re = 0, im = 0;
        const cf32* p = &buf_[k];
        for (size_t j = 0; j < T; j++) { re += t[j] * p[j].real(); im += t[j] * p[j].imag(); }
        out.emplace_back(re, im);
    }
    if (L >= H) std::copy(buf_.begin() + (long)(L - H), buf_.end(), hist_.begin());
    skip_ = k - (L - H);
}

// ---------------------------------------------------------------- multi-station decoder

namespace {
constexpr int kFftN = 4096;
constexpr double kChanRate = 240e3;   // target rate of a station channel
constexpr double kRetuneBlindSec = 0.3;   // IQ already in flight when the radio retunes
}

struct MultiKaalDecoder::Impl {
    struct Channel {
        int id = 0;
        std::unique_ptr<Channelizer> chz;
        std::unique_ptr<dect2::KaalDecoder> dec;
        std::thread th;
        std::mutex qm;
        std::condition_variable cv, space;
        std::deque<std::vector<cf32>> q;
        size_t qSamples = 0;
        bool stop = false;
        std::mutex stm;
        dect2::KaalDecoderStatus st;
        std::vector<dect2::KaalSlotInfo> slots;
        bool haveStatus = false;
        std::vector<cf32> tmp;
    };

    mutable std::mutex mu;
    // feed() holds mu for the whole block (channelizing, the detection pass, the audio setup). The window's reads (stations(), selectedView(), cpuLoad())
    // only try the lock and, while the feeding thread has it, return the last answer: the window never waits (it did, 30 to 60 ms).
    mutable std::mutex cacheMu;
    mutable std::vector<StationView> cacheStations;
    mutable AutoView cacheView;
    mutable bool cacheHaveView = false;
    mutable double cacheCpu = 0;
    std::atomic<double> centreA{0};   // centre, readable without mu (setCentreHz is called every frame)
    MultiOptions opt;
    StationTable table;
    std::vector<std::unique_ptr<Channel>> chans;
    double rate = 0, centre = 0, now = 0, detectHold = 0;
    int decim = 1;
    uint64_t samples = 0;
    // spectrum
    dect2::Fft fft{kFftN};
    std::vector<float> win;
    std::vector<cf32> fbuf;
    std::vector<double> acc, avg;
    int accN = 0;
    bool haveAvg = false;
    double lastDetect = 0;
    // selection and audio
    int selected = -1;
    bool userPicked = false;
    std::string prefer;
    double firstLockAt = -1;
    float volume = 0.8f;
    bool muted = false, silent = false;
    int playSlot = -1;
    std::function<void(const int16_t*, size_t)> tap;   // the selected station's decoded audio (tests, level meters)
    std::mutex tapMu;
    std::atomic<int> selNow{-1};
    std::shared_ptr<StationMixer> mixer = std::make_shared<StationMixer>();
    std::function<std::unique_ptr<dect2::KaalDecoder>()> factory;
    bool rec = false;
    std::string recDir;
    std::map<int, std::string> names;
    std::map<int, Logo> logos;
    std::map<int, int> logoSerial;
    // meters
    std::atomic<int64_t> busyNs{0};
    std::atomic<uint64_t> dropped{0};
    double cpu = 0, lastBusy = 0, lastCpuAt = 0;
    uint64_t droppedSeen = 0;
    double softMaxUntil = 0;
    dect2::KaalDecoderStatus noneSt;

    Impl() {
        win.resize(kFftN);
        for (int i = 0; i < kFftN; i++) win[(size_t)i] = 0.5f - 0.5f * std::cos(2.0f * 3.14159265f * (float)i / (float)kFftN);
        acc.assign(kFftN, 0.0);
    }
    ~Impl() { stopAll(); }
    void stopAll() { for (auto& c : chans) stopChannel(*c); chans.clear(); mixer->clear(); }

    static void stopChannel(Channel& c) {
        { std::lock_guard<std::mutex> lk(c.qm); c.stop = true; }
        c.cv.notify_all(); c.space.notify_all();
        if (c.th.joinable()) c.th.join();
    }
    void worker(Channel* c) {
        for (;;) {
            std::vector<cf32> blk;
            {
                std::unique_lock<std::mutex> lk(c->qm);
                c->cv.wait(lk, [&] { return c->stop || !c->q.empty(); });
                if (c->stop) return;
                blk = std::move(c->q.front());
                c->q.pop_front();
                c->qSamples -= blk.size();
            }
            c->space.notify_all();
            const auto t0 = std::chrono::steady_clock::now();
            c->dec->feed(blk.data(), blk.size());
            dect2::KaalDecoderStatus s;
            if (c->dec->status(s)) {
                auto sl = c->dec->slots();
                std::lock_guard<std::mutex> lk(c->stm);
                c->st = std::move(s); c->slots = std::move(sl); c->haveStatus = true;
            }
            busyNs += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t0).count();
        }
    }

    Channel* chan(int id) { for (auto& c : chans) if (c->id == id) return c.get(); return nullptr; }
    const Channel* chan(int id) const { for (auto& c : chans) if (c->id == id) return c.get(); return nullptr; }

    // Every decoder runs silent (no device of its own) and feeds its audio into the mixer; the mixer plays the selected one.
    void applyAudio() {
        for (auto& c : chans) {
            const bool sel = c->id == selected;
            const Station* s = nullptr;
            for (auto& t : table.all()) if (t.id == c->id) s = &t;
            c->dec->setSilent(true);
            c->dec->setPlaySlot(playSlot);
            mixer->setStationGain(c->id, !sel && opt.monitorAll && s && s->locked ? 0.5f : 0.f);
            if (auto* ar = dynamic_cast<AutoReceiver*>(c->dec.get())) { ar->setRecordDir(recDir); ar->setRecording(rec && sel); }
        }
        mixer->setVolume(volume); mixer->setMuted(muted); mixer->setSilent(silent);
        mixer->select(selected);
        selNow = selected;
    }

    void attachTap(Channel& c) {
        const int id = c.id;
        StationMixer* mx = mixer.get();
        auto cb = [this, mx, id](const int16_t* p, size_t n, int rate) {
            mx->push(id, p, n, rate);
            if (selNow.load() == id) { std::lock_guard<std::mutex> lk(tapMu); if (tap) tap(p, n); }
        };
        if (auto* ar = dynamic_cast<AutoReceiver*>(c.dec.get())) ar->setRatedTap(cb);
        else c.dec->setAudioTap([cb](const int16_t* p, size_t n) { cb(p, n, 16000); });   // the voice decoder: 16 kHz
    }

    void startChannel(int id, double freqHz) {
        if (chan(id) || rate <= 0) return;
        auto c = std::make_unique<Channel>();
        c->id = id;
        c->chz = std::make_unique<Channelizer>(rate, decim, freqHz - centre);
        c->dec = factory ? factory() : dect2::makeKaalVoiceDecoder();
        c->dec->setSilent(true);
        c->dec->reset();
        c->dec->configure(c->chz->outRate());
        attachTap(*c);
        Channel* raw = c.get();
        c->th = std::thread([this, raw] { worker(raw); });
        chans.push_back(std::move(c));
        applyAudio();
    }

    void dropChannel(int id) {
        for (size_t i = 0; i < chans.size(); i++) if (chans[i]->id == id) { stopChannel(*chans[i]); chans.erase(chans.begin() + (long)i); mixer->remove(id); return; }
    }

    // after every detection pass (stream time `now`): the decoders' states into the table, selection, drops
    void service() {
        for (auto& c : chans) {
            dect2::KaalDecoderStatus s;
            bool have;
            { std::lock_guard<std::mutex> lk(c->stm); s = c->st; have = c->haveStatus; }
            if (!have) continue;
            table.setState(c->id, s.state, s.state == 2 ? s.snrDb : -100.f, now);
            if (Station* t = table.find(c->id)) {
                if (s.state == 2 && std::fabs(s.cfoHz) < 30e3) table.refine(c->id, centre + c->chz->offsetHz() + s.cfoHz);
                if (Station* t2 = table.find(c->id)) t = t2; else continue;
                if (s.beaconValid) { t->callsign = s.callsign; t->grid = s.grid; }
                if (!s.text.empty()) t->text = s.text;
            }
        }
        table.expire(now);
        // overload: weakest first. The decoders run on their own threads; blocks dropped or the load above 70 % of the cores means they do not keep up.
        const double dt = now - lastCpuAt;
        if (dt >= 1.0) {
            const double busy = (double)busyNs.load() * 1e-9;
            cpu = (busy - lastBusy) / dt;
            lastBusy = busy; lastCpuAt = now;
            const unsigned hw = std::max(2u, std::thread::hardware_concurrency());
            const bool overload = dropped.load() > droppedSeen || cpu > 0.7 * hw;
            droppedSeen = dropped.load();
            if (overload && table.startedCount() > 1) {
                TableParams tp = table.params();
                tp.maxStations = std::max(1, table.startedCount() - 1);
                table.setParams(tp);
                softMaxUntil = now + 60;
                table.evictWeakest();
            }
        }
        if (softMaxUntil > 0 && now > softMaxUntil) { TableParams tp = table.params(); tp.maxStations = opt.maxStations; table.setParams(tp); softMaxUntil = 0; }
        for (int id : table.takeRemoved()) {
            dropChannel(id);
            names.erase(id); logos.erase(id); logoSerial.erase(id);
            if (selected == id) selected = -1;
        }
        // selection: the one the user picked stays; else the preferred callsign; else the strongest locked one
        if (!userPicked) {
            const Station* pick = nullptr;
            for (auto& t : table.all()) {
                if (!t.locked) continue;
                if (!prefer.empty() && t.callsign == prefer) { pick = &t; break; }
                if (!pick || t.snrDb > pick->snrDb) pick = &t;
            }
            if (pick && firstLockAt < 0) firstLockAt = now;
            const bool waitPrefer = !prefer.empty() && pick && pick->callsign != prefer && now - firstLockAt < 6.0;
            if (pick && !waitPrefer && pick->id != selected) { selected = pick->id; applyAudio(); }
        }
        if (selected >= 0 && !table.find(selected)) selected = -1;
        applyAudio();
    }

    void detectPass() {
        std::vector<float> db((size_t)kFftN);
        for (int k = 0; k < kFftN; k++) {
            const double v = acc[(size_t)k] / std::max(1, accN);
            avg.resize((size_t)kFftN);
            avg[(size_t)k] = haveAvg ? 0.5 * avg[(size_t)k] + 0.5 * v : v;
            db[(size_t)k] = (float)(10.0 * std::log10(avg[(size_t)k] / ((double)kFftN * kFftN) + 1e-14));
        }
        haveAvg = true;
        std::fill(acc.begin(), acc.end(), 0.0);
        accN = 0;
        if (now < detectHold) return;
        if (opt.autoDetect) {
            const auto det = detectSignals(db, rate, 5.f);
            for (int id : table.observe(det, centre, now)) if (const Station* s = table.find(id)) startChannel(id, s->freqHz);
        }
        service();
    }
};

MultiKaalDecoder::MultiKaalDecoder() : p_(new Impl) {}
MultiKaalDecoder::~MultiKaalDecoder() = default;

void MultiKaalDecoder::configure(double r) {
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    m.stopAll();
    m.table.clear(); m.table.takeRemoved();
    m.rate = r;
    m.decim = std::max(1, (int)std::lround(r / kChanRate));
    m.fbuf.clear(); std::fill(m.acc.begin(), m.acc.end(), 0.0); m.accN = 0; m.haveAvg = false;
    m.samples = 0; m.now = 0; m.lastDetect = 0; m.lastCpuAt = 0; m.lastBusy = 0; m.busyNs = 0; m.selected = -1; m.firstLockAt = -1;
    TableParams tp = m.table.params(); tp.maxStations = m.opt.maxStations; m.table.setParams(tp);
    m.applyAudio();
}
void MultiKaalDecoder::reset() { configure(p_->rate); }

void MultiKaalDecoder::feed(const cf32* iq, size_t n) {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    if (m.rate <= 0) return;
    // channels
    for (auto& c : m.chans) {
        c->tmp.clear();
        c->chz->process(iq, n, c->tmp);
        if (c->tmp.empty()) continue;
        std::unique_lock<std::mutex> ql(c->qm);
        const size_t cap = (size_t)(3.0 * c->chz->outRate());
        if (m.opt.sync) c->space.wait(ql, [&] { return c->stop || c->qSamples < cap / 6; });
        else if (c->qSamples > cap) { m.dropped++; continue; }
        c->qSamples += c->tmp.size();
        c->q.push_back(std::move(c->tmp));
        c->tmp = {};
        ql.unlock();
        c->cv.notify_one();
    }
    // spectrum for the detection
    const bool blind = m.now < m.detectHold;   // the samples in flight after a retune are from the old tuning: not in the spectrum
    for (size_t i = 0; i < n && !blind; i++) {
        m.fbuf.push_back(iq[i]);
        if ((int)m.fbuf.size() < kFftN) continue;
        for (int k = 0; k < kFftN; k++) m.fbuf[(size_t)k] *= m.win[(size_t)k];
        m.fft.forward(m.fbuf.data());
        for (int k = 0; k < kFftN; k++) m.acc[(size_t)((k + kFftN / 2) & (kFftN - 1))] += std::norm(m.fbuf[(size_t)k]);
        m.accN++;
        m.fbuf.clear();
    }
    m.samples += n;
    m.now = (double)m.samples / m.rate;
    if (m.now - m.lastDetect >= 0.5 && m.accN > 0) { m.lastDetect = m.now; m.detectPass(); }
}

bool MultiKaalDecoder::status(dect2::KaalDecoderStatus& out) {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    if (const Impl::Channel* c = m.chan(m.selected)) {
        std::lock_guard<std::mutex> l2(const_cast<Impl::Channel*>(c)->stm);
        out = c->st;
        if (!c->haveStatus) { out = dect2::KaalDecoderStatus(); out.state = 1; }
        return true;
    }
    out = dect2::KaalDecoderStatus();
    out.state = m.rate > 0 ? 1 : 0;
    int n = 0;
    for (auto& t : m.table.all()) if (m.table.visible(t)) n++;
    out.summary = n ? "KAAL multi: " + std::to_string(n) + " station(s), searching" : "KAAL multi: searching";
    return true;
}
std::vector<dect2::KaalSlotInfo> MultiKaalDecoder::slots() const {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    if (const Impl::Channel* c = m.chan(m.selected)) { std::lock_guard<std::mutex> l2(const_cast<Impl::Channel*>(c)->stm); return c->slots; }
    return {};
}
int MultiKaalDecoder::slotCount() const { return (int)slots().size(); }
void MultiKaalDecoder::setPlaySlot(int s) { std::lock_guard<std::mutex> lk(p_->mu); p_->playSlot = s; p_->applyAudio(); }
void MultiKaalDecoder::setVolume(float v) { std::lock_guard<std::mutex> lk(p_->mu); p_->volume = v; p_->applyAudio(); }
void MultiKaalDecoder::setMuted(bool mu) { std::lock_guard<std::mutex> lk(p_->mu); p_->muted = mu; p_->applyAudio(); }
void MultiKaalDecoder::setSilent(bool s) { std::lock_guard<std::mutex> lk(p_->mu); p_->silent = s; p_->applyAudio(); }
void MultiKaalDecoder::setAudioTap(std::function<void(const int16_t*, size_t)> cb) { std::lock_guard<std::mutex> lk(p_->tapMu); p_->tap = std::move(cb); }

void MultiKaalDecoder::setOptions(const MultiOptions& o) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->opt = o;
    p_->opt.maxStations = std::max(1, std::min(kMaxWarm, o.maxStations));
    TableParams tp = p_->table.params(); tp.maxStations = p_->opt.maxStations; p_->table.setParams(tp);
    p_->applyAudio();
}
MultiOptions MultiKaalDecoder::options() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->opt; }
void MultiKaalDecoder::retuned(double d) {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    if (m.rate <= 0 || m.centre == 0) return;
    m.centre += d;   // setCentreHz() with the same value is then a no-op
    m.centreA = m.centre;
    for (auto& c : m.chans) {
        const double off = c->chz->offsetHz() - d;
        const Station* t = m.table.find(c->id);
        const double half = (t ? t->bwHz : 20e3) / 2 + 5e3;
        if (std::fabs(off) + half < 0.5 * m.rate * 0.95) c->chz->setOffset(off); else m.table.drop(c->id);
    }
    for (int id : m.table.takeRemoved()) {
        m.dropChannel(id);
        m.names.erase(id); m.logos.erase(id); m.logoSerial.erase(id);
        if (m.selected == id) m.selected = -1;
    }
    m.table.touchAll(m.now);
    m.fbuf.clear(); std::fill(m.acc.begin(), m.acc.end(), 0.0); m.accN = 0;
    m.detectHold = m.now + kRetuneBlindSec;
    m.lastDetect = m.detectHold - 0.25;   // the first detection on the new spectrum comes 0.25 s after the blind time
    m.haveAvg = false;
    m.applyAudio();
}
void MultiKaalDecoder::setCentreHz(double hz) {
    Impl& m = *p_;
    if (std::fabs(hz - m.centreA.load()) < 1.0) return;   // the same centre as every frame: no lock
    std::lock_guard<std::mutex> lk(m.mu);
    if (std::fabs(hz - m.centre) < 1.0) return;
    m.centre = hz;
    m.centreA = hz;
    m.stopAll();
    m.table.clear(); m.table.takeRemoved();
    m.selected = -1; m.firstLockAt = -1;
    m.detectHold = m.now + 0.8;   // samples already in flight are from the old tuning
    m.haveAvg = false;
    m.applyAudio();
}
double MultiKaalDecoder::centreHz() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->centre; }
double MultiKaalDecoder::spanHz() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->rate; }

std::vector<StationView> MultiKaalDecoder::stations() const {
    Impl& m = *p_;
    std::unique_lock<std::mutex> lk(m.mu, std::try_to_lock);
    if (!lk.owns_lock()) { std::lock_guard<std::mutex> cl(m.cacheMu); return m.cacheStations; }
    std::vector<StationView> v = stationsLocked();
    lk.unlock();
    std::lock_guard<std::mutex> cl(m.cacheMu);
    m.cacheStations = v;
    return v;
}
std::vector<StationView> MultiKaalDecoder::stationsLocked() const {   // mu is held
    Impl& m = *p_;
    std::vector<StationView> v;
    for (auto& t : m.table.all()) {
        if (!m.table.visible(t)) continue;
        StationView s;
        s.id = t.id; s.freqHz = t.freqHz; s.bwHz = t.bwHz; s.snrDb = t.snrDb;
        s.state = t.locked ? 2 : 1;
        s.selected = t.id == m.selected;
        s.warm = m.chan(t.id) && m.mixer->has(t.id);
        s.callsign = t.callsign; s.grid = t.grid; s.text = t.text;
        if (const Impl::Channel* c = m.chan(t.id))
            if (auto* ar = dynamic_cast<AutoReceiver*>(c->dec.get())) {
                const AutoView av = ar->view();
                const AutoKind k = av.kind;
                s.kind = k == AutoKind::Music ? "Music" : k == AutoKind::VoiceData ? "Voice and data" : "";
                if (k != AutoKind::Searching) { s.channels = channelTabs(av); s.slot = av.selected; }
            }
        const auto nm = m.names.find(t.id);
        if (nm != m.names.end()) s.name = nm->second;
        else if (!t.callsign.empty()) s.name = t.callsign;
        else { char b[48]; snprintf(b, sizeof b, "KAAL %.3f MHz", t.freqHz / 1e6); s.name = b; }
        const auto ls = m.logoSerial.find(t.id);
        s.logoSerial = ls == m.logoSerial.end() ? 0 : ls->second;
        v.push_back(std::move(s));
    }
    std::sort(v.begin(), v.end(), [](const StationView& a, const StationView& b) { return a.freqHz < b.freqHz; });
    return v;
}
void MultiKaalDecoder::select(int id) { selectStation(id); }
void MultiKaalDecoder::selectStation(int id) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (!p_->table.find(id)) return;
    p_->selected = id; p_->userPicked = true;
    p_->applyAudio();
}
int MultiKaalDecoder::stationAt(double hz) const {
    Impl& m = *p_;
    std::lock_guard<std::mutex> lk(m.mu);
    int best = -1;
    double bd = 1e30;
    for (auto& t : m.table.all()) {
        if (!m.table.visible(t)) continue;
        const double d = std::fabs(hz - t.freqHz);
        if (d <= t.bwHz / 2 && d < bd) { bd = d; best = t.id; }
    }
    return best;
}
std::shared_ptr<StationMixer> MultiKaalDecoder::mixer() const { return p_->mixer; }
int MultiKaalDecoder::selectedId() const { std::lock_guard<std::mutex> lk(p_->mu); return p_->selected; }
void MultiKaalDecoder::preferCallsign(const std::string& cs) { std::lock_guard<std::mutex> lk(p_->mu); p_->prefer = cs; }
void MultiKaalDecoder::setName(int id, const std::string& n) { std::lock_guard<std::mutex> lk(p_->mu); p_->names[id] = n; }
void MultiKaalDecoder::setLogo(int id, int w, int h, const unsigned char* rgba) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (w <= 0 || h <= 0 || !rgba) { p_->logos.erase(id); return; }
    Logo l; l.w = w; l.h = h; l.rgba.assign(rgba, rgba + (size_t)w * h * 4);
    p_->logos[id] = std::move(l);
    p_->logoSerial[id]++;
}
bool MultiKaalDecoder::logo(int id, Logo& out) const {
    std::lock_guard<std::mutex> lk(p_->mu);
    const auto it = p_->logos.find(id);
    if (it == p_->logos.end()) return false;
    out = it->second;
    return true;
}
void MultiKaalDecoder::setDecoderFactory(std::function<std::unique_ptr<dect2::KaalDecoder>()> f) { std::lock_guard<std::mutex> lk(p_->mu); p_->factory = std::move(f); }
void MultiKaalDecoder::setRecordDir(const std::string& d) { std::lock_guard<std::mutex> lk(p_->mu); p_->recDir = d; p_->applyAudio(); }
void MultiKaalDecoder::setRecording(bool on) { std::lock_guard<std::mutex> lk(p_->mu); p_->rec = on; p_->applyAudio(); }
bool MultiKaalDecoder::selectedView(AutoView& out) const {
    Impl& m = *p_;
    std::unique_lock<std::mutex> lk(m.mu, std::try_to_lock);
    if (!lk.owns_lock()) { std::lock_guard<std::mutex> cl(m.cacheMu); if (m.cacheHaveView) out = m.cacheView; return m.cacheHaveView; }
    bool have = false;
    if (const Impl::Channel* c = m.chan(m.selected))
        if (auto* ar = dynamic_cast<AutoReceiver*>(c->dec.get())) { out = ar->view(); have = true; }
    lk.unlock();
    std::lock_guard<std::mutex> cl(m.cacheMu);
    m.cacheHaveView = have;
    if (have) m.cacheView = out;
    return have;
}
double MultiKaalDecoder::cpuLoad() const {
    Impl& m = *p_;
    std::unique_lock<std::mutex> lk(m.mu, std::try_to_lock);
    if (!lk.owns_lock()) { std::lock_guard<std::mutex> cl(m.cacheMu); return m.cacheCpu; }
    const double c = m.cpu;
    lk.unlock();
    std::lock_guard<std::mutex> cl(m.cacheMu);
    m.cacheCpu = c;
    return c;
}
uint64_t MultiKaalDecoder::droppedBlocks() const { return p_->dropped.load(); }
int MultiKaalDecoder::activeDecoders() const { std::lock_guard<std::mutex> lk(p_->mu); return (int)p_->chans.size(); }

}  // namespace kaalapp
