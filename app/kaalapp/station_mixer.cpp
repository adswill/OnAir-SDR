// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "station_mixer.h"
#include <algorithm>
#include <cmath>

namespace kaalapp {

void StationMixer::push(int id, const int16_t* x, size_t n, int rateHz) {
    if (!x || n == 0 || rateHz <= 0) return;
    std::lock_guard<std::mutex> lk(mu_);
    Ring& r = rings_[id];
    const size_t cap = (size_t)(kRingSec * rateHz);
    if (r.rate != rateHz || r.buf.size() != cap) {
        r.rate = rateHz; r.buf.assign(cap, 0.f); r.w = 0; r.count = 0; r.frac = 0;
    }
    for (size_t i = 0; i < n; i++) {
        r.buf[r.w] = (float)x[i] * (1.f / 32768.f);
        r.w = (r.w + 1) % cap;
    }
    r.count = std::min(cap, r.count + n);
    r.lastChunk = std::min(n, cap);
}

void StationMixer::remove(int id) {
    std::lock_guard<std::mutex> lk(mu_);
    rings_.erase(id);
    if (sel_ == id) sel_ = -1;
}
void StationMixer::clear() {
    std::lock_guard<std::mutex> lk(mu_);
    rings_.clear();
    sel_ = -1;
}

void StationMixer::select(int id) {
    std::lock_guard<std::mutex> lk(mu_);
    if (id == sel_) return;
    sel_ = id;
    selAt_ = std::chrono::steady_clock::now();
    waitFirst_ = id >= 0;
    switchMs_ = -1;
    auto it = rings_.find(id);
    if (it == rings_.end()) return;
    Ring& r = it->second;
    const size_t keep = std::max(r.lastChunk, (size_t)(kMinBackfillSec * r.rate));
    if (r.count > keep) { r.count = keep; r.frac = 0; }
}
int StationMixer::selected() const { std::lock_guard<std::mutex> lk(mu_); return sel_; }
void StationMixer::setStationGain(int id, float g) {
    std::lock_guard<std::mutex> lk(mu_);
    auto it = rings_.find(id);
    if (it != rings_.end()) it->second.extra = g;
}
void StationMixer::setVolume(float v) { std::lock_guard<std::mutex> lk(mu_); volume_ = v; }
void StationMixer::setMuted(bool m) { std::lock_guard<std::mutex> lk(mu_); muted_ = m; }
void StationMixer::setSilent(bool s) { std::lock_guard<std::mutex> lk(mu_); silent_ = s; }
size_t StationMixer::buffered(int id) const {
    std::lock_guard<std::mutex> lk(mu_);
    auto it = rings_.find(id);
    return it == rings_.end() ? 0 : it->second.count;
}
bool StationMixer::has(int id) const { std::lock_guard<std::mutex> lk(mu_); return rings_.count(id) != 0; }
int StationMixer::stationCount() const { std::lock_guard<std::mutex> lk(mu_); return (int)rings_.size(); }
double StationMixer::lastSwitchMs() const { std::lock_guard<std::mutex> lk(mu_); return switchMs_; }

void StationMixer::pull(float* out, int frames) {
    std::fill(out, out + (size_t)frames * 2, 0.f);
    std::lock_guard<std::mutex> lk(mu_);
    const float fade = 1.f / (float)(kFadeSec * kOutRate);
    const float master = (muted_ || silent_) ? 0.f : volume_;
    for (auto& kv : rings_) {
        Ring& r = kv.second;
        const float target = kv.first == sel_ ? 1.f : r.extra;
        if (r.gain == 0.f && target == 0.f) continue;   // not heard: the ring only collects
        const double step = (double)r.rate / kOutRate;
        const size_t cap = r.buf.size();
        for (int i = 0; i < frames; i++) {
            if (r.gain < target) r.gain = std::min(target, r.gain + fade); else if (r.gain > target) r.gain = std::max(target, r.gain - fade);
            if (r.count < 2) continue;   // underrun: silence, the fade goes on
            const size_t a = (r.w + cap - r.count) % cap, b = (a + 1) % cap;
            const float s = r.buf[a] + (r.buf[b] - r.buf[a]) * (float)r.frac;
            const float v = s * r.gain * master;
            out[2 * i] += v; out[2 * i + 1] += v;
            if (kv.first == sel_ && waitFirst_ && std::fabs(s) > 1e-4f && r.gain > 0.f) {
                waitFirst_ = false;
                switchMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - selAt_).count();
            }
            r.frac += step;
            while (r.frac >= 1.0 && r.count > 1) { r.frac -= 1.0; r.count--; }
        }
    }
}

}  // namespace kaalapp
