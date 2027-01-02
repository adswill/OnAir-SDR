// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/rail/rail_rx.h"
#include "dect2/rail/rail_front.h"
#include "dect2/common/diag.h"
#include "dect2/dsp/decim_fir.h"
#include <algorithm>
#include <cmath>
#include <ctime>
#include <mutex>

namespace dect2 {
using namespace rail;
namespace {

constexpr size_t kPackets = 400, kUnits = 512;
constexpr double kAtcsBase[6] = {935.8875e6, 935.9375e6, 935.9875e6, 936.8875e6, 936.9375e6, 936.9875e6}, kAtcsPair = 39e6;
constexpr double kPtcFirst = 217.5875e6, kPtcStep = 25e3;
constexpr int kPtcLast = 176;

int numberOf(System s, double hz) {
    if (s == System::Ptc) { const int n = (int)std::lround((hz - kPtcFirst) / kPtcStep); return n >= 1 && n <= kPtcLast ? n : 0; }
    for (int i = 0; i < 6; i++) if (std::min(std::fabs(hz - kAtcsBase[i]), std::fabs(hz + kAtcsPair - kAtcsBase[i])) < 3000) return i + 1;
    return 0;
}
// by the band; the PTC channels do not tell who sends
int directionOf(System s, double hz) { return s == System::Ptc ? 0 : hz >= 935e6 && hz < 937e6 ? 1 : hz >= 896e6 && hz < 898e6 ? 2 : 0; }

std::vector<int> changes(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    std::vector<int> out;
    if (a.size() == b.size()) for (size_t i = 0; i < 8 * a.size(); i++) if ((a[i / 8] ^ b[i / 8]) >> i % 8 & 1) out.push_back((int)i);
    return out;
}
template <class T, class Same> T& unit(std::vector<T>& list, Same&& same) {
    const auto it = std::find_if(list.begin(), list.end(), same);
    if (it != list.end()) return *it;
    if (list.size() >= kUnits) list.erase(std::min_element(list.begin(), list.end(), [](const T& a, const T& b) { return a.lastSec < b.lastSec; }));
    return list.emplace_back();
}
template <class T> void newest(std::vector<T>& list, const T& p) {
    if (list.size() >= kPackets) list.pop_back();
    list.insert(list.begin(), p);
}

} // namespace

std::vector<double> railChannels(System system) {
    std::vector<double> out;
    if (system == System::Atcs) for (double down : {0.0, kAtcsPair}) for (double hz : kAtcsBase) out.push_back(hz - down);
    else for (int n = 1; n <= kPtcLast; n++) out.push_back(kPtcFirst + n * kPtcStep);
    return out;
}

std::string railSummary(const RailTelemetry& t) {
    const std::string name = t.system == System::Atcs ? "ATCS" : "PTC";
    if (t.state == 0) return name + ": waiting for samples";
    if (t.system == System::Atcs && !t.atcs.empty()) return name + " " + t.atcs.front().from.text + " > " + t.atcs.front().to.text + " " + t.atcs.front().labelText();
    if (t.system == System::Ptc && !t.ptc.empty()) return name + " " + ptcTypeName(t.ptc.front().type) + " " + t.ptc.front().wayside;
    return name + ": listening";
}

struct RailReceiver::Impl : ChannelSink {
    mutable std::mutex mu;
    RailTelemetry tel;
    ChannelBank bank;
    std::vector<AtcsDecoder> atcs;
    std::vector<PtcDecoder> ptc;
    std::vector<AtcsPacket> atcsFound;
    std::vector<PtcPacket> ptcFound;
    std::vector<double> plan, lastBurst;    // plan: as set by hand
    std::vector<cf32> clean;
    std::function<void(const std::string&)> log;
    double rate = 0, offset = 0, centre = 0, lastPublish = 0, lastPacket = -1e9;
    uint64_t samplesIn = 0, ids = 0;
    bool ready = false, added = false;

    std::vector<double> wanted() const {
        const bool isAtcs = tel.system == System::Atcs;
        const double half = isAtcs ? 6000 : 12000;
        std::vector<double> list;
        for (double hz : centre > 0 ? (plan.empty() ? railChannels(tel.system) : plan) : std::vector<double>()) if (std::fabs(hz - centre) + half <= rate / 2) list.push_back(hz);
        const double tuned = centre + offset;
        if (std::fabs(offset) + half <= rate / 2 && std::none_of(list.begin(), list.end(), [&](double hz) { return std::fabs(hz - tuned) < half; })) list.push_back(tuned);
        return list;
    }
    // new channels when something they depend on has changed
    void build() {
        const bool isAtcs = tel.system == System::Atcs;
        FrontPlan f;
        f.minRate = isAtcs ? 36000 : 64000;
        f.gateHz = isAtcs ? 5500 : 9000;
        if (isAtcs) f.passHz = {6000, 0}; else f.passHz = {14000, 7500};
        tel.channels.clear(); atcs.clear(); ptc.clear();
        std::vector<double> offsets;
        ready = std::isfinite(rate) && rate >= (isAtcs ? 48000 : 96000);
        if (ready) for (double hz : wanted()) {
            ChannelState c;
            c.freqHz = hz;
            c.number = numberOf(tel.system, hz);
            c.direction = directionOf(tel.system, hz);
            tel.channels.push_back(c);
            offsets.push_back(hz - centre);
        }
        ready = ready && bank.configure(rate, f, offsets);
        if (ready) for (const ChannelBank::Channel& c : bank.channels()) {
            if (isAtcs) atcs.emplace_back().configure(bank.outRate(), c.residualHz);
            else ptc.emplace_back().configure(bank.outRate(), c.residualHz);
        }
        lastBurst.assign(tel.channels.size(), -1);
        samplesIn = 0;
        lastPublish = 0; lastPacket = -1e9;
        tel.inputRate = rate; tel.centerHz = centre;
        tel.state = ready ? 1 : 0;
        tel.seq++;
    }
    void rebuild() {
        std::vector<double> now;
        for (const ChannelState& c : tel.channels) now.push_back(c.freqHz);
        if (rate > 0 && (tel.centerHz != centre || now != wanted())) build();
    }
    void samples(int channel, const cf32* first, const cf32* second, size_t n, int64_t at) override {
        const size_t i = (size_t)channel;
        if (!tel.channels[i].active) { tel.channels[i].active = true; tel.channels[i].bursts++; }
        if (!atcs.empty()) atcs[i].feed(first, n, at, atcsFound);
        else ptc[i].feed(first, second, n, at, ptcFound);
        collect(i);
    }
    void closed(int channel) override {
        const size_t i = (size_t)channel;
        tel.channels[i].active = false;
        if (!atcs.empty()) atcs[i].gap(); else ptc[i].gap(ptcFound);
        collect(i);
    }
    template <class P> void stamp(P& p, size_t i) {
        ChannelState& c = tel.channels[i];
        p.id = ++ids;
        p.wallTime = (int64_t)std::time(nullptr);
        p.freqHz = c.freqHz; p.channel = c.number;
        p.snrDb = (float)ChannelBank::snrDb(bank.channels()[i]);
        added = true;
    }
    void heard(size_t i, double cfo, double sec) {
        tel.channels[i].cfoHz = cfo;
        tel.channels[i].lastSec = lastPacket = sec;
    }
    void collect(size_t i) {
        for (AtcsPacket& p : atcsFound) {
            stamp(p, i);
            p.direction = tel.channels[i].direction;
            heard(i, p.cfoHz, p.timeSec);
            // the field end of the packet: who sends an indication, who gets a control
            const bool sends = p.from.isWayside();
            const AtcsAddress& a = sends ? p.from : p.to;
            if (a.isWayside()) {
                AtcsWayside& w = unit(tel.atcsWaysides, [&](const AtcsWayside& v) { return v.address.digits == a.digits; });
                w.address = a;
                w.freqHz = p.freqHz; w.lastSec = p.timeSec; w.lastWall = p.wallTime;
                w.packets++;
                if (p.label == kAtcsIndication && sends) {
                    w.indications++;
                    if (p.code.valid) { w.changed = changes(w.indication.bytes, p.code.bytes); w.indication = p.code; }
                }
                if (p.label == kAtcsControl && !sends) { w.controls++; if (p.code.valid) w.control = p.code; }
                if (p.label == kAtcsRecall && !sends) w.recalls++;
            }
            newest(tel.atcs, p);
        }
        for (PtcPacket& p : ptcFound) {
            stamp(p, i);
            if (lastBurst[i] >= 0) p.intervalSec = p.timeSec - lastBurst[i];
            lastBurst[i] = p.timeSec;
            if (p.crcOk) heard(i, p.cfoHz, p.timeSec);
            if (!p.wayside.empty()) {
                PtcWayside& w = unit(tel.ptcWaysides, [&](const PtcWayside& v) { return v.id == p.wayside; });
                w.id = p.wayside;
                w.freqHz = p.freqHz; w.lastSec = p.timeSec; w.lastWall = p.wallTime; w.sequence = p.sequence;
                w.packets++;
                w.changed = changes(w.status, p.status);
                w.status = p.status;
            }
            if (p.radio >= 0) {
                PtcRadio& r = unit(tel.ptcRadios, [&](const PtcRadio& v) { return v.id == p.radio; });
                r.id = p.radio; r.freqHz = p.freqHz; r.lastSec = p.timeSec; r.lastWall = p.wallTime; r.lastType = p.type;
                r.packets++;
            }
            newest(tel.ptc, p);
        }
        atcsFound.clear(); ptcFound.clear();
    }
    void publish() {
        tel.timeSec = (double)samplesIn / rate;
        tel.good = tel.bad = tel.syncs = 0;
        for (size_t i = 0; i < tel.channels.size(); i++) {
            ChannelState& c = tel.channels[i];
            c.levelDb = (float)bank.levelDb(bank.channels()[i]);
            c.snrDb = (float)ChannelBank::snrDb(bank.channels()[i]);
            const auto counts = [&](const auto& d) { c.good = d.good; c.bad = d.bad; tel.syncs += d.syncs; };
            if (!atcs.empty()) { counts(atcs[i]); c.idle = atcs[i].idle; } else counts(ptc[i]);
            tel.good += c.good; tel.bad += c.bad;
        }
        tel.state = tel.timeSec - lastPacket < 30 ? 2 : 1;
        tel.seq++;
        lastPublish = tel.timeSec;
    }
    void clear() {
        tel.atcs.clear(); tel.ptc.clear(); tel.atcsWaysides.clear(); tel.ptcWaysides.clear(); tel.ptcRadios.clear();
        lastPacket = -1e9;
        tel.seq++;
    }
};

RailReceiver::RailReceiver(System system) : p_(std::make_unique<Impl>()) { p_->tel.system = system; }
RailReceiver::~RailReceiver() = default;

void RailReceiver::configure(double rate) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->rate = rate;
    p_->build();
    if (!p_->ready) DIAG(546549, "The sample rate of %.0f Hz is too low for the railway data radio, so nothing is received.", rate);
}
void RailReceiver::setCenterHz(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->centre = hz;
    p_->rebuild();
}
void RailReceiver::setSignalOffset(double hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->offset = hz;
    p_->rebuild();
}
void RailReceiver::setChannels(std::vector<double> hz) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->plan = std::move(hz);
    p_->rebuild();
}
bool RailReceiver::ready() const {
    std::lock_guard<std::mutex> lk(p_->mu);
    return p_->ready;
}
void RailReceiver::reset() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->clear();
    p_->build();
}
void RailReceiver::clearResults() {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->clear();
}
void RailReceiver::feed(const cf32* iq, size_t n) {
    if (!iq || !n) return;
    std::lock_guard<std::mutex> lk(p_->mu);
    Impl& m = *p_;
    if (!m.ready) return;
    m.added = false;
    constexpr size_t kPiece = 4096;
    m.clean.resize(kPiece);
    for (size_t k = 0; n > 0; iq += k, n -= k) {
        k = std::min(n, kPiece);
        dsp::cleanPower(iq, k, m.clean.data(), 16.f);
        m.bank.feed(m.clean.data(), k, m);
        m.samplesIn += k;
    }
    if (m.added || (double)m.samplesIn / m.rate - m.lastPublish >= 0.25) m.publish();
    if (m.added && m.log) m.log(railSummary(m.tel));
}
bool RailReceiver::telemetry(RailTelemetry& out, uint64_t lastSeq) {
    std::lock_guard<std::mutex> lk(p_->mu);
    if (p_->tel.seq <= lastSeq) return false;
    out = p_->tel;
    return true;
}
void RailReceiver::setLogCallback(std::function<void(const std::string&)> cb) {
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->log = std::move(cb);
}

} // namespace dect2
