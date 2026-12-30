// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The decisions of the channel scanner as pure functions (scanner.cpp runs them, tests/engine/test_scan_steps.cpp pins them).
#pragma once
#include "dect2/engine/mode_tuning.h"
#include "dect2/tv/table_watch.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <limits>
#include <thread>
#include <vector>

namespace dect2 {

// Is there power in the channel? The level inside it against the noise floor beside it. The median of everything beside the channel is a
// floor only while no neighbour fills it: a strong station next to an equally strong one read 0.5-2.4 dB, "empty". So the lowest of these
// counts: that median, each side alone, the narrow gap at either channel edge, and the floor of the channels visited just before.
class ScanOccupancy {
public:
    explicit ScanOccupancy(double chBwMhz) : half_(chBwMhz * 0.5) {}
    void add(const std::vector<float>& dbfs, double fsMhz) {
        const size_t n = dbfs.size();
        for (size_t b = 0; b < n; b++) {
            const double f = ((double)b / n - 0.5) * fsMhz, a = std::fabs(f);
            const int side = f > 0;
            if (a < kDcMhz) continue;
            if (a < half_ * 0.9) { in_ += std::pow(10.0, dbfs[b] / 10.0); nIn_++; }
            else if (a > half_ * 1.12 && a < fsMhz * 0.5 * 0.94) beside_[side].push_back(dbfs[b]);
            else if (a > half_ * 0.99 && a < half_ * 1.01) gap_[side].push_back(dbfs[b]);
        }
    }
    double levelDbfs() const { return nIn_ ? 10 * std::log10(in_ / nIn_) : -120.0; }
    // the lowest floor of this capture; +infinity without a bin beside the channel
    double floorDb() const {
        std::vector<float> all = beside_[0];
        all.insert(all.end(), beside_[1].begin(), beside_[1].end());
        return std::min({median(all), sure(beside_[0]), sure(beside_[1]), sure(gap_[0]), sure(gap_[1])});
    }
    double occupancyDb(double neighbourFloorDb) const {
        const double fl = std::min(floorDb(), neighbourFloorDb);
        return nIn_ && std::isfinite(fl) ? levelDbfs() - fl : 0.0;
    }
private:
    // The radio's DC spike and the noise around it: one bin of it filled an empty channel. Every television signal is flat here, so nothing of it is lost
    static constexpr double kDcMhz = 0.05;
    static double median(std::vector<float> v) {
        if (v.size() < 8) return std::numeric_limits<double>::infinity();
        std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
        return v[v.size() / 2];
    }
    // The median of n noise bins is off by about 7 dB / sqrt(n), and the lowest of several is the one that is off the most: without this
    // allowance the few bins of an edge gap make an empty channel look 1 dB fuller
    static double sure(const std::vector<float>& v) { return median(v) + (v.empty() ? 0.0 : 2 * 7.0 / std::sqrt((double)v.size())); }
    double half_, in_ = 0;
    size_t nIn_ = 0;
    std::vector<float> beside_[2], gap_[2];
};

// The floors of the last channels visited. Only a few: the floor of a radio changes over a whole band, and one low reading must not make every
// empty channel after it look occupied. Another gain makes them worthless: clear().
class ScanFloors {
public:
    double lowest() const { double m = std::numeric_limits<double>::infinity(); for (double v : last_) m = std::min(m, v); return m; }
    void add(double floorDb) { if (!std::isfinite(floorDb)) return; last_.push_back(floorDb); if (last_.size() > 3) last_.pop_front(); }
    void clear() { last_.clear(); }
private:
    std::deque<double> last_;
};

// Another channel width: the engine resets its receivers for it, but only when the width really changes. The counter is read first, since the
// reset can be over before setBandwidth() returns to the caller's next line; both cases used to wait the full second. False: no change needed.
template <class E, class Cancelled>
bool scanSetWidth(E& e, double mhz, Cancelled cancelled) {
    if (std::fabs(e.activeBandwidth() - mhz) < 1e-6) return false;
    const auto before = e.resetCount();
    e.setBandwidth(mhz);
    for (int w = 0; w < 100 && e.resetCount() == before && !cancelled(); w++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    return true;
}

// ---- the looks of the first sweeps

// The other DVB channel widths a look tries on a raster of chBwMhz: only those whose receiver works at the radio's rate
inline std::vector<double> scanOtherWidths(double chBwMhz, double rateHz) {
    std::vector<double> w;
    for (double b : {8.0, 7.0, 6.0, 5.0, 1.7}) {
        if (std::fabs(b - chBwMhz) <= 0.05) continue;
        if (minSampleRateFor(0, b) > rateHz + 1) continue;
        w.push_back(b);
    }
    return w;
}

// How long after a retune the samples may still be of the channel before. usbSec: the radio's synthesizer and its USB blocks. A network radio (rtl_tcp,
// SpyServer, SoapyRemote) adds the delay of its link and of its server's buffers to that, and an unknown one may buffer as much.
inline double scanSettleSec(double usbSec, bool slowLink) { return slowLink ? usbSec + 0.3 : usbSec; }

// Which samples were taken after a moment? The engine reads its ring in bursts, so the samples of one call were taken at different times.
// Sample i of the stream came at offset + i / rate; the offset is the smallest one seen lately (a burst that waited in the ring reads late,
// never early). Lost samples make the estimate early, which only throws more away: old samples are never taken for new ones.
class ArrivalClock {
public:
    // n samples were handed over at time now (seconds). Returns when the first of them was taken
    double add(double now, size_t n, double rate) {
        const double first = (double)count_ / rate;
        count_ += n;
        last_.push_back(now - (double)count_ / rate);
        if (last_.size() > 96) last_.pop_front();
        double off = last_[0];
        for (double v : last_) off = std::min(off, v);
        return off + first;
    }
private:
    uint64_t count_ = 0;
    std::deque<double> last_;
};

// What the looks at one channel have shown so far
struct ScanEvidence {
    int looks = 0;
    bool occupied = false;      // the rule of power and shape said so in any look
    double occupancyDb = 0;     // the most
    double z = 0;               // the most (autodet/tv_look.h)
    bool named = false;
    bool sign() const { return occupied || z >= 4.5; }
};

enum class ScanStep { Look, Decode, Patient, Done };

// What a channel needs next. tried: it had its short visit; finished: its result is complete. Nothing is called empty before three looks
// showed no sign, and nothing with a sign is given up before a patient visit.
inline ScanStep scanNextStep(const ScanEvidence& v, bool tried, bool patientTried, bool finished) {
    if (finished || patientTried) return ScanStep::Done;
    if (v.named && !tried) return ScanStep::Decode;
    if (tried || v.occupied) return ScanStep::Patient;
    if (v.looks < 3) return ScanStep::Look;
    return v.sign() ? ScanStep::Patient : ScanStep::Done;
}

// How long the next look at a channel is: weak power without a name gets a longer one
inline double scanLookSeconds(const ScanEvidence& v) { return v.looks < 2 ? (v.z >= 4 ? 0.040 : 0.020) : v.occupancyDb >= 1 || v.z >= 4 ? 0.120 : 0.020; }

// ---- leaving a multiplex
struct ScanTableState {
    TsTables tables;
    int services = 0, named = 0;
    bool wantNetwork = false;        // the standard sends the network's name (a NIT; ATSC has none)
    bool network = false;            // the network's name is there
    double sinceStart = 0;           // seconds since the lock
    double sinceNames = -1;          // seconds since the first name, -1 none yet
};
enum class ScanLeave { Stay, Complete, NamesLater, GiveUp };

// How long a multiplex whose services have names is still read for the name of its network. The NIT may come only every 10 s, and waiting that
// long at every multiplex without one would double the scan: 3 s is what the scanner has always given it.
constexpr double kScanNetworkSec = 3.0;

// The list is complete when every section of its tables came: a service without a name, or a stream without a network table, used to cost
// three seconds more. Only named services without the name of their network are waited for, up to kScanNetworkSec. patient: the second visit waits
// for names up to the limit; the first one leaves a clean stream without a name table.
inline ScanLeave scanTablesDone(const ScanTableState& s, double limit, bool patient) {
    const bool awaitNetwork = s.wantNetwork && !s.network && s.named > 0 && s.sinceNames <= kScanNetworkSec && s.sinceStart <= limit;
    if (s.services > 0 && s.tables.complete()) return awaitNetwork ? ScanLeave::Stay : ScanLeave::Complete;
    if (s.tables.pat && s.tables.names && s.sinceNames > kScanNetworkSec) return ScanLeave::Complete;   // a programme is listed whose PMT never comes
    if (s.sinceStart > limit) return ScanLeave::GiveUp;
    if (!patient && s.tables.pat && s.tables.pmt && !s.tables.names && s.tables.cleanSeconds > 2.6) return ScanLeave::NamesLater;
    return ScanLeave::Stay;
}

// ---- the short visit: how long to wait for a lock, seconds since the reset
struct ScanPatience { double noSign, withSign; };
inline ScanPatience scanFirstPatience(bool dvb, bool t2) { return !dvb ? ScanPatience{5.0, 5.0} : t2 ? ScanPatience{1.0, 2.0} : ScanPatience{0.6, 2.0}; }

} // namespace dect2
