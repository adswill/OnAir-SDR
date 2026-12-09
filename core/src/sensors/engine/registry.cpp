// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "decoders.h"
#include <algorithm>

namespace dect2::subghz {

namespace {
struct TableRow {
    unsigned num;
    const char* name;
    Coding coding;
    float shortUs, longUs, resetUs, gapUs, syncUs, toleranceUs;
    unsigned priority, state;
    const char* fields;
};

const TableRow kTable[] = {
#include "protocol_table.inc"
};

const std::vector<Device>& registry() {
    static const std::vector<Device> devices = [] {
        std::vector<Device> out;
        for (const TableRow& r : kTable) {
            Device d;
            d.num = r.num;
            d.name = r.name;
            d.coding = r.coding;
            d.timing = Timing{r.shortUs, r.longUs, r.resetUs, r.gapUs, r.syncUs, r.toleranceUs};
            d.priority = r.priority;
            d.state = (DefaultState)r.state;
            d.fields = r.fields;
            d.decode = builtinDecoder(r.num);
            out.push_back(std::move(d));
        }
        return out;
    }();
    return devices;
}
}

size_t protocolCount() { return registry().size(); }
const Device& protocol(size_t index) { return registry()[index]; }

DeviceSet::DeviceSet() : on_(protocolCount()), stats_(protocolCount()) { resetToDefaults(); }

bool DeviceSet::enabled(unsigned num) const { return num >= 1 && num <= on_.size() && on_[num - 1]; }

void DeviceSet::setEnabled(unsigned num, bool on) {
    if (num < 1 || num > on_.size() || protocol(num - 1).state == DefaultState::Hidden) return;
    on_[num - 1] = on;
}

void DeviceSet::select(const std::vector<unsigned>& nums) {
    std::fill(on_.begin(), on_.end(), 0);
    for (const unsigned n : nums) setEnabled(n, true);
}

void DeviceSet::enableAll(bool includeDefaultOff) {
    for (size_t i = 0; i < on_.size(); i++) {
        const DefaultState s = protocol(i).state;
        on_[i] = s == DefaultState::On || (includeDefaultOff && s != DefaultState::Hidden);
    }
}

void DeviceSet::resetToDefaults() { enableAll(false); }

void DeviceSet::addCustom(Device d) {
    custom_.push_back(std::move(d));
    customStats_.push_back(DeviceStats());
}

void DeviceSet::clearCustom() {
    custom_.clear();
    customStats_.clear();
}

DeviceStats DeviceSet::stats(unsigned num) const { return num >= 1 && num <= stats_.size() ? stats_[num - 1] : DeviceStats(); }
DeviceStats DeviceSet::customStats(size_t index) const { return index < customStats_.size() ? customStats_[index] : DeviceStats(); }

void DeviceSet::resetStats() {
    std::fill(stats_.begin(), stats_.end(), DeviceStats());
    std::fill(customStats_.begin(), customStats_.end(), DeviceStats());
}

std::vector<DeviceSet::Entry> DeviceSet::active() {
    std::vector<Entry> out;
    for (size_t i = 0; i < on_.size(); i++)
        if (on_[i] && protocol(i).decode) out.push_back({&protocol(i), &stats_[i]});
    for (size_t i = 0; i < custom_.size(); i++)
        if (custom_[i].decode) out.push_back({&custom_[i], &customStats_[i]});
    return out;
}

int DeviceSet::runOne(const Entry& e, BitRows& rows, const RecordSink& sink) {
    DeviceStats& s = *e.stats;
    s.tries++;
    const int got = e.dev->decode(rows, sink);
    if (got > 0) {
        s.successes++;
        s.records += (unsigned)got;
        return got;
    }
    if (got == kRejectLength) s.badLength++;
    else if (got == kRejectNotMine) s.notMine++;
    else if (got == kRejectIntegrity) s.badIntegrity++;
    else if (got == kRejectContent) s.badContent++;
    return 0;
}

int DeviceSet::decode(const Package& p, const RecordSink& sink) {
    std::vector<Entry> list = active();
    list.erase(std::remove_if(list.begin(), list.end(), [&](const Entry& e) { return isFsk(e.dev->coding) != p.fsk; }), list.end());
    std::stable_sort(list.begin(), list.end(), [](const Entry& a, const Entry& b) { return a.dev->priority < b.dev->priority; });
    int total = 0;
    for (size_t i = 0; i < list.size(); i++) {
        if (total && list[i].dev->priority != list[i - 1].dev->priority) break;   // an earlier tier has already read this package
        const Entry& e = list[i];
        slice(p, e.dev->coding, e.dev->timing, [&](BitRows& rows) { total += runOne(e, rows, sink); });
    }
    return total;
}

int DeviceSet::decodeRows(const BitRows& rows, const RecordSink& sink) {
    std::vector<Entry> list = active();
    std::stable_sort(list.begin(), list.end(), [](const Entry& a, const Entry& b) { return a.dev->priority < b.dev->priority; });
    int total = 0;
    for (size_t i = 0; i < list.size(); i++) {
        if (total && list[i].dev->priority != list[i - 1].dev->priority) break;
        BitRows copy = rows;   // decoders may change the rows they are given
        total += runOne(list[i], copy, sink);
    }
    return total;
}

}  // namespace dect2::subghz
