// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/engine/device_claims.h"
#include "dect2/common/diag.h"
#include "dect2/source/synth_group.h"
#include <algorithm>
#include <map>
#include <mutex>

namespace dect2 {
namespace {
std::mutex gMu;
std::map<std::string, int> gHeld;
}

std::string deviceClaimKey(const DeviceInfo& d) {
    if (!d.isRadio() && !d.isAudio()) return "";
    std::string id = !d.serial.empty() ? d.serial : !d.nativeArgs.empty() ? d.nativeArgs : !d.soapyArgs.empty() ? d.soapyArgs : d.name;
    // RTL-SDR dongles are sold with one shared serial (00000001): the second one then looked "in use by RX 1" (#328); the name tells them apart, it has the
    // listing position when two are alike. Never the position alone: it changes when any dongle is put in another USB port, and a dongle in use
    // then looked like a second, free one that a receiver tried to open (#1085)
    if (d.board == "rtlsdr" && !d.serial.empty()) id += "@" + d.name;
    // An SDRplay RSPduo has two tuners that two receivers may use at once (#1080): tuner 2 is a device of its own. "Tuner 1" and "Tuner 1 Hi-Z" are
    // two inputs of one tuner, and so are the inputs "#1" of the other RSPs
    if (d.board == "sdrplay" && d.name.find("RSPduo") != std::string::npos && d.nativeArgs.size() > 2 && d.nativeArgs.compare(d.nativeArgs.size() - 2, 2, "#1") == 0) id += "#1";
    return std::to_string((int)d.kind) + "|" + d.board + "|" + id;
}

bool claimDevice(const DeviceInfo& d, int owner, int* holder) {
    const std::string k = deviceClaimKey(d);
    if (k.empty()) return true;
    // a radio group holds its members too: none of them may be open elsewhere, and none can be opened while the group runs
    std::vector<std::string> keys{k};
    if (d.kind == DeviceInfo::Group) for (const auto& m : synthGroupMembers(d)) keys.push_back(deviceClaimKey(m));
    std::lock_guard<std::mutex> lk(gMu);
    for (const auto& kk : keys) {
        auto it = gHeld.find(kk);
        if (it != gHeld.end() && it->second != owner) {
            DIAG_DEBUG(229859, "A receiver asked for a device that receiver %d already holds, so the claim is refused.", it->second);
            if (holder) *holder = it->second;
            return false;
        }
    }
    for (const auto& kk : keys) gHeld[kk] = owner;
    return true;
}

void releaseDevice(int owner) {
    std::lock_guard<std::mutex> lk(gMu);
    for (auto it = gHeld.begin(); it != gHeld.end();) it = it->second == owner ? gHeld.erase(it) : std::next(it);
}

std::string deviceHolderText(int holder) { return holder == kDpdClaimOwner ? "the DPD observation receiver" : holder >= kTxClaimOwner ? "the transmitter" : "RX " + std::to_string(holder); }

std::string radioPreferenceKey(const DeviceInfo& d, const std::vector<DeviceInfo>& devices) {
    // An RTL serial (including a custom one) can belong to two sticks plugged in one at a time.
    // Use a list-local selection for these and for radios without a unique serial. Never save driver arguments.
    if (!d.isRadio() || !d.canReceive || !d.autoPickable() || d.board == "rtlsdr" || d.serial.empty()) return {};
    if (d.serial == "00000001" || d.serial.find_first_not_of('0') == std::string::npos) return {};
    if (d.board.find_first_of("|:\r\n") != std::string::npos || d.serial.find_first_of("|:\r\n") != std::string::npos) return {};
    const auto matches = std::count_if(devices.begin(), devices.end(), [&](const DeviceInfo& other) {
        return other.kind == d.kind && other.board == d.board && other.serial == d.serial;
    });
    if (matches != 1) return {};
    return std::to_string((int)d.kind) + ":" + d.board + ":" + d.serial;
}

int deviceHolder(const DeviceInfo& d) { return deviceHolderOther(d, 0); }

int deviceHolderOther(const DeviceInfo& d, int owner) {
    const std::string k = deviceClaimKey(d);
    if (k.empty()) return 0;
    std::vector<std::string> keys{k};
    if (d.kind == DeviceInfo::Group) for (const auto& m : synthGroupMembers(d)) {
        const std::string mk = deviceClaimKey(m);
        if (!mk.empty()) keys.push_back(mk);
    }
    std::lock_guard<std::mutex> lk(gMu);
    for (const auto& kk : keys) {
        auto it = gHeld.find(kk);
        if (it != gHeld.end() && it->second != owner) return it->second;
    }
    return 0;
}

}
