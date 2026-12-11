// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_l2_frame.h"

namespace dect2 { namespace hdr {

namespace {
constexpr int kLongFrame = 72000;
// Any two defined sequences differ in many more than twice this many places, so a match stays unambiguous
constexpr int kMaxPciErrors = 3;

// Calls fn(frame index, payload index or -1, header index or -1) for every bit of the frame
template <class Fn> void walk(const PciLayout& l, int frameBits, Fn fn) {
    int h = 0, p = 0;
    for (int i = 0; i < frameBits; i++) {
        if (h < l.count && i == l.first + h * l.step) fn(i, -1, h++);
        else fn(i, p++, -1);
    }
}
}

bool pciLayout(int frameBits, PciLayout& l) {
    const int rest = frameBits % 8;
    l.count = rest == 0 ? 24 : rest == 7 ? 23 : 22;
    if (frameBits >= kLongFrame) {
        l.first = rest == 0 ? frameBits - 30000 : 8 * (frameBits / 8) - 29999;
        l.step = rest == 0 ? 1248 : rest == 7 ? 1304 : 1360;   // the table gives the gap between header bits: one less
    } else {
        l.first = 120;
        // step = gap + 1
        l.step = rest == 0 ? (frameBits - 120) / 24 : (frameBits / 8 - 14) / l.count * 8;
    }
    return l.step > 0 && l.first + (l.count - 1) * l.step < frameBits;
}

int pduBytes(int frameBits) {
    PciLayout l;
    return pciLayout(frameBits, l) ? (frameBits - l.count) / 8 : 0;
}

void packTransfer(const std::vector<uint8_t>& pdu, uint32_t pci, int frameBits, uint8_t* bits) {
    PciLayout l;
    if (!pciLayout(frameBits, l)) return;
    walk(l, frameBits, [&](int i, int p, int h) {
        if (h >= 0) bits[i] = (pci >> (23 - h)) & 1;
        else bits[i] = (size_t)(p / 8) < pdu.size() ? (pdu[(size_t)(p / 8)] >> (p % 8)) & 1 : 0;
    });
}

bool unpackTransfer(const uint8_t* bits, int frameBits, std::vector<uint8_t>& pdu, uint32_t& pci) {
    pci = 0;
    PciLayout l;
    if (!pciLayout(frameBits, l)) { pdu.clear(); return false; }
    const int bytes = pduBytes(frameBits);
    pdu.assign((size_t)bytes, 0);
    walk(l, frameBits, [&](int i, int p, int h) {
        if (h >= 0) pci |= (uint32_t)(bits[i] & 1) << (23 - h);
        else if (p / 8 < bytes) pdu[(size_t)(p / 8)] |= (uint8_t)((bits[i] & 1) << (p % 8));
    });
    return true;
}

int matchPci(uint32_t received, int count, uint32_t& sequence) {
    int best = kMaxPciErrors + 1;
    for (uint32_t cw : {kPciAudio, kPciAudioOpp, kPciAudioFixed, kPciAudioFixedOpp, kPciFixed}) {
        int errors = 0;
        for (int h = 0; h < count && h < 24; h++) errors += ((received ^ cw) >> (23 - h)) & 1;
        if (errors < best) { best = errors; sequence = cw; }
    }
    return best <= kMaxPciErrors ? best : -1;
}

}} // namespace dect2::hdr
