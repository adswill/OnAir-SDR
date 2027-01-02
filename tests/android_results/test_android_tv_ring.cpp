// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The player and the packet tap without Android or a receiver.
#include "../../android/native/src/tv_ring.h"
#include "../common/test_util.h"
#include <thread>

using namespace onair::tv;

static void checkOverflow(TvRing& ring, std::vector<uint8_t>& out) {
    // A full queue loses the oldest packet only. The two ends of a wrapped read must still line up.
    std::vector<uint8_t> burst((kRingPackets + 1) * kPkt);
    for (size_t i = 0; i <= kRingPackets; ++i) {
        burst[i * kPkt] = 0x47;
        burst[i * kPkt + 2] = 42;
        burst[i * kPkt + 3] = (uint8_t)i;
    }
    ring.push(burst.data(), kRingPackets + 1, 0);
    CHECK(ring.dropped == 1 && ring.count == kRingPackets, "drop one oldest packet on overflow");
    CHECK(ring.readPackets(out, kRingPackets, 0) == (int)(kRingPackets * kPkt) &&
          std::equal(out.begin(), out.end(), burst.begin() + kPkt, burst.end()), "preserve the newest complete packets");
}

static void checkConcurrentRead(TvRing& ring, std::vector<uint8_t>& out, const std::vector<uint8_t>& pk) {
    std::thread producer([&] {
        for (size_t i = 0; i < TvRing::kBatch; i++) ring.push(pk.data() + i * kPkt, 1, 0);
    });
    std::vector<uint8_t> stream;
    while (stream.size() < pk.size() && ring.readPackets(out, 700, 1000) > 0) stream.insert(stream.end(), out.begin(), out.end());
    producer.join();
    CHECK(stream == pk, "no missing, duplicate or reordered packets");
}

int main() {
    TvRing ring;
    std::vector<uint8_t> out;
    CHECK(ring.readPackets(out, 700, 0) == -1, "closed");
    ring.active = true;
    ring.want[42] = 1;
    std::vector<uint8_t> pk(TvRing::kBatch * kPkt);
    for (size_t i = 0; i < TvRing::kBatch; i++) {
        pk[i * kPkt] = 0x47;
        pk[i * kPkt + 2] = 42;
        pk[i * kPkt + 3] = (uint8_t)i;
    }
    ring.head = kRingPackets - 3;
    ring.push(pk.data(), TvRing::kBatch, 0);
    CHECK(ring.readPackets(out, 5, 0) == 5 * kPkt && out == std::vector<uint8_t>(pk.begin(), pk.begin() + 5 * kPkt), "wrap and short destination");
    CHECK(ring.readPackets(out, 700, 0) == (TvRing::kBatch - 5) * kPkt && out == std::vector<uint8_t>(pk.begin() + 5 * kPkt, pk.end()), "remaining packets");
    CHECK(ring.readPackets(out, 700, 1) == 0 && out.empty(), "timeout clears old bytes");
    checkConcurrentRead(ring, out, pk);
    pk[2] = 43;
    ring.push(pk.data(), 2, 0);
    CHECK(ring.readPackets(out, 700, 0) == kPkt && out[3] == 1, "filter and immediate partial read");
    checkOverflow(ring, out);
    std::thread stop([&] {
        std::lock_guard<std::mutex> lk(ring.mu);
        ring.active = false;
        ring.cv.notify_all();
    });
    CHECK(ring.readPackets(out, 700, 1000) == -1, "service deselected");
    stop.join();
    return testSummary("android_tv_ring");
}
