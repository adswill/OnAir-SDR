// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#pragma once
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <vector>

namespace onair::tv {

constexpr size_t kPkt = 188;
constexpr size_t kRingPackets = 40000;   // ~7.5 MB: about 6 s of a 10 Mbit/s service, so a slow decoder start loses nothing

struct TvRing {
    std::mutex mu;
    std::condition_variable cv;
    std::vector<uint8_t> buf = std::vector<uint8_t>(kRingPackets * kPkt);
    size_t head = 0, count = 0;           // packets: oldest at head
    std::vector<uint8_t> want = std::vector<uint8_t>(8192, 0);
    bool all = false;                     // every PID (no service picked yet: nothing is kept)
    bool active = false;
    uint64_t seen = 0, kept = 0, dropped = 0;
    double streamSecs = 0;

    void push(const uint8_t* pk, size_t n, double secs) {
        std::lock_guard<std::mutex> lk(mu);
        seen += n;
        streamSecs += secs;
        const size_t before = count;
        for (size_t i = 0; i < n; i++) {
            const uint8_t* p = pk + i * kPkt;
            if (p[0] != 0x47) continue;
            const int pid = ((p[1] & 0x1F) << 8) | p[2];
            if (!all && !want[(size_t)pid]) continue;
            if (count == kRingPackets) { head = (head + 1) % kRingPackets; count--; dropped++; }   // the reader is too slow: lose the oldest
            const size_t slot = (head + count) % kRingPackets;
            std::copy_n(p, kPkt, buf.data() + slot * kPkt);
            count++; kept++;
        }
        if ((!before && count) || (before < kBatch && count >= kBatch)) cv.notify_one();
    }

    // DTMB delivers a few packets per codeword. While the player is idle, give adjacent
    // codewords up to 2 ms to arrive together, never extending the caller's deadline.
    static constexpr size_t kBatch = 12;
    // The mutex is released by each wait. Recheck both the selection and the
    // queue under the lock when deciding whether a second wait makes sense.
    bool partialBatch() const { return active && count > 0 && count < kBatch; }
    int readPackets(std::vector<uint8_t>& out, size_t want, int timeoutMs) {
        out.clear();
        if (!want) return 0;
        using Clock = std::chrono::steady_clock;
        using Ms = std::chrono::milliseconds;
        std::unique_lock<std::mutex> lk(mu);
        if (active && !count && timeoutMs > 0) {
            const auto deadline = Clock::now() + Ms(timeoutMs);
            cv.wait_until(lk, deadline, [this] { return count || !active; });
            if (want >= kBatch && partialBatch()) {
                cv.wait_until(lk, std::min(deadline, Clock::now() + Ms(2)), [this] { return count >= kBatch || !active; });
            }
        }
        if (!active) return -1;
        const size_t n = std::min(want, count);
        const size_t first = std::min(n, kRingPackets - head);
        out.insert(out.end(), buf.data() + head * kPkt, buf.data() + (head + first) * kPkt);
        if (n > first) out.insert(out.end(), buf.data(), buf.data() + (n - first) * kPkt);
        head = (head + n) % kRingPackets;
        count -= n;
        return (int)out.size();
    }
    void clear() { head = 0; count = 0; }
};

} // namespace onair::tv
