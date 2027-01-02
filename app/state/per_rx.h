// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// PerRx<T>: what a panel last gave a receiver ("pushed"), once for each receiver (RX 1 .. RX 4). Every panel's tick() runs for every receiver in
// every frame, each with its own engine: with one shared "pushed" value the first receiver got a setting and the others never did (RX 2 had no
// Meshtastic keys, no region, no thresholds). It reads and writes like a plain T of the receiver in turn (plat::gPrefRx); a receiver that is
// closed and opened again has a new engine and starts from the first value (perRxRenew). reset(): every receiver is given the setting again.
// Pure, tested by tests/state/test_per_receiver.cpp.
#pragma once
#include <cstdint>
#include <type_traits>
#include <utility>

namespace plat { extern int gPrefRx; }

inline constexpr int kPerRxSlots = 5;   // RX 1 .. RX 4, and slot 0 for any other id
inline uint32_t gPerRxGen[kPerRxSlots] = {};
inline int perRxSlot(int id) { return id >= 1 && id < kPerRxSlots ? id : 0; }
inline void perRxRenew(int id) { gPerRxGen[perRxSlot(id)]++; }   // the receiver has a new engine: nothing was given to it yet

template <class T> class PerRx {
public:
    PerRx() : PerRx(T{}) {}
    PerRx(T first) : first_(std::move(first)) { reset(); }
    PerRx& operator=(T v) { cur() = std::move(v); return *this; }
    operator const T&() const { return const_cast<PerRx*>(this)->cur(); }
    void reset() { for (int i = 0; i < kPerRxSlots; i++) { v_[i] = first_; gen_[i] = gPerRxGen[i]; } }
    // numbers compare as themselves through the conversion; text needs to be told
    friend bool operator==(const PerRx& a, const T& b) requires(!std::is_arithmetic_v<T>) { return static_cast<const T&>(a) == b; }

private:
    T& cur() {
        const int i = perRxSlot(plat::gPrefRx);
        if (gen_[i] != gPerRxGen[i]) { gen_[i] = gPerRxGen[i]; v_[i] = first_; }
        return v_[i];
    }
    T first_;
    T v_[kPerRxSlots];
    uint32_t gen_[kPerRxSlots] = {};
};
