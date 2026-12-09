// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Combines several single-programme transport streams into one multi-programme
// stream (ISO/IEC 13818-1, ETSI EN 300 468): every input gets a programme of its
// own, with new PIDs and new PAT / PMT / SDT.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace dect2 {

struct TsRemuxInput {
    std::function<bool(uint8_t*)> pop;      // one 188-byte packet, or false
    std::function<double()> rate;           // TS bit/s with nulls, 0 = not running
    std::function<size_t()> queued;         // packets waiting (optional)
    std::function<void()> flush;            // drop the backlog (optional)
    std::string name, provider;             // empty = the input's own
};

struct TsRemuxConfig {
    double outBitrate = 0;
    int firstServiceId = 1;
    int tsid = 1;
    int onid = 0xFF01;
};

class TsRemux {
public:
    TsRemux(std::vector<TsRemuxInput> inputs, const TsRemuxConfig& config);
    void next(uint8_t* pk);                 // exactly one 188-byte packet

    static int pmtPid(int k) { return 0x1000 + k; }
    static int esPidBase(int k) { return 0x100 * (k + 1); }

private:
    using Packet = std::array<uint8_t, 188>;
    struct Table {                          // version bookkeeping of one table
        std::vector<uint8_t> body;
        int version = 0;
        int update(const std::vector<uint8_t>& now);
    };
    struct State {
        bool running = false;
        double credit = 0, share = 0;
        int programme = 0, pmtInPid = -1;
        bool havePmt = false;
        std::map<int, int> pids;            // input PID -> output PID
        int serviceType = 1;
        std::string name, provider;         // learned from the input's SDT
        Table pmt;
    };

    void updateShares();
    void forget(State& s);
    bool take(int k, const uint8_t* in, uint8_t* out);
    bool takePmt(int k, const uint8_t* in, uint8_t* out);
    void queuePat();
    void queueSdt();
    void queueSection(const std::vector<uint8_t>& section, int pid, int& cc);

    std::vector<TsRemuxInput> in_;
    std::vector<State> st_;
    TsRemuxConfig cfg_;
    std::deque<Packet> psi_;
    Table pat_, sdt_;
    int patCc_ = 0, sdtCc_ = 0;
    long patEvery_ = 1, sdtEvery_ = 1, patIn_ = 0, sdtIn_ = 0;
};

} // namespace dect2
