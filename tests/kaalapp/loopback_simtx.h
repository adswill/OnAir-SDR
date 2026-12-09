// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Test stand-in for SimTX's "GNU Radio IQ" input: a TCP server on 127.0.0.1 that takes bare float32 IQ, the way a radio's sink takes it.
//   paced = true:  hardware-like. After `prefillSec` of signal arrived it takes samples at exactly the sample rate by the wall clock (a radio's DAC).
//                  When the clock wants a sample and the socket has none, that is a starvation: the signal on the air has a hole. The longest hole is the
//                  number that shows as a dropout on a spectrum. Its receive buffer is small on purpose (a radio program does not hold seconds of signal).
//   paced = false: takes whatever arrives at once; only the arrival times and the signal are measured.
// Both: the envelope of the signal that was taken. A window of one OFDM symbol is compared with the running level (about one second); a window below half of it
// is a dip, and the longest run of such windows is the length of the dip.
#pragma once
#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

namespace kaaltest {

struct SimTxOptions {
    bool paced = true;
    double rate = 48000;
    double prefillSec = 0.25;          // paced: signal that must have arrived before the clock starts
    int rcvBuf = 65536;                // bytes
    int symbolSamples = 0;             // envelope window: one OFDM symbol at the link rate (0: no envelope check)
    double warmupSec = 2.0;            // the envelope is not judged before this
    double readStallAtSec = 0;         // > 0: once, after this much signal arrived, the far end stops reading for readStallSec (a stalled server or link)
    double readStallSec = 0;
    // throttled (paced only): between throttleFromSec and throttleUntilSec after the connection the far end's clock runs at `throttle` times the sample rate,
    // so a far end that is slower than the signal (a loaded SimTX, a poor link) makes the sender's writes wait. throttleUntilSec <= 0: to the end.
    double throttle = 1.0, throttleFromSec = 0, throttleUntilSec = 0;
};

struct SimTxResult {
    uint64_t samples = 0;
    double starveMaxMs = 0, starveTotalMs = 0;
    int starveEvents = 0;
    double arrivalGapMaxMs = 0;        // longest time between two reads that returned data
    int dipEvents = 0;
    double dipMaxMs = 0, dipMinRatio = 1;
    double seconds = 0;
    double zeroRunMaxMs = 0;           // longest run of exact-zero samples in the signal that was taken (a zero-filled block or a stalled link)
    double zeroRunAtSec = 0;           // where in the stream it was
};

class LoopbackSimTx {
public:
    ~LoopbackSimTx() { stop(); }
    int start(const SimTxOptions& o) {   // returns the port, 0 on failure
        o_ = o;
        lis_ = ::socket(AF_INET, SOCK_STREAM, 0);
        if (lis_ < 0) return 0;
        int one = 1;
        setsockopt(lis_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        sockaddr_in a{};
        a.sin_family = AF_INET; a.sin_port = 0; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (::bind(lis_, (sockaddr*)&a, sizeof a) != 0 || ::listen(lis_, 1) != 0) return 0;
        socklen_t l = sizeof a;
        getsockname(lis_, (sockaddr*)&a, &l);
        port_ = ntohs(a.sin_port);
        run_ = true;
        th_ = std::thread([this] { loop(); });
        return port_;
    }
    void stop() {
        run_ = false;
        if (th_.joinable()) th_.join();
        if (lis_ >= 0) { ::close(lis_); lis_ = -1; }
    }
    SimTxResult result() const { std::lock_guard<std::mutex> l(mu_); return r_; }

private:
    using Clock = std::chrono::steady_clock;
    void loop() {
        int fd = -1;
        fcntl(lis_, F_SETFL, fcntl(lis_, F_GETFL) | O_NONBLOCK);
        while (run_ && fd < 0) {
            fd = ::accept(lis_, nullptr, nullptr);
            if (fd < 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        if (fd < 0) return;
        if (o_.paced) setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &o_.rcvBuf, sizeof o_.rcvBuf);
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
        std::vector<uint8_t> buf(1 << 20);
        size_t have = 0;   // bytes of a partial sample kept from the last read
        const double rate = o_.rate;
        bool started = !o_.paced;
        auto last = Clock::now(), lastData = Clock::time_point{};
        double budget = 0;   // samples the clock has asked for and not yet been given
        double starveRun = 0;
        auto closeRun = [&] {
            if (starveRun > 0.0005) { std::lock_guard<std::mutex> l(mu_); r_.starveEvents++; if (starveRun * 1000 > r_.starveMaxMs) r_.starveMaxMs = starveRun * 1000; }
            starveRun = 0;
        };
        bool stalledOnce = false;
        const auto t0 = Clock::now();
        while (run_) {
            if (!stalledOnce && o_.readStallAtSec > 0 && o_.readStallSec > 0) {
                bool due;
                { std::lock_guard<std::mutex> l(mu_); due = r_.seconds >= o_.readStallAtSec; }
                if (due) {
                    stalledOnce = true;
                    const auto until = Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(o_.readStallSec));
                    while (run_ && Clock::now() < until) std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    last = Clock::now(); budget = 0;   // the radio's clock held still with its data: not a starvation, the link was down
                    lastData = Clock::time_point{};
                }
            }
            const auto now = Clock::now();
            const double dt = std::chrono::duration<double>(now - last).count();
            last = now;
            size_t want = buf.size() / 8;
            double factor = 1.0;
            if (o_.throttle != 1.0) {
                const double since = std::chrono::duration<double>(now - t0).count();
                if (since >= o_.throttleFromSec && (o_.throttleUntilSec <= 0 || since < o_.throttleUntilSec)) factor = o_.throttle;
            }
            if (started && o_.paced) { budget += dt * rate * factor; want = (size_t)std::min<double>(budget, (double)want); }
            size_t got = 0;
            if (want > 0) {
                const long long r = ::recv(fd, buf.data() + have, want * 8 - have, 0);
                if (r > 0) {
                    const size_t bytes = have + (size_t)r;
                    got = bytes / 8;
                    have = bytes % 8;
                    process((const std::complex<float>*)buf.data(), got);
                    have = bytes - got * 8;
                    if (have) std::memmove(buf.data(), buf.data() + got * 8, have);
                    if (lastData.time_since_epoch().count() != 0) {
                        const double g = std::chrono::duration<double, std::milli>(now - lastData).count();
                        std::lock_guard<std::mutex> l(mu_);
                        if (g > r_.arrivalGapMaxMs) r_.arrivalGapMaxMs = g;
                    }
                    lastData = now;
                } else if (r == 0) break;
            }
            if (!started) {
                std::lock_guard<std::mutex> l(mu_);
                if (r_.samples >= (uint64_t)(o_.prefillSec * rate)) { started = true; last = Clock::now(); budget = 0; }
            } else if (o_.paced) {
                budget -= (double)got;
                if (budget > 0.002 * rate) {   // the clock wanted more than the socket had: the signal has a hole, and the clock waits for the data
                    starveRun += dt;
                    { std::lock_guard<std::mutex> l(mu_); r_.starveTotalMs += dt * 1000; }
                    budget = 0;
                } else closeRun();
            }
            if (got == 0) std::this_thread::sleep_for(std::chrono::microseconds(500));
        }
        closeRun();
        ::close(fd);
    }
    void process(const std::complex<float>* x, size_t n) {
        std::lock_guard<std::mutex> l(mu_);
        r_.samples += n;
        r_.seconds = (double)r_.samples / o_.rate;
        for (size_t i = 0; i < n; i++) {   // exact zeros: the samples were never made (silence fill), not an amplitude dip
            if (x[i].real() == 0.f && x[i].imag() == 0.f) { zeroRun_++; const double ms = (double)zeroRun_ * 1000.0 / o_.rate; if (ms > r_.zeroRunMaxMs) { r_.zeroRunMaxMs = ms; r_.zeroRunAtSec = (double)(r_.samples - n + i) / o_.rate; } }
            else zeroRun_ = 0;
        }
        if (o_.symbolSamples < 8) return;
        const size_t S = (size_t)o_.symbolSamples / 4;
        for (size_t i = 0; i < n; i++) {
            subSum_ += (double)std::norm(x[i]);
            if (++subN_ < S) continue;
            sub_[subIdx_ & 3] = subSum_ / (double)S;
            subIdx_++;
            subSum_ = 0; subN_ = 0;
            if (subIdx_ < 4) continue;
            const double pw = (sub_[0] + sub_[1] + sub_[2] + sub_[3]) / 4;
            const double t = (double)subIdx_ * (double)S / o_.rate;
            if (ref_ <= 0) { ref_ = pw; continue; }
            const double dtS = (double)S / o_.rate;
            if (t > o_.warmupSec) {
                const double ratio = pw / ref_;
                if (ratio < r_.dipMinRatio) r_.dipMinRatio = ratio;
                if (ratio < 0.5) { if (dipRun_ == 0) r_.dipEvents++; dipRun_++; r_.dipMaxMs = std::max(r_.dipMaxMs, (double)dipRun_ * dtS * 1000); }
                else dipRun_ = 0;
            } else dipRun_ = 0;
            if (pw > 0.5 * ref_) ref_ += (pw - ref_) * std::min(1.0, dtS / 1.0);   // a dip does not pull the running level down
        }
    }
    SimTxOptions o_;
    int lis_ = -1, port_ = 0;
    std::atomic<bool> run_{false};
    std::thread th_;
    mutable std::mutex mu_;
    SimTxResult r_;
    double sub_[4] = {0, 0, 0, 0}, subSum_ = 0, ref_ = 0;
    size_t subN_ = 0, subIdx_ = 0, dipRun_ = 0, zeroRun_ = 0;
};

}  // namespace kaaltest
#endif
