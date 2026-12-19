// DVB-S/S2 receiver front end, see dvbs_front.h.
#include "dvbs_front.h"
#include "dect2/common/platform.h"
#include "dect2/common/thread_name.h"
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace dect2 {
namespace dvbs {

struct DvbsFront::Pipe {
    std::mutex mu;
    std::condition_variable workCv, doneCv;
    std::thread th;
    bool stop = false;
    bool busy = false;
    bool hasResult = false;
    SplitBuf twoWork;
    std::vector<cf32> symWork;
    std::vector<cf32> pending;   // symbols preserved when flush(nullptr) is called (e.g. setTimingLoop / recentre)

    // Helper thread for splitting PolyResampler work in half on wide carriers.
    std::mutex rsMu;
    std::condition_variable rsWorkCv, rsDoneCv;
    std::thread rsTh;
    bool rsStop = false;
    bool rsBusy = false;
    size_t rsKBegin = 0, rsKEnd = 0, rsBase = 0;
    double rsPos0 = 0;
    SplitBuf* rsOut = nullptr;
};

DvbsFront::DvbsFront() = default;
DvbsFront::~DvbsFront() { setThreaded(false); }

void DvbsFront::setThreaded(bool on) {
    if (on == threaded_) return;
    flush();
    if (!on) {
        if (pipe_) {
            {
                std::lock_guard<std::mutex> lk(pipe_->mu);
                pipe_->stop = true;
            }
            pipe_->workCv.notify_one();
            if (pipe_->th.joinable()) pipe_->th.join();
            {
                std::lock_guard<std::mutex> lk(pipe_->rsMu);
                pipe_->rsStop = true;
            }
            pipe_->rsWorkCv.notify_one();
            if (pipe_->rsTh.joinable()) pipe_->rsTh.join();
            pipe_.reset();
        }
        threaded_ = false;
        return;
    }
    pipe_ = std::make_unique<Pipe>();
    Pipe* p = pipe_.get();
    p->th = dect2::namedThread("onair-dvbs-ft", [this, p] {
        dect2::setThreadPriority(dect2::ThreadPriority::Realtime);
        std::unique_lock<std::mutex> lk(p->mu);
        for (;;) {
            p->workCv.wait(lk, [&] { return p->busy || p->stop; });
            if (p->stop) return;
            lk.unlock();
            timer_.process(p->twoWork, p->symWork);
            if (!p->symWork.empty()) eq_.process(p->symWork.data(), p->symWork.size());
            rateOffsetSnap_.store(timer_.rateOffset(), std::memory_order_relaxed);
            errRmsSnap_.store(timer_.errorRms(), std::memory_order_relaxed);
            lk.lock();
            p->busy = false;
            p->doneCv.notify_one();
        }
    });
    p->rsTh = dect2::namedThread("onair-dvbs-rs", [this, p] {
        dect2::setThreadPriority(dect2::ThreadPriority::High);
        std::unique_lock<std::mutex> lk(p->rsMu);
        for (;;) {
            p->rsWorkCv.wait(lk, [&] { return p->rsBusy || p->rsStop; });
            if (p->rsStop) return;
            const size_t kb = p->rsKBegin, ke = p->rsKEnd, base = p->rsBase;
            const double pos0 = p->rsPos0;
            SplitBuf* out = p->rsOut;
            lk.unlock();
            rs_.computeRange(kb, ke, pos0, *out, base);
            lk.lock();
            p->rsBusy = false;
            p->rsDoneCv.notify_one();
        }
    });
    threaded_ = true;
}

void DvbsFront::flush(std::vector<cf32>* out) {
    if (!pipe_) return;
    std::unique_lock<std::mutex> lk(pipe_->mu);
    pipe_->doneCv.wait(lk, [&] { return !pipe_->busy; });
    if (pipe_->hasResult) {
        if (!pipe_->symWork.empty()) {
            if (pipe_->pending.empty()) pipe_->pending.swap(pipe_->symWork);
            else pipe_->pending.insert(pipe_->pending.end(), pipe_->symWork.begin(), pipe_->symWork.end());
        }
        pipe_->symWork.clear();
        pipe_->hasResult = false;
    }
    if (out && !pipe_->pending.empty()) {
        if (out->empty()) out->swap(pipe_->pending);
        else out->insert(out->end(), pipe_->pending.begin(), pipe_->pending.end());
        pipe_->pending.clear();
    }
}

void DvbsFront::configure(const Config& c) {
    flush();
    c_ = c;
    mix_.configure(c.fs, c.centerHz);
    // decimate by two while at least three samples per symbol remain
    int k = 0;
    while (c.fs / (double)(1 << (k + 1)) >= 3.0 * c.symbolRate && k < 8) k++;
    hb_.assign((size_t)k, Halfband());
    stage_.assign((size_t)k + 1, SplitBuf());
    fs1_ = c.fs / (double)(1 << k);
    // Use compact L1-friendly phase banks only on wideband carriers (>=10 Msym/s);
    // keep full 1024-phase banks at lower rates so weak-signal and high-order S2X tests are unaffected.
    const bool fastBank = c.symbolRate >= 10e6;
    rs_.configure(fs1_ / (2.0 * c.symbolRate), fastBank ? 256 : 1024);
    // exactly two samples per symbol: the resampler would be an identity (its phase-0 taps are a unit impulse), so the samples go to the timing loop as
    // they are and the loop absorbs the small symbol rate offset of the transmitter (about 0.14 CPU-s per s at 10 Msps, 5 Msym/s)
    bypass_ = false;   // was: skip the resampler at exactly 2 samples per symbol: lost VL-SNR (dvbs_vlsnr) lock, the loop alone cannot absorb the offset
    // the matched filter spans 2 * hs symbols: the tails of a root raised cosine pulse fall off more slowly the smaller the roll-off, so a small
    // roll-off needs a longer filter (the truncation stays below -40 dB; each symbol of span costs four multiply-adds per sample of the filter)
    const int hs = c.rollOff >= 0.30 ? 6 : c.rollOff >= 0.20 ? 8 : c.rollOff >= 0.10 ? 10 : 12;
    timer_.configure(c.rollOff, hs, fastBank ? 128 : 1024);
    reset();
}

void DvbsFront::reset() {
    flush();
    mix_.reset();
    for (auto& h : hb_) h.reset();
    rs_.reset();
    timer_.reset();
    eq_.reset();
    a_.clear(); b_.clear(); two_.clear();
    if (pipe_) { pipe_->twoWork.clear(); pipe_->symWork.clear(); pipe_->pending.clear(); }
    rateOffsetSnap_.store(0.0, std::memory_order_relaxed);
    errRmsSnap_.store(0.f, std::memory_order_relaxed);
}

void DvbsFront::recentre() {
    if (bypass_) return;                  // no resampler: the loop keeps the offset itself
    flush();
    const double off = timer_.rateOffset();
    // the loop found that the symbols come (1 + off) times faster than nominal: the resampler should produce 2 samples per real symbol
    c_.symbolRate *= (1.0 + off);
    rs_.setRatio(fs1_ / (2.0 * c_.symbolRate));
    timer_.shiftIntegrator(off);
    rateOffsetSnap_.store(timer_.rateOffset(), std::memory_order_relaxed);
}

void DvbsFront::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    if (threaded_ && !bypass_ && n >= 4096 && pipe_) {
        two_.clear();
        const size_t chunk = hb_.empty() ? 65536 : 4096;
        size_t done = 0;
        while (done < n) {
            const size_t m = std::min<size_t>(chunk, n - done);
            a_.clear();
            mix_.process(x + done, m, a_);
            done += m;
            SplitBuf* cur = &a_;
            for (size_t k = 0; k < hb_.size(); k++) {
                stage_[k].clear();
                hb_[k].process(*cur, cur->size(), stage_[k]);
                cur = &stage_[k];
            }
            double pos0 = 0;
            size_t base = 0;
            const size_t total = rs_.prepare(*cur, cur->size(), two_, pos0, base);
            if (total >= 8192) {
                const size_t mid = total / 2;
                {
                    std::lock_guard<std::mutex> rlk(pipe_->rsMu);
                    pipe_->rsKBegin = mid;
                    pipe_->rsKEnd = total;
                    pipe_->rsPos0 = pos0;
                    pipe_->rsBase = base;
                    pipe_->rsOut = &two_;
                    pipe_->rsBusy = true;
                }
                pipe_->rsWorkCv.notify_one();
                rs_.computeRange(0, mid, pos0, two_, base);
                std::unique_lock<std::mutex> rlk(pipe_->rsMu);
                pipe_->rsDoneCv.wait(rlk, [&] { return !pipe_->rsBusy; });
                rs_.finish(pos0 + (double)total * rs_.ratio());
            } else if (total > 0) {
                rs_.computeRange(0, total, pos0, two_, base);
                rs_.finish(pos0 + (double)total * rs_.ratio());
            }
        }
        std::unique_lock<std::mutex> lk(pipe_->mu);
        pipe_->doneCv.wait(lk, [&] { return !pipe_->busy; });
        if (!pipe_->pending.empty()) {
            if (out.empty()) out.swap(pipe_->pending);
            else out.insert(out.end(), pipe_->pending.begin(), pipe_->pending.end());
            pipe_->pending.clear();
        }
        if (pipe_->hasResult && !pipe_->symWork.empty()) {
            if (out.empty()) out.swap(pipe_->symWork);
            else out.insert(out.end(), pipe_->symWork.begin(), pipe_->symWork.end());
            pipe_->symWork.clear();
        }
        pipe_->twoWork.re.swap(two_.re);
        pipe_->twoWork.im.swap(two_.im);
        pipe_->busy = true;
        pipe_->hasResult = true;
        lk.unlock();
        pipe_->workCv.notify_one();
        return;
    }

    if (pipe_) flush(&out);
    size_t done = 0;
    while (done < n) {
        const size_t m = std::min<size_t>(4096, n - done);
        a_.clear();
        mix_.process(x + done, m, a_);
        done += m;
        SplitBuf* cur = &a_;
        for (size_t k = 0; k < hb_.size(); k++) {
            stage_[k].clear();
            hb_[k].process(*cur, cur->size(), stage_[k]);
            cur = &stage_[k];
        }
        if (bypass_) {
            const size_t base = out.size();
            timer_.process(*cur, out);
            eq_.process(out.data() + base, out.size() - base);
            continue;
        }
        two_.clear();
        rs_.process(*cur, cur->size(), two_);
        const size_t base = out.size();
        timer_.process(two_, out);
        eq_.process(out.data() + base, out.size() - base);
    }
    rateOffsetSnap_.store(timer_.rateOffset(), std::memory_order_relaxed);
    errRmsSnap_.store(timer_.errorRms(), std::memory_order_relaxed);
}

} // namespace dvbs
} // namespace dect2
