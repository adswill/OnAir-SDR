// DVB-S/S2 receiver front end: input samples at any rate -> matched filter output at one sample per symbol (timing recovered).
#pragma once
#include "dvbs_dsp.h"
#include <atomic>
#include <memory>

namespace dect2 {
namespace dvbs {

class DvbsFront {
public:
    DvbsFront();
    ~DvbsFront();
    DvbsFront(const DvbsFront&) = delete;
    DvbsFront& operator=(const DvbsFront&) = delete;

    struct Config {
        double fs = 10e6;
        double symbolRate = 5e6;
        double centerHz = 0;       // the carrier relative to the centre of the input
        double rollOff = 0.35;
    };
    void configure(const Config& c);
    void reset();                                           // keeps the configuration, forgets the signal
    void setThreaded(bool on);                              // optional 1-block pipeline: Mix+Poly on caller, SymbolTimer on worker thread
    void flush(std::vector<cf32>* out = nullptr);           // waits for any in-flight pipelined SymbolTimer block
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends symbols
    const Config& config() const { return c_; }
    SymbolTimer& timer() { flush(); return timer_; }
    const SymbolTimer& timer() const { return timer_; }
    void setTimingLoop(double bnT, double zeta, bool decimate = false) { flush(); timer_.setLoop(bnT, zeta, decimate); }
    void setRollOff(double rollOff) { if (std::fabs(rollOff - c_.rollOff) < 1e-3) return; flush(); c_.rollOff = rollOff; timer_.setRollOff(rollOff); eq_.restartAcquisition(); }
    void setEqualizerEnabled(bool on) { flush(); eq_.setEnabled(on); }
    void unfreezeEqualizer() { flush(); eq_.setFrozen(false); }
    void getEqualizerTaps(float wr[CmaEqualizer::kTaps], float wi[CmaEqualizer::kTaps]) { flush(); eq_.getTaps(wr, wi); }
    void setEqualizerTaps(const float wr[CmaEqualizer::kTaps], const float wi[CmaEqualizer::kTaps], bool freeze) { flush(); eq_.setTaps(wr, wi, freeze); }
    float timingErrorRms() const { return errRmsSnap_.load(std::memory_order_relaxed); }
    int halfbands() const { return (int)hb_.size(); }
    double fs1() const { return fs1_; }
    // the symbol rate the timing loop follows: nominal rate times (1 + offset)
    double symbolRateNow() const { return c_.symbolRate * (1.0 + rateOffsetSnap_.load(std::memory_order_relaxed)); }
    // Folds the loop's rate offset into the resampler so that the loop works around zero again (call once in a while)
    void recentre();
    void setCenter(double hz) { mix_.setFrequency(hz); c_.centerHz = hz; }

private:
    struct Pipe;
    Config c_;
    double fs1_ = 0;
    bool bypass_ = false;
    bool threaded_ = false;
    MixDc mix_;
    std::vector<Halfband> hb_;
    std::vector<SplitBuf> stage_;
    PolyResampler rs_;
    SymbolTimer timer_;
    CmaEqualizer eq_;
    SplitBuf a_, b_, two_;
    std::atomic<double> rateOffsetSnap_{0.0};
    std::atomic<float> errRmsSnap_{0.f};
    std::unique_ptr<Pipe> pipe_;
};

} // namespace dvbs
} // namespace dect2
