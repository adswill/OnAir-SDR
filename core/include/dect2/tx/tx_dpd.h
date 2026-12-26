// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Digital predistortion (DPD) for the transmit chain: a memory-polynomial predistorter in front of the radio, trained from an observation of the
// power amplifier's output by an indirect-learning architecture (docs/TX-DPD.md).
//
//   wanted x --> [ predistorter  w ] --> v --> (IQ correction, soft limit) --> radio --> PA --> attenuator --> observation receiver --> y
//                      ^                  |                                                                                          |
//                      |                  +-- history of x and v (the reference) ------------+                                       |
//                      +--------------------- coefficients <-- identification <-- alignment <--+--------------------------------------+
//
// Indirect learning: a postdistorter is fitted that maps the observed output y / G back to the PA input v; the same polynomial is then used as the
// predistorter, so no model of the amplifier is ever built. The model is the memory polynomial
//         v(n) = sum over odd orders k and delays m of  w[k][m] * x(n-m) * |x(n-m)|^(k-1)
// (causal; orders 1, 3, 5, optionally 7; memory 1 to 8 taps).
//
// Two observation set-ups feed it (DpdObserver): a second receiving radio (RTL-SDR, Airspy, a second HackRF ...) beside a half-duplex transmitter,
// or the receive channel of a full-duplex radio (PlutoSDR, LimeSDR, bladeRF, USRP) that is given up to DPD feedback while DPD runs.
//
// The two radios do not share a clock, so every training pass first aligns the observation with the reference: the delay (USB buffers, tens to
// hundreds of ms) by cross-correlation of the signal envelopes, then the sub-sample delay and the sample-clock difference (ppm) by the cross-spectrum
// phase, then the carrier offset between the two local oscillators, then the complex gain of the amplifier chain.
//
// What is NOT here: nothing limits power, frequency or mode (the rest of the transmitter has the same policy). The predistorter can only make the
// signal cleaner: a pass whose alignment is poor, whose fit does not improve on "no predistortion", or whose result would expand the signal beyond
// maxExpansionDb is discarded, and a coefficient set that measures worse than the best one seen is rolled back.
#pragma once
#include "dect2/common/ring.h"
#include <atomic>
#include <complex>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace dect2 {
namespace dpd {

// How the coefficients are found. LeastSquares solves the normal equations of one capture (with an optional memory of earlier captures: lambda);
// Rls and Lms update sample by sample and keep their state from capture to capture (continuous tracking, less exact per capture).
enum class Algo { LeastSquares, Rls, Lms };
// When training happens. Burst: one capture when DPD starts and then every burstIntervalSec (and on trainNow()). Continuous: capture after capture with
// pauseSec between. Frozen: the coefficients are kept as they are; only trainNow() trains.
enum class Adapt { Burst, Continuous, Frozen };
// Where the observation comes from
enum class ObsMode { DualDevice, FullDuplex };

const char* algoName(Algo a);
const char* adaptName(Adapt a);

struct Model {
    std::vector<int> orders{1, 3, 5};   // odd, ascending; the first is 1
    int memory = 3;                     // taps per order (1 .. 8); 0 in a Config: chosen from the signal width (suggestMemory)
    size_t terms() const { return orders.size() * (size_t)memory; }
    bool valid(std::string* why = nullptr) const;
};

struct Config {
    bool enabled = false;
    Model model;
    Algo algo = Algo::LeastSquares;
    Adapt adapt = Adapt::Burst;
    bool bypass = false;                // send the signal unchanged (the coefficients and the training stay as they are)
    double burstIntervalSec = 20;       // Burst: seconds between captures (thermal drift tracking without a busy CPU)
    double pauseSec = 0.5;              // Continuous: rest between captures
    double captureSec = 0.06;           // length of one observation capture; 0.04 to 0.1 s is plenty
    double historySec = 0;              // reference history kept to find the delay; 0 = the transmit queue's length plus 0.6 s
    double lambda = 0.9;                // memory of earlier captures in the normal equations (0: each capture alone); the forgetting factor of Rls
    double lmsStep = 0.5;               // normalised step of Lms (0 to 2)
    double blend = 1.0;                 // 0..1: share of the new coefficients taken at each update (1: replace)
    double ridge = 1e-6;                // regularisation of the normal equations, relative to the mean diagonal
    double signalBwHz = 0;              // occupied bandwidth of the signal (0: unknown). Only used for the spectral-shoulder figure and the bandwidth advice.
    double obsOffsetHz = 0;             // the observation receiver is tuned this far from the transmitter's LO (keeps the signal off the receiver's DC spike)
    bool sharedClock = false;           // both radios run from the same reference (HackRF Pro CLKOUT into the other receiver): no sample-clock drift is fitted
    double minCorrelation = 0.85;       // a capture whose aligned correlation is lower is discarded
    double maxExpansionDb = 6;          // a coefficient set that raises the gain of any amplitude up to the signal peak by more than this is discarded
    double rollbackDb = 1.5;            // measured error worse than the best seen by this much: back to the best set
    size_t maxHistoryBytes = 128u << 20;   // memory for the reference history (shortens it at very high transmit rates)
    size_t maxTrainSamples = 262144;    // samples of one capture used for the fit (at the transmit rate)
};

// What the controller reports. Plain numbers for the panel; nothing here changes the signal.
struct Stats {
    bool running = false;
    bool bypass = false;
    bool active = false;                // the predistorter is applying coefficients other than the identity, and is not bypassed
    Adapt adapt = Adapt::Burst;
    Algo algo = Algo::LeastSquares;
    std::string state;                  // "waiting", "capturing", "aligning", "fitting", "idle", "frozen", "stopped"
    uint64_t passes = 0, accepted = 0, rejected = 0, rollbacks = 0, droppedCaptures = 0;
    std::string lastNote;               // why the last pass was rejected / what it did, in plain words
    // the last aligned capture
    double latencyMs = 0;               // reference-to-observation delay found
    double driftPpm = 0;                // sample-clock difference between the radios
    double cfoHz = 0;                   // carrier offset between the radios (including obsOffsetHz)
    double gainDb = 0;                  // gain of the amplifier chain (observation power over reference power, small-signal)
    double correlation = 0;             // 0..1, quality of the alignment
    double obsSnrDb = 0;                // observation signal-to-noise (the noise floor limits how clean the result can be measured)
    double errDb = 0;                   // error of the observation against the wanted signal (dB below the signal; lower is better)
    double bestErrDb = 0;               // the best error seen with any coefficient set
    double fitDb = 0;                   // the fit error of the new coefficients / of the identity on the same data
    double fitIdentityDb = 0;
    double shoulderDb = 0;              // spectral shoulder of the observation relative to the in-band level (valid when shoulderValid)
    double shoulderCleanDb = 0;         // the same figure for the wanted signal itself (the floor DPD cannot go below)
    bool shoulderValid = false;
    double obsRateHz = 0, txRateHz = 0;
    double obsCoverageX = 0;            // observation bandwidth as a multiple of the signal bandwidth (about 3 or more is needed for 3rd order, 5 for 5th)
    uint64_t obsOverflows = 0;          // observation samples the ring could not hold
    double baseErrDb = 0;               // the error measured while no predistortion was active (identity or bypass): the "before" of the MER
    bool baseValid = false;
    std::string warning;                // advice (observation too narrow, clipping, ...) or empty
};

// ---- the predistorter ------------------------------------------------------------------------------------------------------------------------
// Used by one thread (the transmit generator); the coefficients and the bypass flag may be changed from any thread. Block boundaries do not matter:
// the output is the same whatever the block sizes (the memory is kept).
class Predistorter {
public:
    Predistorter();
    void configure(const Model& m);                        // identity coefficients, state cleared. Not for use while process() runs.
    const Model& model() const { return model_; }
    void setCoefficients(const std::vector<std::complex<float>>& w);   // size model().terms(), index = orderIndex * memory + delay
    std::vector<std::complex<float>> coefficients() const;
    bool isIdentity() const;
    void setBypass(bool on);                               // a 512-sample cross-fade, so that switching does not click
    bool bypass() const { return bypassWanted_.load(); }
    void process(const std::complex<float>* in, std::complex<float>* out, size_t n);
    void reset();                                          // forget the memory (not the coefficients)
private:
    using cf = std::complex<float>;
    Model model_;
    mutable std::mutex mu_;
    std::shared_ptr<const std::vector<cf>> w_;
    std::vector<cf> dl_;                                   // delay lines of the basis values, [order][memory] circular
    size_t pos_ = 0;
    std::atomic<bool> bypassWanted_{false};
    float mix_ = 1.f;                                      // 1 = predistorted, 0 = bypassed
};

// ---- observation ------------------------------------------------------------------------------------------------------------------------------
// Something that delivers complex samples of the amplifier's (attenuated) output into a ring at its own sample rate, tuned to the transmitter's frequency
// (plus obsOffsetHz). Implementations: a second radio (tx_dpd_obs.cpp makeRadioObserver) or the receive channel of the transmitting radio (TxSink).
class Observer {
public:
    virtual ~Observer() = default;
    virtual bool start(IqRing& ring, std::string& err) = 0;
    virtual void stop() = 0;
    virtual double sampleRate() const = 0;                 // the rate it really runs at (valid after start)
    virtual std::string name() const = 0;
    virtual uint64_t overflows() const { return 0; }
    // An observer that is itself a model of the amplifier (the simulation) is handed what the predistorter sends, block by block, from the transmit thread.
    virtual bool wantsFeed() const { return false; }
    virtual void feed(const std::complex<float>*, size_t) {}
};

// ---- one training pass, without threads (what the tests use) ----------------------------------------------------------------------------------
struct Alignment {
    bool ok = false;
    std::string why;                   // when not ok
    double posRef = 0;                 // position in the reference (samples) of observation sample 0
    double refPerObs = 0;              // reference samples per observation sample (txRate / obsRate, drift included)
    double driftPpm = 0, cfoHz = 0, latencySamples = 0;
    std::complex<float> gain{1.f, 0.f};
    double correlation = 0, snrDb = 0, errDb = 0;
};

struct PassInput {
    const std::complex<float>* x = nullptr;   // wanted signal (the predistorter's input), at txRateHz
    const std::complex<float>* v = nullptr;   // what the predistorter sent (the PA input), same length as x
    size_t nRef = 0;
    double txRateHz = 0;
    const std::complex<float>* y = nullptr;   // observation at obsRateHz
    size_t nObs = 0;
    double obsRateHz = 0;
    uint64_t refStart = 0;                    // absolute index of x[0] (for notes only)
};

struct PassResult {
    bool ok = false;                          // alignment good and a fit made
    std::string why;
    Alignment al;
    std::vector<std::complex<float>> w;       // the new coefficients (before blending)
    // a window of the training data on the transmit grid, for the monitor: wanted x, PA input v, observation y / G (carrier offset and gain removed)
    std::vector<std::complex<float>> monX, monV, monY;
    double fitDb = 0, fitIdentityDb = 0;      // fit error of w, and of "no predistortion", on the training data (dB below the target)
    double shoulderDb = 0, shoulderCleanDb = 0;
    bool shoulderValid = false;
    size_t trainSamples = 0;
};

// Keeps the state of Rls / Lms / the accumulated normal equations between passes
class Identifier {
public:
    Identifier(const Model& m, const Config& c);
    void reset();
    // yg: observation normalised and sampled on the transmit grid, t: target (the PA input), both nTrain long; lpCut > 0: both are low-passed to this
    // fraction of the transmit Nyquist and thinned by `decim` first (observation narrower than the transmit signal's span).
    bool fit(const std::vector<std::complex<float>>& yg, const std::vector<std::complex<float>>& t, double lpCut, int decim,
             std::vector<std::complex<float>>& w, double& fitDb, double& identityDb, std::string& why);
    void setCurrent(const std::vector<std::complex<float>>& w) { cur_ = w; }
private:
    Model m_; Config c_;
    size_t N_ = 0;
    std::vector<std::complex<double>> R_, r_;              // accumulated normal equations (LeastSquares)
    bool haveStats_ = false;
    std::vector<std::complex<double>> P_, h_;              // Rls / Lms state (h = conj(w))
    bool haveAdaptive_ = false;
    std::vector<std::complex<float>> cur_;
};

// Aligns an observation with the reference, then identifies new coefficients from it. The Identifier carries the state between calls.
PassResult runPass(const PassInput& in, const Config& cfg, Identifier& id);

// ---- the monitor: what the panel shows ------------------------------------------------------------------------------------------------------
// A window of the last accepted measurement, all on the transmit grid and aligned sample by sample: x the wanted signal (before the predistorter),
// v what the predistorter sent (the PA input), y the amplifier output as seen by the observation receiver (gain, phase and carrier offset removed).
// yBase is the same measurement made while no predistortion was active (identity or bypass); it is kept until a new one replaces it.
struct Monitor {
    double rateHz = 0;
    std::vector<std::complex<float>> x, v, y, yBase;
    double merDb = 0, merBaseDb = 0;
    double merEqDb = 0, merEqBaseDb = 0;    // the same after a linear equaliser (17 taps) on the observation: what is left is the nonlinear error and the noise        // modulation error ratio of y against x (dB, higher is better); the base one is "without DPD"
    bool valid = false, baseValid = false;
    bool yIsBase = false;                   // the last window was itself measured without predistortion
    uint64_t pass = 0;                      // the number of the pass the window comes from
    double ageSec = 0;                      // how long ago it was measured
};

struct TraceStats {
    double rmsDb = -200, peakDb = -200;     // of the magnitude, dBFS (full scale 1.0)
    double paprDb = 0;                      // peak over rms power
    double papr999Db = 0;                   // the level that 0.1 % of the samples exceed over rms: what a PA really has to carry
    double obwHz = 0;                       // 99 % occupied bandwidth (0: not measured)
    bool valid = false;
};
TraceStats traceStats(const std::complex<float>* x, size_t n, double rateHz);
// Modulation error ratio of y against the reference x after the best complex scalar gain (dB; 200 when identical, -200 when not measurable)
double merDb(const std::complex<float>* x, const std::complex<float>* y, size_t n);
// The same after the best linear filter (2*halfTaps+1 taps, acausal) from x to y: the linear response of the amplifier and of the observation receiver
// (roll-off, I/Q imbalance, a few samples of group delay) is not distortion a predistorter can see, so it is taken out to show the nonlinear part.
double merEqDb(const std::complex<float>* x, const std::complex<float>* y, size_t n, int halfTaps = 8);
// Memory taps that suit a signal of this width at this sample rate (a wide signal sees more of the linear memory of the chain); bw 0 (unknown): 4
int suggestMemory(double signalBwHz, double txRateHz);
// A width to start from for a mode the advice table does not know: the channel's own rate times 0.8 (0: unknown, the first measurement finds it)
double guessBandwidth(double nominalRateHz);

// ---- the controller -----------------------------------------------------------------------------------------------------------------------------
class Engine {
public:
    Engine();
    ~Engine();
    Engine(const Engine&) = delete;
    Engine& operator=(const Engine&) = delete;

    // Starts the observation and the training thread. txRateHz: the rate the generator runs at; queueSec: how long the transmit queue is (sets the
    // history that is needed to find the latency). The Engine owns the observer from now on.
    bool start(const Config& cfg, double txRateHz, double queueSec, std::unique_ptr<Observer> obs, std::string& err);
    void stop();
    bool running() const { return running_.load(); }

    // The generator thread: x (wanted) to v (for the radio). Always call it, even in bypass (the history is kept either way).
    void process(const std::complex<float>* x, std::complex<float>* v, size_t n);

    // Control, from any thread
    void setAdapt(Adapt a);
    void setBypass(bool on);
    void freeze(bool on) { setAdapt(on ? Adapt::Frozen : lastActive_.load()); }
    void trainNow();                                       // one capture now, whatever the adaptation setting
    void resetCoefficients();                              // back to the identity
    void loadCoefficients(const std::vector<std::complex<float>>& w);
    std::vector<std::complex<float>> coefficients() const { return pd_.coefficients(); }
    Stats stats() const;
    const Config& config() const { return cfg_; }
    // The panel: the last measured window (see Monitor), and the newest n samples of x and v as they go through (live, every block).
    bool monitor(Monitor& out) const;
    bool copyRecent(std::vector<std::complex<float>>& x, std::vector<std::complex<float>>& v, size_t n) const;

private:
    void loop();
    void doPass();
    void note(const std::string& s);
    void setState(const char* s);

    Config cfg_;
    Predistorter pd_;
    std::unique_ptr<Observer> obs_;
    Observer* feedObs_ = nullptr;   // obs_ when it wants the PA input (the simulation)
    std::unique_ptr<IqRing> ring_;
    std::unique_ptr<Identifier> id_;
    double txRate_ = 0, obsRate_ = 0;

    // reference history: x and v, a circular buffer indexed by the sample counter
    std::mutex histMu_;
    std::vector<std::complex<float>> hx_, hv_;
    uint64_t written_ = 0;
    size_t histCap_ = 0;

    std::thread th_;
    std::atomic<bool> running_{false}, stop_{false}, trainReq_{false}, forcedPass_{false};
    std::atomic<Adapt> adapt_{Adapt::Burst}, lastActive_{Adapt::Burst};
    std::mutex cvMu_;
    std::condition_variable cv_;

    mutable std::mutex stMu_;
    Stats st_;
    Monitor mon_;
    std::chrono::steady_clock::time_point monAt_{};
    std::vector<std::complex<float>> best_;
    double bestErr_ = 1e9;
    bool firstDone_ = false;
};

// ---- helpers shared with the panel and the tests ----------------------------------------------------------------------------------------
// What the modes need from the observation: the signal's occupied bandwidth and the factor of it the observation should cover (3rd order needs about 3,
// 5th about 5; narrow-window operation with less is possible, see docs/TX-DPD.md).
struct ModeAdvice { double signalBwHz = 0; double wantedCoverage = 3; int memory = 3; std::vector<int> orders{1, 3, 5}; const char* note = ""; };
ModeAdvice adviceForMode(const std::string& modeId);
// "" when the observation rate covers the signal as asked, else a plain-words warning
std::string coverageWarning(double signalBwHz, double obsRateHz, double wantedCoverage);

} // namespace dpd
} // namespace dect2
