// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M parametric OFDM building blocks: a real-passband modulator and a frame demodulator for an audio-rate HF channel.
//
// Frame = one known preamble symbol (every carrier carries a BPSK pilot) + nSymbols data symbols, each with a cyclic prefix.
// Data symbols carry scattered pilots (pattern Dx x Dy) and continual pilots. Cells of a frame are placed by a combined
// frequency (per symbol permutation) and time (round robin over symbols) interleaver, so neighbouring code bits land far apart
// in both. Signal model: z[n] = sum_k X_k exp(j 2 pi bin_k n / N), transmitted x = Re z (scaled to a fixed RMS). The receiver
// builds the analytic signal (exact, FFT based), finds symbol timing and the fractional carrier offset from the cyclic prefix,
// the integer offset and the frame start from the preamble, estimates the channel from the pilots (time then frequency
// interpolation, with the timing slope removed), and returns soft bits (LLR > 0 means bit 0) in transmit code-bit order.
// Limits: one frame per call; the carrier offset search is +-maxCfoHz (default 2500); carriers must sit above ~300 Hz and below fs/2.
#pragma once
#include <complex>
#include <cstdint>
#include <vector>

namespace dect2::kaalm {

using cf = std::complex<float>;

// In place radix-2 complex FFT (size must be a power of two). inverse = true gives the unnormalised inverse.
void fft(std::vector<cf>& a, bool inverse);
// Analytic signal of a real buffer (negative frequencies removed by an exact FFT; length is kept).
std::vector<cf> analyticSignal(const float* x, size_t n);

// ---- QAM with Gray labelling --------------------------------------------------------------------------------------
// bitsPerCell is 2 (QPSK), 4 (16-QAM) or 6 (64-QAM). Bit order inside a cell: first half of the bits = I axis (MSB first), second half = Q.
// Constellations have unit average power.
cf qamMap(const uint8_t* bits, int bitsPerCell);
// Max-log LLRs (positive = bit 0) for an equalised cell y with complex noise variance noiseVar (after equalisation).
void qamDemap(cf y, float noiseVar, int bitsPerCell, float* llr);

// ---- configuration ------------------------------------------------------------------------------------------------
struct OfdmConfig {
    double fs = 48000;          // audio sample rate
    int fftSize = 512;          // N (power of two); subcarrier spacing = fs / N
    int numCarriers = 48;       // K used carriers (occupied bandwidth = K * fs / N)
    int cpLen = 96;             // cyclic prefix samples
    double centerHz = 2550;     // centre of the occupied band
    int bitsPerCell = 2;        // 2, 4, 6
    int nSymbols = 20;          // data symbols per frame (not counting the preamble)
    int pilotDx = 6;            // scattered pilot spacing in carriers
    int pilotDy = 2;            // scattered pilot period in symbols (Dx must be a multiple of Dy)
    int contSpacing = 24;       // continual pilot spacing in carriers (0 = only the two band edges)
    float pilotBoost = 1.33f;   // pilot amplitude relative to unit-power data
    uint32_t seed = 0x4b41414du;   // pilot / preamble sequence seed
    float clipRatioDb = 0;      // PAPR clip level above RMS in dB (0 = no clipping); clip + filter iterations
    int clipIterations = 3;
    float outRms = 0.2f;        // RMS of the transmitted audio
    double maxCfoHz = 2500;     // receiver carrier offset search range (tuner clock errors reach kHz at VHF)
};

// Presets for the occupied bandwidths of the KAAL-M profiles: 4.5, 9.5 and 18 kHz (spacing 93.75 Hz, N = 512, 2.0 ms cyclic prefix).
OfdmConfig ofdmPreset(double bandwidthHz, int bitsPerCell, int nSymbols);

// ---- layout shared by both ends -----------------------------------------------------------------------------------
class OfdmLayout {
public:
    explicit OfdmLayout(const OfdmConfig& c);
    const OfdmConfig& cfg() const { return c_; }
    int symbolLen() const { return c_.fftSize + c_.cpLen; }
    int frameSamples() const { return (c_.nSymbols + 1) * symbolLen(); }
    double spacingHz() const { return c_.fs / c_.fftSize; }
    double bandwidthHz() const { return c_.numCarriers * spacingHz(); }
    int firstBin() const { return firstBin_; }                       // FFT bin of carrier 0
    // data symbol s (0..nSymbols-1), carrier k: is it a pilot, and its value
    bool isPilot(int s, int k) const;
    cf pilotValue(int s, int k) const;                              // boosted BPSK
    cf preambleValue(int k) const;                                  // unit BPSK
    int dataCellsInSymbol(int s) const { return (int)dataCarriers_[s].size(); }
    size_t dataCellsPerFrame() const { return cells_.size(); }
    size_t bitsPerFrame() const { return cells_.size() * c_.bitsPerCell; }
    // code cell j -> (symbol, carrier); the interleaver
    struct Cell { uint16_t sym, car; };
    const std::vector<Cell>& cells() const { return cells_; }
private:
    OfdmConfig c_;
    int firstBin_ = 0;
    std::vector<std::vector<int>> dataCarriers_;   // per symbol, ascending carriers
    std::vector<Cell> cells_;
    std::vector<uint8_t> contMask_;
};

// Optional per symbol hook of the modulator: it may change the carrier values of a symbol (t = 0 is the preamble, t >= 1 the data
// symbols) after the cells are placed and before the inverse FFT and the clipper. Used by the station mark (imprint.h).
struct FrameShaper {
    virtual ~FrameShaper() = default;
    virtual void shape(uint64_t frame, int t, std::vector<cf>& X, const OfdmLayout& L) const = 0;
};

// ---- modulator ----------------------------------------------------------------------------------------------------
class OfdmModulator {
public:
    explicit OfdmModulator(const OfdmConfig& c) : L_(c) {}
    const OfdmLayout& layout() const { return L_; }
    // bits: 0/1 values, length bitsPerFrame() (shorter input is padded with zeros). Returns frameSamples() audio samples.
    // shaper (optional) is called for every symbol of the frame with the frame's running index.
    std::vector<float> modulateFrame(const std::vector<uint8_t>& bits, const FrameShaper* shaper = nullptr, uint64_t frameIndex = 0) const;
    // Peak to average power ratio (dB) of a buffer.
    static float paprDb(const std::vector<float>& x);
private:
    OfdmLayout L_;
};

// ---- receiver -----------------------------------------------------------------------------------------------------
struct OfdmAcq {
    bool found = false;
    int frameStart = 0;      // first sample of the preamble symbol's cyclic prefix
    double cfoHz = 0;        // total carrier offset (received = transmitted + cfoHz)
    float metric = 0;        // preamble correlation quality 0..1
};
struct OfdmFrame {
    std::vector<float> llr;  // bitsPerFrame() soft bits, transmit code-bit order, > 0 means 0
    float snrDb = 0;         // estimated per-cell SNR after equalisation
    double residualCfoHz = 0;   // remaining offset seen by the pilots (feed back into the AFC)
    std::vector<cf> eqCells;    // equalised data cells in code order (for constellation views)
    std::vector<float> cellNoiseVar;   // complex noise variance of every equalised cell (the one used for llr): a faded cell is noisier
    double timingSamples = 0;   // measured frame start error: the frame began this many samples after `start` (move the start by it); 0 when the channel's mean delay sits at the window's nominal place
};
// Known transmitted cells for a data aided second pass: cells[j] is the unit-power constellation point of code cell j, known[j] says
// whether the decoder is sure of it (its codeword converged). Cells with known = 0 are ignored by the estimate.
struct OfdmAid {
    const std::vector<cf>* cells = nullptr;
    const std::vector<uint8_t>* known = nullptr;
    int timeHalf = 1, freqHalf = 2;   // smoothing window half sizes in symbols and carriers
    bool keepNoise = false;           // keep the pilot based noise estimate (the known cells were picked for being clean: their residual is too small)
};

class OfdmReceiver {
public:
    explicit OfdmReceiver(const OfdmConfig& c) : L_(c) {}
    const OfdmLayout& layout() const { return L_; }
    // Find the first complete frame in z (analytic signal): symbol timing and fractional offset from the cyclic prefix,
    // integer offset and frame start from the preamble. z needs at least two frames of samples when the start is unknown.
    OfdmAcq acquire(const std::vector<cf>& z) const;
    // Demodulate the frame starting at `start` after removing a carrier offset of cfoHz. Needs frameSamples() samples from start.
    // cellGain (optional, one amplitude per code cell, as Imprint::cellGains gives it) is a known transmit side gain of the data cells (the
    // station mark's dips): it is divided out and a dipped cell is weighted by its lower SNR.
    OfdmFrame demodulateFrame(const std::vector<cf>& z, int start, double cfoHz, const std::vector<float>* cellGain = nullptr) const;
    // The same with the channel estimate refined from decoded (re-encoded) data cells as extra pilots.
    OfdmFrame demodulateFrameAided(const std::vector<cf>& z, int start, double cfoHz, const OfdmAid& aid, const std::vector<float>* cellGain = nullptr) const;
private:
    OfdmFrame demod(const std::vector<cf>& z, int start, double cfoHz, const OfdmAid* aid, const std::vector<float>* cellGain) const;
    OfdmLayout L_;
    std::vector<cf> symbolBins(const std::vector<cf>& z, int symStart, double cfoHz) const;
};

}  // namespace dect2::kaalm
