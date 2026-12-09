// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M music codec, building blocks (original code): layer/profile table, band layout, mixed-radix FFT, MDCT with window
// switching, a rational resampler, an adaptive range coder, and the layered encoder / decoder.
#pragma once
#include <memory>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dect2 {
namespace kaalm {

constexpr int kMaxLayers = 6;
enum class Profile : uint8_t { Std = 0, Hi = 1 };

struct Config {
    Profile profile = Profile::Std;
    int channels = 2;          // 1 or 2
    int internalRate = 24000;  // 24000 or 32000; 8000 / 6000 for the narrowest layer tables (a band-limited core)
    int ioRate = 48000;
    // Optional layer table (default 0 = the Std / Hi table). With numLayersOverride > 0 these replace it: layer k is
    // layerBytesOverride[k] bytes per 40 ms and codes bands below layerHiBandOverride[k] (0 = keep the profile's value).
    int numLayersOverride = 0;
    int layerBytesOverride[kMaxLayers] = {};
    int layerHiBandOverride[kMaxLayers] = {};
    // > 0: only the first bandLimit bands exist (speech-grade channels): no energies, no coefficients and no band replication above it.
    int bandLimit = 0;
    // One layer of layerBytesOverride[0] bytes carries the KAAL voice codec (8 kHz, 40 ms frames) instead of the transform coder: the
    // 4 kbit/s speech table. Mono (a stereo config decodes the same signal on both channels).
    bool voiceCore = false;
    // Long transform: a quiet 40 ms group may be coded as one MDCT of hop 40 ms (80 ms window, 20 ms overlap slopes) instead of two of hop 20 ms;
    // groups with an attack or a gain-controlled span keep the 20 ms / short blocks. A group carries one flag bit. Tables 12-19.
    bool longBlocks = false;
};
// Layered table with a small base for a narrow first level: base 28 B (5.6 kbit/s) of totalBytes per 40 ms (default 120 =
// 24 kbit/s), then the stereo / first refinement layer (~25 %), then the rest. Three layers.
void applyLayeredBase28(Config& c, int totalBytes = 120, int topBand = 40);
// Low-budget layer tables. Existing ids keep their layout: the default Std / Hi tables and the 96 B layered table
// (applyLayeredBase28(c, 96)). Bytes are per 40 ms group (0.2 kbit/s per byte). Tables 1-3 use a 28 B base and a stereo layer
// (layer 1: dropping it gives exact mono), 4-6 are smaller layered tables, 7-8 are single-layer mono (a stereo config decodes as mono).
// 9-11 are the speech family: single layer, mono; 9 runs the voice codec at 8 kHz, 10 and 11 the transform coder on a 6 kHz core.
// Tables 6-11 run on a down-sampled core (8 or 6 kHz), so their output is band-limited to 3.3 / 2.4 kHz.
enum LayerTableId {
    kTable24 = 1,   // 120 B, 24 kbit/s, coded up to 12 kHz
    kTable20 = 2,   // 100 B, 20 kbit/s, 11 kHz
    kTable16 = 3,   //  80 B, 16 kbit/s, 10 kHz
    kTable12 = 4,   //  60 B, 12 kbit/s, 8 kHz
    kTable8 = 5,    //  40 B,  8 kbit/s, 6.5 kHz
    kTable6 = 6,    //  30 B,  6 kbit/s, 8 kHz core, 3.3 kHz
    kTable4 = 7,    //  20 B,  4 kbit/s, 8 kHz core, 3.3 kHz
    kTable3 = 8,    //  15 B,  3 kbit/s, 6 kHz core, 2.4 kHz
    kSpeech4 = 9,   //  20 B,  4 kbit/s, mono speech (voice codec)
    kSpeech3 = 10,  //  15 B,  3 kbit/s, mono speech, 6 kHz core
    kSpeech2 = 11,  //  10 B,  2 kbit/s, mono speech, 6 kHz core
    // 12-19: tables 1-8 with the long transform (same bytes, layers and bands; a different stream, so new ids)
    kTableLongOffset = 11,
    kTable24L = 12, kTable20L = 13, kTable16L = 14, kTable12L = 15, kTable8L = 16, kTable6L = 17, kTable4L = 18, kTable3L = 19,
    kNumTables = 19
};
int layerTableBytes(int tableId);               // total bytes per 40 ms of a table id (0 for an unknown id)
bool applyLayerTable(Config& c, int tableId);  // false (config untouched) for an unknown id

// Fixed per profile: a group is 40 ms (two blocks), each layer packet has an exact byte size.
struct ProfileInfo {
    int numLayers = 0;
    int layerBytes[kMaxLayers] = {};
    int layerHiBand[kMaxLayers] = {};
    int numBands = 0;
    int blockN = 0;      // long MDCT hop (20 ms)
    int shortN = 0;      // blockN / 4
    int groupBytes = 0;  // all layers
    double kbitPerSecond(int layers) const;  // one byte per 40 ms = 0.2 kbit/s
};
bool configValid(const Config& c);
ProfileInfo profileInfo(const Config& c);
// band edges in MDCT bins (25 Hz per bin at both internal rates), all widths multiples of 4; 48 bands, 49 entries
const std::vector<int>& bandEdges();
// the same layout cut at a block size (bins per 20 ms): the codec's own edges for that internal rate (last band clipped)
const std::vector<int>& bandEdgesFor(int blockN);

// FFT of size 2^a 3^b 5^c (throws std::invalid_argument otherwise), out of place, forward (e^-i).
class Fft {
public:
    explicit Fft(int n);
    int size() const { return n_; }
    void transform(const std::complex<double>* in, std::complex<double>* out) const;
    mutable long long butterflies = 0;  // counted complex multiply-adds (for the Lua operation count)
private:
    void rec(const std::complex<double>* in, size_t is, std::complex<double>* out, int n, size_t fi) const;
    int n_;
    std::vector<int> factors_;
    std::vector<std::complex<double>> w_;
};

// Orthonormal MDCT of hop n: 2n inputs -> n coefficients, via a DCT-IV on n/2 complex points.
class Mdct {
public:
    explicit Mdct(int n);
    int n() const { return n_; }
    void forward(const double* x2n, double* spec) const;  // x2n already windowed
    void inverse(const double* spec, double* y2n) const;  // output not yet windowed
    void dct4(const double* v, double* out) const;        // orthonormal, its own inverse
    Fft fft;
private:
    int n_;
    std::vector<std::complex<double>> tw_;
};

// One long group block: hop 2n (two normal blocks), window 4n starting n/2 before the first normal block, flat top and sine slopes of
// length n whose fold points coincide with those of the normal blocks beside it, so it joins them (and itself) without transition windows.
class LongBlock {
public:
    explicit LongBlock(int n);
    void forward(const double* in4n, double* spec2n) const;  // in4n unwindowed
    void inverse(const double* spec2n, double* out4n) const; // windowed, to overlap-add
private:
    int n_;
    Mdct m_;
    std::vector<double> w_;
};

// Long block of hop n, or four short blocks of hop n/4 (interleaved spectrum: coefficient k of short j at 4k+j).
// A long block's left window half is a short slope when the previous block is short, the right half likewise.
class LappedTransform {
public:
    explicit LappedTransform(int n);
    int n() const { return n_; }
    void forward(const double* in2n, bool isShort, bool leftShort, bool rightShort, double* spec) const;
    void inverse(const double* spec, bool isShort, bool leftShort, bool rightShort, double* out2n) const;  // windowed, to overlap-add
private:
    int n_, ns_;
    Mdct big_, small_;
    std::vector<double> wl_, ws_;  // long sine (2n), short sine (2ns)
};

// Rational resampler (windowed sinc, centred: no delay), streaming.
class Resampler {
public:
    Resampler(int inRate, int outRate);
    void process(const double* in, size_t n, std::vector<double>& out);
    void flush(std::vector<double>& out);
private:
    void run(std::vector<double>& out, bool final);
    int in_, out_, half_;
    double fc_;
    std::vector<double> table_;
    std::vector<double> hist_;
    long long base_ = 0, total_ = 0, m_ = 0;
};

// ---- adaptive range coder (carry-propagating, 32-bit range, multi-symbol frequency tables) ----
class RangeEncoder {
public:
    void encode(uint32_t cum, uint32_t freq, uint32_t total);  // total <= 65536
    void encodeBits(uint32_t value, int nbits);                // equiprobable, nbits <= 16
    std::vector<uint8_t> finish();                             // shortest tail; trailing zero bytes dropped (decoder reads zeros past the end)
    long long symbols = 0;                                     // encode() calls (for the operation count)
private:
    void shiftLow();
    uint64_t low_ = 0;
    uint32_t range_ = 0xFFFFFFFFu;
    uint8_t cache_ = 0;
    uint64_t cacheSize_ = 1;
    std::vector<uint8_t> out_;
};

class RangeDecoder {
public:
    RangeDecoder(const uint8_t* data, size_t n);
    uint32_t target(uint32_t total);  // value in [0,total) to look up, then call consume()
    void consume(uint32_t cum, uint32_t freq);
    uint32_t decodeBits(int nbits);
private:
    uint8_t next() { return pos_ < n_ ? data_[pos_++] : 0; }
    const uint8_t* data_;
    size_t n_, pos_ = 0;
    uint32_t code_ = 0, range_ = 0xFFFFFFFFu, r_ = 1;
};

// Adaptive frequency table over nsym symbols, geometric starting prior (ratio r), increment 24, halved at 2^13.
class AdaptiveModel {
public:
    AdaptiveModel() = default;
    AdaptiveModel(int nsym, double ratio, int centre = 0);  // prior ~ ratio^|s-centre|
    AdaptiveModel(const uint16_t* freq, int nsym);          // prior given as frequencies (each >= 1)
    bool empty() const { return f_.empty(); }
    void encode(RangeEncoder& e, int sym);
    int decode(RangeDecoder& d);
private:
    void update(int sym);
    std::vector<uint16_t> f_;
    uint32_t total_ = 0;
};

// ---- layered codec ----
// One group = 40 ms = two MDCT blocks. Layer k of a group is one range-coded packet of exactly layerBytes[k] bytes.
// Layer 0: block types, all M band energies, coarse M coefficients (decodable alone, mono). Layer 1: S energies and
// first refinement. Later layers refine the residual with a finer quantizer chosen to fill the byte budget.
using Packet = std::vector<uint8_t>;
struct EncodeStats {
    long long groups = 0;
    long long fftButterflies = 0;   // complex multiply-adds in all FFTs
    long long rangeSymbols = 0;     // range coder symbols over all gain-search passes
    long long searchPasses = 0;     // layer encodes tried by the gain search
    long long quantised = 0;        // coefficient quantiser evaluations
};

class Encoder {
public:
    explicit Encoder(const Config& c);  // throws std::invalid_argument on a bad config
    // pcm: interleaved ioRate samples in [-1,1]. Returns groups[g][layer] (each packet exactly layerBytes[layer] long).
    std::vector<std::vector<Packet>> encode(const std::vector<float>& pcm);
    const EncodeStats& stats() const { return stats_; }
    const ProfileInfo& info() const { return pi_; }
private:
    Config cfg_;
    ProfileInfo pi_;
    EncodeStats stats_;
};

class Decoder {
public:
    // numSamples: frames per channel at ioRate to emit in total (-1 = everything decoded).
    explicit Decoder(const Config& c, long long numSamples = -1);
    // layers[k] empty = packet missing. Layers after the first missing one in a group are ignored (they refine it).
    // A group with no layer 0 is concealed from the previous one. Appends interleaved ioRate samples.
    void decodeGroup(const std::vector<Packet>& layers, std::vector<float>& out);
    void finish(std::vector<float>& out);
    const ProfileInfo& info() const { return pi_; }
    double noiseGain = 0.6;  // noise level when a band has no lower spectrum to copy, relative to the coded band energy
    double patchGain = 0.5;  // band replication: copied (envelope-adjusted) lower spectrum above the coded range
    double patchNoise = 0.6; // ... plus noise, both relative to the coded band energy
private:
    struct Impl;
    std::shared_ptr<Impl> p_;
    Config cfg_;
    ProfileInfo pi_;
};

}  // namespace kaalm
}  // namespace dect2
