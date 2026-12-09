// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// KAAL-M music codec, building blocks (original code): layer/profile table, band layout, mixed-radix FFT, MDCT with window
// switching, and a rational resampler. The layered bitstream coder is not in this commit yet.
#pragma once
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
    int internalRate = 24000;  // 24000 or 32000
    int ioRate = 48000;
};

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

}  // namespace kaalm
}  // namespace dect2
