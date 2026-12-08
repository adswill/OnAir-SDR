// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/uat/uat_burst.h"
#include "dect2/uat/uat_fec.h"
#include "dect2/uat/uat_frame.h"
#include "dect2/dsp/fast_phase.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstring>
#include <numeric>

namespace dect2 {

namespace {

using dect2::math::kPi;

constexpr int kSps = 4;                       // work samples per bit
constexpr int kSyncBits = 36;
constexpr uint64_t kDownlinkSync = 0xEACDDA4E2ULL;   // the uplink word is its complement
constexpr double kBitPhase = 0.6 * 3.14159265358979323846;   // phase advance over one bit (modulation index 0.6)
constexpr int kSyncSpan = kSyncBits * kSps;
constexpr int kUplinkBits = UAT_UPLINK_FRAME_BYTES * 8;
constexpr int kLongBits = UAT_LONG_FRAME_BYTES * 8;
constexpr size_t kBurstSpan = (size_t)(kSyncBits + kUplinkBits + 3) * kSps;   // samples a search position needs after it
constexpr size_t kHistory = 16;
constexpr float kSyncThreshold = 0.55f;       // normalised correlation with the sync word
constexpr int kMaxSyncErrors = 6;
constexpr int kNoiseBlock = 1024;

inline float syncSign(int k) { return (kDownlinkSync >> (kSyncBits - 1 - k)) & 1 ? 1.f : -1.f; }

// conj of the CPFSK waveform of one bit, for a 0 and a 1, and the rotations of every 5-bit path
struct Detector {
    std::array<std::array<cf32, kSps>, 2> bitRef;
    std::array<cf32, 2> step;
    std::array<std::array<cf32, 32>, 5> rot;   // rot[j][p]: rotation in front of bit j for the j-bit prefix p
    Detector() {
        for (int b = 0; b < 2; b++) {
            const double s = b ? 1.0 : -1.0;
            for (int m = 0; m < kSps; m++) {
                const double a = -s * kBitPhase * (m + 0.5) / kSps;
                bitRef[b][m] = cf32((float)std::cos(a), (float)std::sin(a));
            }
            step[b] = cf32((float)std::cos(-s * kBitPhase), (float)std::sin(-s * kBitPhase));
        }
        rot[0][0] = cf32(1, 0);
        for (int j = 1; j < 5; j++)
            for (int p = 0; p < (1 << j); p++) rot[j][p] = rot[j - 1][p >> 1] * step[p & 1];
    }
};

const Detector& detector() {
    static const Detector d;
    return d;
}

inline cf32 mul(cf32 a, cf32 b) {   // without the library's infinity handling
    return cf32(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real());
}

// The n least reliable of `bytes` bytes (bit values start at v).
void weakest(const float* v, int bytes, int stride, int offset, int n, int* out) {
    std::array<float, UAT_UPLINK_BLOCK_BYTES> rel{};
    std::array<int, UAT_UPLINK_BLOCK_BYTES> order{};
    for (int i = 0; i < bytes; i++) {
        const float* p = v + 8 * (i * stride + offset);
        float m = std::fabs(p[0]);
        for (int b = 1; b < 8; b++) m = std::min(m, std::fabs(p[b]));
        rel[i] = m;
        order[i] = i;
    }
    std::partial_sort(order.begin(), order.begin() + n, order.begin() + bytes, [&](int a, int b) { return rel[a] < rel[b]; });
    std::copy(order.begin(), order.begin() + n, out);
}

// With erasures the code has less redundancy left to reject noise: ask for two parity bytes beyond what the correction used.
bool enoughMargin(const uint8_t* before, const uint8_t* after, int n, const int* eras, int nEras, int parity) {
    int errors = 0;
    for (int i = 0; i < n; i++)
        if (before[i] != after[i] && std::find(eras, eras + nEras, i) == eras + nEras) errors++;
    return 2 * errors + nEras <= parity - 2;
}

} // namespace

UatDemod::UatDemod() {
    setPrefilter(1);
    reset();
}

void UatDemod::configure(double inputRateHz) {
    rate_ = inputRateHz;
    ready_ = inputRateHz >= 1.9e6 - 1 && resampler_.configure(inputRateHz, kWorkRate, 8);
    init_fec();
    reset();
}

void UatDemod::setPrefilter(int level) {
    prefilter_ = level;
    taps_.clear();
    if (level > 0) {
        const double cut = (level >= 2 ? 0.52e6 : 0.65e6) / kWorkRate;
        constexpr int n = 15, mid = n / 2;
        double sum = 0;
        for (int i = 0; i < n; i++) {
            const int t = i - mid;
            const double sinc = t == 0 ? 2 * cut : std::sin(2 * kPi * cut * t) / (kPi * t);
            const double w = 0.54 + 0.46 * std::cos(kPi * t / (mid + 1));
            taps_.push_back((float)(sinc * w));
            sum += sinc * w;
        }
        for (float& v : taps_) v = (float)(v / sum);
    }
    tail_.assign(taps_.empty() ? 0 : taps_.size() - 1, cf32(0, 0));
}

void UatDemod::reset() {
    resampler_.reset();
    fed_ = 0;
    noiseDb_ = -120;
    noisePow_ = blockPow_ = 0;
    blockCount_ = 0;
    std::fill(tail_.begin(), tail_.end(), cf32(0, 0));
    x_.assign(kHistory, cf32(0, 0));
    disc_.assign(kHistory - 1, 0.f);
    bit_.assign(kHistory - 4, 0.f);
    base_ = 0;
    pos_ = kHistory / 2;
}

void UatDemod::feed(const cf32* x, size_t n) {
    if (!ready_) return;
    // in pieces, so that the buffers stay small whatever the caller's block size
    constexpr size_t kPiece = 32768;
    for (size_t o = 0; o < n; o += kPiece) {
        const size_t m = std::min(kPiece, n - o);
        resampled_.clear();
        if (resampler_.passthrough()) resampled_.assign(x + o, x + o + m);
        else resampler_.process(x + o, m, resampled_);
        fed_ += m;
        filterAndAppend();
        scan();
    }
}

void UatDemod::filterAndAppend() {
    const size_t first = x_.size();
    if (taps_.empty()) {
        x_.insert(x_.end(), resampled_.begin(), resampled_.end());
    } else {
        tail_.insert(tail_.end(), resampled_.begin(), resampled_.end());
        const size_t nt = taps_.size();
        for (size_t i = 0; i + nt <= tail_.size(); i++) {
            float re = 0, im = 0;
            for (size_t k = 0; k < nt; k++) { re += taps_[k] * tail_[i + k].real(); im += taps_[k] * tail_[i + k].imag(); }
            x_.emplace_back(re, im);
        }
        tail_.erase(tail_.begin(), tail_.end() - (long)(nt - 1));
    }
    // noise floor: follows the quietest blocks at once and creeps upwards otherwise, so bursts do not raise it
    for (size_t i = first; i < x_.size(); i++) {
        blockPow_ += std::norm(x_[i]);
        if (++blockCount_ < kNoiseBlock) continue;
        const double p = blockPow_ / kNoiseBlock;
        blockPow_ = 0;
        blockCount_ = 0;
        if (p < 1e-14) continue;   // digital silence says nothing about the radio
        if (noisePow_ <= 0) noisePow_ = p;
        else if (p < noisePow_) noisePow_ += 0.2 * (p - noisePow_);
        else noisePow_ *= 1.0005;
        noiseDb_ = (float)(10 * std::log10(noisePow_));
    }
    for (size_t i = disc_.size(); i + 1 < x_.size(); i++) {
        const cf32 a = i > 0 ? x_[i - 1] : cf32(0, 0), b = x_[i + 1];
        disc_.push_back(fastAtan2(b.imag() * a.real() - b.real() * a.imag(), b.real() * a.real() + b.imag() * a.imag()));
    }
    for (size_t i = bit_.size(); i + 3 < disc_.size(); i++) bit_.push_back(disc_[i + 1] + disc_[i + 2] + disc_[i + 3]);
}

void UatDemod::scan() {
    if (x_.size() < pos_ + kBurstSpan + 8) return;
    const size_t end = x_.size() - kBurstSpan - 4;   // search [pos_, end)
    const size_t lo = pos_ - 3, count = end + 3 - lo;

    float sign[kSyncBits], meanSign = 0;
    for (int k = 0; k < kSyncBits; k++) { sign[k] = syncSign(k); meanSign += sign[k]; }
    meanSign /= kSyncBits;
    const float signVar = kSyncBits * (1 - meanSign * meanSign);

    rho_.resize(count);
    double sum[kSps] = {}, sq[kSps] = {};
    for (size_t i = 0; i < count; i++) {
        const float* b = bit_.data() + lo + i;
        const int ph = (int)(i % kSps);
        if (i < kSps) {
            for (int k = 0; k < kSyncBits; k++) { sum[ph] += b[k * kSps]; sq[ph] += (double)b[k * kSps] * b[k * kSps]; }
        } else {
            const float in = b[(kSyncBits - 1) * kSps], out = b[-kSps];
            sum[ph] += (double)in - out;
            sq[ph] += (double)in * in - (double)out * out;
        }
        float dot = 0;
        for (int k = 0; k < kSyncBits; k++) dot += sign[k] * b[k * kSps];
        const double var = sq[ph] - sum[ph] * sum[ph] / kSyncBits;
        rho_[i] = var > 1e-6 ? (float)((dot - meanSign * sum[ph]) / std::sqrt(var * signVar)) : 0.f;
    }

    size_t at = pos_;
    while (at < end) {
        const size_t i = at - lo;
        const float r = rho_[i], a = std::fabs(r);
        bool peak = a >= kSyncThreshold;
        for (int d = 1; peak && d <= 3; d++) peak = a >= std::fabs(rho_[i + d]) && a > std::fabs(rho_[i - d]);
        if (peak) {
            const bool up = r < 0;
            candidates_++;
            bool done = false;
            for (int off : {0, 1, -1}) {
                if (tryBurst(at + off, up)) { done = true; break; }
            }
            if (done) {
                // skip the burst just delivered (a short frame's length at least, so nothing inside it is found again)
                const int bits = up ? kUplinkBits : UAT_SHORT_FRAME_BYTES * 8;
                at += (size_t)(kSyncBits + bits - 2) * kSps;
                continue;
            }
        }
        at++;
    }
    pos_ = at;

    // drop what is behind the search position
    const size_t keep = std::min(pos_, end) - kHistory / 2;
    if (keep > 8192) {
        x_.erase(x_.begin(), x_.begin() + (long)keep);
        disc_.erase(disc_.begin(), disc_.begin() + (long)keep);
        bit_.erase(bit_.begin(), bit_.begin() + (long)keep);
        base_ += keep;
        pos_ -= keep;
    }
}

bool UatDemod::tryBurst(size_t at, bool uplink) {
    // fit the sync word on the discriminator: amplitude and the offset a carrier error adds
    const float pol = uplink ? -1.f : 1.f;
    double sumS = 0, sumB = 0, sumSB = 0;
    for (int k = 0; k < kSyncBits; k++) {
        const double s = pol * syncSign(k), b = bit_[at + (size_t)k * kSps];
        sumS += s; sumB += b; sumSB += s * b;
    }
    const double amp = (sumSB - sumS * sumB / kSyncBits) / (kSyncBits - sumS * sumS / kSyncBits);
    const double dc = (sumB - amp * sumS) / kSyncBits;
    if (amp <= 0) return false;
    int wrong = 0;
    for (int k = 0; k < kSyncBits; k++) wrong += (bit_[at + (size_t)k * kSps] > dc) != (pol * syncSign(k) > 0);
    if (wrong > kMaxSyncErrors) return false;

    // carrier error in radians a sample: coarse from the discriminator (three overlapping half-bit steps), then from the
    // phase drift between six stretches of the known sync waveform
    double omega = dc / 6.0;
    if (prefilter_ > 0) {
        const Detector& det = detector();
        cf32 phase(1, 0), prev(0, 0), drift(0, 0);
        for (int chunk = 0; chunk < 6; chunk++) {
            cf32 g(0, 0);
            for (int k = chunk * 6; k < chunk * 6 + 6; k++) {
                const int b = pol * syncSign(k) > 0;
                for (int m = 0; m < kSps; m++) {
                    const size_t n = (size_t)k * kSps + m;
                    const cf32 turn((float)std::cos(omega * (double)n), (float)-std::sin(omega * (double)n));
                    g += mul(mul(x_[at + n], turn), mul(det.bitRef[b][m], phase));
                }
                phase = mul(phase, det.step[b]);
            }
            if (chunk) drift += mul(g, std::conj(prev));
            prev = g;
        }
        omega += std::arg(drift) / (6 * kSps);
    }

    UatRawFrame f;
    f.uplink = uplink;
    bool ok;
    int sentBits;
    if (uplink) {
        bitValues(at, kUplinkBits, omega, dc);
        ok = decodeUplink(f);
        sentBits = kUplinkBits;
    } else {
        bitValues(at, kLongBits, omega, dc);
        ok = decodeDownlink(f);
        sentBits = (f.dataBytes == UAT_SHORT_FRAME_DATA_BYTES ? UAT_SHORT_FRAME_BYTES : UAT_LONG_FRAME_BYTES) * 8;
    }
    if (!ok) return false;

    const size_t len = (size_t)(kSyncBits + sentBits) * kSps;
    double p = 0;
    for (size_t i = 0; i < len; i++) p += std::norm(x_[at + i]);
    f.levelDbfs = (float)(10 * std::log10(p / (double)len + 1e-20));
    const double delay = (double)kHistory + (taps_.empty() ? 0.0 : (double)(taps_.size() / 2));
    f.timeSec = std::max(0.0, ((double)(base_ + at) - delay) / kWorkRate);
    if (sink_) sink_(f);
    return true;
}

// value_[k] > 0 means data bit k is a 1; the size says how sure.
void UatDemod::bitValues(size_t at, int nbits, double omega, double dc) {
    value_.resize((size_t)nbits);
    const size_t data = at + kSyncSpan;
    if (prefilter_ <= 0) {
        // one phase step in the middle of each bit, nothing averaged
        for (int k = 0; k < nbits; k++) value_[k] = (float)(disc_[data + (size_t)k * kSps + kSps / 2] - dc / 3);
        return;
    }
    const Detector& det = detector();
    const size_t first = data - 2 * kSps;
    const int total = nbits + 4;
    work_.resize((size_t)total * 2);   // per bit: correlation with a 0 and with a 1
    cf32 turn(1, 0);
    const cf32 dTurn((float)std::cos(omega), (float)-std::sin(omega));
    for (int k = 0; k < total; k++) {
        cf32 y0(0, 0), y1(0, 0);
        for (int m = 0; m < kSps; m++) {
            const cf32 r = mul(x_[first + (size_t)k * kSps + m], turn);
            y0 += mul(r, det.bitRef[0][m]);
            y1 += mul(r, det.bitRef[1][m]);
            turn = mul(turn, dTurn);
        }
        turn /= std::abs(turn);
        work_[2 * k] = y0;
        work_[2 * k + 1] = y1;
    }
    std::array<cf32, 32> acc, next;
    for (int k = 0; k < nbits; k++) {
        const cf32* y = work_.data() + 2 * k;
        acc[0] = y[0];
        acc[1] = y[1];
        for (int j = 1; j < 5; j++) {
            for (int p = 0; p < (1 << j); p++) {
                next[2 * p] = acc[p] + mul(det.rot[j][p], y[2 * j]);
                next[2 * p + 1] = acc[p] + mul(det.rot[j][p], y[2 * j + 1]);
            }
            std::copy(next.begin(), next.begin() + (2 << j), acc.begin());
        }
        float best[2] = {0, 0};
        for (int p = 0; p < 32; p++) {
            const int b = (p >> 2) & 1;   // the middle bit of the five
            best[b] = std::max(best[b], std::norm(acc[p]));
        }
        value_[k] = std::sqrt(best[1]) - std::sqrt(best[0]);
    }
}

bool UatDemod::decodeDownlink(UatRawFrame& f) {
    uint8_t rx[UAT_LONG_FRAME_BYTES];
    for (int i = 0; i < UAT_LONG_FRAME_BYTES; i++) {
        int v = 0;
        for (int b = 0; b < 8; b++) v = (v << 1) | (value_[8 * i + b] > 0);
        rx[i] = (uint8_t)v;
    }
    uint8_t word[UAT_LONG_FRAME_BYTES];
    std::memcpy(word, rx, sizeof word);
    int fixed = 0;
    int kind = correct_adsb_frame(word, &fixed);
    if (kind < 0 && soft_) {
        int eLong[6], eShort[4];
        weakest(value_.data(), UAT_LONG_FRAME_BYTES, 1, 0, 6, eLong);
        weakest(value_.data(), UAT_SHORT_FRAME_BYTES, 1, 0, 4, eShort);
        for (int half = 0; half < 2 && kind < 0; half++) {
            const int nl = half ? 3 : 6, ns = half ? 2 : 4;
            std::memcpy(word, rx, sizeof word);
            kind = correct_adsb_frame_eras(word, eLong, nl, eShort, ns, &fixed);
            if (kind == 2 && !enoughMargin(rx, word, UAT_LONG_FRAME_BYTES, eLong, nl, UAT_LONG_FRAME_BYTES - UAT_LONG_FRAME_DATA_BYTES)) kind = -1;
            if (kind == 1 && !enoughMargin(rx, word, UAT_SHORT_FRAME_BYTES, eShort, ns, UAT_SHORT_FRAME_BYTES - UAT_SHORT_FRAME_DATA_BYTES)) kind = -1;
        }
        if (kind > 0) erasureFixes_++;
    }
    if (kind < 0) return false;
    f.dataBytes = kind == 2 ? UAT_LONG_FRAME_DATA_BYTES : UAT_SHORT_FRAME_DATA_BYTES;
    f.rsErrors = fixed;
    std::memcpy(f.data, word, (size_t)f.dataBytes);
    return true;
}

bool UatDemod::decodeUplink(UatRawFrame& f) {
    bool erased = false;
    f.rsErrors = 0;
    for (int blk = 0; blk < UAT_UPLINK_FRAME_BLOCKS; blk++) {
        uint8_t rx[UAT_UPLINK_BLOCK_BYTES], word[UAT_UPLINK_BLOCK_BYTES];
        for (int i = 0; i < UAT_UPLINK_BLOCK_BYTES; i++) {
            int v = 0;
            for (int b = 0; b < 8; b++) v = (v << 1) | (value_[8 * (i * UAT_UPLINK_FRAME_BLOCKS + blk) + b] > 0);
            rx[i] = (uint8_t)v;
        }
        std::memcpy(word, rx, sizeof word);
        int fixed = correct_uplink_block_eras(word, nullptr, 0);
        if ((fixed < 0 || fixed > 10) && soft_) {
            int eras[10];
            weakest(value_.data(), UAT_UPLINK_BLOCK_BYTES, UAT_UPLINK_FRAME_BLOCKS, blk, 10, eras);
            std::memcpy(word, rx, sizeof word);
            fixed = correct_uplink_block_eras(word, eras, 10);
            if (fixed >= 0 && !enoughMargin(rx, word, UAT_UPLINK_BLOCK_BYTES, eras, 10, UAT_UPLINK_BLOCK_BYTES - UAT_UPLINK_BLOCK_DATA_BYTES)) fixed = -1;
            if (fixed >= 0) erased = true;
        } else if (fixed > 10) {
            fixed = -1;
        }
        if (fixed < 0) return false;
        f.rsErrors += fixed;
        std::memcpy(f.data + blk * UAT_UPLINK_BLOCK_DATA_BYTES, word, UAT_UPLINK_BLOCK_DATA_BYTES);
    }
    f.dataBytes = UAT_UPLINK_FRAME_DATA_BYTES;
    if (erased) erasureFixes_++;
    return true;
}

} // namespace dect2
