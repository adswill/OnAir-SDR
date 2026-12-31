// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/uat/uat_burst.h"
#include "dect2/uat/uat_fec.h"
#include "dect2/uat/uat_frame.h"
#include "dect2/common/mathconst.h"
#include "dect2/common/stage_prof.h"
#include "uat_vec.h"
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
constexpr float kSyncMatch = 0.5f;            // the sync word against its waveform, carrier phase and all, 1 at best
constexpr int kNoiseBlock = 1024;
constexpr float kLeastVar = 1e-6f;

inline float syncSign(int k) { return (kDownlinkSync >> (kSyncBits - 1 - k)) & 1 ? 1.f : -1.f; }

// conj of the CPFSK waveform of one bit, for a 0 and a 1, and the turns between the bits
struct Detector {
    std::array<std::array<cf32, kSps>, 2> bitRef;
    std::array<cf32, 2> step;
    std::array<float, 9> cs, sn;   // 4 + q: the turn in front of a bit that q more zeros than ones went before
    Detector() {
        for (int b = 0; b < 2; b++) {
            const double s = b ? 1.0 : -1.0;
            for (int m = 0; m < kSps; m++) {
                const double a = -s * kBitPhase * (m + 0.5) / kSps;
                bitRef[b][m] = cf32((float)std::cos(a), (float)std::sin(a));
            }
            step[b] = cf32((float)std::cos(-s * kBitPhase), (float)std::sin(-s * kBitPhase));
        }
        for (int q = -4; q <= 4; q++) { cs[q + 4] = (float)std::cos(q * kBitPhase); sn[q + 4] = (float)std::sin(q * kBitPhase); }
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
        {
            DECT2_STAGE("uat.resample");
            if (resampler_.passthrough()) resampled_.assign(x + o, x + o + m);
            else resampler_.process(x + o, m, resampled_);
        }
        fed_ += m;
        filterAndAppend();
        scan();
    }
}

void UatDemod::filterAndAppend() {
    DECT2_STAGE("uat.filter");
    const size_t first = x_.size();
    if (taps_.empty()) {
        x_.insert(x_.end(), resampled_.begin(), resampled_.end());
    } else {
        tail_.insert(tail_.end(), resampled_.begin(), resampled_.end());
        const size_t nt = taps_.size();
        const size_t n = tail_.size() - (nt - 1);
        x_.resize(first + n);
        uatvec::lowpass(reinterpret_cast<const float*>(tail_.data()), taps_.data(), (int)(nt / 2), reinterpret_cast<float*>(x_.data() + first), (int)(2 * n));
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
    const size_t d0 = disc_.size(), b0 = bit_.size();   // sample 0 is behind both since reset()
    if (x_.size() > d0 + 1) {
        disc_.resize(x_.size() - 1);
        uatvec::phaseSteps(reinterpret_cast<const float*>(x_.data() + d0 - 1), disc_.data() + d0, (int)(disc_.size() - d0));
    }
    if (disc_.size() > b0 + 3) {
        bit_.resize(disc_.size() - 3);
        const float* d = disc_.data();
        float* b = bit_.data();
        for (size_t i = b0; i < bit_.size(); i++) b[i] = d[i + 1] + d[i + 2] + d[i + 3];
    }
}

void UatDemod::scan() {
    if (x_.size() < pos_ + kBurstSpan + 8) return;
    DECT2_STAGE("uat.sync");
    const size_t end = x_.size() - kBurstSpan - 4;   // search [pos_, end)
    const size_t lo = pos_ - 3, count = end + 3 - lo;

    float meanSign = 0;
    for (int k = 0; k < kSyncBits; k++) meanSign += syncSign(k);
    meanSign /= kSyncBits;
    const float signVar = kSyncBits * (1 - meanSign * meanSign);

    num_.resize(count);
    var_.resize(count);
    uatvec::sync(bit_.data() + lo, meanSign, num_.data(), var_.data(), (int)count);
    // the square of the normalised correlation at place i, times signVar
    const auto match = [&](size_t i) { return var_[i] > kLeastVar ? num_[i] * num_[i] / var_[i] : 0.f; };

    size_t at = pos_;
    while (at < end) {
        const size_t i = at - lo;
        const size_t hit = (size_t)uatvec::nextPeak(num_.data(), var_.data(), kSyncThreshold * kSyncThreshold * signVar, kLeastVar, (int)i, (int)(end - lo));
        if (hit > i) { at = lo + hit; continue; }
        const float a = match(i);
        bool peak = true;
        for (int d = 1; peak && d <= 3; d++) peak = a >= match(i + d) && a > match(i - d);
        if (peak) {
            const bool up = num_[i] < 0;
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
    DECT2_STAGE("uat.try");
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
        cf32 phase(1, 0), prev(0, 0), drift(0, 0), turn(1, 0), even[6];
        const cf32 dTurn((float)std::cos(omega), (float)-std::sin(omega));
        for (int chunk = 0; chunk < 6; chunk++) {
            cf32 g(0, 0);
            for (int k = chunk * 6; k < chunk * 6 + 6; k++) {
                const int b = pol * syncSign(k) > 0;
                for (int m = 0; m < kSps; m++) {
                    const cf32 v = mul(mul(x_[at + (size_t)k * kSps + m], turn), mul(det.bitRef[b][m], phase));
                    const float p = std::norm(v);
                    g += v;
                    if (p > 0) even[chunk] += v / std::sqrt(p);
                    turn = mul(turn, dTurn);
                }
                phase = mul(phase, det.step[b]);
            }
            if (chunk) drift += mul(g, std::conj(prev));
            prev = g;
        }
        // Noise gets through the test on the phase steps some thousand times a second, and an uplink frame is long: before its bits are worked out the
        // whole sync word has to fit its waveform. Every sample counts the same, whatever its power, so that an impulse spoils only its own samples.
        cf32 evenDrift(0, 0);
        for (int chunk = 1; chunk < 6; chunk++) evenDrift += mul(even[chunk], std::conj(even[chunk - 1]));
        const double step = std::arg(evenDrift);
        std::complex<double> all(0, 0);
        for (int chunk = 0; chunk < 6; chunk++) all += std::complex<double>(even[chunk]) * std::polar(1.0, -step * chunk);
        if (std::norm(all) < (double)kSyncMatch * kSyncMatch * kSyncSpan * kSyncSpan) return false;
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
    DECT2_STAGE("uat.bits");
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
    const size_t row = (size_t)total + 16, rows = (size_t)nbits + 8;
    work_.resize(4 * row + 2 * rows);
    float* w = work_.data();
    float* const y[2][2] = {{w, w + row}, {w + 2 * row, w + 3 * row}};
    const float* const yc[2][2] = {{y[0][0], y[0][1]}, {y[1][0], y[1][1]}};
    float *best0 = w + 4 * row, *best1 = best0 + rows;
    cf32 ref[2][kSps];
    for (int m = 0; m < kSps; m++) {
        const cf32 turn((float)std::cos(omega * m), (float)-std::sin(omega * m));
        for (int b = 0; b < 2; b++) ref[b][m] = mul(det.bitRef[b][m], turn);
    }
    uatvec::bitCorrelate(x_.data() + first, ref, cf32(1, 0), cf32((float)std::cos(omega * kSps), (float)-std::sin(omega * kSps)), y, total);
    uatvec::fiveBits(yc, det.cs.data(), det.sn.data(), best0, best1, nbits);
    for (int k = 0; k < nbits; k++) value_[k] = std::sqrt(best1[k]) - std::sqrt(best0[k]);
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
