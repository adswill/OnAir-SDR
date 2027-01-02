// CMMB (GY/T 220.1-2006): the physical layer front end. The transform of 5.7, the beacon of 4.3.2, the
// soft demapper of 5.4 and the receiver front end.
//
// The numbers come from docs/cmmb-chain.md (the frame in samples at 10 MHz) and from cmmb_defs.h (the
// tables): the sync waveform, the scrambler and the carrier map are taken from there, not rebuilt here.
#include "dect2/cmmb/cmmb_ofdm.h"
#include "dect2/common/mathconst.h"
#include "cmmb_kernels.h"
#include "cmmb_slotinfo.h"

#include "dect2/common/stage_prof.h"
#include "dect2/dsp/resampler.h"
#include "dect2/dsp/simd.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdio>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

namespace dect2::cmmb {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr int kFftSize = 4096;      // the transform of 5.7
constexpr int kSyncLen = 2048;      // the sync waveform: the 2048 point IFFT of X_b (4.3.2.2)
constexpr int kSyncShort = 256;     // the short reference of the coarse search
constexpr int kSyncDelay = 2048;    // the distance between the two copies of the sync
constexpr int kCfoGrid = 8;         // the coarse carrier offset grid: +-8 * 39.0625 kHz
// The fine grid around the coarse point: 1.2207 kHz a step. It has to cover a whole coarse cell
// (the coarse point is up to 19.531 kHz away from the true offset, and the peak of the correlation
// falls at the same distance), so 20 steps give some margin on both sides.
constexpr int kFineGrid = 20;
constexpr double kChannelRate = kSampleRate8M;
// The coherence of the two copies of the sync at the beacon: the two copies are the same waveform, so
// it is nearly one there, while the noise of the captured IQ stays around 0.02.
constexpr double kRhoFloor = 0.3;
// How far the position of the beacon is searched around the one of the delay-and-multiply. The coherence
// of the delay-and-multiply is flat over a few samples, so its own position is only good to one or two
// samples; the correlation with the carrier offset taken out sharpens it.
constexpr int kTauSearchSpan = 8;
// How far the position is searched around the one of the delay-and-multiply when the carrier offset is
// looked for as well: the correlation of a few samples of the waveform needs them to line up, so the
// position cannot be taken from the delay-and-multiply alone.
constexpr int kPosSearchSpan = 32;
// How many teeth of the comb of the sync are tried around the point of the search. The fine grid of
// the search reaches five teeth either way, and the coarse point can be four teeth off, so the tooth
// of the beacon can be up to nine teeth away from the point of the search.
constexpr int kToothSpan = 10;
// How many taps of the impulse response of the channel are kept when the channel is taken into the
// time domain (see the front end). Zero leaves the channel as the interpolation of the pilots gives
// it.
//
// Measured on the captured IQ: the truncation makes the equalisation worse (the distance of the
// equalised carriers to the constellation goes from 0.255 to 0.28 with 768 taps and to 0.49 with 64).
// The reason is the hole in the middle of the band: the impulse response is the one of the channel
// spread by the kernel of the hole, so the taps around the peak do not carry the channel alone.
// How many samples before the end of a slot the buffer is cut (see the end of FrontEnd::process).
constexpr int kSlotMargin = 96;

// The scratch of the transform: one pair of split buffers per thread, so that two threads may use the
// same Fft object. The tables themselves are shared and read only.
struct FftScratch {
    std::vector<float> re, im;
};
FftScratch& fftScratch() {
    static thread_local FftScratch s;
    if (s.re.size() != (size_t)kFftSize) {
        s.re.resize((size_t)kFftSize);
        s.im.resize((size_t)kFftSize);
    }
    return s;
}

// The complex multiply without the NaN check of std::complex (the compiler does not always drop it).
inline cf32 mul(cf32 a, cf32 b) {
    return cf32(a.real() * b.real() - a.imag() * b.imag(), a.real() * b.imag() + a.imag() * b.real());
}

// The noise of the equalised carriers, carrier by carrier.
//
// The soft demapper is called by the chain with the carriers of the slot in the order of 5.5.3, so the
// front end hands the noise of every one of those carriers over with them: the demapper has no
// channel estimate of its own, and one noise variance over the whole band would make the receiver
// believe the carriers of a deep fade as much as the strong ones.
struct CarrierNoise {
    size_t count = 0;
    std::vector<float> scale;   // the multiplier of the soft bits of every carrier
};
CarrierNoise& carrierNoise() {
    static thread_local CarrierNoise s;
    return s;
}

} // namespace

// ---------------------------------------------------------------------------------------------------
// The transform (cmmb_kernels.h), the bins put in order.
namespace {

void fftRun(const cf32* in, cf32* out, bool inverse, float scale) {
    FftScratch& s = fftScratch();
    float *re = s.re.data(), *im = s.im.data();
    for (int i = 0; i < kFftSize; i++) { re[i] = in[i].real(); im[i] = in[i].imag(); }
    const kernel::Tables& t = kernel::tables();
    if (inverse) kernel::fft(im, re, t); else kernel::fft(re, im, t);
    for (int i = 0; i < kFftSize; i++) out[i] = cf32(re[t.place[(size_t)i]] * scale, im[t.place[(size_t)i]] * scale);
}

inline const float* flat(const cf32* p) { return reinterpret_cast<const float*>(p); }
inline float* flat(cf32* p) { return reinterpret_cast<float*>(p); }

} // namespace

void Fft::forward(const cf32* in, cf32* out) { fftRun(in, out, false, 1.f); }
void Fft::inverse(const cf32* in, cf32* out) { fftRun(in, out, true, 1.f / (float)kFftSize); }

// ---------------------------------------------------------------------------------------------------
// The beacon: the sync waveform and the buffers of the search.
struct SyncState {
    std::vector<cf32> wave;      // the 2048 sample sync waveform
    std::vector<cf32> ref;       // its first 256 samples
    std::vector<double> rho;      // the coherence of the delay-and-multiply over the buffer; all zero between two searches
    std::vector<float> sumRe, sumIm, energy;   // of every block of the buffer (kernel::kSumBlock samples)
    std::vector<std::pair<size_t, size_t>> parts;   // the parts of rho, from .. to, that were worked out
    double waveNorm2 = 0.0;
    size_t skip = 0;             // samples to drop when the search met a beacon whose slot began before the buffer, else 0
    Fft fft;

    SyncState() {
        // The sync signal (4.3.2.2, (5)-(7)): the 2048 point inverse transform of X_b. On the 4096 point
        // grid it sits on the even bins, so the inverse transform of that spectrum is the waveform twice
        // over (the 1/4096 of the long transform makes it half of the waveform: the factor 2 puts it right).
        const std::vector<int8_t>& chips = syncSequence();
        std::vector<cf32> z((size_t)kFftSize, cf32(0, 0));
        for (int i = 0; i < kSyncLen; i++) z[(size_t)(2 * i)] = cf32((float)chips[(size_t)i], 0.f);
        std::vector<cf32> body((size_t)kFftSize);
        fft.inverse(z.data(), body.data());
        wave.assign(body.begin(), body.begin() + kSyncLen);
        for (auto& v : wave) {
            v *= 2.f;
            waveNorm2 += (double)std::norm(v);
        }
        ref.assign(wave.begin(), wave.begin() + kSyncShort);
    }
};

// The normalised delay-and-multiply of the two copies of the sync.
//
// The product of a sample with the one 2048 samples earlier is the same complex value over the second
// copy of the sync (the carrier offset turns both by the same amount), so the sliding sum of those
// products peaks where the second copy sits. The magnitude of that sum is not a good statistic on its
// own: the energy of the signal sets its scale and the noise floor of the captured IQ comes close to
// the beacon. The coherence of the two windows is: the sum over the energy of both of them, so that
// the two copies of the sync - the same waveform - give nearly one at the beacon and the noise stays
// where it belongs.
//
// It is worked out only where it can reach kRhoFloor, and stays zero elsewhere. That is decided for a block of positions at once, from sums over
// blocks of samples: while the window slides through a block the sum changes at most by the products that leave and the ones that come in, and
// those are at most the root of the energies of the blocks they are made of (Cauchy-Schwarz); the energies of the two windows are at least those
// of the blocks that stay in them. A limit and not an estimate, so no beacon is missed whatever else is in the samples: next to an impulse the
// limit is wide and the block is worked out. Noise stays at a third of the floor.
void delayMultiply(SyncState& st, const cf32* x, size_t count) {
    constexpr size_t B = (size_t)kernel::kSumBlock, W = (size_t)kSyncLen / B;   // blocks in a window
    static_assert((size_t)kSyncLen % B == 0);
    for (const auto& [from, to] : st.parts) std::fill(st.rho.begin() + (std::ptrdiff_t)from, st.rho.begin() + (std::ptrdiff_t)to, 0.0);
    st.parts.clear();
    st.rho.resize(count, 0.0);
    if (count < (size_t)(2 * kSyncLen)) return;
    const size_t blocks = count / B, products = (count - (size_t)kSyncLen) / B;
    st.sumRe.resize(products); st.sumIm.resize(products); st.energy.resize(blocks);
    const float *re = st.sumRe.data(), *im = st.sumIm.data(), *e = st.energy.data();
    kernel::lagSums(flat(x), (size_t)kSyncLen, products, st.sumRe.data(), st.sumIm.data());
    kernel::energySums(flat(x), blocks, st.energy.data());

    double sr = 0, si = 0, e1 = 0, e2 = 0;   // over the windows that begin with block b: the products, the energy of the later and of the earlier one
    const size_t places = count - (size_t)(2 * kSyncLen) + 1;   // of the first window; the second begins kSyncLen later
    for (size_t b = 0; b * B < places; b++) {
        if (b % W == 0) {   // from the start again now and then: a value beyond the range of a float does not stay in the sums
            sr = si = e1 = e2 = 0;
            for (size_t k = b; k < b + W; k++) { sr += re[k]; si += im[k]; e1 += e[k + W]; e2 += e[k]; }
        } else {
            sr += (double)re[b + W - 1] - (double)re[b - 1]; si += (double)im[b + W - 1] - (double)im[b - 1];
            e1 += (double)e[b + 2 * W - 1] - (double)e[b + W - 1]; e2 += (double)e[b + W - 1] - (double)e[b - 1];
        }
        if (b + 2 * W < blocks) {
            const double out = e[b], mid = e[b + W], in = e[b + 2 * W];
            const double most = std::sqrt(sr * sr + si * si) + std::sqrt(out * mid) + std::sqrt(mid * in);
            const double least = std::sqrt(std::max(0.0, e1 - mid) * std::max(0.0, e2 - out));
            // (the thousandth is far more than the rounding; a value that is not finite counts as reaching the floor)
            if (most == 0 || most * 1.001 < kRhoFloor * least) continue;
        }
        double ar = 0, ai = 0, a1 = 0, a2 = 0;
        for (size_t k = b; k < b + W; k++) { ar += re[k]; ai += im[k]; a1 += e[k + W]; a2 += e[k]; }
        const size_t end = std::min(places, (b + 1) * B);
        for (size_t i = b * B; i < end; i++) {
            const double den = std::sqrt(a1 * a2);
            const double r = den > 0.0 ? std::sqrt(ar * ar + ai * ai) / den : 0.0;
            st.rho[i + kSyncLen] = r >= kRhoFloor ? r : 0.0;
            if (i + 1 == end) break;
            // the windows slide by one sample: the sample that leaves, the one that comes in
            const cf32 *a = x + i, *m = a + kSyncLen, *z = m + kSyncLen;
            const cf32 d = mul(*z, std::conj(*m)) - mul(*m, std::conj(*a));
            ar += d.real(); ai += d.imag();
            const double em = std::norm(*m);
            a1 += (double)std::norm(*z) - em;
            a2 += em - (double)std::norm(*a);
        }
        const size_t from = b * B + kSyncLen, to = end + kSyncLen;
        if (!st.parts.empty() && st.parts.back().second == from) st.parts.back().second = to; else st.parts.emplace_back(from, to);
    }
}

// The search for the beacon: it gives the start of the slot and the carrier offset. Both the public
// Sync::find and the front end use it (the front end has to take the carrier offset out, and the frozen
// interface of Sync::find has no room for it).
bool searchBeacon(SyncState& st, const cf32* x, size_t count, int& slotStart, double& cfoHz) {
    slotStart = -1;
    cfoHz = 0;
    st.skip = 0;
    if (count < (size_t)(kSyncLen + kFftSize)) return false;

    // ---- 1. where the sync is: the normalised delay-and-multiply.
    // The profile of the delay-and-multiply is a triangle: it rises as the window covers more of the
    // second copy of the sync and falls after its top, so only the top of the triangle is the beacon.
    //
    // The slot that comes first is the one to take: the search stops at the first top that stands out
    // of the noise, not at the strongest one of the buffer (a strong beacon several slots later would
    // win otherwise, and the slots would be skipped).
    delayMultiply(st, x, count);
    long u = -1;
    for (const auto& [from, to] : st.parts) for (size_t t = from; t < to && u < 0; t++) {
        if (st.rho[t] < kRhoFloor) continue;
        // the top of the triangle: the strongest point of its whole width, on both sides
        double best = st.rho[t];
        const size_t lo = t > (size_t)kSyncLen ? t - kSyncLen : 0;
        const size_t hi = std::min(st.rho.size(), t + kSyncLen);
        for (size_t v = lo; v < hi; v++) best = std::max(best, st.rho[v]);
        if (st.rho[t] < best) continue;
        u = (long)t;
        break;
    }
    if (u < 0) return false;
    // a beacon whose slot began before the buffer: the caller drops the samples up to the end of its second copy and looks for the next one
    const size_t pastBeacon = (size_t)u + (size_t)kSyncLen;
    long tau = u - (long)kSyncDelay;    // the start of the sync body
    if (tau < 0) { st.skip = pastBeacon; return false; }
    if (tau + kSyncLen > (long)count) return false;
    // The position is not sharpened here: the correlation of the buffer with the sync waveform has a comb
    // with a tooth every fs/2048, and between the teeth its peak is an order of magnitude lower - as low
    // as the bump that the transmitter identification signal leaves in it. The delay-and-multiply does not
    // care about the carrier offset, so it is the one that finds the beacon; the correlation is used below,
    // with the offset taken out, to sharpen the position.

    // ---- 2. the position and the coarse carrier offset, together.
    //
    // The correlation of the buffer with the first 256 samples of the waveform has a tooth every
    // fs/256 = 39 kHz (the first null), and its peak in the position is one sample wide. Both are
    // needed at once: the delay-and-multiply gives the position to within a few samples only - its
    // coherence is flat over a few samples, because the two copies of the sync are the same waveform -
    // and the correlation needs the samples to line up, or it is only the noise that is left. So the
    // two are looked for together: the offset on its grid, the position over a few samples around the
    // one of the delay-and-multiply.
    const double gridStep = kChannelRate / (double)kSyncShort;
    double coarseF = 0.0, coarseVal = -1.0;
    {
        const long lo = std::max(0L, tau - kPosSearchSpan);
        const long hi = std::min((long)count - kSyncShort, tau + kPosSearchSpan);
        for (int k = -kCfoGrid; k <= kCfoGrid; k++) {
            const double f = (double)k * gridStep;
            const double dw = -2.0 * kPi * f / kChannelRate;
            const cf32 step((float)std::cos(dw), (float)std::sin(dw));
            for (long t = lo; t <= hi; t++) {
                cf32 rot(1, 0), acc(0, 0);
                for (int i = 0; i < kSyncShort; i++) {
                    acc += mul(mul(x[(size_t)(t + i)], std::conj(st.ref[(size_t)i])), rot);
                    rot = mul(rot, step);
                }
                const double v = math::mag(acc);
                if (v > coarseVal) { coarseVal = v; coarseF = f; tau = t; }
            }
        }
    }

    // ---- 3. the fine carrier offset: the whole waveform correlates over a comb of fs/2048, so the grid
    // around the coarse one is finer, and the peak is interpolated.
    const double fineStep = kChannelRate / (4.0 * (double)kSyncLen);
    double fineF = coarseF, fineVal = 0.0;
    double mag[2 * kFineGrid + 1];
    for (int j = -kFineGrid; j <= kFineGrid; j++) {
        const double f = coarseF + (double)j * fineStep;
        const double dw = -2.0 * kPi * f / kChannelRate;
        cf32 rot(1, 0), acc(0, 0);
        const cf32 step((float)std::cos(dw), (float)std::sin(dw));
        for (int i = 0; i < kSyncLen; i++) {
            acc += mul(mul(x[(size_t)(tau + i)], std::conj(st.wave[(size_t)i])), rot);
            rot = mul(rot, step);
            if ((i & 255) == 255) rot /= math::mag(rot);
        }
        mag[j + kFineGrid] = math::mag(acc);
        if (mag[j + kFineGrid] > fineVal) { fineVal = mag[j + kFineGrid]; fineF = f; }
    }
    // the peak of the correlation is a parabola in the log of the magnitude: fit it through the neighbours
    {
        // The peak can be on either side of the coarse point, so the whole range is searched: looking at
        // the right side only left the estimate on the coarse point whenever the peak was on the left,
        // and the error was then a whole fine step (1.2 kHz), which is enough to pull the lone pilots down.
        int best = 0;
        for (int j = -kFineGrid + 1; j <= kFineGrid; j++)
            if (mag[j + kFineGrid] > mag[best + kFineGrid]) best = j;
        if (best > -kFineGrid && best < kFineGrid && mag[best - 1 + kFineGrid] > 0 && mag[best + 1 + kFineGrid] > 0) {
            const double a = std::log(mag[best - 1 + kFineGrid]), b = std::log(mag[best + kFineGrid]);
            const double c = std::log(mag[best + 1 + kFineGrid]);
            const double den = a - 2.0 * b + c;
            if (den < -1e-12) {
                const double off = std::max(-0.5, std::min(0.5, 0.5 * (a - c) / den));
                fineF += off * fineStep;
            }
        }
    }

    // ---- 4. the position: the correlation of the whole waveform with the carrier offset taken out. The
    // peak is sharp - the waveform is noise like, so its autocorrelation falls off within a sample - and
    // it is the only one that is exact whatever the offset is.
    //
    // The delay-and-multiply gives the position within a sample or two (its coherence is flat over a few
    // samples, because the two copies of the sync are the same waveform), so the search runs over a few
    // samples around it. The next peak of the correlation is the second copy of the sync, 2048 samples
    // further on, so the search cannot run into it.
    {
        const long lo = tau - kTauSearchSpan, hi = tau + kTauSearchSpan;
        double tauVal = 0.0;
        long best = tau;
        for (long t = lo; t <= hi; t++) {
            if (t < 0 || t + kSyncLen > (long)count) continue;
            const double dw = -2.0 * kPi * fineF / kChannelRate;
            cf32 rot(1, 0), acc(0, 0);
            const cf32 step((float)std::cos(dw), (float)std::sin(dw));
            for (int i = 0; i < kSyncLen; i++) {
                acc += mul(mul(x[(size_t)(t + i)], std::conj(st.wave[(size_t)i])), rot);
                rot = mul(rot, step);
                if ((i & 255) == 255) rot /= math::mag(rot);
            }
            const double v = math::mag(acc);
            if (v > tauVal) { tauVal = v; best = t; }
        }
        tau = best;
    }
    const long syncTau = tau;
    if (syncTau < 0) return false;

    // ---- 5. the slot. The sync window starts 24 samples before the first OFDM symbol (they overlap by
    // the guard interval) and the sync body is one guard interval into that window: the body of the sync
    // therefore starts 408 samples into the slot.
    const Geometry& g = geometry();
    const int syncWindowAt = g.firstSymbol - g.syncWindow + g.ofdmGi;
    slotStart = (int)(syncTau - (syncWindowAt + g.syncGi));
    if (slotStart < 0) { st.skip = pastBeacon; return false; }
    cfoHz = fineF;
    return true;
}

// Fast-path beacon refinement once locked: skips delay-and-multiply, coarse CFO grid and comb scan
// by searching a small timing window around the predicted slot start with the tracked CFO.
bool trackBeacon(const SyncState& st, const cf32* x, size_t count, double cfoHz, int expectedSlotStart, int& slotStart) {
    DECT2_STAGE("cmmb.fe.track");
    slotStart = -1;
    const Geometry& g = geometry();
    if (expectedSlotStart < 0 || (size_t)expectedSlotStart + (size_t)g.slotSamples > count) return false;
    const int syncOffset = g.firstSymbol - g.syncWindow + g.ofdmGi + g.syncGi;
    const long expectedTau = (long)expectedSlotStart + (long)syncOffset;
    const long lo = std::max(0L, expectedTau - kPosSearchSpan);
    const long hi = std::min((long)count - (long)kSyncLen, expectedTau + kPosSearchSpan);
    if (lo > hi || st.waveNorm2 <= 0.0) return false;

    double bestVal = -1.0;
    long bestTau = expectedTau;
    cf32 flatOffset[kSyncLen + 2 * kPosSearchSpan + 1];   // the samples of all the places with the carrier offset taken out
    kernel::spin(flat(x + lo), flat(flatOffset), (size_t)(hi - lo) + (size_t)kSyncLen, -2.0 * kPi * cfoHz / kChannelRate, 0.0);
    for (long t = lo; t <= hi; t++) {
        const double v = std::sqrt((double)kernel::corrPower(flat(flatOffset + (t - lo)), flat(st.wave.data()), kSyncLen));
        if (v > bestVal) { bestVal = v; bestTau = t; }
    }
    double eSig = 0.0;
    for (int i = 0; i < kSyncLen; i++) eSig += (double)std::norm(x[(size_t)(bestTau + i)]);
    const double rho = eSig > 0.0 ? bestVal / std::sqrt(eSig * st.waveNorm2) : 0.0;
    if (rho < 0.35) return false;

    const long candStart = bestTau - (long)syncOffset;
    if (candStart < 0 || (size_t)candStart + (size_t)g.slotSamples > count) return false;
    slotStart = (int)candStart;
    return true;
}

bool Sync::find(const cf32* samples, size_t count, double sampleRate, std::vector<int>& symbolStart, int& slotStart) {
    if (!state_) state_ = std::make_shared<SyncState>();
    SyncState& st = *state_;
    symbolStart.clear();
    slotStart = -1;
    // The search works on the channel's sample rate: the geometry, the carrier spacing and the sync
    // waveform are all defined there.
    if (std::fabs(sampleRate - kChannelRate) > 1.0) return false;
    double cfoHz = 0;
    if (!searchBeacon(st, samples, count, slotStart, cfoHz)) return false;
    const Geometry& g = geometry();
    symbolStart.resize((size_t)g.symbols);
    for (int n = 0; n < g.symbols; n++) symbolStart[(size_t)n] = slotStart + g.firstSymbol + g.ofdmStep * n;
    return true;
}

// ---------------------------------------------------------------------------------------------------
// The front end.
struct FrontEndState {
    double inRate = 0;
    RationalResampler rs;
    bool rsOk = false;
    std::vector<cf32> buf;      // the stream at 10 MHz
    int64_t base = 0;            // the index of buf[0] in the stream (64 bits everywhere: a long of 32 is full after 214 s)
    Fft fft;
    std::shared_ptr<SyncState> sync;   // the beacon search (the same one Sync::find uses)
    std::vector<cf32> work;
    std::vector<cf32> spec;
    std::vector<cf32> pilots, chan;   // of the slot: the scattered pilots, the channel
    std::vector<cf32> rot;      // the slot with the carrier offset taken out (the time domain)
    double cfoHz = 0;
    int scramblerOption = 0;     // the option of 5.6 that the front end divides out
    int64_t lastSync = -1;       // the index of the last sync in the stream
    double clockPpm = 0;         // the measured drift of the radio's clock (not fed back)
    bool tracked = false;
    double trackedCfoHz = 0.0;
    size_t bufHead = 0;

    size_t avail() const { return buf.size() - bufHead; }
    const cf32* ptr() const { return buf.data() + bufHead; }
    void consume(size_t drop, size_t slotLen) {
        if (drop == 0 || drop > avail()) return;
        bufHead += drop;
        base += (int64_t)drop;
        if (bufHead == buf.size()) {
            buf.clear();
            bufHead = 0;
        } else if (bufHead >= 2 * slotLen) {
            buf.erase(buf.begin(), buf.begin() + (long)bufHead);
            bufHead = 0;
        }
    }

    void reset() {
        rs.reset();
        buf.clear();
        bufHead = 0;
        base = 0;
        lastSync = -1;
        clockPpm = 0;
        cfoHz = 0;
        tracked = false;
        trackedCfoHz = 0.0;
    }
};
static_assert(std::is_same_v<decltype(FrontEndState::base), int64_t> && std::is_same_v<decltype(FrontEndState::lastSync), int64_t>, "stream positions are 64 bits on every system");

namespace {

// The continuous pilots (5.5.1): the same carriers in every symbol.
const std::vector<char>& continuousPilotMap() {
    static const std::vector<char> map = [] {
        std::vector<char> c((size_t)geometry().validCarriers, 0);
        for (int p : continuousPilotPositions()) c[(size_t)p] = 1;
        return c;
    }();
    return map;
}

// The carriers of one symbol: the body of the symbol taken out of the buffer, the transform and the
// descrambling (the scrambler touches the pilots too, 5.6).
void descrambleSymbol(FrontEndState& st, const cf32* window, int symbol, int scramblerOption, cf32* out) {
    const Geometry& g = geometry();
    st.fft.forward(window, st.spec.data());
    const std::vector<cf32>& pc = scramblerSequence(scramblerOption);
    const cf32* pn = &pc[(size_t)symbol * (size_t)g.validCarriers];
    for (int i = 0; i < g.validCarriers; i++)
        out[i] = mul(st.spec[(size_t)carrierBin(i)], std::conj(pn[i]));
}

// The carriers of one symbol with the carrier offset taken out of the window itself. This is the
// search of the tooth of the comb of the sync: it has to try several offsets, and each of them is
// taken out of the time domain, before the transform.
void demodSymbol(FrontEndState& st, int bodyAt, int symbol, double cfoHz, int scramblerOption, cf32* out) {
    const double ph0 = -2.0 * kPi * cfoHz * (double)bodyAt / kChannelRate;
    const double dw = -2.0 * kPi * cfoHz / kChannelRate;
    cf32 rot((float)std::cos(ph0), (float)std::sin(ph0));
    const cf32 step((float)std::cos(dw), (float)std::sin(dw));
    for (int i = 0; i < kFftSize; i++) {
        st.work[(size_t)i] = mul(st.ptr()[bodyAt + i], rot);
        rot = mul(rot, step);
        if ((i & 1023) == 1023) rot /= math::mag(rot);
    }
    descrambleSymbol(st, st.work.data(), symbol, scramblerOption, out);
}

// The carrier offset out of the time domain.
//
// The offset has to be taken out before the transform: a small offset mixes every carrier with its
// neighbours - the inter carrier interference - and a rotation after the transform cannot take that
// mixing away. So the samples of the slot are multiplied by exp(-j 2 pi f n / fs), with n the index
// of the sample in the slot, and the transform then sees a signal without an offset.
void deRotateSlot(FrontEndState& st, int slotStart, size_t len, double cfoHz) {
    const size_t need = (size_t)slotStart + len + (size_t)kFftSize;
    if (st.rot.size() < need) st.rot.resize(need, cf32(0, 0));
    const double dw = -2.0 * kPi * cfoHz / kChannelRate;
    // the buffer holds the slot but not always the 4096 samples after it: read only what is there
    // (the rest of st.rot stays zero), or the loop reads past the end of the heap block
    const size_t stop = std::min(need, st.avail());
    if (stop > (size_t)slotStart) kernel::spin(flat(st.ptr() + slotStart), flat(st.rot.data() + slotStart), stop - (size_t)slotStart, dw, 0.0);   // (the slot starts with phase 0: the channel takes it up)
}

// The advance of the phase of a symbol over the symbol of the same parity before it.
//
// The scattered pilots of two symbols of the same parity sit on the same carriers, and they carry the
// same thing: the channel at that carrier times the phase of the symbol. Their ratio therefore drops
// the channel, the ramp of the timing (the same carrier in both symbols) and the scrambler (the
// carriers are descrambled). What is left is the advance of the carrier offset over the two symbols,
// and that is the same on every carrier, so the sum of the ratios is coherent.
//
// Taking the turn of a symbol from the sum of its pilots instead does not work: the pilots of a symbol
// do not have the same phase - the phase of the channel across the band is not flat - so the sum is
// small and its argument is noisy by tens of degrees.
struct Advance {
    double angle = 0;     // the advance of the phase over the two symbols, in radians
    double score = 0;     // the coherence of the ratios, 0..1
};

Advance turnAdvance(const cf32* cur, const cf32* prev, int symbol) {
    const Geometry& g = geometry();
    Advance out;
    cf32 acc(0, 0);
    double mag = 0;
    for (int i = 0; i < g.validCarriers; i++) {
        if (!isScatteredPilot(symbol, i)) continue;
        const cf32 a = cur[i], b = prev[i];
        const float n2 = std::norm(b);
        if (n2 < 1e-12f) continue;
        const cf32 r = mul(a, std::conj(b)) * (1.0f / n2);   // the ratio of the two pilots
        acc += r;
        mag += (double)math::mag(r);
    }
    if (mag <= 0) return out;
    out.angle = std::arg(acc);
    out.score = math::mag(acc) / mag;
    return out;
}

} // namespace

void FrontEnd::configure(double inputRateHz) {
    if (!state_) state_ = std::make_shared<FrontEndState>();
    FrontEndState& st = *state_;
    st.inRate = inputRateHz;
    st.rsOk = st.rs.configure(inputRateHz, kChannelRate, nullptr, 0.0);
    st.work.assign((size_t)kFftSize, cf32(0, 0));
    st.spec.assign((size_t)kFftSize, cf32(0, 0));
    st.reset();
}

void FrontEnd::reset() {
    if (!state_) return;
    state_->reset();
}

double FrontEnd::carrierOffset() const { return state_ ? state_->cfoHz : 0; }

// The scrambler option of 5.6 that the front end divides out. The receiver sets it whenever the
// configuration changes; option 0 (the control logical channel) is the default.
void FrontEnd::setScramblerOption(int option) {
    if (!state_) state_ = std::make_shared<FrontEndState>();
    FrontEndState& st = *state_;
    if (option < 0) option = 0;
    if (option >= kScramblerOptions) option = kScramblerOptions - 1;
    st.scramblerOption = option;
}

void FrontEnd::process(const cf32* samples, size_t count, std::vector<cf32>& symbols, std::vector<uint8_t>& pilotBits) {
    symbols.clear();
    pilotBits.clear();
    if (!state_) return;
    FrontEndState& st = *state_;
    const Geometry& g = geometry();
    const size_t slotLen = (size_t)g.slotSamples;
    if (!st.rsOk) return;
    if (count && samples) { DECT2_STAGE("cmmb.fe.buffer"); st.rs.process(samples, count, st.buf); }
    else if (st.avail() < slotLen) return;
    if (!st.sync) st.sync = std::make_shared<SyncState>();

    const int V = g.validCarriers;
    const int N = g.symbols;
    const std::vector<char>& continuous = continuousPilotMap();
    int slotStart = -1;
    double cfoFinal = 0.0;
    double pilotScore = 0.0;
    std::vector<double> turn((size_t)N, 0.0);
    double advanceDeg = 0.0;
    int winShift = 0;   // samples the transform's window is moved against the end of the cyclic prefix of the path the beacon was found on
    auto searchSlot = [&]() -> bool {
        double cfoHz = 0;
        bool found = searchBeacon(*st.sync, st.ptr(), st.avail(), slotStart, cfoHz);
        // The first slot of the buffer is cut: go on behind its beacon. Dropping whole slot lengths instead would stop at the same place of
        // the next slot, and the next, and never lock.
        while (!found && st.sync->skip > 0 && st.sync->skip < st.avail()) {
            st.consume(st.sync->skip, slotLen);
            found = searchBeacon(*st.sync, st.ptr(), st.avail(), slotStart, cfoHz);
        }
        if (!found) {
            // no beacon: keep only what is still worth searching
            if (st.avail() > 2 * slotLen) {
                st.consume(st.avail() - slotLen, slotLen);
            }
            return false;
        }
        if (slotStart < 0 || (size_t)slotStart + slotLen > st.avail()) return false;   // the slot is not complete yet
        cfoFinal = cfoHz;
        return true;
    };

    auto refineSlot = [&](bool toothSearch) {
        DECT2_STAGE("cmmb.fe.transform+turn");
        symbols.assign((size_t)N * (size_t)V, cf32(0, 0));
        pilotBits.assign(16, 0);

        if (toothSearch) {
            // ---- the tooth of the comb of the sync.
            const double cfoBase = cfoFinal;
            const double tooth = kChannelRate / (double)kSyncLen;
            const int bodyAt0 = slotStart + g.firstSymbol + g.ofdmGi + g.ofdmCp;
            const int bodyAt2 = bodyAt0 + 2 * g.ofdmStep;
            double best = -1;
            for (int k = -kToothSpan; k <= kToothSpan; k++) {
                const double f = cfoBase + (double)k * tooth;
                if (bodyAt2 + kFftSize > (int)st.avail()) break;
                demodSymbol(st, bodyAt0, 0, f, st.scramblerOption, &symbols[0]);
                demodSymbol(st, bodyAt2, 2, f, st.scramblerOption, &symbols[(size_t)2 * (size_t)V]);
                const Advance a = turnAdvance(&symbols[(size_t)2 * (size_t)V], &symbols[0], 0);
                if (a.score > best) { best = a.score; cfoFinal = f; }
            }
        }

        // ---- the turn of every symbol, and the carrier offset they give.
        std::fill(turn.begin(), turn.end(), 0.0);
        pilotScore = 0.0;
        advanceDeg = 0.0;
        for (int pass = 0; pass < 3; pass++) {
            // the slot is demodulated with the offset of this pass
            deRotateSlot(st, slotStart, slotLen, cfoFinal);
            for (int s = 0; s < N; s++) {
                const int bodyAt = slotStart + g.firstSymbol + g.ofdmGi + g.ofdmCp + g.ofdmStep * s;
                if (bodyAt + winShift + kFftSize > (int)st.rot.size()) break;
                descrambleSymbol(st, st.rot.data() + bodyAt + winShift, s, st.scramblerOption, &symbols[(size_t)s * (size_t)V]);
            }
            // the advance of the phase from one symbol to the one of the same parity before it, over every
            // pair of symbols of the slot
            cf32 acc(0, 0);
            double mag = 0;
            for (int s = 2; s < N; s++) {
                const cf32* cur = &symbols[(size_t)s * (size_t)V];
                const cf32* prev = &symbols[(size_t)(s - 2) * (size_t)V];
                for (int i : scatteredPilots().pos[s & 1]) {
                    const cf32 a = cur[i], b = prev[i];
                    const cf32 r = mul(a, std::conj(b));   // the turn between the two pilots, weighted by their strength: one in a notch of the
                    acc += r;                               // channel is mostly noise
                    mag += (double)std::sqrt(std::norm(r));
                }
            }
            if (mag <= 0) break;
            const double meanAdv = std::arg(acc);
            pilotScore = math::mag(acc) / mag;
            advanceDeg = meanAdv * 0.5 * 180.0 / kPi;
            for (int s = 0; s < N; s++) turn[(size_t)s] = 0.5 * (double)s * meanAdv;
            const double corr = meanAdv * kChannelRate / (2.0 * kPi * 2.0 * (double)g.ofdmStep);
            if (pass == 2 || pilotScore <= 0.3 || std::fabs(corr) > 1000.0) break;
            if (std::fabs(corr) < 0.5) break;   // the offset is as good as it gets
            cfoFinal += corr;
        }
    };

    // ---- the drift of the clock inside the slot.
    // 50 ppm move the symbols by 12 samples from the first to the last one of a slot, which turns the carriers at the edges of the band by
    // several whole turns: the average of the pilots over the slot then cancels there. The delay of a symbol is a phase that grows with the
    // frequency, so the advance of the pilots over two symbols differs between the upper and the lower half of the band by the drift times
    // the distance of their middles. It is taken off every carrier, from the middle of the slot.
    auto removeClockDrift = [&] {
        DECT2_STAGE("cmmb.fe.drift");
        const auto freq = [V](int i) { return i < V / 2 ? i + 1 : i - V; };   // the order of 5.7: the upper half of the band comes first
        cf32 half[2] = {cf32(0, 0), cf32(0, 0)};
        for (int s = 2; s < N; s++) {
            const cf32* cur = &symbols[(size_t)s * (size_t)V];
            const cf32* prev = &symbols[(size_t)(s - 2) * (size_t)V];
            for (int i : scatteredPilots().pos[s & 1]) half[freq(i) > 0 ? 0 : 1] += mul(cur[i], std::conj(prev[i]));
        }
        const double diff = std::arg(mul(half[0], std::conj(half[1])));
        const double perCarrier = 0.5 * diff / (0.5 * (double)V);   // per symbol and carrier; the halves are V / 2 carriers apart
        for (int s = 0; s < N; s++) {
            cf32* car = &symbols[(size_t)s * (size_t)V];
            const double w = -perCarrier * ((double)s - 0.5 * (double)(N - 1));
            for (int a : {0, V / 2}) kernel::spin(flat(car + a), flat(car + a), (size_t)(V / 2), w, w * freq(a));
        }
    };

    enum class TrackResult { Done, Wait, Fallback };
    auto tryTracked = [&]() -> TrackResult {
        if (!st.tracked || st.lastSync < 0) return TrackResult::Fallback;
        const int64_t expected = st.lastSync + (int64_t)slotLen - st.base;
        if (expected >= 0 && st.avail() < (size_t)expected + slotLen) return TrackResult::Wait;   // wait for the full slot before dropping tracking
        if (expected >= 0 && trackBeacon(*st.sync, st.ptr(), st.avail(), st.trackedCfoHz, (int)expected, slotStart)) {
            cfoFinal = st.trackedCfoHz;
            refineSlot(false);
            if (pilotScore >= 0.35) return TrackResult::Done;
        }
        st.tracked = false;
        return TrackResult::Fallback;
    };

    switch (tryTracked()) {
    case TrackResult::Wait:
        return;
    case TrackResult::Fallback:
        slotStart = -1;
        if (!searchSlot()) return;
        refineSlot(true);
        break;
    case TrackResult::Done:
        break;
    }

    removeClockDrift();

    const int64_t syncAbs = st.base + slotStart;
    if (st.lastSync >= 0) {
        const int64_t drift = syncAbs - st.lastSync - (int64_t)slotLen;
        if (std::llabs(drift) < 2000) st.clockPpm = (double)drift * 1e6 / (double)slotLen;
    }
    st.lastSync = syncAbs;
    st.cfoHz = cfoFinal;
    if (pilotScore >= 0.45) {
        st.tracked = true;
        st.trackedCfoHz = cfoFinal;
    } else if (pilotScore < 0.35) {
        st.tracked = false;
    }

    // ---- the channel, symbol by symbol.
    //
    // The scattered pilots stand on every fourth carrier over two symbols, so they tell delays up to 1024 samples apart, twice the cyclic prefix.
    // 1. The impulse response of the slot shows every path. The beacon is found on the strongest one, but another can arrive before it: the
    //    window then goes where the least power falls outside the cyclic prefix, and the slot is transformed again.
    // 2. In time every pilot carrier is averaged over the symbols around the one wanted, over as many as the movement of the channel allows
    //    (each choice is measured by how well it predicts a pilot that was left out), with a straight line at the ends of the slot.
    // 3. Between the pilots a Wiener filter over the delays that were found.
    DECT2_STAGE_VAR(chanStage, "cmmb.fe.channel");
    const auto freqOf = [V](int i) { return i < V / 2 ? i + 1 : i - V; };   // the order of 5.7: the upper half of the band comes first
    std::vector<int> pilotCar;                 // the pilot carriers in the order of frequency; parity: the symbols they come in
    std::vector<char> pilotPar;
    for (int h = 1; h >= 0; h--)
        for (int i = h ? V / 2 : 0; i < (h ? V : V / 2); i++) {
            if (isScatteredPilot(0, i)) { pilotCar.push_back(i); pilotPar.push_back(0); }
            else if (isScatteredPilot(1, i)) { pilotCar.push_back(i); pilotPar.push_back(1); }
        }
    const int P = (int)pilotCar.size();
    // pilots of symbol s with its turn taken off
    std::vector<cf32>& pv = st.pilots;
    pv.resize((size_t)N * (size_t)P);
    std::vector<cf32> back((size_t)N);
    auto gatherPilots = [&] {
        double meanTurn = 0;
        for (double v : turn) meanTurn += v;
        meanTurn /= (double)N;
        for (int s = 0; s < N; s++) {
            const double a = -(turn[(size_t)s] - meanTurn);
            back[(size_t)s] = cf32((float)std::cos(a), (float)std::sin(a));
            for (int j = 0; j < P; j++)
                pv[(size_t)s * (size_t)P + (size_t)j] = pilotPar[(size_t)j] == (s & 1) ? mul(symbols[(size_t)s * (size_t)V + (size_t)pilotCar[(size_t)j]], back[(size_t)s]) : cf32(0, 0);
        }
    };
    // Weights of the symbols j = s - w .. s + w of one parity for the value at s: a straight line fitted to them; `skip`: a symbol left out
    auto lineWeights = [&](int s, int w, int parity, int skip, double* wt) {
        double n = 0, m = 0, xx = 0;
        const int a = std::max(0, s - w), b = std::min(N - 1, s + w);
        for (int j = a; j <= b; j++) if ((j & 1) == parity && j != skip) { n++; m += j; }
        for (int j = 0; j < N; j++) wt[j] = 0;
        if (n < 1) return 0;
        m /= n;
        for (int j = a; j <= b; j++) if ((j & 1) == parity && j != skip) xx += (j - m) * (j - m);
        for (int j = a; j <= b; j++) if ((j & 1) == parity && j != skip) wt[j] = 1 / n + (xx > 0 ? (s - m) * (j - m) / xx : 0);
        return (int)n;
    };
    std::vector<cf32> hp((size_t)P + 2);       // (the filter reads 16 where it needs 14)
    double noiseVar = 1e-12, pathMid = 0, pathHalf = 256, chanPow = 0;
    double before = 0; int first = -512, tried = -512;   // the noise before the window was moved; the delay the period of 1024 samples begins with
    int reach = N;                             // symbols on each side that the average in time takes
    for (int look = 0; look < 3; look++) {
        gatherPilots();
        // the noise of one pilot: the second difference of three of the same carrier, two symbols apart (a moving channel hardly enters it)
        double e = 0, pw = 0; long ne = 0;
        for (int s = 0; s + 4 < N; s++) for (int j = 0; j < P; j++) if (pilotPar[(size_t)j] == (s & 1)) {
            const cf32 a = pv[(size_t)s * P + j], b = pv[(size_t)(s + 2) * P + j], c = pv[(size_t)(s + 4) * P + j];
            e += std::norm(a - 2.f * b + c); pw += std::norm(b); ne++;
        }
        noiseVar = std::max(1e-12, e / (6.0 * (double)std::max(1L, ne)));
        chanPow = std::max(1e-12, pw / (double)std::max(1L, ne) - noiseVar);
        // A path more than a prefix late looks like an early one, and one as early looks late. Where the window was moved for the wrong one of the two
        // it takes more of the neighbouring symbol in, not less, and that is measured as noise: the window goes back.
        if (look == 1) {
            const bool worse = tried == first ? noiseVar > 1.02 * before : noiseVar > 0.98 * before;
            if (worse) { first = tried == first ? -64 : -512; winShift = 0; refineSlot(false); removeClockDrift(); continue; }
            if (tried != first) first = tried - winShift;   // (delays count from the window)
        }
        // How far the average may reach. The pilot that is left out brings its own noise into every one of these errors, so near the threshold a channel
        // that moves tells itself apart by less than half a percent: many symbols are measured, and the least error wins without a margin.
        // The pilots of the two parities take turns along the band, so those of one symbol are packed together first.
        const size_t H = (size_t)(P + 1) / 2;
        std::vector<cf32> own((size_t)N * H, cf32(0, 0));
        for (int s = 0; s < N; s++) for (int j = s & 1; j < P; j += 2) own[(size_t)s * H + (size_t)(j / 2)] = pv[(size_t)s * P + j];
        double least = 1e300;
        std::vector<double> wt((size_t)N);
        for (int w : {53, 20, 12, 8, 5, 3}) {
            double err = 0;
            for (int s = 2; s < N - 2; s += 3) {
                lineWeights(s, w, s & 1, s, wt.data());
                std::fill(hp.begin(), hp.end(), cf32(0, 0));
                for (int u = std::max(0, s - w); u <= std::min(N - 1, s + w); u++) if (wt[(size_t)u] != 0) kernel::add(flat(&own[(size_t)u * H]), (float)wt[(size_t)u], 2 * (int)H, flat(hp.data()));
                for (size_t j = 0; j < H; j++) err += std::norm(hp[j] - own[(size_t)s * H + j]);
            }
            if (err < least) { least = err; reach = w; }
        }
        // the impulse response, in five stretches of the slot so that a moving channel does not cancel in the sum
        std::vector<double> pdp((size_t)1024, 0.0);
        std::vector<cf32> grid((size_t)kFftSize), resp((size_t)kFftSize);
        for (int part = 0; part < 5; part++) {
            std::fill(grid.begin(), grid.end(), cf32(0, 0));
            const int a = part * N / 5, b = (part + 1) * N / 5;
            for (int j = 0; j < P; j++) {
                cf32 q(0, 0); int n = 0;
                for (int s = a; s < b; s++) if (pilotPar[(size_t)j] == (s & 1)) { q += pv[(size_t)s * P + j]; n++; }
                const float win = 0.5f - 0.5f * (float)std::cos(2 * kPi * (j + 0.5) / P);
                const int f = freqOf(pilotCar[(size_t)j]);
                if (n) grid[(size_t)((f + kFftSize) % kFftSize)] = q * (win / (float)n);
            }
            st.fft.inverse(grid.data(), resp.data());
            for (int d = -512; d < 512; d++) pdp[(size_t)(d + 512)] += (double)std::norm(resp[(size_t)((d + kFftSize) % kFftSize)]);
        }
        const auto from512 = [&](int f) { std::rotate(pdp.begin(), pdp.begin() + ((f + 1536) & 1023), pdp.end()); };   // the period from -512 on -> from f on
        from512(first);
        std::vector<double> sorted(pdp);
        std::nth_element(sorted.begin(), sorted.begin() + 256, sorted.end());
        double top = 0; for (double v : pdp) top = std::max(top, v);
        const double thr = std::max(4.0 * sorted[256], top * 1e-3);
        double lo = 0, hi = 0, tot = 0; bool any = false;
        for (int d = 0; d < 1024; d++) if (pdp[(size_t)d] > thr) { if (!any) lo = d + first; hi = d + first; any = true; tot += pdp[(size_t)d]; }
        if (!any || top < 12.0 * sorted[256]) { pathMid = 0; pathHalf = 480; break; }
        pathMid = 0.5 * (lo + hi); pathHalf = std::min(500.0, 0.5 * (hi - lo) + 8);
        if (look) break;
        before = noiseVar;
        // a path of delay d is clean when it lies from 0 to the length of the prefix behind the window's end of it
        // The cost of every place from tried - prefix on: it grows by the power of the paths that are early and falls by that of the late ones.
        std::vector<double> costs((size_t)(1024 + g.ofdmCp));
        const auto fillCosts = [&] {
            double early = 0, late = 0, sumEarly = 0, sumLate = 0;
            const auto at = [&](int d) { return d >= 0 && d < 1024 && pdp[(size_t)d] > thr ? pdp[(size_t)d] : 0.0; };
            for (int d = 1; d < 1024; d++) { sumLate += at(d); late += d * at(d); }
            for (int k = 0; k < 1024 + g.ofdmCp; k++) {
                costs[(size_t)k] = early + late;
                sumEarly += at(k - g.ofdmCp); early += sumEarly;
                late -= sumLate; sumLate -= at(k + 1);
            }
        };
        const auto cost = [&](int x) { return costs[(size_t)(x - tried + g.ofdmCp)]; };
        const auto goTo = [&](int& q, double& best) {
            fillCosts();
            const int from = tried - g.ofdmCp, last = tried + 1023;
            const int at = from + (int)(std::min_element(costs.begin(), costs.end()) - costs.begin());
            best = cost(at);
            int a = at, b = at;
            while (a > from && cost(a - 1) <= best + tot * 0.3) a--;
            while (b < last && cost(b + 1) <= best + tot * 0.3) b++;
            q = b - (int)std::min(0.5 * (b - a), 32.0);
        };
        int q = 0; double best = 0;
        goTo(q, best);
        if (cost(0) <= best + tot * 0.5) {
            // nothing to gain, unless the late paths are early ones: tried when the noise is as large as the neighbouring symbol would make it
            double isi = 0;
            for (int d = 512 + 64; d < 1024; d++) if (pdp[(size_t)d] > thr) isi += pdp[(size_t)d] / tot * (1024 - (d - 512)) * 2.0 / kFftSize;
            if (isi < 0.003 || noiseVar < 0.5 * isi * chanPow) break;
            tried = -960;
            from512(tried);
            goTo(q, best);
        }
        winShift = q;
        refineSlot(false);
        removeClockDrift();
    }
    // the Wiener filter from the nearest pilots to a carrier; the arrangement repeats along the band, so few are different. It is built around the
    // middle of the delays: the pilots are turned by it before the filter, which is real then, and the carriers back afterwards.
    constexpr int kTap = 14;
    std::vector<uint16_t> filtFirst((size_t)V), filtPattern((size_t)V);
    std::vector<float> filtW, invNoise((size_t)V);
    double gain[2] = {1, 1};                   // the noise left by the average in time (the worst symbol is not far from the middle one)
    {
        std::vector<double> wt((size_t)N);
        for (int c = 0; c < 2; c++) { lineWeights(N / 2, reach, c, -1, wt.data()); gain[c] = 0; for (double v : wt) gain[c] += v * v; }
        const double ridge = std::max(1e-5, noiseVar * 0.5 * (gain[0] + gain[1]) / chanPow), width = 2.0 * pathHalf / kFftSize;
        double sinc[256];
        for (int d = 0; d < 256; d++) { const double y = kPi * d * width; sinc[d] = std::fabs(y) < 1e-9 ? 1.0 : std::sin(y) / y; }
        struct Inverse { int gap[kTap]; double m[kTap][kTap]; };   // of the correlation of 14 pilots: only their distances count
        struct Known { int rel[kTap]; double err; };
        std::vector<Inverse> inverses;
        std::vector<Known> known;
        int j = 0;
        for (int h = 1; h >= 0; h--) for (int i = h ? V / 2 : 0; i < (h ? V : V / 2); i++) {
            const int f = freqOf(i);
            while (j + kTap < P && std::abs(freqOf(pilotCar[(size_t)(j + kTap)]) - f) < std::abs(freqOf(pilotCar[(size_t)j]) - f)) j++;
            Known q;
            for (int k = 0; k < kTap; k++) q.rel[k] = freqOf(pilotCar[(size_t)(j + k)]) - f;
            size_t hit = known.size();
            for (size_t k = known.size(); k-- > 0;) if (!std::memcmp(known[k].rel, q.rel, sizeof q.rel)) { hit = k; break; }
            if (hit == known.size()) {
                int gap[kTap];
                for (int k = 0; k < kTap; k++) gap[k] = q.rel[k] - q.rel[0];
                const Inverse* inv = nullptr;
                for (const Inverse& v : inverses) if (!std::memcmp(v.gap, gap, sizeof gap)) inv = &v;
                if (!inv) {
                    Inverse v; std::memcpy(v.gap, gap, sizeof gap);
                    for (int a = 0; a < kTap; a++) for (int b = 0; b < kTap; b++) v.m[a][b] = sinc[std::abs(gap[a] - gap[b])] + (a == b ? ridge : 0);
                    for (int c = 0; c < kTap; c++) {   // in place; the matrix is positive definite, so it needs no pivots
                        const double p = 1 / v.m[c][c]; v.m[c][c] = 1;
                        for (double& x : v.m[c]) x *= p;
                        for (int a = 0; a < kTap; a++) if (a != c) { const double m = v.m[a][c]; v.m[a][c] = 0; for (int b = 0; b < kTap; b++) v.m[a][b] -= m * v.m[c][b]; }
                    }
                    inverses.push_back(v); inv = &inverses.back();
                }
                q.err = 1;
                for (int c = 0; c < 16; c++) {
                    double w = 0;
                    if (c < kTap) { for (int b = 0; b < kTap; b++) w += inv->m[c][b] * sinc[std::abs(q.rel[b])]; q.err -= w * sinc[std::abs(q.rel[c])]; }
                    filtW.push_back((float)w); filtW.push_back((float)w);
                }
                known.push_back(q);
            }
            filtFirst[(size_t)i] = (uint16_t)j; filtPattern[(size_t)i] = (uint16_t)hit;
            invNoise[(size_t)i] = (float)(1 / (noiseVar + chanPow * std::max(0.0, known[hit].err)));
        }
    }
    std::vector<cf32>& chan = st.chan;   // the channel as it stands in `symbols`: with the turn of the symbol
    chan.resize((size_t)N * (size_t)V);
    {
        // exp(j 2 pi f mid / 4096): the middle is a whole number of half samples, so one circle of 8192 points has them all
        static const std::vector<cf32> circle = [] { std::vector<cf32> c(8192); for (int k = 0; k < 8192; k++) c[(size_t)k] = cf32((float)std::cos(2 * kPi * k / 8192), (float)std::sin(2 * kPi * k / 8192)); return c; }();
        const int mid2 = (int)std::lround(2 * pathMid);
        std::vector<cf32> turnP((size_t)P), turnC((size_t)V), a((size_t)V), b((size_t)V, cf32(0, 0));
        for (int j = 0; j < P; j++) turnP[(size_t)j] = circle[(size_t)((freqOf(pilotCar[(size_t)j]) * mid2) & 8191)];
        for (int i = 0; i < V; i++) turnC[(size_t)i] = std::conj(circle[(size_t)((freqOf(i) * mid2) & 8191)]);
        std::vector<double> wt[2] = {std::vector<double>((size_t)N), std::vector<double>((size_t)N)};
        const auto row = [&](int s, cf32* o) {   // the channel of symbol s, without its turn and that of the delays
            for (int c = 0; c < 2; c++) lineWeights(s, reach, c, -1, wt[c].data());
            std::fill(hp.begin(), hp.end(), cf32(0, 0));
            for (int u = std::max(0, s - reach); u <= std::min(N - 1, s + reach); u++) kernel::add(flat(&pv[(size_t)u * (size_t)P]), (float)wt[u & 1][(size_t)u], 2 * P, flat(hp.data()));   // (zero where the pilot belongs to the other symbols)
            for (int j = 0; j < P; j++) hp[(size_t)j] = mul(hp[(size_t)j], turnP[(size_t)j]);
            kernel::filter(flat(hp.data()), filtFirst.data(), filtPattern.data(), filtW.data(), V, flat(o));
        };
        // An average over the whole slot is a straight line in time: its two ends give every symbol.
        const bool line = reach >= N - 1;
        if (line) { row(0, a.data()); row(N - 1, b.data()); for (int i = 0; i < V; i++) b[(size_t)i] -= a[(size_t)i]; }
        for (int s = 0; s < N; s++) {
            if (!line) row(s, a.data());
            const cf32 fwd = std::conj(back[(size_t)s]);
            kernel::channel(flat(a.data()), flat(b.data()), line ? (float)s / (float)(N - 1) : 0.f, flat(turnC.data()), fwd.real(), fwd.imag(), V, flat(&chan[(size_t)s * (size_t)V]));
        }
    }

    chanStage.stop();
    // the data carriers are divided by the channel; the pilots stay as they are. The noise of an equalised carrier is the receiver's noise and the
    // error of the estimate divided by the power of the channel there: a carrier in a deep fade is as unsure as it deserves.
    {
        DECT2_STAGE("cmmb.fe.equalise");
        const size_t payload = (size_t)g.payloadCarriers;
        CarrierNoise& cn = carrierNoise();
        cn.scale.resize(payload);
        std::vector<cf32> y((size_t)V);
        std::vector<float> worth((size_t)V);
        size_t p = 0;
        for (int s = 0; s < N; s++) {
            cf32* car = &symbols[(size_t)s * (size_t)V];
            kernel::equalise(flat(car), flat(&chan[(size_t)s * (size_t)V]), invNoise.data(), V, flat(y.data()), worth.data());
            const std::vector<uint16_t>& pos = dataCarriers().pos[s & 1];
            for (int i : pos) car[i] = y[(size_t)i];
            const size_t k = std::min(payload - p, pos.size());
            for (size_t i = 0; i < k; i++) cn.scale[p + i] = worth[pos[i]];
            p += k;
        }
        cn.count = p;
    }

    // ---- the transmission indication information (5.5.1, Table 6): sixteen bits, four pilots each.
    // The scattered pilots carry 1+0j, so their value is the channel: the pilots are derotated with it
    // before their sign is read. The gain is taken from the scattered pilots of the same symbol, so
    // that the phase of the channel and the phase of the offset of the symbol cancel each other.
    {
        const std::vector<int>& txInfo = txInfoPilotPositions();
        double acc[16] = {0.0};
        for (int s = 0; s < N; s++)
            for (int b = 0; b < 16; b++)
                for (int k = 0; k < 4; k++) {
                    const size_t m = (size_t)s * (size_t)V + (size_t)txInfo[(size_t)(b * 4 + k)];
                    acc[b] += (double)mul(symbols[m], std::conj(chan[m])).real();   // (the channel of this very symbol, its turn included)
                }
        for (int b = 0; b < 16; b++) pilotBits[(size_t)b] = acc[b] < 0.0 ? 1 : 0;
        // The chain reads these pilots again (slotTxInfo), against the nearest scattered pilot, which up to two carriers away already differs by most of a
        // turn under a long echo. They are handed over as they would stand beside that pilot: with the turn and the strength of the channel's
        // estimate taken off and those of the scattered pilot put on.
        const NearestScattered& near = nearestScattered();
        for (int s = 0; s < N; s++)
            for (int m : txInfo) {
                cf32& c = symbols[(size_t)s * (size_t)V + (size_t)m];
                c = mul(mul(c, std::conj(chan[(size_t)s * (size_t)V + (size_t)m])), symbols[(size_t)s * (size_t)V + (size_t)near.pos[s & 1][m]]) * (float)(1.0 / chanPow);
            }

        // The CMMB_TRACE environment variable turns on the diagnostic of the front end. For every slot
        // it prints the position of the slot, the carrier offset, the sixteen bits of the transmission
        // indication information, the coherence of the pilots, the advance of the phase over a symbol
        // and the error of the equalized carriers: the distance of every one of them to the nearest
        // point of the QPSK constellation (the spacing of the points is 1.414).
        static const bool trace1 = std::getenv("CMMB_TRACE") != nullptr;
        static const bool trace2 = std::getenv("CMMB_TRACE2") != nullptr;
        if (trace1) {
            double err = 0;
            int nerr = 0;
            for (int s = 0; s < N; s += 4) {
                const cf32* car = &symbols[(size_t)s * (size_t)V];
                for (int i = 0; i < V; i++) {
                    if (continuous[(size_t)i] || isScatteredPilot(s, i)) continue;
                    const double er = (double)std::fabs(car[i].real()) - 0.70710678118654752;
                    const double ei = (double)std::fabs(car[i].imag()) - 0.70710678118654752;
                    err += std::sqrt(er * er + ei * ei);
                    nerr++;
                }
            }
            std::fprintf(stderr, "[cmmb] slotStart=%d cfo=%.1f bits=", slotStart, cfoFinal);
            for (int b = 0; b < 16; b++) std::fprintf(stderr, "%d", pilotBits[(size_t)b]);
            std::fprintf(stderr, " pilot=%.3f adv=%+.2f err=%.4f\n", pilotScore, advanceDeg,
                         nerr ? err / (double)nerr : 0.0);
            // TEMPORARY: the error of every symbol on its own, so a symbol that demodulates wrong
            // stands out from the ones that do not
            if (trace2) {
                std::fprintf(stderr, "[cmmb]   per symbol err:");
                for (int s = 0; s < N; s++) {
                    const cf32* car = &symbols[(size_t)s * (size_t)V];
                    double e = 0;
                    int n = 0;
                    for (int i = 0; i < V; i++) {
                        if (continuous[(size_t)i] || isScatteredPilot(s, i)) continue;
                        const double er = (double)std::fabs(car[i].real()) - 0.70710678118654752;
                        const double ei = (double)std::fabs(car[i].imag()) - 0.70710678118654752;
                        e += std::sqrt(er * er + ei * ei);
                        n++;
                    }
                    std::fprintf(stderr, " %.3f", n ? e / (double)n : 0.0);
                }
                std::fprintf(stderr, "\n");
            }
        }
    }

    // ---- the buffer: the slot is done with
    // The next beacon is found a little earlier or later than the nominal slot length from this one
    // (the peak of the correlation moves by a few samples with the channel: an echo shifts it). The
    // buffer is therefore cut kSlotMargin samples short of the end of this slot, so that a beacon that
    // comes early still has its whole slot in the buffer. Cut at the end of the slot, an early beacon
    // gave a negative slot start, the search failed on it, and the slots of the stretch were thrown away.
    const size_t end = (size_t)slotStart + slotLen;
    const size_t drop = end > (size_t)kSlotMargin ? end - (size_t)kSlotMargin : 0;
    st.consume(drop, slotLen);
}

// ---------------------------------------------------------------------------------------------------
// The soft demapper of 5.4: the max-log rule. The first bit of a symbol is the least significant bit
// of its label, so the label of constellation(mod)[k] carries the bits (k >> b) & 1.
//
// The noise of the equalised carriers is not the same on every carrier: the front end measured it and
// left it with the demapper (see CarrierNoise), so the soft bits of a carrier in a deep fade are as
// unsure as that carrier deserves. Without it the demapper would use one noise variance over the whole
// band and the soft bits of the faded carriers would be far too sure of themselves.
bool hasCarrierNoise(size_t count) {
    const CarrierNoise& cn = carrierNoise();
    return count > 0 && cn.count == count && !cn.scale.empty();
}
//
// The points of 5.4 lie on a grid with the bits of the two axes apart, so the nearest point with a bit of 0 and the nearest one with a bit
// of 1 differ on one axis only and the difference of their distances is a formula of that axis. With k the unit of the grid and a = 2k*x:
//   16QAM (+-k, +-3k)   the sign bit: sign(a) * max(2|a|, 4|a| - 8k^2), the inner or outer bit: 2|a| - 8k^2
//   QPSK (+-k)          2a
//   BPSK (both axes)    2(a_I + a_Q)
// A carrier that is not a number or beyond 1e15 is worth nothing, and so is a gain beyond kGainMax: the soft bits are always finite.
namespace {

constexpr float kPowerMax = 1e30f, kGainMax = 1e22f;

inline float keep(float v, uint32_t mask) { return std::bit_cast<float>(std::bit_cast<uint32_t>(v) & mask); }
// all ones for a carrier that counts (a comparison with a NaN is false)
inline uint32_t usable(float re, float im, float gain) {
    return (0u - (uint32_t)(re * re + im * im < kPowerMax)) & (0u - (uint32_t)(gain < kGainMax));
}

DECT2_SIMD_BODY void demapBpskBody(const float* __restrict y, const float* __restrict gain, size_t count, float* __restrict o) {
    const float k4 = 4.f * constellation(Modulation::Bpsk)[0].re;
    for (size_t s = 0; s < count; s++) {
        const float re = y[2 * s], im = y[2 * s + 1];
        const uint32_t ok = usable(re, im, gain[s]);
        o[s] = k4 * (keep(re, ok) + keep(im, ok)) * keep(gain[s], ok);
    }
}
DECT2_AVX2_DISPATCH(void, demapBpsk, (const float* y, const float* gain, size_t count, float* o), (y, gain, count, o))

DECT2_SIMD_BODY void demapQpskBody(const float* __restrict y, const float* __restrict gain, size_t count, float* __restrict o) {
    const float k4 = 4.f * constellation(Modulation::Qpsk)[0].re;
    for (size_t s = 0; s < count; s++) {
        const float re = y[2 * s], im = y[2 * s + 1];
        const uint32_t ok = usable(re, im, gain[s]);
        const float g = k4 * keep(gain[s], ok);
        o[2 * s] = keep(im, ok) * g;
        o[2 * s + 1] = keep(re, ok) * g;
    }
}
DECT2_AVX2_DISPATCH(void, demapQpsk, (const float* y, const float* gain, size_t count, float* o), (y, gain, count, o))

DECT2_SIMD_BODY void demapQam16Body(const float* __restrict y, const float* __restrict gain, size_t count, float* __restrict o) {
    const float k = constellation(Modulation::Qam16)[3].re;   // the label 0011: the inner point (k, k)
    const float k4 = 4.f * k, k8 = 8.f * k * k;
    for (size_t s = 0; s < count; s++) {
        const float re = y[2 * s], im = y[2 * s + 1];
        const uint32_t ok = usable(re, im, gain[s]);
        const float g = keep(gain[s], ok);
        const float i = k4 * keep(re, ok), q = k4 * keep(im, ok);   // 2a of the two axes
        const float ai = std::fabs(i), aq = std::fabs(q);
        const float li = ai - k8, lq = aq - k8;
        const float hi = ai + (li > 0.f ? li : 0.f), hq = aq + (lq > 0.f ? lq : 0.f);
        o[4 * s] = lq * g;
        o[4 * s + 1] = li * g;
        o[4 * s + 2] = std::copysign(hq, q) * g;
        o[4 * s + 3] = std::copysign(hi, i) * g;
    }
}
DECT2_AVX2_DISPATCH(void, demapQam16, (const float* y, const float* gain, size_t count, float* o), (y, gain, count, o))

} // namespace

void demodulate(Modulation m, const cf32* symbols, size_t count, float noiseVariance, float* llr) {
    constexpr size_t kBlock = 512;
    const size_t bits = (size_t)bitsPerSymbol(m);
    const CarrierNoise& cn = carrierNoise();
    const bool perCarrier = hasCarrierNoise(count);
    float same[kBlock];
    if (!perCarrier) std::fill(same, same + kBlock, noiseVariance > 0.f ? 1.f / noiseVariance : 0.f);
    for (size_t at = 0; at < count; at += kBlock) {
        const size_t n = std::min(kBlock, count - at);
        const float* y = reinterpret_cast<const float*>(symbols + at);
        // the noise of the carrier itself, measured by the front end: the soft bits of a carrier in a
        // deep fade are as unsure as that carrier deserves
        const float* gain = perCarrier ? cn.scale.data() + at : same;
        float* o = llr + at * bits;
        switch (m) {
        case Modulation::Bpsk: demapBpsk(y, gain, n, o); break;
        case Modulation::Qpsk: demapQpsk(y, gain, n, o); break;
        default: demapQam16(y, gain, n, o); break;
        }
    }
}

} // namespace dect2::cmmb
