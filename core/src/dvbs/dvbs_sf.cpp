// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-S2X super-frames, ETSI EN 302 307-2 annex E: sequences (E.2.2, E.2.3, E.3.1.1), two-way scrambling (E.2.4) and the receiver step that finds the super-frame
// grid in the timing-recovered symbols and takes SOSF, SFFI and SF-pilots out (formats 0 and 1; anything else is passed on unchanged).
#include "dvbs_sf.h"
#include "dect2/common/mathconst.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace dvbs {

namespace {
const cf32 kDiagonal(0.70710678f, 0.70710678f);
constexpr uint32_t kM = (1u << 20) - 1;
constexpr int kSearchFft = 1024, kFineFft = 2048, kDiffLen = kSosfLen - 1;
constexpr int kSearchStep = kSearchFft - kDiffLen + 1;
constexpr int kPilotFields = 16;                                                       // fields examined to tell whether SF-pilots are on
constexpr int kReadLen = kSfPilotAfter + (kPilotFields - 1) * kSfPilotPeriod + kSfPilotLen;
constexpr int kSlip = 8;
constexpr uint64_t kFirstSearch = 2 * (uint64_t)kSfl + 65536;                          // before a carrier is reported as having no super-frames
constexpr uint64_t kRetrySearch = (uint64_t)kSfl + kReadLen;                           // then one super-frame's worth is searched again
constexpr uint64_t kRest = 4 * (uint64_t)kSfl;                                         // after this many symbols passed straight through

float parity(unsigned v) {
    int p = 0;
    for (; v; v &= v - 1) p ^= 1;
    return p ? -1.f : 1.f;
}

struct MSequences {
    std::vector<uint8_t> x, y;
    MSequences() : x(kM), y(kM) {
        for (uint32_t i = 0; i < 20; i++) { x[i] = i == 0; y[i] = 1; }
        for (uint32_t i = 0; i + 20 < kM; i++) {
            x[i + 20] = x[i + 3] ^ x[i];
            y[i + 20] = y[i + 17] ^ y[i + 11] ^ y[i + 2] ^ y[i];
        }
    }
};
}

const char* sfFormatName(int format) {
    static const char* names[8] = {"DVB-S2X", "DVB-S2 legacy", "bundled PLFRAMEs, 64800", "bundled PLFRAMEs, 16200", "flexible, VL-SNR PLH tracking",
                                   "periodic beam hopping", "traffic driven beam hopping", "simplified beam hopping"};
    return format >= 0 && format < 8 ? names[format] : "reserved";
}

// row i of H256, then columns 1 to 14 of row i mod 16 of H16
std::vector<float> sfSosfSequence(int i) {
    std::vector<float> h(kSosfLen);
    for (int k = 0; k < 256; k++) h[(size_t)k] = parity((unsigned)(i & k));
    for (int k = 0; k < 14; k++) h[(size_t)(256 + k)] = parity((unsigned)((i & 15) & (k + 1)));
    return h;
}

// row i of H32, then row i mod 4 of H4
std::vector<float> sfPilotSequence(int i) {
    std::vector<float> h(kSfPilotLen);
    for (int k = 0; k < 32; k++) h[(size_t)k] = parity((unsigned)(i & k));
    for (int k = 0; k < 4; k++) h[(size_t)(32 + k)] = parity((unsigned)((i & 3) & k));
    return h;
}

// the (15,4) simplex code: column j of the generator matrix is the number j+1
void sfCodeword(int format, bool out[15]) {
    for (int j = 0; j < 15; j++) out[j] = parity((unsigned)(format & (j + 1))) < 0;
}

int sfDecodeSffi(const float soft[15], float& match) {
    float total = 0, best = -1e30f;
    int format = 0;
    for (int j = 0; j < 15; j++) total += std::fabs(soft[j]);
    for (int f = 0; f < 16; f++) {
        bool c[15];
        sfCodeword(f, c);
        float s = 0;
        for (int j = 0; j < 15; j++) s += c[j] ? -soft[j] : soft[j];
        if (s > best) { best = s; format = f; }
    }
    match = total > 0 ? best / total : 0.f;
    return format;
}

static std::vector<uint8_t> sfQuarters(uint32_t n) {
    static const MSequences m;
    std::vector<uint8_t> q(kSfl);
    auto z = [&](uint32_t i) { return (uint8_t)(m.x[(i + n) % kM] ^ m.y[i]); };
    for (uint32_t i = 0; i < (uint32_t)kSfl; i++) q[i] = (uint8_t)(2 * z((i + 524288u) % kM) + z(i));
    return q;
}

SfScrambler::SfScrambler(uint32_t n) {
    static const std::vector<uint8_t> zero = sfQuarters(0);   // the one every receiver starts with, twice
    if (n == 0) quarter = zero; else quarter = sfQuarters(n);
}

cf32 SfScrambler::factor(size_t i) const {
    static const cf32 t[4] = {cf32(1, 0), cf32(0, 1), cf32(-1, 0), cf32(0, -1)};
    return t[quarter[i]];
}

SfPart sfPart(size_t k, bool pilots) {
    if (k < (size_t)kSosfLen) return SfPart::Sosf;
    if (k < (size_t)kSfHead) return SfPart::Sffi;
    if (pilots && k < (size_t)kSfl && k % kSfPilotPeriod >= (size_t)kSfPilotAfter) return SfPart::Pilot;
    return SfPart::Payload;
}

std::vector<cf32> sfSosfSymbols(int seq, const SfScrambler& reference) {
    const auto h = sfSosfSequence(seq);
    std::vector<cf32> s(kSosfLen);
    for (size_t k = 0; k < s.size(); k++) s[k] = h[k] * kDiagonal * reference.factor(k);
    return s;
}

std::vector<cf32> sfSffiSymbols(int format, const SfScrambler& payload) {
    bool c[15];
    sfCodeword(format, c);
    std::vector<cf32> s(kSffiLen);
    for (size_t k = 0; k < s.size(); k++) s[k] = (c[k / 30] ? -1.f : 1.f) * kDiagonal * payload.factor((size_t)kSosfLen + k);
    return s;
}

std::vector<cf32> sfPilotSymbols(int seq, const SfScrambler& reference, size_t at) {
    const auto h = sfPilotSequence(seq);
    std::vector<cf32> s(kSfPilotLen);
    for (size_t k = 0; k < s.size(); k++) s[k] = h[k] * kDiagonal * reference.factor(at + k);
    return s;
}

SfStripper::SfStripper() : reference_(0), payload_(0), fft_(std::make_unique<Fft>(kSearchFft)) {
    limit_ = kFirstSearch;
    sosf_ = sfSosfSymbols(0, reference_);
    pilot_ = sfPilotSequence(0);
    // the search correlates symbol-to-symbol phase steps, which a carrier offset only turns as a whole
    sosfDiff_.resize(kDiffLen);
    for (int k = 0; k < kDiffLen; k++) sosfDiff_[(size_t)k] = sosf_[(size_t)k + 1] * std::conj(sosf_[(size_t)k]);
    kernel_.assign(kSearchFft, cf32(0, 0));
    std::copy(sosfDiff_.begin(), sosfDiff_.end(), kernel_.begin());
    fft_->forward(kernel_.data());
    for (auto& v : kernel_) v = std::conj(v);
}

void SfStripper::reset() {
    buf_.clear();
    base_ = scan_ = budget_ = rest_ = start_ = 0;
    limit_ = kFirstSearch;
    haveStart_ = false;
    misses_ = 0;
    w_ = corr_ = 0;
    view_ = SfView();
}

void SfStripper::release(uint64_t upto, std::vector<cf32>& out) {
    if (upto <= base_) return;
    const size_t n = std::min<size_t>((size_t)(upto - base_), buf_.size());
    const cf32 turn = std::polar(1.0f, (float)corr_);
    if (corr_ == 0) out.insert(out.end(), buf_.begin(), buf_.begin() + (std::ptrdiff_t)n);
    else for (size_t k = 0; k < n; k++) out.push_back(buf_[k] * turn);
    buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)n);
    base_ += n;
}

// releases up to limit, without the symbols that belong to the super-frame itself. The carrier is not recovered yet at this point, so what follows a removed symbol
// is turned back by one symbol's worth of the carrier offset (the sum is in corr_): the receiver sees no phase step where symbols were taken out
bool SfStripper::releaseLocked(uint64_t limit, std::vector<cf32>& out) {
    limit = std::min<uint64_t>(limit, base_ + buf_.size());
    if (limit <= base_) return false;
    if (!view_.carriesPlframes()) { release(limit, out); return true; }
    cf32 turn = std::polar(1.0f, (float)corr_);
    for (uint64_t n = base_; n < limit; n++) {
        if (n < start_ || sfPart((size_t)(n - start_), view_.pilots) == SfPart::Payload) {
            out.push_back(corr_ == 0 ? at(n) : at(n) * turn);
        } else {
            corr_ = std::remainder(corr_ - w_, 6.283185307179586);
            turn = std::polar(1.0f, (float)corr_);
        }
    }
    buf_.erase(buf_.begin(), buf_.begin() + (std::ptrdiff_t)(limit - base_));
    base_ = limit;
    return true;
}

// coherent correlation with the SOSF at p, the best over all carrier offsets
float SfStripper::sosfMatch(uint64_t p) const {
    Fft fine(kFineFft);
    std::vector<cf32> z(kFineFft, cf32(0, 0));
    float norm = 0;
    for (int k = 0; k < kSosfLen; k++) {
        z[(size_t)k] = at(p + (uint64_t)k) * std::conj(sosf_[(size_t)k]);
        norm += math::mag(z[(size_t)k]);
    }
    fine.forward(z.data());
    float best = 0;
    for (const cf32& v : z) best = std::max(best, std::norm(v));
    return norm > 0 ? std::sqrt(best) / norm : 0.f;
}

// reads the header of the super-frame starting at p: carrier offset and phase from the SOSF, then the format and the presence of SF-pilots
void SfStripper::readSuperframe(uint64_t p) {
    Fft fine(kFineFft);
    std::vector<cf32> z(kFineFft, cf32(0, 0));
    for (int k = 0; k < kSosfLen; k++) z[(size_t)k] = at(p + (uint64_t)k) * std::conj(sosf_[(size_t)k]);
    fine.forward(z.data());
    int peak = 0;
    for (int k = 1; k < kFineFft; k++)
        if (std::norm(z[(size_t)k]) > std::norm(z[(size_t)peak])) peak = k;
    const double a = math::mag(z[(size_t)((peak + kFineFft - 1) % kFineFft)]), b = math::mag(z[(size_t)peak]), c = math::mag(z[(size_t)((peak + 1) % kFineFft)]);
    const double d = a - 2 * b + c;
    const double bin = peak + (d < 0 ? 0.5 * (a - c) / d : 0.0);
    w_ = 6.283185307179586 * (bin > kFineFft / 2 ? bin - kFineFft : bin) / kFineFft;
    auto turn = [&](int k) { return std::polar(1.0f, (float)(-w_ * k)); };
    cf32 head(0, 0);
    for (int k = 0; k < kSosfLen; k++) head += at(p + (uint64_t)k) * std::conj(sosf_[(size_t)k]) * turn(k);
    const cf32 phase = math::mag(head) > 0 ? std::conj(head) / math::mag(head) : cf32(1, 0);

    float soft[15] = {};
    for (int k = 0; k < kSffiLen; k++) {
        const int at_ = kSosfLen + k;
        soft[k / 30] += (at(p + (uint64_t)at_) * std::conj(kDiagonal * payload_.factor((size_t)at_)) * turn(at_) * phase).real();
    }
    view_.format = sfDecodeSffi(soft, view_.sffiMatch);

    float sum = 0;
    for (int f = 0; f < kPilotFields; f++) {
        const int first = kSfPilotAfter + f * kSfPilotPeriod;
        cf32 acc(0, 0);
        float norm = 0;
        for (int k = 0; k < kSfPilotLen; k++) {
            const cf32 v = at(p + (uint64_t)(first + k));
            acc += v * std::conj(pilot_[(size_t)k] * kDiagonal * reference_.factor((size_t)(first + k))) * turn(k);
            norm += math::mag(v);
        }
        if (norm > 0) sum += math::mag(acc) / norm;
    }
    view_.pilots = sum / kPilotFields > 0.45f;
    view_.superframes++;
    start_ = p;
    haveStart_ = true;
}

bool SfStripper::nextSuperframe(uint64_t due, uint64_t& at_) {
    float best = 0;
    for (int off = -kSlip; off <= kSlip; off++) {
        const uint64_t p = due + (uint64_t)(int64_t)off;
        const float m = sosfMatch(p);
        if (m > best) { best = m; at_ = p; }
    }
    view_.sosfMatch = best;
    return best > 0.35f;
}

// looks for a SOSF from scan_ on; true when one was found and its header read
bool SfStripper::search() {
    while (heldFrom(scan_) > (size_t)kSearchFft) {
        work_.resize(kSearchFft);
        float mag[kSearchFft - 1];
        for (int k = 0; k < kSearchFft; k++) work_[(size_t)k] = at(scan_ + (uint64_t)k + 1) * std::conj(at(scan_ + (uint64_t)k));
        for (int k = 0; k < kSearchFft - 1; k++) mag[k] = math::mag(work_[(size_t)k]);
        fft_->forward(work_.data());
        for (int k = 0; k < kSearchFft; k++) work_[(size_t)k] *= kernel_[(size_t)k];
        fft_->inverse(work_.data());
        float norm = 0;
        for (int k = 0; k < kDiffLen; k++) norm += mag[k];
        for (int i = 0; i < kSearchStep; i++) {
            if (norm > 0 && math::mag(work_[(size_t)i]) / (float)kSearchFft > 0.27f * norm) {
                const uint64_t p = scan_ + (uint64_t)i;
                const float m = sosfMatch(p);
                if (m > 0.4f) {
                    // the header is read once enough of the super-frame is here; until then everything from p on is held
                    if (heldFrom(p) < (size_t)kReadLen) { scan_ = p; return false; }
                    view_.sosfMatch = m;
                    readSuperframe(p);
                    return true;
                }
            }
            if (i + kDiffLen < kSearchFft - 1) norm += mag[i + kDiffLen] - mag[i];
        }
        scan_ += kSearchStep;
        budget_ += kSearchStep;
    }
    return false;
}

void SfStripper::push(const cf32* in, size_t n, std::vector<cf32>& out) {
    if (rest_ > 0) {
        const size_t k = (size_t)std::min<uint64_t>(rest_, n);
        out.insert(out.end(), in, in + k);
        base_ += k;
        rest_ -= k;
        if (rest_ > 0) return;
        scan_ = base_;
        budget_ = 0;
        in += k;
        n -= k;
    }
    buf_.insert(buf_.end(), in, in + n);
    for (;;) {
        if (!view_.locked) {
            const bool found = search();
            if (found) {
                release(start_, out);
                view_.locked = true;
                view_.searching = false;
                view_.noneFound = false;
                misses_ = 0;
                continue;
            }
            if (budget_ >= limit_) {
                view_.noneFound = true;
                view_.searching = false;
                release(base_ + buf_.size(), out);
                buf_.shrink_to_fit();
                rest_ = kRest;
                limit_ = kRetrySearch;
            } else {
                release(scan_, out);
            }
            return;
        }
        const uint64_t due = start_ + (uint64_t)kSfl;
        if (heldFrom(due) < (size_t)(kSlip + kReadLen)) {
            releaseLocked(due - kSlip, out);
            return;
        }
        releaseLocked(due - kSlip, out);
        uint64_t next = due;
        if (nextSuperframe(due, next)) {
            releaseLocked(next, out);
            if (next != due) view_.slips++;
            readSuperframe(next);
            misses_ = 0;
        } else if (++misses_ < 3) {
            releaseLocked(due, out);   // carry the grid over a header that cannot be read
            start_ = due;
        } else {
            view_.locked = false;
            view_.searching = true;
            view_.losses++;
            haveStart_ = false;
            scan_ = base_;
            budget_ = 0;
            limit_ = kFirstSearch;
        }
    }
}

}
}
