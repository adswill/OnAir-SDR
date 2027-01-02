// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The facts come from public descriptions of the link; what they do not give is marked ASSUMED here, and read in the other likely ways too where that is cheap.
#include "dect2/rail/rail_ptc.h"
#include "dect2/rail/rail_rs.h"
#include "dect2/common/crc.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/rrc.h"
#include "dect2/dsp/viterbi27_step.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace dect2::rail {
namespace {

using Rs = ShortRs<8, 0x11D, 0>;
constexpr uint64_t kWord = 0xF337EEB637660672ULL;
constexpr int kWordSymbols = 32, kHeadSymbols = 24, kMaxLength = 0xC0, kMaxWordErrors = 10;
constexpr double kRollOff = 0.5;   // ASSUMED: the pulse shape is not public
constexpr float kWordLike = 0.62f;
constexpr size_t kBlock = 256;
inline int wordBit(int k) { return (int)(kWord >> (63 - k) & 1); }
// the step of a symbol in eighths of a turn: first bit the sign (1: back), second the size (1: three eighths)
inline int stepOf(int first, int second) { return (second ? 3 : 1) * (first ? -1 : 1); }
cf32 eighth(int k) {
    constexpr float h = 0.70710678f;
    constexpr float c[8] = {1, h, 0, -h, -1, -h, 0, h};
    return {c[k & 7], c[(k + 6) & 7]};
}

} // namespace

const char* ptcTypeName(int type) {
    switch (type) {
    case 0x01: return "slot request";
    case 0x02: return "base beacon";
    case 0x03: return "acknowledgement";
    case 0x04: return "acquisition";
    case 0x05: return "base control";
    case 0x06: return "time";
    case 0x31: case 0x33: return "wayside status";
    case 0x34: return "status response";
    case 0x70: return "unicast";
    default: return "unknown";
    }
}

// Tail-biting, 24 bits: every starting state is tried, the path has to end where it began
bool ptcHeader(const int* soft, int& length, int& type) {
    const vit27::Signs& sg = vit27::signs();
    int best = -30000;
    uint32_t word = 0;
    for (int from = 0; from < 64; from++) {
        alignas(16) int16_t m[64], dec[24][vit27::kDecisions];
        std::fill(m, m + 64, (int16_t)-15000);
        m[from] = 0;
        for (int k = 0; k < 24; k++) vit27::step(sg, m, dec[k], soft[2 * k + 1], soft[2 * k]);
        if (m[from] <= best) continue;
        best = m[from];
        word = 0;
        for (int k = 23, s = from; k >= 0; k--) { word |= (uint32_t)(s & 1) << (23 - k); s = vit27::previous(dec[k], s); }
    }
    uint32_t rem = word;
    for (int b = 23; b >= 3; b--) if (rem >> b & 1) rem ^= 0xBu << (b - 3);
    length = (int)(word >> 15);
    type = (int)(word >> 3 & 255);
    return rem == 0 && (word >> 11 & 15) == 1 && length >= 3 && length <= kMaxLength;
}

int ptcAirBytes(int length) { return length + 4 * (length / 12 + 1); }

int ptcData(const std::vector<uint8_t>& air, int length, std::vector<uint8_t>& data, int& layout) {
    // ASSUMED, each with its alternative: a length that is a multiple of 12 ends in a block without data (or has none); the short last block
    // drops out of the interleaver when it is used up (or the check bytes of all blocks come together at the end); bytes are sent high bit first
    for (layout = 0; layout < 8; layout++) {
        if ((layout & 1) && length % 12) continue;
        const int blocks = length / 12 + ((layout & 1) ? 0 : 1), last = length - 12 * (blocks - 1);
        if (blocks < 1 || (int)air.size() < length + 4 * blocks) continue;
        uint8_t code[17][16];
        size_t at = 0;
        const auto next = [&] {
            uint8_t v = air[at++];
            if (layout & 4) { uint8_t t = 0; for (int i = 0; i < 8; i++) t = (uint8_t)(t | (v >> i & 1) << (7 - i)); v = t; }
            return v;
        };
        const auto size = [&](int b) { return b == blocks - 1 ? last : 12; };
        if (!(layout & 2)) { for (int i = 0; i < 16; i++) for (int b = 0; b < blocks; b++) if (i < size(b) + 4) code[b][i] = next(); }
        else {
            for (int i = 0; i < 12; i++) for (int b = 0; b < blocks; b++) if (i < size(b)) code[b][i] = next();
            for (int i = 0; i < 4; i++) for (int b = 0; b < blocks; b++) code[b][size(b) + i] = next();
        }
        int fixed = 0;
        data.clear();
        for (int b = 0; b < blocks && fixed >= 0; b++) {
            const int f = Rs::correct(code[b], size(b) + 4);
            fixed = f < 0 ? -1 : fixed + f;
            data.insert(data.end(), code[b], code[b] + size(b));
        }
        const size_t n = data.size() - 2;
        if (fixed >= 0 && crc::lsbBytes<0xA001>(data.data(), n, 0) == (uint32_t)(data[n] | data[n + 1] << 8)) return fixed;
    }
    layout = 0;
    data.clear();
    return -1;
}

void ptcParse(const std::vector<uint8_t>& data, PtcPacket& p) {
    const bool signedOne = p.type > 5 && p.type != 0x70 && data.size() >= 4;
    const size_t n = data.size() - (signedOne ? 4 : 0);
    p.payload.assign(data.begin(), data.begin() + (std::ptrdiff_t)n);
    p.trailer.assign(data.begin() + (std::ptrdiff_t)n, data.end());
    const std::vector<uint8_t>& d = p.payload;
    const auto id24 = [&](size_t at) { return (int64_t)(d[at] << 16 | d[at + 1] << 8 | d[at + 2]); };
    // ASSUMED: the fields lie from the first byte on in the order in which they are described, high byte first
    if ((p.type == 0x02 || p.type == 0x05) && n >= 4) {
        p.radio = id24(0);
        if (p.type == 0x05) p.sequence = d[3];
    } else if (p.type == 0x70 && n >= 8) {
        p.radio = id24(0); p.toRadio = id24(3); p.sequence = d[7];
    } else if ((p.type == 0x31 || p.type == 0x33 || p.type == 0x34) && n >= 8) {
        uint64_t unit = 0;
        for (size_t i = 0; i < 5; i++) unit = unit << 8 | d[i];
        if (unit >= 1000000000000ULL) return;
        char s[32];
        std::snprintf(s, sizeof s, "7.%03d.%03d.%06d", (int)(unit / 1000000000), (int)(unit / 1000000 % 1000), (int)(unit % 1000000));   // ASSUMED: 3 + 3 + 6 digits
        p.wayside = s;
        p.railroad = (int)(unit / 1000000000);
        const uint32_t h = (uint32_t)id24(5);
        p.stayingOn = (int)(h >> 23); p.messageType = (int)(h >> 17 & 63); p.version = (int)(h >> 12 & 31);
        p.time16 = (int)(h >> 8 & 15); p.sequence = (int)(h & 255);
        p.status.assign(d.begin() + 8, d.end());
    }
}

void PtcDecoder::configure(double rate, double residualHz) {
    rate_ = rate; residual_ = residualHz;
    for (size_t i = 0; i < 2; i++) {
        Path& p = path_[i];
        p.baud = i ? 16000 : 8000;
        p.sps = rate / p.baud;
        p.lag = (int)std::lround(p.sps);
        for (int k = 1; k < kWordSymbols; k++) p.at[(size_t)(k - 1)] = (int)std::lround(k * p.sps);
        const double sps = p.sps;
        p.pulse.design(2 * (int)std::ceil(2 * sps), [sps](double t) { return std::fabs(t) > 4 * sps ? 0.0 : dsp::rrc(t / sps, kRollOff); });
    }
    std::vector<PtcPacket> none;
    gap(none);
}

void PtcDecoder::gap(std::vector<PtcPacket>& out) {
    for (Path& p : path_) {
        if (p.headed) {   // the burst stopped before its end
            bad++;
            p.packet.cut = true;
            out.push_back(p.packet);
        }
        p.headed = p.held = false;
        p.scan = p.need = 0;
        p.re.clear(); p.im.clear(); p.mag.clear();
        p.past.assign((size_t)p.lag, cf32(0, 0));
    }
    buf_.clear();
    started_ = false;
}

void PtcDecoder::feed(const cf32* wide, const cf32* narrow, size_t n, int64_t at, std::vector<PtcPacket>& out) {
    if (!started_) { base_ = at; started_ = true; }
    buf_.insert(buf_.end(), wide, wide + n);
    for (Path& p : path_) {
        const cf32* x = p.baud == 8000 ? narrow : wide;
        const size_t lag = (size_t)p.lag;
        for (size_t i = 0; i < n; i++) {
            const cf32 d = x[i] * std::conj(i < lag ? p.past[i] : x[i - lag]);
            p.re.push_back(d.real()); p.im.push_back(d.imag()); p.mag.push_back(std::sqrt(std::norm(d)));
        }
        std::copy(x + n - lag, x + n, p.past.begin());   // a piece is longer than a symbol
    }
    for (bool more = true; more;) {
        more = false;
        for (Path& p : path_) more = (p.held ? burst(p, out) : hunt(p)) || more;
    }
    size_t used = std::min(path_[0].held ? (size_t)path_[0].start : path_[0].scan, path_[1].held ? (size_t)path_[1].start : path_[1].scan);
    const size_t margin = (size_t)path_[0].pulse.len + 4 * (size_t)path_[0].lag;
    if (used < margin + 2048) return;
    used -= margin;
    const auto cut = [&](auto& v) { v.erase(v.begin(), v.begin() + (std::ptrdiff_t)used); };
    cut(buf_);
    base_ += (int64_t)used;
    for (Path& p : path_) { cut(p.re); cut(p.im); cut(p.mag); p.scan -= std::min(p.scan, used); p.need -= std::min(p.need, used); p.start -= (double)used; }
}

// The unique word by its phase steps: no carrier is needed, and the angle of the sum is the frequency error
bool PtcDecoder::hunt(Path& p) {
    const size_t tail = (size_t)p.at.back() + 1;
    if (p.re.size() < p.scan + tail) return false;
    const size_t n = std::min(kBlock, p.re.size() - p.scan - tail + 1);
    float ar[kBlock] = {}, ai[kBlock] = {}, br[kBlock] = {}, bi[kBlock] = {}, m[kBlock] = {};
    for (int k = 1; k < kWordSymbols; k++) {
        const size_t o = p.scan + (size_t)p.at[(size_t)(k - 1)];
        const float *re = &p.re[o], *im = &p.im[o], *mag = &p.mag[o];
        const float c = wordBit(2 * k + 1) ? -1.f : 1.f, s = wordBit(2 * k) ? -1.f : 1.f;   // the signs of the step's two parts
        for (size_t i = 0; i < n; i++) { ar[i] += c * re[i]; ai[i] += c * im[i]; br[i] += s * re[i]; bi[i] += s * im[i]; m[i] += mag[i]; }
    }
    const auto sum = [&](size_t i, bool inverted) { return inverted ? cf32(ar[i] - bi[i], ai[i] + br[i]) : cf32(ar[i] + bi[i], ai[i] - br[i]); };
    const auto like = [&](size_t i) { return std::max(std::norm(sum(i, false)), std::norm(sum(i, true))) / (2 * m[i] * m[i] + 1e-30f); };
    size_t i = 0;
    while (i < n && like(i) < kWordLike * kWordLike) i++;
    if (i == n) { p.scan += n; return true; }
    const size_t reach = (size_t)(0.6 * p.sps) + 1;
    if (i + reach + 1 > n) { p.scan += i; return i > 0; }
    size_t best = i;
    for (size_t k = i; k < n && k <= best + reach; k++) if (like(k) > like(best)) best = k;
    p.inverted = std::norm(sum(best, true)) > std::norm(sum(best, false));
    p.cfo = std::arg(sum(best, p.inverted)) * rate_ / (2 * math::kPi * p.lag);
    p.start = (double)(p.scan + best);
    p.scan += best + reach;
    p.need = (size_t)(p.start + (kWordSymbols + kHeadSymbols + 1) * p.sps) + (size_t)p.pulse.half + 2;
    p.held = true; p.headed = false;
    return true;
}

// count symbols from the unique word on, with the carrier followed. turn: what is left of the frequency error, radians a symbol
void PtcDecoder::symbols(const Path& p, int count, std::vector<uint8_t>& bits, std::vector<int>* soft, int& errors, double& turn) {
    const double lead = p.pulse.half + p.sps;
    const int64_t first = (int64_t)std::floor(p.start - lead);
    const size_t n = (size_t)(lead * 2 + count * p.sps) + 4;
    work_.assign(n, cf32(0, 0));
    const int64_t skip = std::max<int64_t>(0, -first), from = first + skip;
    if (from < (int64_t)buf_.size()) std::copy_n(buf_.begin() + from, std::min(n - (size_t)skip, buf_.size() - (size_t)from), work_.begin() + skip);
    double phase = 0;
    dsp::mixBlock(work_.data(), n, work_.data(), phase, -2 * math::kPi * p.cfo / rate_);
    const auto strobe = [&](double t) { float re, im; p.pulse.at(work_.data(), std::llround((t - (double)first) * 128), re, im); return cf32(re, im); };
    const auto step = [&](int k) { return stepOf(wordBit(2 * k) ^ (p.inverted ? 1 : 0), wordBit(2 * k + 1)); };
    // the best instant, with the word known
    double power[5] = {};
    cf32 half[2], keep[5][2];
    for (int o = 0; o < 5; o++) {
        keep[o][0] = keep[o][1] = {0, 0};
        for (int k = 0, a = 0; k < kWordSymbols; k++) {
            if (k) a += step(k);
            keep[o][k / 16] += strobe(p.start + (k + (o - 2) * 0.125) * p.sps) * std::conj(eighth(a & 7));
        }
        power[o] = std::abs(keep[o][0]) + std::abs(keep[o][1]);
    }
    const int top = (int)(std::max_element(power, power + 5) - power);
    half[0] = keep[top][0]; half[1] = keep[top][1];
    double t = (top - 2) * 0.125;
    if (top > 0 && top < 4) { const double q = power[top - 1] - 2 * power[top] + power[top + 1]; if (q < 0) t += std::clamp(0.0625 * (power[top - 1] - power[top + 1]) / q, -0.0625, 0.0625); }
    t = p.start + t * p.sps;
    turn = std::arg(half[1] * std::conj(half[0])) / 16;
    const float size = (float)(power[top] / kWordSymbols) + 1e-20f;
    const double at0 = std::arg(half[0]) - 7.5 * turn;
    cf32 ref((float)std::cos(at0), (float)std::sin(at0)), walk((float)std::cos(turn), (float)std::sin(turn));
    const auto nudge = [](cf32 v, float e) { v *= cf32(1, e); return v * (1.5f - 0.5f * std::norm(v)); };
    bits.clear();
    errors = 0;
    for (int k = 0, a = 0; k < count; k++) {
        const cf32 z = strobe(t + k * p.sps) * std::conj(ref), u = z * std::conj(eighth(a & 7));
        int b0 = u.imag() < 0, b1 = u.real() < 0, s = stepOf(b0, b1);
        if (k && k < kWordSymbols) { errors += (s < 0) != (step(k) < 0); errors += (s * s > 1) != (step(k) * step(k) > 1); s = step(k); }
        if (k) a += s;
        if (p.inverted) b0 ^= 1;
        if (k >= kWordSymbols) { bits.push_back((uint8_t)b0); bits.push_back((uint8_t)b1); }
        if (soft && k >= kWordSymbols) for (float v : {p.inverted ? u.imag() : -u.imag(), -u.real()}) soft->push_back((int)std::clamp(v / size * 48, -100.f, 100.f));
        const float e = std::clamp((z * std::conj(eighth(a & 7))).imag() / size, -1.f, 1.f);
        ref = nudge(ref, 0.12f * e) * walk;
        walk = nudge(walk, 0.004f * e);
    }
}

bool PtcDecoder::burst(Path& p, std::vector<PtcPacket>& out) {
    if (buf_.size() < p.need) return false;
    std::vector<uint8_t> bits;
    int errors = 0;
    double turn = 0;
    if (!p.headed) {
        std::vector<int> soft;
        symbols(p, kWordSymbols + kHeadSymbols, bits, &soft, errors, turn);
        int length = 0, type = 0;
        if (errors > kMaxWordErrors) { p.held = false; return true; }
        if (!ptcHeader(soft.data(), length, type)) { p.held = false; bad++; return true; }
        syncs++;
        p.headed = true;
        p.packet = PtcPacket();
        p.packet.timeSec = ((double)base_ + p.start) / rate_;
        p.packet.cfoHz = p.cfo + turn * p.baud / (2 * math::kPi) + residual_;
        p.packet.symbolRate = p.baud;
        p.packet.inverted = p.inverted;
        p.packet.length = length; p.packet.type = type;
        p.need = (size_t)(p.start + (kWordSymbols + kHeadSymbols + 4 * ptcAirBytes(length) + 1) * p.sps) + (size_t)p.pulse.half + 2;
        return true;
    }
    const int bytes = ptcAirBytes(p.packet.length), count = kWordSymbols + kHeadSymbols + 4 * bytes;
    symbols(p, count, bits, nullptr, errors, turn);
    std::vector<uint8_t> air((size_t)bytes, 0), data;
    for (size_t i = 0; i < (size_t)bytes * 8; i++) air[i / 8] = (uint8_t)(air[i / 8] << 1 | bits[2 * kHeadSymbols + i]);
    const int fixed = ptcData(air, p.packet.length, data, p.packet.layout);
    p.held = p.headed = false;
    p.scan = std::max(p.scan, (size_t)(p.start + (count - 0.5) * p.sps));
    if (fixed < 0) bad++;
    else {
        good++;
        p.packet.crcOk = true;
        p.packet.corrected = fixed;
        data.resize(data.size() - 2);
        ptcParse(data, p.packet);
    }
    out.push_back(p.packet);
    return true;
}

} // namespace dect2::rail
