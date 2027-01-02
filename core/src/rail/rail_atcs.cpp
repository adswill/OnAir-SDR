// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The facts come from a secondary description of the system; what it does not give is marked ASSUMED here.
#include "dect2/rail/rail_atcs.h"
#include "dect2/rail/rail_rs.h"
#include "dect2/common/crc.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/fast_phase.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace dect2::rail {
namespace {

using Rs = ShortRs<5, 0x25, 14>;
constexpr uint8_t kOffset[16] = {0x1C, 0x12, 0x13, 0x0E, 0x1F, 0x06, 0x16, 0x1C, 0x16, 0x1C, 0x16, 0x1C, 0x01, 0x06, 0x1C, 0x0C};
constexpr uint64_t kSync = 0x07092A446FULL;
constexpr int kSyncBits = 40, kBlockBits = 85, kMaxSyncErrors = 5;
constexpr int kSyncOnes = std::popcount(kSync);
constexpr float kSyncLike = 0.72f;      // correlation with the sync word
// ASSUMED: the deviation is not published, so it is measured on the sync word and only has to be one that fits the channel
constexpr double kMinDev = 400, kMaxDev = 5000;
constexpr size_t kBlock = 256;
inline int syncBit(int k) { return (int)(kSync >> (kSyncBits - 1 - k) & 1); }

std::string dotted(const std::string& d, std::initializer_list<int> parts) {
    std::string s;
    size_t at = 0;
    for (int n : parts) { if (at) s += '.'; s += d.substr(at, (size_t)n); at += (size_t)n; }
    return s;
}
int num(const std::string& d, size_t at, size_t n) { int v = 0; for (size_t i = at; i < at + n; i++) v = v * 10 + d[i] - '0'; return v; }

// digits packed high half first, a 0 sent as A. ASSUMED: source follows destination without a gap, an odd end is filled up to the octet
bool digits(const uint8_t* p, size_t n, int first, int count, std::string& out) {
    out.clear();
    for (int i = first; i < first + count; i++) {
        if ((size_t)i / 2 >= n) return false;
        const int v = i & 1 ? p[i / 2] & 15 : p[i / 2] >> 4;
        if (v < 1 || v > 10) return false;
        out += (char)('0' + v % 10);
    }
    return true;
}

// The published layouts of the code-line data; one holds only when its lengths agree with the message
AtcsCodeLine codeLine(const uint8_t* d, size_t n) {
    AtcsCodeLine c;
    const auto take = [&](char layout, size_t head, int count, int last) {
        if (c.valid || count < 1 || n != head + (size_t)count || last < 0 || last > 8) return;
        c.valid = true; c.layout = layout;
        c.bitCount = (count - 1) * 8 + (last ? last : 8);
        c.bytes.assign(d + head, d + n);
    };
    if (n >= 2) take('a', 2, d[0], d[1]);
    if (n >= 3) { take('b', 3, d[1], d[2]); take('c', 3, d[0] | d[1] << 8, d[2]); }
    for (size_t lead : {size_t(5), size_t(6)}) if (n >= lead + 4) {   // after a time of five octets, on controls also an address
        const int count = d[lead] | d[lead + 1] << 8, b = d[lead + 2] | d[lead + 3] << 8;
        take('d', lead + 4, count, b > 8 * (count - 1) && b <= 8 * count ? b - 8 * (count - 1) : b);   // ASSUMED: all bits, or those of the last octet
    }
    return c;
}

} // namespace

std::string AtcsPacket::labelText() const {
    if (label < 0) return {};
    std::string s = std::to_string(label >> 9) + '.' + std::to_string(label >> 6 & 7) + '.' + std::to_string(label & 63);
    if (label == kAtcsControl) s += " control";
    if (label == kAtcsIndication) s += " indication";
    if (label == kAtcsRecall) s += " recall";
    return s;
}

int atcsBlock(const uint8_t* air, uint8_t* data, int* busy) {
    uint8_t code[16] = {};
    int n = 0, set = 0;
    for (int i = 0; i < kBlockBits; i++) {
        if (i % 16 == 15) { set += air[i]; continue; }   // the channel-busy bits
        code[n / 5] = (uint8_t)(code[n / 5] | air[i] << n % 5);
        n++;
    }
    if (busy) *busy = set;
    for (int i = 0; i < 16; i++) code[i] ^= kOffset[15 - i];
    const int fixed = Rs::correct(code, 16);
    for (int i = 0; i < 60; i++) data[i] = code[i / 5] >> i % 5 & 1;
    return fixed;
}

bool atcsHeader(const uint8_t* o, int& blocks, int& padBits) {
    if (crc::crc16X25(o, 3) != (o[3] | o[4] << 8)) return false;
    padBits = o[1]; blocks = o[2];
    const int bits = 60 * blocks - padBits;
    return blocks >= 1 && blocks <= 41 && bits >= 56 && bits % 8 == 0;
}

AtcsAddress atcsAddress(const std::string& d) {
    AtcsAddress a;
    a.digits = a.text = d;
    if (d.empty()) return a;
    a.type = d[0] - '0';
    const size_t n = d.size();
    if (n >= 4) a.railroad = num(d, 1, 3);
    if ((a.type == 0 || a.type == 2 || a.type == 3) && n == 10) a.text = dotted(d, {1, 3, 2, 4});
    else if ((a.type == 1 || a.type == 4) && (n == 10 || n == 12)) a.text = dotted(d, {1, 3, (int)n - 6, 2});
    else if (a.type == 6 && n == 14) a.text = dotted(d, {1, 3, 8, 2});
    else if ((a.type == 3 || a.type == 5) && n == 15) { a.text = dotted(d, {1, 3, 6, 2, 3}); a.wayside = d.substr(4, 6); a.device = num(d, 10, 2); }
    else if (a.type == 5 && n == 10) { a.text = dotted(d, {1, 3, 2, 2, 2}); a.line = num(d, 6, 2); a.group = num(d, 8, 2); a.wayside = d.substr(4, 6); }
    else if (a.type == 7 && n == 14) { a.text = dotted(d, {1, 3, 3, 3, 2, 2}); a.line = num(d, 4, 3); a.group = num(d, 7, 3); a.device = num(d, 10, 2); a.wayside = d.substr(4, 6); }
    return a;
}

void atcsParse(const std::vector<uint8_t>& g, AtcsPacket& p) {
    p.datagram = g;
    const size_t n = g.size();
    if (n < 3) return;
    std::string to, from;
    // the long form first: its addresses hardly ever pass by chance, and a plain data packet shares its first four bits with the radio acknowledgement
    if (n >= 7 && (g[0] >> 4 & 3) == 2 && !(g[4] & 1)) {
        const int src = g[5] >> 4, dst = g[5] & 15;
        const size_t fac = 6 + (size_t)(src + dst + 1) / 2;
        if (src && dst && fac < n && digits(&g[6], n - 6, 0, dst, to) && digits(&g[6], n - 6, dst, src, from) && fac + 1 + (g[fac] & 63) <= n) {
            p.kind = AtcsKind::Data;
            p.priority = g[0] >> 1 & 7;
            p.logicalChannel = g[2]; p.sendSeq = g[3] >> 1; p.recvSeq = g[4] >> 1;
            p.to = atcsAddress(to); p.from = atcsAddress(from);
            p.user.assign(g.begin() + (std::ptrdiff_t)(fac + 1 + (g[fac] & 63)), g.end());
            const std::vector<uint8_t>& u = p.user;
            if (u.size() < 6) return;
            p.message = u[0] >> 1; p.part = u[1] >> 1; p.parts = u[2] >> 1;
            p.vital = u[2] & 1;
            p.label = u[3] << 8 | u[4];
            p.version = u[5];
            const size_t tail = p.vital ? 4 : 0;   // a check of its own that is not public
            if ((p.label == kAtcsControl || p.label == kAtcsIndication) && p.parts <= 1 && u.size() > 6 + tail) p.code = codeLine(&u[6], u.size() - 6 - tail);
            return;
        }
    }
    const int top = g[0] >> 4, src = g[2] >> 4, dst = g[2] & 15;
    if ((top == 0 || top == 2 || top == 3) && dst && n == 3 + (size_t)(src + dst + 1) / 2 && digits(&g[3], n - 3, 0, dst, to) && digits(&g[3], n - 3, dst, src, from)) {
        p.kind = top == 3 ? AtcsKind::Ack : top == 0 ? AtcsKind::Nack : AtcsKind::RfAck;
        p.recvSeq = g[1] >> 1;
        p.to = atcsAddress(to); p.from = atcsAddress(from);
    }
}

void AtcsDecoder::configure(double rate, double residualHz) {
    rate_ = rate; residual_ = residualHz; spb_ = rate / 4800;
    // the discriminator is weighted over the bit: its noise sits at the bit's two ends
    const int n = std::max(3, (int)std::lround(spb_));
    w_.clear();
    float sum = 0;
    for (int i = 0; i < n; i++) { const double u = (2 * i + 1.0) / n - 1; w_.push_back((float)(1 - u * u)); sum += w_.back(); }
    for (float& v : w_) v /= sum;
    smooth_ = (n - 1) / 2.0;
    at_.clear();
    for (int k = 0; k < kSyncBits; k++) at_.push_back((int)std::lround(k * spb_));
    gap();
}

void AtcsDecoder::gap() {
    if (inFrame_ && block_ > 0) bad++;   // cut off
    inFrame_ = started_ = false;
    prev_ = {0, 0};
    raw_.assign(w_.size() - 1, 0.f);
    y_.clear();
    scan_ = 0;
}

float AtcsDecoder::value(double t) const {
    const size_t i = (size_t)t;
    const float f = (float)(t - (double)i);
    return y_[i] + f * (y_[i + 1] - y_[i]);
}

void AtcsDecoder::feed(const cf32* z, size_t n, int64_t at, std::vector<AtcsPacket>& out) {
    if (!started_) { base_ = at; started_ = true; }
    const size_t hist = w_.size() - 1, had = y_.size();
    raw_.resize(hist + n);
    const float toHz = (float)(rate_ / (2 * math::kPi));
    for (size_t i = 0; i < n; i++) {
        const cf32 d = z[i] * std::conj(prev_);
        prev_ = z[i];
        raw_[hist + i] = std::clamp(toHz * fastAtan2(d.imag(), d.real()), -9000.f, 9000.f);   // a click of the discriminator is not worth more than a tone
    }
    y_.resize(had + n);
    for (size_t i = 0; i < n; i++) {
        float s = 0;
        for (size_t k = 0; k < w_.size(); k++) s += w_[k] * raw_[i + k];
        y_[had + i] = s;
    }
    std::copy(raw_.end() - (std::ptrdiff_t)hist, raw_.end(), raw_.begin());
    raw_.resize(hist);
    while (inFrame_ ? bit(out) : hunt()) {}
    const size_t keep = (size_t)(3 * spb_), used = inFrame_ ? (size_t)t_ : scan_;
    if (used > keep + 4096) {
        const size_t cut = used - keep;
        y_.erase(y_.begin(), y_.begin() + (std::ptrdiff_t)cut);
        base_ += (int64_t)cut;
        scan_ -= std::min(scan_, cut);
        t_ -= (double)cut; frameStart_ -= (double)cut;
    }
}

void AtcsDecoder::resume(double from) { inFrame_ = false; scan_ = (size_t)std::max(0.0, from); }

// The sync word by correlation: the mean gives the frequency error, the slope the deviation and the polarity
bool AtcsDecoder::hunt() {
    const size_t tail = (size_t)at_.back() + (size_t)(2 * spb_) + 2;
    if (y_.size() < scan_ + tail + 1) return false;
    const size_t n = std::min(kBlock, y_.size() - scan_ - tail);
    float a[kBlock] = {}, b[kBlock] = {}, c[kBlock] = {};   // ones, all, squares
    for (int k = 0; k < kSyncBits; k++) {
        const float* p = y_.data() + scan_ + at_[(size_t)k];
        const float s = syncBit(k) ? 1.f : 0.f;
        for (size_t i = 0; i < n; i++) { const float v = p[i]; a[i] += s * v; b[i] += v; c[i] += v * v; }
    }
    constexpr float ones = (float)kSyncOnes, all = (float)kSyncBits, var = ones * (all - ones) / all;
    const auto like = [&](size_t i) { return -(a[i] - b[i] * ones / all) / std::sqrt(var * std::max(1.f, c[i] - b[i] * b[i] / all)); };
    size_t i = 0;
    while (i < n && std::fabs(like(i)) < kSyncLike) i++;
    if (i == n) { scan_ += n; return true; }
    const size_t reach = (size_t)(0.6 * spb_) + 1;
    if (i + reach + 1 > n) { scan_ += i; return i > 0; }   // the peak may lie in the next piece
    size_t best = i;
    for (size_t k = i; k < n && k <= best + reach; k++) if (std::fabs(like(k)) > std::fabs(like(best))) best = k;
    double t = (double)(scan_ + best);
    if (best > 0 && best + 1 < n) {
        const double l = std::fabs(like(best - 1)), m = std::fabs(like(best)), r = std::fabs(like(best + 1)), q = l - 2 * m + r;
        if (q < 0) t += std::clamp(0.5 * (l - r) / q, -0.5, 0.5);
    }
    double one = 0, zero = 0;
    for (int k = 0; k < kSyncBits; k++) (syncBit(k) ? one : zero) += value(t + k * spb_);
    one /= kSyncOnes; zero /= kSyncBits - kSyncOnes;
    mid_ = (one + zero) / 2; dev_ = (zero - one) / 2;
    int errors = 0;
    for (int k = 0; k < kSyncBits; k++) errors += ((value(t + k * spb_) - mid_) * dev_ < 0) != (syncBit(k) != 0);
    scan_ += best + reach;
    if (errors > kMaxSyncErrors || std::fabs(dev_) < kMinDev || std::fabs(dev_) > kMaxDev) return true;
    inFrame_ = true;
    frameStart_ = t;
    t_ = t + kSyncBits * spb_;
    last_ = 1;   // the sync word ends with a 1
    have_ = block_ = blocks_ = corrected_ = 0;
    failed_ = false;
    bits_.clear();
    return true;
}

bool AtcsDecoder::bit(std::vector<AtcsPacket>& out) {
    if (t_ + 2 >= (double)y_.size()) return false;
    const double v = value(t_) - mid_;
    const int b = v * dev_ < 0;
    // the clock: half way between two different bits the signal crosses the middle
    if (b != last_) t_ -= spb_ * std::clamp(0.03 * (value(t_ - spb_ / 2) - mid_) / (b ? -dev_ : dev_), -0.03, 0.03);
    mid_ += 0.01 * std::clamp(v - (b ? -dev_ : dev_), -std::fabs(dev_), std::fabs(dev_));
    last_ = b;
    t_ += spb_;
    air_[have_++] = (uint8_t)b;
    if (have_ == kBlockBits) blockDone(out);
    return true;
}

void AtcsDecoder::blockDone(std::vector<AtcsPacket>& out) {
    uint8_t data[60];
    const int fixed = atcsBlock(air_, data);
    have_ = 0;
    if (fixed < 0) {   // a new transmission may have begun inside this block
        if (block_ > 0) bad++;
        resume(block_ > 0 ? t_ - kBlockBits * spb_ : (double)scan_);
        return;
    }
    corrected_ += fixed;
    bits_.insert(bits_.end(), data, data + 60);
    const auto octets = [&](size_t n) {
        std::vector<uint8_t> o(n, 0);
        for (size_t i = 0; i < 8 * n; i++) o[i / 8] = (uint8_t)(o[i / 8] | bits_[i] << i % 8);
        return o;
    };
    if (block_++ == 0) {
        if (!atcsHeader(octets(5).data(), blocks_, pad_)) { block_ = 0; resume((double)scan_); return; }
        syncs++;
    }
    if (block_ < blocks_) return;
    const std::vector<uint8_t> o = octets((size_t)(60 * blocks_ - pad_) / 8);
    resume(t_ - 0.6 * spb_);   // the next frame may follow at once
    const size_t n = o.size() - 7;
    if (crc::crc16X25(&o[5], n) != (o[5 + n] | o[6 + n] << 8)) { bad++; return; }
    if (n == 0) { idle++; return; }   // a base station with nothing to say
    good++;
    AtcsPacket p;
    p.timeSec = ((double)base_ + frameStart_ - smooth_) / rate_;
    p.cfoHz = mid_ + residual_;
    p.deviationHz = std::fabs(dev_);
    p.inverted = dev_ < 0;
    p.addressType = o[0]; p.blocks = blocks_; p.corrected = corrected_;
    atcsParse(std::vector<uint8_t>(o.begin() + 5, o.begin() + 5 + (std::ptrdiff_t)n), p);
    out.push_back(std::move(p));
}

} // namespace dect2::rail
