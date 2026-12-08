// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB carrier identification, ETSI TS 103 129: identifier and content fields (clause 4), frame coding (5.1, 5.2), repetition, differential coding and spreading
// (5.3 to 5.6), and the receiver for the spread signal under the host carrier.
#include "dect2/dvbs/dvbs_cid.h"
#include "dect2/dsp/fftutil.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace dect2 {
namespace dvbcid {

namespace {
constexpr double kPi = 3.141592653589793;
constexpr uint32_t kUw = 0x147147, kUwSecond = 0x2B8EB8;

uint8_t crc8(const uint8_t* bits, int n) {
    uint8_t r = 0xFF;
    for (int i = 0; i < n; i++) {
        const int f = (r >> 7) ^ bits[i];
        r = (uint8_t)(r << 1);
        if (f) r ^= 0xD5;
    }
    return r;
}

// BCH(127,85), t = 6, shortened to (111,69): GF(128) built on x^7 + x^6 + 1, in which the product of table 4 has the roots alpha^1 .. alpha^12
struct Bch {
    uint8_t ex[254], lg[128];
    uint64_t gen;   // the degree 42 generator without its leading term
    Bch() {
        int v = 1;
        for (int i = 0; i < 127; i++) {
            ex[i] = ex[i + 127] = (uint8_t)v;
            lg[v] = (uint8_t)i;
            v <<= 1;
            if (v & 128) v ^= 0xC1;
        }
        lg[0] = 0;
        const int g[6] = {0x91, 0x9D, 0xBF, 0xC1, 0xD5, 0xF1};
        uint64_t p = 1;
        for (int q : g) {
            uint64_t r = 0;
            for (int b = 0; b < 8; b++)
                if (q >> b & 1) r ^= p << b;
            p = r;
        }
        gen = p & ((1ull << kParity) - 1);
    }
    uint8_t mul(uint8_t a, uint8_t b) const { return a && b ? ex[lg[a] + lg[b]] : 0; }
    uint8_t div(uint8_t a, uint8_t b) const { return a ? ex[lg[a] + 127 - lg[b]] : 0; }
    void encode(uint8_t* word) const {   // the 42 parity bits follow the 69 data bits
        uint64_t r = 0;
        for (int i = 0; i < kData; i++) {
            const int f = (int)(r >> (kParity - 1) & 1) ^ word[i];
            r = (r << 1) & ((1ull << kParity) - 1);
            if (f) r ^= gen;
        }
        for (int i = 0; i < kParity; i++) word[kData + i] = (uint8_t)(r >> (kParity - 1 - i) & 1);
    }
    // corrects in place; the number of bits corrected, or -1
    int decode(uint8_t* word) const {
        uint8_t s[13] = {};
        bool any = false;
        for (int j = 1; j <= 12; j++) {
            for (int i = 0; i < kHalf; i++)
                if (word[i]) s[j] ^= ex[(j * (kHalf - 1 - i)) % 127];
            any |= s[j] != 0;
        }
        if (!any) return 0;
        uint8_t c[14] = {1}, b[14] = {1}, bd = 1;
        int len = 0, m = 1;
        for (int n = 0; n < 12; n++) {
            uint8_t d = s[n + 1];
            for (int i = 1; i <= len; i++) d ^= mul(c[i], s[n + 1 - i]);
            if (!d) { m++; continue; }
            uint8_t old[14];
            std::copy(c, c + 14, old);
            const uint8_t k = div(d, bd);
            for (int i = 0; i + m < 14; i++) c[i + m] ^= mul(k, b[i]);
            if (2 * len <= n) {
                len = n + 1 - len;
                std::copy(old, old + 14, b);
                bd = d;
                m = 1;
            } else {
                m++;
            }
        }
        if (len > 6) return -1;
        int found[6], count = 0;
        for (int deg = 0; deg < kHalf; deg++) {
            uint8_t v = 1;
            for (int i = 1; i <= len; i++)
                if (c[i]) v ^= ex[(lg[c[i]] + i * (127 - deg)) % 127];
            if (!v && count < 6) found[count++] = kHalf - 1 - deg;
        }
        if (count != len) return -1;
        for (int i = 0; i < count; i++) word[found[i]] ^= 1;
        return count;
    }
};

const Bch& bch() {
    static const Bch b;
    return b;
}

// x^9 + x^5 + 1 from 0x41, restarted with every frame; the feedback bit is the output
void scramble(uint8_t* bits, int n) {
    unsigned s = 0x41;
    for (int i = 0; i < n; i++) {
        const unsigned f = ((s >> 8) ^ (s >> 4)) & 1;
        s = ((s << 1) | f) & 0x1FF;
        bits[i] ^= (uint8_t)f;
    }
}

void putBits(uint8_t* to, uint64_t v, int n) {
    for (int i = 0; i < n; i++) to[i] = (uint8_t)(v >> (n - 1 - i) & 1);
}
uint64_t getBits(const uint8_t* from, int n) {
    uint64_t v = 0;
    for (int i = 0; i < n; i++) v = (v << 1) | from[i];
    return v;
}

// square root raised cosine, roll-off 0.35, t in chips
double rrc(double t) {
    const double a = 0.35;
    if (std::fabs(t) < 1e-9) return 1.0 - a + 4 * a / kPi;
    if (std::fabs(std::fabs(t) - 1.0 / (4 * a)) < 1e-9)
        return a / std::sqrt(2.0) * ((1 + 2 / kPi) * std::sin(kPi / (4 * a)) + (1 - 2 / kPi) * std::cos(kPi / (4 * a)));
    return (std::sin(kPi * t * (1 - a)) + 4 * a * t * std::cos(kPi * t * (1 + a))) / (kPi * t * (1 - 16 * a * a * t * t));
}
}

double chipRate(double hostSymbolRate) { return hostSymbolRate >= 512e3 ? 224e3 : 112e3; }

double psdBelowHostDb(double hostSymbolRate) {   // table 6
    if (hostSymbolRate < 2048e3) return 27.5;
    if (hostSymbolRate < 4096e3) return 24.5;
    if (hostSymbolRate < 8192e3) return 21.5;
    if (hostSymbolRate < 16384e3) return 18.5;
    return 17.5;
}

const std::vector<uint8_t>& chipSequence() {
    static const std::vector<uint8_t> seq = [] {
        std::vector<uint8_t> c(kChips);
        const uint8_t init[15] = {0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 0, 1, 0, 0, 0};
        for (int i = 0; i < kChips; i++) c[(size_t)i] = i < 15 ? init[i] : (uint8_t)(c[(size_t)i - 15] ^ c[(size_t)i - 14]);
        return c;
    }();
    return seq;
}

uint8_t checkDigits(uint64_t guid) {
    uint8_t b[64];
    putBits(b, guid, 64);
    return crc8(b, 64);
}

std::string guidText(uint64_t guid) {
    char s[40];
    int n = snprintf(s, sizeof s, "%02X", checkDigits(guid));
    for (int i = 7; i >= 0; i--) n += snprintf(s + n, sizeof s - (size_t)n, ":%02X", (unsigned)(guid >> (8 * i) & 0xFF));
    return s;
}

std::string guidMac(uint64_t guid) {
    const unsigned mark = (unsigned)(guid >> 24 & 0xFFFF);
    if (mark != 0xFFFE && mark != 0xFFFF) return std::string();
    char s[24];
    snprintf(s, sizeof s, "%02X:%02X:%02X:%02X:%02X:%02X", (unsigned)(guid >> 56 & 0xFF), (unsigned)(guid >> 48 & 0xFF), (unsigned)(guid >> 40 & 0xFF),
             (unsigned)(guid >> 16 & 0xFF), (unsigned)(guid >> 8 & 0xFF), (unsigned)(guid & 0xFF));
    return s;
}

std::vector<uint8_t> buildFrame(uint64_t guid, const Field fields[2], bool second) {
    std::vector<uint8_t> f(kFrameBits);
    putBits(f.data(), second ? kUwSecond : kUw, kUwBits);
    for (int h = 0; h < 2; h++) {
        uint8_t* w = f.data() + kUwBits + h * kHalf;
        putBits(w, h ? guid & 0xFFFFFFFFu : guid >> 32, 32);
        putBits(w + 32, (uint64_t)fields[h].contentId, 5);
        putBits(w + 37, fields[h].info, 24);
        putBits(w + 61, crc8(w, 61), 8);
        bch().encode(w);
    }
    scramble(f.data() + kUwBits, kFrameBits - kUwBits);
    return f;
}

// the unique word only tells which of the two it is; up to a few wrong bits in it do not matter
bool parseFrame(const uint8_t* bits244, Frame& out) {
    uint8_t b[kFrameBits];
    std::copy(bits244, bits244 + kFrameBits, b);
    scramble(b + kUwBits, kFrameBits - kUwBits);
    Frame f;
    uint64_t id[2];
    for (int h = 0; h < 2; h++) {
        uint8_t* w = b + kUwBits + h * kHalf;
        const int n = bch().decode(w);
        if (n < 0 || crc8(w, 61) != getBits(w + 61, 8)) return false;
        f.corrected += n;
        id[h] = getBits(w, 32);
        f.fields[h].contentId = (int)getBits(w + 32, 5);
        f.fields[h].info = (uint32_t)getBits(w + 37, 24);
    }
    f.guid = id[0] << 32 | id[1];
    int differ = 0;
    for (int i = 0; i < kUwBits; i++) differ += b[i] != (kUw >> (kUwBits - 1 - i) & 1);
    f.second = differ > kUwBits / 2;
    out = f;
    return true;
}

std::vector<uint8_t> spreadFrames(const std::vector<std::vector<uint8_t>>& frames, uint8_t& diff) {
    const auto& c = chipSequence();
    std::vector<uint8_t> out;
    out.reserve(frames.size() * (size_t)(kRepeat * kFrameBits) * kChips);
    for (const auto& f : frames)
        for (int r = 0; r < kRepeat; r++)
            for (uint8_t bit : f) {
                diff ^= bit;
                for (int i = 0; i < kChips; i++) out.push_back((uint8_t)(c[(size_t)i] ^ diff));
            }
    return out;
}

void Report::add(const Frame& f) {
    if (haveGuid && guid != f.guid) *this = Report();
    haveGuid = true;
    guid = f.guid;
    for (const Field& d : f.fields)
        if (d.contentId >= 0 && d.contentId < 13) { have[d.contentId] = true; fields[d.contentId] = d.info; }
}

// NMEA style degrees and minutes, ddmm.mm, as a binary number; the lowest bit is the hemisphere
void Report::setPosition(double latitude, double longitude) {
    auto code = [](double deg) {
        const long hundredths = std::lround(std::fabs(deg) * 6000.0);
        return (uint32_t)(hundredths / 6000 * 10000 + hundredths % 6000);
    };
    fields[1] = code(latitude) << 4 | (latitude < 0 ? 1u : 0u);
    fields[2] = code(longitude) << 3 | (longitude < 0 ? 1u : 0u);
    have[1] = have[2] = true;
}

void Report::setTelephone(const std::string& number) {
    std::vector<uint8_t> n;
    bool ext = false;
    for (char ch : number) {
        if (std::isdigit((unsigned char)ch)) n.push_back((uint8_t)(ch - '0'));
        else if ((ch == 'x' || ch == 'X') && !ext) { n.push_back(0xD); ext = true; }
    }
    n.resize(18, 0xF);
    for (int f = 0; f < 3; f++) {
        uint32_t v = 0;
        for (int i = 0; i < 6; i++) v = v << 4 | n[(size_t)(f * 6 + i)];
        fields[3 + f] = v;
        have[3 + f] = true;
    }
}

void Report::setUserText(const std::string& text) {
    uint8_t bits[168] = {};
    for (size_t i = 0; i < text.size() && i < 24; i++) putBits(bits + 7 * i, (uint64_t)(text[i] & 0x7F), 7);
    for (int f = 0; f < 7; f++) {
        fields[6 + f] = (uint32_t)getBits(bits + 24 * f, 24);
        have[6 + f] = true;
    }
}

// content ID 0 first, then the fields that are set in ascending order (all seven of the user data, empty ones too), made even with another ID 0
std::vector<std::vector<Field>> Report::frameFields() const {
    std::vector<Field> list{{0, 1}};
    for (int i = 1; i < 13; i++)
        if (have[i]) list.push_back({i, fields[i]});
    if (list.size() & 1) list.push_back({0, 1});
    std::vector<std::vector<Field>> out;
    for (size_t i = 0; i < list.size(); i += 2) out.push_back({list[i], list[i + 1]});
    return out;
}

namespace {
bool degrees(uint32_t code, bool negative, double limit, double& out) {
    const double v = code / 10000 + (code % 10000) / 6000.0;
    if (code % 10000 >= 6000 || v > limit) return false;
    out = negative ? -v : v;
    return true;
}
}

bool Report::latitude(double& deg) const { return have[1] && degrees(fields[1] >> 4, fields[1] & 1, 90.0, deg); }
bool Report::longitude(double& deg) const { return have[2] && degrees(fields[2] >> 3, fields[2] & 1, 180.0, deg); }

std::string Report::telephone() const {
    if (!have[3] || !have[4] || !have[5]) return std::string();
    std::string s;
    for (int i = 0; i < 18; i++) {
        const unsigned d = fields[3 + i / 6] >> (20 - 4 * (i % 6)) & 0xF;
        if (d < 10) s += (char)('0' + d);
        else if (d == 0xD) s += " ext. ";
    }
    return s.empty() ? s : "+" + s;
}

std::string Report::userText() const {
    uint8_t bits[168] = {};
    for (int f = 0; f < 7 && have[6 + f]; f++) putBits(bits + 24 * f, fields[6 + f], 24);
    std::string s;
    for (int i = 0; i < 24; i++) {
        const char c = (char)getBits(bits + 7 * i, 7);
        if (!c) break;
        s += c >= 32 && c < 127 ? c : '?';
    }
    return s;
}

bool Report::hasText() const { return have[6]; }

// BPSK chips, root raised cosine pulses, kSps samples per nominal chip; clockPpm is the error of the transmitter's chip clock
std::vector<cf32> modulate(const std::vector<uint8_t>& chips, double freqHz, double chipRateHz, double clockPpm, double phase) {
    constexpr int kPhases = 256, kSpan = 6;
    std::vector<float> pulse((size_t)(2 * kSpan * kPhases + 1));
    for (size_t i = 0; i < pulse.size(); i++) pulse[i] = (float)rrc((double)i / kPhases - kSpan);
    const double step = (1.0 + clockPpm * 1e-6) / kSps;
    const size_t n = (size_t)((double)chips.size() / step);
    std::vector<cf32> x(n);
    const double w = 2 * kPi * freqHz / (chipRateHz * kSps);
    const cf32 rot = std::polar(1.0f, (float)w);
    cf32 osc;
    for (size_t k = 0; k < n; k++) {
        if ((k & 255) == 0) osc = std::polar(1.0f, (float)std::fmod(phase + w * (double)k, 2 * kPi));
        const double t = (double)k * step;
        const int64_t first = (int64_t)t - kSpan + 1;
        float v = 0;
        for (int64_t i = std::max<int64_t>(first, 0); i < first + 2 * kSpan && i < (int64_t)chips.size(); i++) {
            const float h = pulse[(size_t)((t - (double)i + kSpan) * kPhases + 0.5)];
            v += chips[(size_t)i] ? -h : h;
        }
        x[k] = v * osc;
        osc *= rot;
    }
    return x;
}

// mix to the host carrier's centre, low-pass with decimation, then linear interpolation to kSps samples per chip
Tap::Tap(double inputRateHz, double chipRateHz) : fs_(inputRateHz), fsOut_(chipRateHz * kSps) {
    ok_ = chipRateHz > 0 && inputRateHz >= 2 * chipRateHz;
    if (!ok_) return;
    dec_ = std::max(1, (int)(fs_ / (6 * chipRateHz)));
    const int half = std::max(8, (int)std::ceil(1.5 * fs_ / chipRateHz));
    const double cut = std::min(0.45, 1.5 * chipRateHz / fs_);
    double sum = 0;
    for (int i = -half; i <= half; i++) {
        const double s = i ? std::sin(2 * kPi * cut * i) / (kPi * i) : 2 * cut;
        const double w = 0.54 + 0.46 * std::cos(kPi * i / half);
        taps_.push_back((float)(s * w));
        sum += s * w;
    }
    for (float& t : taps_) t = (float)(t / sum);
    hist_.assign(taps_.size() - 1, cf32(0, 0));
}

void Tap::process(const cf32* x, size_t n, double hostCenterHz, std::vector<cf32>& out) {
    if (!ok_) return;
    const size_t keep = taps_.size() - 1;
    const double w = -2 * kPi * hostCenterHz / fs_;
    const cf32 rot = std::polar(1.0f, (float)w);
    cf32 osc;
    dsBuf_.assign(hist_.begin(), hist_.end());
    dsBuf_.resize(keep + n);
    for (size_t k = 0; k < n; k++) {
        if ((k & 255) == 0) osc = std::polar(1.0f, (float)std::fmod(phase_ + w * (double)k, 2 * kPi));
        dsBuf_[keep + k] = x[k] * osc;
        osc *= rot;
    }
    phase_ = std::fmod(phase_ + w * (double)n, 2 * kPi);
    const double step = fs_ / dec_ / fsOut_;   // intermediate samples per output sample
    for (size_t k = 0; k < n; k++) {
        if (++decCount_ < (size_t)dec_) continue;
        decCount_ = 0;
        cf32 acc(0, 0);
        for (size_t t = 0; t < taps_.size(); t++) acc += dsBuf_[k + t] * taps_[t];
        for (; frac_ < 1.0; frac_ += step) out.push_back(last_ + (acc - last_) * (float)frac_);
        frac_ -= 1.0;
        last_ = acc;
    }
    hist_.assign(dsBuf_.end() - (std::ptrdiff_t)keep, dsBuf_.end());
}

// ---------------------------------------------------------------------------- receiver
// The input goes through the matched filter to two samples per chip. Acquisition correlates one code period (one bit) at every code phase and frequency step and
// adds the powers of several periods; tracking then despreads bit by bit with an early-late timing loop and a frequency loop on the squared differential product.
namespace {
constexpr int kPeriod = 2 * kChips;   // samples per bit after the matched filter
constexpr int kFftLen = 2 * kPeriod;
constexpr int kLooks = 12;            // code periods added in one acquisition
constexpr size_t kAcqLen = (size_t)(kLooks + 1) * kPeriod + 16;
constexpr double kRangeHz = 800.0;    // searched on both sides of +220 Hz (and so over -220 Hz of an inverted spectrum too)
constexpr int kMfHalf = 32;           // matched filter half length in input samples

struct Acquired {
    bool ok = false;
    double tau = 0, freq = 0;
};

cf32 sampleAt(const std::vector<cf32>& y, double t) {
    if (t < 0) return cf32(0, 0);
    const size_t i = (size_t)t;
    if (i + 1 >= y.size()) return cf32(0, 0);
    const float f = (float)(t - (double)i);
    return y[i] + (y[i + 1] - y[i]) * f;
}

// despreads the bit that starts at tau; parts, when given, receives the four quarters of it
cf32 despread(const std::vector<cf32>& y, double tau, double period, double freq, double fs, double theta, cf32* parts = nullptr) {
    const auto& c = chipSequence();
    const double chip = period / kChips, w = -2 * kPi * freq / fs;
    const cf32 rot = std::polar(1.0f, (float)(w * chip));
    cf32 osc = std::polar(1.0f, (float)std::fmod(theta, 2 * kPi)), total(0, 0), part(0, 0);
    for (int i = 0; i < kChips; i++) {
        const cf32 v = sampleAt(y, tau + chip * i) * osc;
        part += c[(size_t)i] ? -v : v;
        osc *= rot;
        if ((i & (kChips / 4 - 1)) == kChips / 4 - 1) {
            if (parts) parts[i / (kChips / 4)] = part;
            total += part;
            part = cf32(0, 0);
        }
    }
    return total;
}

Acquired acquire(const std::vector<cf32>& y, double fs) {
    Fft fft(kFftLen);
    std::vector<cf32> code(kFftLen, cf32(0, 0));
    const auto& c = chipSequence();
    for (int i = 0; i < kChips; i++) code[(size_t)(2 * i)] = c[(size_t)i] ? -1.f : 1.f;
    fft.forward(code.data());
    std::vector<std::vector<cf32>> spec((size_t)kLooks);
    for (int l = 0; l < kLooks; l++) {
        spec[(size_t)l].assign(y.begin() + l * kPeriod, y.begin() + l * kPeriod + kFftLen);
        fft.forward(spec[(size_t)l].data());
    }
    const double binHz = fs / kFftLen;
    const int lo = (int)std::floor((kOffsetHz - kRangeHz - 2 * kOffsetHz) / binHz), hi = (int)std::ceil((kOffsetHz + kRangeHz) / binHz);
    std::vector<float> power((size_t)kPeriod);
    std::vector<cf32> work((size_t)kFftLen);
    double best = 0, total = 0, cells = 0;
    int bestBin = 0, bestPhase = 0;
    for (int m = lo; m <= hi; m++) {
        std::fill(power.begin(), power.end(), 0.f);
        for (int l = 0; l < kLooks; l++) {
            const auto& s = spec[(size_t)l];
            for (int k = 0; k < kFftLen; k++) work[(size_t)k] = s[(size_t)((k + m + kFftLen) % kFftLen)] * std::conj(code[(size_t)k]);
            fft.inverse(work.data());
            for (int p = 0; p < kPeriod; p++) power[(size_t)p] += std::norm(work[(size_t)p]);
        }
        for (int p = 0; p < kPeriod; p++) {
            total += power[(size_t)p];
            if (power[(size_t)p] > best) { best = power[(size_t)p]; bestBin = m; bestPhase = p; }
        }
        cells += kPeriod;
    }
    Acquired a;
    if (!(total > 0) || best < 3.5 * total / cells) return a;
    a.ok = true;
    a.freq = bestBin * binHz;
    a.tau = bestPhase;
    // code phase over the first periods (the sum above is centred later, where a clock error has moved it)
    double top = 0;
    for (int off = -3; off <= 3; off++) {
        double e = 0;
        for (int l = 0; l < 4; l++) e += std::norm(despread(y, bestPhase + off + l * kPeriod, kPeriod, a.freq, fs, -2 * kPi * a.freq * l * kPeriod / fs));
        if (e > top) { top = e; a.tau = bestPhase + off; }
    }
    // frequency: first from the quarters inside each bit, then from the turn between squared neighbouring bits
    const double bitSecs = kPeriod / fs;
    cf32 acc(0, 0);
    for (int l = 0; l < kLooks; l++) {
        cf32 q[4];
        despread(y, a.tau + l * kPeriod, kPeriod, a.freq, fs, 0, q);
        for (int i = 0; i < 3; i++) acc += q[i + 1] * std::conj(q[i]);
    }
    a.freq += std::arg(acc) / (2 * kPi * bitSecs / 4);
    cf32 prev(0, 0), sq(0, 0);
    for (int l = 0; l < kLooks; l++) {
        const cf32 p = despread(y, a.tau + l * kPeriod, kPeriod, a.freq, fs, -2 * kPi * a.freq * l * bitSecs);
        const cf32 d = p * std::conj(prev);
        sq += d * d;
        prev = p;
    }
    a.freq += 0.5 * std::arg(sq) / (2 * kPi * bitSecs);
    return a;
}
}

struct Rx::Impl {
    double fs;   // after the matched filter: two samples per chip
    bool async;
    std::vector<float> mf;
    std::vector<cf32> in, y;
    std::future<Acquired> job;
    Stats st;
    double tau = 0, period = kPeriod, freq = 0, theta = 0;
    cf32 prev{0, 0};
    double m2 = 0, m4 = 0;
    std::vector<float> soft;   // the last four frame lengths of differential decisions, positive for a zero
    uint64_t nBits = 0, sinceFrame = 0, lastAt = 0;
    Frame last;

    Impl(double chipRateHz, bool a) : fs(2 * chipRateHz), async(a) {
        for (int i = -kMfHalf; i <= kMfHalf; i++) mf.push_back((float)(rrc((double)i / kSps) / kSps));
        reset();
    }

    void reset() {
        if (job.valid()) job.wait();
        job = std::future<Acquired>();
        in.assign(kMfHalf, cf32(0, 0));
        y.clear();
        st = Stats();
        unlock();
    }

    void unlock() {
        st.acquired = false;
        prev = cf32(0, 0);
        m2 = m4 = 0;
        soft.clear();
        nBits = sinceFrame = lastAt = 0;
        period = kPeriod;
        theta = 0;
    }

    void filter(const cf32* x, size_t n) {
        in.insert(in.end(), x, x + n);
        size_t at = 0;
        for (; at + mf.size() <= in.size(); at += kSps / 2) {
            cf32 acc(0, 0);
            for (size_t t = 0; t < mf.size(); t++) acc += in[at + t] * mf[t];
            y.push_back(acc);
        }
        in.erase(in.begin(), in.begin() + (std::ptrdiff_t)std::min(at, in.size()));
    }

    void run(std::vector<Frame>& out) {
        for (;;) {
            if (!st.acquired) {
                Acquired a;
                if (job.valid()) {
                    if (job.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
                    a = job.get();
                } else {
                    if (y.size() < kAcqLen) return;
                    std::vector<cf32> window(y.begin(), y.begin() + (std::ptrdiff_t)kAcqLen);
                    if (async) {
                        job = std::async(std::launch::async, [w = std::move(window), rate = fs]() { return acquire(w, rate); });
                        return;
                    }
                    a = acquire(window, fs);
                }
                st.searches++;
                if (!a.ok) {
                    y.erase(y.begin(), y.begin() + (std::ptrdiff_t)std::min(y.size(), (size_t)(kLooks / 2) * kPeriod));
                    continue;
                }
                unlock();
                st.acquired = true;
                tau = a.tau;
                freq = a.freq;
            }
            if (tau + period + 4 >= (double)y.size()) return;
            bit(out);
        }
    }

    void bit(std::vector<Frame>& out) {
        const double bitSecs = period / fs;
        const cf32 p = despread(y, tau, period, freq, fs, theta);
        const double early = std::abs(despread(y, tau - 1, period, freq, fs, theta)), late = std::abs(despread(y, tau + 1, period, freq, fs, theta));
        const cf32 d = p * std::conj(prev);
        prev = p;
        theta = std::fmod(theta - 2 * kPi * freq * bitSecs, 2 * kPi);
        const double e = early + late > 0 ? (late - early) / (early + late) : 0.0;
        period = std::clamp(period + 0.02 * e, kPeriod - 1.0, kPeriod + 1.0);
        tau += period + 0.4 * e;
        if (nBits > 0 && std::abs(d) > 0) {
            const double turn = 0.5 * std::arg(d * d) / (2 * kPi * bitSecs);
            freq += std::max(0.04, 1.0 / (double)(nBits + 8)) * turn;
        }
        const double power = std::norm(p), a = std::max(0.01, 1.0 / (double)(nBits + 1));
        m2 += a * (power - m2);
        m4 += a * (power * power - m4);
        const double sig = std::sqrt(std::max(0.0, 2 * m2 * m2 - m4));
        st.snrDb = (float)(10 * std::log10(std::max(sig, 1e-9 * m2 + 1e-30) / std::max(m2 - sig, 1e-3 * m2 + 1e-30)));
        st.offsetHz = freq;
        st.clockPpm = (kPeriod / period - 1.0) * 1e6;
        nBits++;
        st.bits++;
        sinceFrame++;
        soft.push_back(d.real() / (float)std::max(m2, 1e-30));
        if (soft.size() > (size_t)(kRepeat * kFrameBits)) soft.erase(soft.begin());
        frameCheck(out);
        // what has been despread is no longer needed
        if (tau > 4.0 * kPeriod) {
            const size_t drop = (size_t)tau - 8;
            y.erase(y.begin(), y.begin() + (std::ptrdiff_t)std::min(drop, y.size()));
            tau -= (double)drop;
        }
        if (sinceFrame > (uint64_t)(3 * kRepeat * kFrameBits)) unlock();
    }

    // the wrong bits in the unique word that starts at `from`, against whichever of the two is closer
    int uwErrors(size_t from, bool& second) const {
        int n = 0;
        for (int i = 0; i < kUwBits; i++) n += (soft[from + (size_t)i] < 0) != (bool)(kUw >> (kUwBits - 1 - i) & 1);
        second = n > kUwBits / 2;
        return second ? kUwBits - n : n;
    }

    // does a frame end with this bit? The copy alone first, then with the earlier copies of it added
    void frameCheck(std::vector<Frame>& out) {
        if (soft.size() < (size_t)kFrameBits) return;
        const size_t from = soft.size() - kFrameBits;
        bool second = false;
        if (uwErrors(from, second) > 3) return;
        float sum[kFrameBits] = {};
        int copies = 0;
        for (int r = 0; r < kRepeat && (size_t)(r * kFrameBits) <= from; r++) {
            const size_t at = from - (size_t)(r * kFrameBits);
            bool s = false;
            if (uwErrors(at, s) > 5 || s != second) break;
            for (int i = 0; i < kFrameBits; i++) sum[i] += soft[at + (size_t)i];
            copies++;
            uint8_t hard[kFrameBits];
            for (int i = 0; i < kFrameBits; i++) hard[i] = sum[i] < 0;
            Frame f;
            if (!parseFrame(hard, f)) continue;
            sinceFrame = 0;
            const bool repeat = st.frames > 0 && nBits - lastAt < (uint64_t)(kRepeat * kFrameBits) && f.guid == last.guid && f.second == last.second &&
                                f.fields[0].info == last.fields[0].info && f.fields[1].info == last.fields[1].info;
            if (!repeat) {
                st.frames++;
                st.report.add(f);
                out.push_back(f);
                last = f;
                lastAt = nBits;
            }
            return;
        }
        if (copies == kRepeat) st.badFrames++;
    }
};

Rx::Rx(double chipRateHz, bool async) : p_(std::make_unique<Impl>(chipRateHz, async)) {}
Rx::~Rx() = default;
void Rx::push(const cf32* x, size_t n, std::vector<Frame>& out) {
    p_->filter(x, n);
    p_->run(out);
}
Stats Rx::stats() const { return p_->st; }
void Rx::reset() { p_->reset(); }

}
}
