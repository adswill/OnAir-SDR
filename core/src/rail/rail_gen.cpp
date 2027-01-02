// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/rail/rail_gen.h"
#include "dect2/rail/rail_rx.h"
#include "dect2/common/crc.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/dsp/rrc.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace dect2 {
namespace rail::gen {
namespace {

constexpr double kTau = 2 * math::kPi;

unsigned gfMul(unsigned a, unsigned b, int bits, unsigned poly) {
    unsigned r = 0;
    for (; b; b >>= 1) {
        if (b & 1) r ^= a;
        a <<= 1;
        if (a >> bits) a ^= poly;
    }
    return r;
}
// four check symbols by long division; gen: the generator without its leading 1
Bytes check4(const Bytes& d, const unsigned (&gen)[4], int bits, unsigned poly) {
    Bytes r(4, 0);
    for (uint8_t v : d) {
        const unsigned f = v ^ r[0];
        for (size_t i = 0; i < 4; i++) r[i] = uint8_t((i < 3 ? r[i + 1] : 0) ^ gfMul(f, gen[i], bits, poly));
    }
    return r;
}

} // namespace

Bytes atcsDatagram(const std::string& to, const std::string& from, int label, const Bytes& data) {
    Bytes g{0xA9, 1, 2, 4, 0, uint8_t(from.size() << 4 | to.size())};
    std::string d = to + from;
    if (d.size() & 1) d += ':';
    const auto nibble = [](char c) { return c == '0' ? 10 : c == ':' ? 0 : c - '0'; };
    for (size_t i = 0; i < d.size(); i += 2) g.push_back(uint8_t(nibble(d[i]) << 4 | nibble(d[i + 1])));
    for (int v : {0, 14, 2, 2, label >> 8, label & 255, 1}) g.push_back(uint8_t(v));
    g.insert(g.end(), data.begin(), data.end());
    return g;
}

Bytes atcsBits(const Bytes& g) {
    const size_t bits = (g.size() + 7) * 8, blocks = (bits + 59) / 60;
    Bytes o{5, uint8_t(blocks * 60 - bits), uint8_t(blocks)};
    const auto seal = [&](size_t from) {
        const unsigned c = crc::crc16X25(&o[from], o.size() - from);
        o.push_back(uint8_t(c)); o.push_back(uint8_t(c >> 8));
    };
    seal(0);
    o.insert(o.end(), g.begin(), g.end());
    seal(5);
    o.resize(o.size() + 8, 0);
    constexpr int kOffset[16] = {0x1C, 0x12, 0x13, 0x0E, 0x1F, 0x06, 0x16, 0x1C, 0x16, 0x1C, 0x16, 0x1C, 0x01, 0x06, 0x1C, 0x0C};
    Bytes air;
    for (int i = 0; i < 40; i++) air.push_back(!(i & 1));
    for (int i = 39; i >= 0; i--) air.push_back(0x07092A446FULL >> i & 1);
    for (size_t b = 0; b < blocks; b++) {
        Bytes c(12, 0);
        for (size_t i = 0; i < 60; i++) { const size_t k = b * 60 + i; c[i / 5] = uint8_t(c[i / 5] | (o[k / 8] >> k % 8 & 1) << i % 5); }
        const Bytes r = check4(c, {0x0A, 0x1D, 0x0A, 0x01}, 5, 0x25);
        c.insert(c.end(), r.begin(), r.end());
        for (size_t i = 0, n = 0; i < 85; i++) {
            if (i % 16 == 15) { air.push_back(1); continue; }
            air.push_back((c[n / 5] ^ kOffset[15 - n / 5]) >> n % 5 & 1);
            n++;
        }
    }
    return air;
}

std::vector<cf32> fsk(const Bytes& bits, double rate, double hz, double dev, double ppm) {
    const double spb = rate / (4800 * (1 + ppm * 1e-6));
    double ph = 0;
    std::vector<cf32> x(size_t(double(bits.size()) * spb));
    for (size_t i = 0; i < x.size(); i++) {
        ph += kTau * (hz + (bits[std::min(bits.size() - 1, size_t(double(i) / spb))] ? -dev : dev)) / rate;
        x[i] = std::polar(1.f, float(std::remainder(ph, kTau)));
    }
    return x;
}

Bytes ptcBits(int type, Bytes d, bool inverted) {
    const unsigned c = crc::lsbBytes<0xA001>(d.data(), d.size(), 0);
    d.push_back(uint8_t(c)); d.push_back(uint8_t(c >> 8));
    uint32_t h = uint32_t(d.size()) << 15 | 1u << 11 | uint32_t(type) << 3, r = h;
    for (int b = 23; b >= 3; b--) if (r >> b & 1) r ^= 0xBu << (b - 3);
    h |= r;
    Bytes bits;
    for (int i = 63; i >= 0; i--) bits.push_back(0xF337EEB637660672ULL >> i & 1);
    unsigned s = h & 63;
    for (int i = 23; i >= 0; i--) {
        s = (s << 1 | (h >> i & 1)) & 127;
        bits.push_back(uint8_t(std::popcount(s & 0x6Du) & 1));
        bits.push_back(uint8_t(std::popcount(s & 0x4Fu) & 1));
    }
    std::vector<Bytes> blocks;
    for (size_t b = 0; b <= d.size() / 12; b++) {
        Bytes k(d.begin() + std::ptrdiff_t(12 * b), d.begin() + std::ptrdiff_t(std::min(d.size(), 12 * b + 12)));
        const Bytes p = check4(k, {15, 54, 120, 64}, 8, 0x11D);
        k.insert(k.end(), p.begin(), p.end());
        blocks.push_back(k);
    }
    for (size_t i = 0; i < 16; i++) for (const Bytes& b : blocks) if (i < b.size()) for (int k = 7; k >= 0; k--) bits.push_back(b[i] >> k & 1);
    if (inverted) for (size_t i = 0; i < bits.size(); i += 2) bits[i] ^= 1;
    return bits;
}

Bytes ptcWayside(uint64_t unit, int sequence, const Bytes& status) {
    Bytes d(5);
    for (size_t i = 5; i-- > 0; unit >>= 8) d[i] = uint8_t(unit);
    for (int v : {0x86, 0x23, sequence}) d.push_back(uint8_t(v));
    d.insert(d.end(), status.begin(), status.end());
    for (uint8_t v : {1, 2, 3, 4}) d.push_back(v);   // where the authentication code goes: not one
    return d;
}

std::vector<cf32> psk(const Bytes& bits, double rate, double hz, int baud, double ppm) {
    const double sps = rate / (baud * (1 + ppm * 1e-6)), lead = 5 * sps;
    std::vector<cf32> x(size_t(double(bits.size() / 2) * sps + 2 * lead));
    double ph = 0;
    for (size_t k = 0; k < bits.size() / 2; k++) {
        ph += (bits[2 * k + 1] ? 3 : 1) * (bits[2 * k] ? -1 : 1) * kTau / 8;
        const cf32 a = std::polar(1.f, float(ph));
        const double c = lead + double(k) * sps;
        for (size_t i = size_t(c - 5 * sps + 1); double(i) < c + 5 * sps && i < x.size(); i++) x[i] += a * float(dsp::rrc((double(i) - c) / sps, 0.5));
    }
    for (size_t i = 0; i < x.size(); i++) x[i] *= std::polar(1.f, float(std::remainder(kTau * hz * double(i) / rate, kTau)));
    return x;
}

} // namespace rail::gen

namespace {
using namespace rail;

// The bursts are made once at a low rate and placed on their channels while the loop plays
class RailSynth : public ModeSynth {
public:
    RailSynth(System system, const SynthConfig& cfg, double rate) : rate_(rate), down_(std::max(1, (int)(rate / kBurstRate))), noise_(11) {
        const bool atcs = system == System::Atcs;
        const double low = rate / down_, tuned = -tuneOffsetAt(railTuning(system), rate), half = atcs ? 6000 : 12000;
        const auto event = [&](double sec, double hz, std::vector<cf32> x) {
            x.push_back({0, 0});   // the interpolation reads one more
            events_.push_back({(uint64_t)(sec * rate), hz, std::move(x)});
        };
        if (atcs) atcsLoop(event, low); else ptcLoop(event, low);
        loop_ = (uint64_t)(kLoopSec * rate);
        const auto fits = [&](const Event& e) { return std::fabs(tuned + e.hz + cfg.cfoHz) + half <= rate / 2; };
        if (std::any_of(events_.begin(), events_.end(), fits)) std::erase_if(events_, [&](const Event& e) { return !fits(e); });
        else {   // a capture too narrow for the channel plan: one station on the tuned channel
            const double first = events_.front().hz;
            std::erase_if(events_, [&](const Event& e) { return e.hz != first; });
            for (Event& e : events_) e.hz = 0;
        }
        for (Event& e : events_) e.hz += tuned + cfg.cfoHz;
        const double snr = std::clamp(cfg.snrDb < -100 ? 60.0 : cfg.snrDb, -30.0, 60.0);
        const double noise = std::pow(10, -snr / 10) * rate / (atcs ? 12500 : 25000);   // the power beside a signal of 1
        gain_ = (float)std::min(0.2, 0.25 / std::sqrt(noise));
        sigma_ = (float)(gain_ * std::sqrt(noise / 2));
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        std::fill(out, out + n, cf32(0, 0));
        for (size_t done = 0; done < n;) {
            const size_t m = (size_t)std::min<uint64_t>(std::min<size_t>(n - done, 4096), loop_ - at_);
            for (const Event& e : events_) play(e, out + done, m);
            done += m;
            at_ = (at_ + m) % loop_;
        }
        noise_.add(out, n, sigma_);
    }

private:
    static constexpr double kBurstRate = 480000, kLoopSec = 4;
    struct Event { uint64_t start; double hz; std::vector<cf32> x; };   // hz: from the mode's default frequency, in the end from the capture's centre

    void play(const Event& e, cf32* out, size_t n) const {
        const uint64_t end = e.start + (e.x.size() - 1) * (uint64_t)down_, from = std::max(at_, e.start), to = std::min(at_ + n, end);
        if (from >= to) return;
        const double step = 2 * math::kPi * e.hz / rate_;
        cf32 turn = std::polar(gain_, (float)std::remainder(step * (double)(from - e.start), 2 * math::kPi));
        const cf32 by = std::polar(1.f, (float)step);
        const float part = 1.f / (float)down_;
        size_t k = (size_t)((from - e.start) / (uint64_t)down_);
        int in = (int)((from - e.start) % (uint64_t)down_);
        for (uint64_t i = from; i < to; i++) {
            const cf32 v = e.x[k] + (e.x[k + 1] - e.x[k]) * ((float)in * part);
            out[i - at_] += cf32(v.real() * turn.real() - v.imag() * turn.imag(), v.real() * turn.imag() + v.imag() * turn.real());
            turn = cf32(turn.real() * by.real() - turn.imag() * by.imag(), turn.real() * by.imag() + turn.imag() * by.real());
            if (++in == down_) { in = 0; k++; }
        }
    }
    // Channels 1, 3, 4 and 5: an office and three field units
    template <class F> static void atcsLoop(F&& event, double low) {
        const std::string office = "2802010001", a = "78020120340102", b = "78020120350102", c = "78020150110103";
        const auto send = [&](double sec, double hz, double dev, const std::string& to, const std::string& from, int label, const gen::Bytes& data) {
            event(sec, hz, gen::fsk(gen::atcsBits(gen::atcsDatagram(to, from, label, data)), low, 0, dev));
        };
        send(0.10, 450e3, 2000, a, office, kAtcsControl, {7, 1, 8, 0x55});
        send(0.40, 450e3, 2000, office, a, kAtcsIndication, {3, 5, 0x81, 0x02, 0x13});
        send(2.40, 450e3, 2000, office, a, kAtcsIndication, {3, 5, 0x80, 0x06, 0x13});
        send(0.90, -550e3, 2000, b, office, kAtcsRecall, {});
        send(1.20, -550e3, 2000, office, b, kAtcsIndication, {3, 5, 0x11, 0x40, 0x02});
        send(3.20, -550e3, 2000, office, b, kAtcsIndication, {3, 5, 0x11, 0x41, 0x02});
        send(1.70, -450e3, -2500, office, c, kAtcsIndication, {2, 8, 0x3C, 0x01});
        send(2.90, 500e3, 2000, c, office, kAtcsControl, {7, 1, 8, 0x2A});
    }
    // Channels 131, 136, 144 and 120: wayside units, a base station, a message between two radios
    template <class F> static void ptcLoop(F&& event, double low) {
        const auto send = [&](double sec, double hz, int baud, int type, const gen::Bytes& data, bool inverted = false) {
            event(sec, hz, gen::psk(gen::ptcBits(type, data, inverted), low, 0, baud));
        };
        send(0.20, -37500, 8000, 0x31, gen::ptcWayside(802012345678ULL, 1, {0xAA, 0x5A}));
        send(2.20, -37500, 8000, 0x31, gen::ptcWayside(802012345678ULL, 2, {0xAA, 0x7A}));
        send(0.70, 87500, 16000, 0x31, gen::ptcWayside(802012345702ULL, 1, {0x0F}), true);
        send(2.70, 87500, 16000, 0x31, gen::ptcWayside(802012345702ULL, 2, {0x0E}), true);
        send(1.00, 287500, 16000, 0x02, {0x01, 0x20, 0x34, 0, 0, 0, 0, 0});
        send(1.50, 287500, 16000, 0x05, {0x01, 0x20, 0x34, 7, 0, 0, 0, 0, 0, 0});
        send(3.20, -312500, 16000, 0x70, {0x01, 0x20, 0x34, 0x02, 0x11, 0x05, 0, 9, 'D', 'E', 'M', 'O', ' ', 'O', 'N', 'L', 'Y'});
    }

    double rate_;
    int down_;
    std::vector<Event> events_;
    uint64_t loop_ = 1, at_ = 0;
    float gain_ = 0, sigma_ = 0;
    genutil::NoiseSource noise_;
};

} // namespace

std::unique_ptr<ModeSynth> makeRailSynth(System system, const SynthConfig& cfg, double sampleRate) {
    if (!(sampleRate >= railTuning(system).minSampleRate - 1)) return nullptr;
    return std::make_unique<RailSynth>(system, cfg, sampleRate);
}

} // namespace dect2
