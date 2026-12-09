// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN test signal generator: PPDU bits, a phase-continuous GFSK modulator and a small network's traffic.
#include "dect2/wisun/wisun_gen.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/wisun/wisun_rx.h"
#include <algorithm>
#include <cmath>
#include <random>

namespace dect2 {

std::vector<uint8_t> wisunPpduBits(const WisunGenFrame& f) {
    std::vector<uint8_t> psdu = f.mpdu;
    wisun::addFcs(psdu, f.fcs2);
    if (f.badFcs) psdu.back() ^= 0xFF;

    wisun::Phr phr;
    phr.modeSwitch = f.msError;
    phr.fcs2 = f.fcs2;
    phr.whitened = f.whiten;
    phr.length = (int)psdu.size();
    const uint16_t h = wisun::buildPhr(phr);
    if (f.whiten) wisun::whiten(psdu.data(), psdu.size());

    std::vector<uint8_t> bits;
    for (int i = 0; i < f.preambleOctets * 8; i++) bits.push_back((uint8_t)(i & 1));
    for (int i = 15; i >= 0; i--) bits.push_back((uint8_t)(wisun::kSfdUncoded >> i & 1));
    for (int i = 15; i >= 0; i--) bits.push_back((uint8_t)(h >> i & 1));
    for (uint8_t o : psdu)
        for (int i = 0; i < 8; i++) bits.push_back((uint8_t)(o >> i & 1));
    return bits;
}

namespace {

constexpr int kSteps = 256;          // pulse table points per bit
constexpr int kReach = 2;            // bits on each side that shape the current one

// Gaussian frequency pulse (BT 0.5), indexed by (offset from the bit centre + kReach + 0.5) * kSteps
const std::vector<float>& pulseTable() {
    static const std::vector<float> t = [] {
        std::vector<float> v((size_t)((2 * kReach + 1) * kSteps + 1));
        for (size_t i = 0; i < v.size(); i++) v[i] = (float)genutil::gfskPulse((double)i / kSteps - (kReach + 0.5), 0.5);
        return v;
    }();
    return t;
}

} // namespace

struct WisunGenerator::Impl {
    WisunGenConfig cfg;
    genutil::NoiseSource noise;
    std::vector<std::vector<uint8_t>> bits;   // per frame
    float sigma = 0;
    double phase = 0;
    size_t frame = 0;            // the frame being sent or sent next
    uint64_t silence = 0;        // samples of silence before it
    uint64_t pos = 0;            // sample inside it
    bool done = false;

    explicit Impl(const WisunGenConfig& c) : cfg(c), noise(c.seed) {
        for (const WisunGenFrame& f : cfg.frames) bits.push_back(wisunPpduBits(f));
        if (cfg.snrDb < 99) {
            const double total = cfg.amp * cfg.amp / std::pow(10.0, cfg.snrDb / 10) * cfg.rate / 400e3;
            sigma = (float)std::sqrt(total / 2);
        }
        silence = (uint64_t)std::llround(std::max(0.0, cfg.leadSec) * cfg.rate);
        done = cfg.frames.empty();
    }

    // adds up to n samples of the current frame into out; returns how many were covered
    size_t send(cf32* out, size_t n) {
        const WisunGenFrame& f = cfg.frames[frame];
        const std::vector<uint8_t>& b = bits[frame];
        const std::vector<float>& pulse = pulseTable();
        const int nbits = (int)b.size();
        const double perSample = f.bitRate * (1 + cfg.clockPpm * 1e-6) / cfg.rate;   // bits
        // one extra bit on each side carries the amplitude ramp
        const uint64_t len = (uint64_t)std::ceil((nbits + 2) / perSample);
        const double toRad = 2 * math::kPi / cfg.rate;
        const double carrier = ((f.mhz - cfg.centerMhz) * 1e6 + cfg.cfoHz + f.cfoHz) * toRad;
        const double dev = f.modIndex * f.bitRate / 2 * toRad;
        const float amp = (float)(cfg.amp * f.ampScale);

        size_t i = 0;
        for (; i < n && pos < len; i++, pos++) {
            const double u = (double)pos * perSample - 1;       // bit time, 0 at the first bit
            const int k = (int)std::floor(u);
            const double frac = u - k;
            float shape = 0;
            for (int d = -kReach; d <= kReach; d++) {
                const int j = std::min(std::max(k + d, 0), nbits - 1);
                const size_t at = (size_t)((frac - 0.5 - d + kReach + 0.5) * kSteps);
                shape += b[(size_t)j] ? pulse[at] : -pulse[at];
            }
            const float env = (float)std::max(0.0, std::min({1.0, u + 1, nbits + 1 - u}));
            out[i] += genutil::fastPolar(phase) * (amp * env);
            phase += carrier + dev * shape;
            if (phase >= 2 * math::kPi || phase < 0) phase -= std::floor(phase / (2 * math::kPi)) * 2 * math::kPi;
        }
        if (pos >= len) {
            pos = 0;
            silence = (uint64_t)std::llround(std::max(0.0, f.gapSec) * cfg.rate);
            if (++frame == cfg.frames.size()) {
                frame = 0;
                done = !cfg.loop;
            }
        }
        return i;
    }
};

WisunGenerator::WisunGenerator(const WisunGenConfig& cfg) : p_(new Impl(cfg)) {}
WisunGenerator::~WisunGenerator() = default;

void WisunGenerator::generate(cf32* out, size_t n) {
    Impl& s = *p_;
    std::fill(out, out + n, cf32(0, 0));
    size_t i = 0;
    while (i < n) {
        if (s.silence) {
            const size_t run = (size_t)std::min<uint64_t>(s.silence, n - i);
            s.silence -= run;
            i += run;
        } else if (s.done) {
            break;
        } else {
            i += s.send(out + i, n - i);
        }
    }
    if (s.sigma > 0) s.noise.add(out, n, s.sigma);
}

std::vector<WisunGenFrame> wisunTestSchedule(double centerMhz, double spanMhz) {
    using namespace wisun;
    const auto anz = plansOf("ANZ");
    const ChannelPlan& narrow = anz[0];   // operating class 1
    const ChannelPlan& wide = anz[1];     // operating class 2

    std::vector<double> hops;
    for (int ch = 0; ch < wide.channels; ch++)
        if (std::fabs(channelMhz(wide, ch) - centerMhz) <= spanMhz + 1e-9) hops.push_back(channelMhz(wide, ch));
    if (hops.empty()) hops.push_back(centerMhz);
    std::mt19937 rng(0x5753);             // fixed: the same order every time and on every platform
    for (size_t i = hops.size() - 1; i > 0; i--) std::swap(hops[i], hops[rng() % (i + 1)]);

    struct Node {
        uint64_t eui;
        double ampScale, cfoHz;
    };
    const Node br{0x00124BFFFE1A2B3CULL, 1.0, 3000}, router{0x000D6FFFFE445566ULL, 0.6, -5000}, meter{0x02A1B2FFFEC3D4E5ULL, 0.4, 8000};
    const uint16_t pan = 0x7A31;
    const char* name = "OnAir-Test-FAN";

    std::vector<WisunGenFrame> out;
    auto send = [&](const Node& from, Build b, double gapSec = 0.004) {
        b.src = from.eui;
        b.ufsi = (uint32_t)(0x2F31 * (out.size() + 1)) & 0xFFFFFF;
        WisunGenFrame f;
        f.mpdu = buildMpdu(b);
        f.mhz = hops[out.size() % hops.size()];
        f.ampScale = from.ampScale;
        f.cfoHz = from.cfoHz;
        f.gapSec = gapSec;
        out.push_back(std::move(f));
    };
    auto broadcast = [&](int utt) {
        Build b;
        b.utt = utt;
        b.srcPanPresent = true;
        b.pan = pan;
        return b;
    };
    auto unicastSchedule = [](Build& b) {
        b.us.present = true;
        b.us.dwellMs = 255;
        b.us.chPlan = 0;
        b.us.regDomain = 0x08;
        b.us.opClass = 2;
        b.us.chFunction = 2;
    };
    auto filler = [](size_t n) {
        std::vector<uint8_t> v(n);
        for (size_t i = 0; i < n; i++) v[i] = (uint8_t)(i * 73 + n * 11 + 0x3D);
        return v;
    };

    // PAN advertisements and an advertisement solicit
    for (int i = 0; i < 2; i++) {
        Build b = broadcast(PA);
        unicastSchedule(b);
        b.panIe = true;
        b.panSize = 3;
        b.routingCost = i ? 128 : 0;
        b.tpsVersion = 2;
        b.netName = name;
        if (!i) b.phyModes = {3, 5};
        send(i ? router : br, b);
    }
    {
        Build b = broadcast(PAS);
        b.pan = 0xFFFF;
        unicastSchedule(b);
        b.netName = name;
        send(meter, b);
    }
    // the meter authenticates through the router
    for (int i = 0; i < 2; i++) {
        Build b;
        b.utt = Eapol;
        b.dst = i ? meter.eui : router.eui;
        b.seq = i + 1;
        b.ea = br.eui;
        b.mpxId = 1;
        b.kmpId = 1;
        if (i) b.payload = {0x03, 0x00, 0x00, 0x06, 0x01, 0x02, 0x00, 0x06, 0x0D, 0x20};   // EAP request, TLS start
        else b.payload = {0x03, 0x00, 0x00, 0x05, 0x02, 0x01, 0x00, 0x05, 0x01};          // EAP response, identity
        send(i ? router : meter, b);
    }
    send(meter, broadcast(PCS));

    // PAN configuration, secured
    uint32_t brCounter = 417967;
    for (int i = 0; i < 2; i++) {
        Build b = broadcast(PC);
        b.secured = true;
        b.frameCounter = i ? 736547 : brCounter++;
        b.bt = true;
        b.bsn = 0x3995 + i;
        b.bio = 0xB5;
        b.lbc = true;
        b.payload = filler(77);
        send(i ? router : br, b);
    }
    // three meter readings, each acknowledged
    for (int i = 0; i < 3; i++) {
        Build d;
        d.dst = router.eui;
        d.secured = true;
        d.seq = 10 + i;
        d.ackReq = true;
        d.frameCounter = (uint32_t)(10 + i);
        d.payload = filler((size_t)(40 + 10 * i));
        send(meter, d, 0.002);
        Build a;
        a.utt = AckFrame;
        a.dst = meter.eui;
        a.seq = 10 + i;
        a.rslDbm = -88 + i;
        send(router, a);
    }
    {
        Build b;
        b.secured = true;
        b.seq = 0x55;
        b.frameCounter = brCounter;
        b.bt = true;
        b.bsn = 0x3996;
        b.bio = 0x16;
        b.payload = filler(90);
        send(br, b);
    }
    // one frame at the 50 kbit/s base rate, on an operating class 1 channel
    send(router, broadcast(PCS), 0.006);
    WisunGenFrame& slow = out.back();
    const int ch = (int)std::lround((slow.mhz - narrow.ch0Mhz) * 1000 / narrow.spacingKhz);
    slow.mhz = channelMhz(narrow, std::min(std::max(ch, 0), narrow.channels - 1));
    slow.bitRate = narrow.rates[0].bitRate;
    slow.modIndex = narrow.rates[0].modIndex;
    return out;
}

namespace {

class WisunSynth : public ModeSynth {
public:
    WisunSynth(const WisunGenConfig& c) : rate_(c.rate), gen_(c) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override { gen_.generate(out, n); }
private:
    double rate_;
    WisunGenerator gen_;
};

} // namespace

std::unique_ptr<ModeSynth> makeWisunSynth(const SynthConfig& cfg, double sampleRate) {
    if (sampleRate <= 0) return nullptr;
    WisunGenConfig c;
    c.rate = sampleRate;
    c.centerMhz = wisunTuning().defMhz;
    c.snrDb = cfg.snrDb;
    c.cfoHz = cfg.cfoHz;
    c.frames = wisunTestSchedule(c.centerMhz, std::min(6.0, 0.4 * sampleRate / 1e6));
    return std::make_unique<WisunSynth>(c);
}

} // namespace dect2
