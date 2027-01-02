// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2027 Kristijonas Adomaitis and OnAir contributors

#include "dect2/navdat/navdat_synth.h"
#include "dect2/common/crc.h"
#include "dect2/common/mathconst.h"
#include "dect2/dsp/gen_util.h"
#include "dect2/dsp/strobe_bank.h"
#include "dect2/navdat/navdat_files.h"
#include "dect2/navdat/navdat_gen.h"
#include "dect2/navdat/navdat_rx.h"
#include <algorithm>
#include <cmath>
#include <deque>

namespace dect2 {
using namespace navdat;

const std::string& navdatDemoText() {
    static const std::string t =
        "TEST TEST TEST\n"
        "ONAIR SDR DEMO SIGNAL. THIS IS NOT A WARNING.\n"
        "TEST 001. EXAMPLE BAY. LIGHT BUOY NUMBER 7 IN 00-00.0N 000-00.0E IS UNLIT.\n"
        "TEST 002. EXAMPLE SOUND. CABLE WORK UNTIL FURTHER NOTICE. SHIPS KEEP 1 MILE CLEAR.\n"
        "THE PLACES DO NOT EXIST. NO ACTION IS NEEDED.\n"
        "END OF TEST\n";
    return t;
}
// a zip with one stored file
static std::vector<uint8_t> zipOf(const std::string& name, const std::string& data) {
    std::vector<uint8_t> z;
    const auto put = [&](uint32_t v, int bytes) { for (int i = 0; i < bytes; i++) z.push_back((uint8_t)(v >> 8 * i)); };
    const uint32_t size = (uint32_t)data.size(), crc = crc::crc32((const uint8_t*)data.data(), data.size());
    const auto common = [&] {   // version, flags, method, time, date (1 January 1980), CRC, sizes, lengths of the name and of the extra field
        put(20, 2); put(0, 2); put(0, 2); put(0, 2); put(33, 2); put(crc, 4); put(size, 4); put(size, 4); put((uint32_t)name.size(), 2); put(0, 2);
    };
    put(0x04034B50, 4); common();
    z.insert(z.end(), name.begin(), name.end());
    z.insert(z.end(), data.begin(), data.end());
    const uint32_t list = (uint32_t)z.size();
    put(0x02014B50, 4); put(20, 2); common(); put(0, 2); put(0, 2); put(0, 2); put(0, 4); put(0, 4);   // comment, disk, attributes, place of the file
    z.insert(z.end(), name.begin(), name.end());
    const uint32_t end = (uint32_t)z.size();
    put(0x06054B50, 4); put(0, 2); put(0, 2); put(1, 2); put(1, 2); put(end - list, 4); put(list, 4); put(0, 2);
    return z;
}
const std::vector<uint8_t>& navdatDemoFile() {
    static const std::vector<uint8_t> f = [] {
        std::string s = "TEST FILE OF THE ONAIR SDR DEMO SIGNAL\n\n";
        for (int h = 0; h < 24; h += 2) s += "TEST " + std::to_string(h) + " UTC: EXAMPLE BAY, WIND CALM, SEA SMOOTH\n";
        return zipOf("test.txt", s);
    }();
    return f;
}

namespace {

class NavdatSynth : public ModeSynth {
public:
    NavdatSynth(const SynthConfig& cfg, double rate) : rate_(rate), noise_(18) {
        const double snr = std::clamp(cfg.snrDb < -100 ? 60.0 : cfg.snrDb, -30.0, 60.0);
        const double noise = std::pow(10, -snr / 10) * rate / 10000;   // the power beside a signal of 1
        cfg_.mis.qam = 4;                                              // the rest is the default: mode A, 10 kHz, rate 1/2
        cfg_.rate = rate;
        cfg_.level = (float)std::min(0.2, 0.25 / std::sqrt(noise));
        sigma_ = (float)(cfg_.level * std::sqrt(noise / 2));
        mixer_.set(2 * math::kPi * (cfg.cfoHz - tuneOffsetAt(navdatTuning(), rate)) / rate);
        gen_ = std::make_unique<NavdatGenerator>(cfg_, [this] { return packet(); });
    }
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override {
        gen_->generate(out, n);
        mixer_.mix(out, n, out);
        noise_.add(out, n, sigma_);
    }

private:
    std::vector<uint8_t> packet() {
        if (queue_.empty()) {
            const std::string& t = navdatDemoText();
            add(kNavdatDemoText, 0, std::vector<uint8_t>(t.begin(), t.end()), false);
            add(kNavdatDemoFile, 2, navdatDemoFile(), true);
            round_ = round_ % 15 + 1;
        }
        std::vector<uint8_t> p = std::move(queue_.front());
        queue_.pop_front();
        return p;
    }
    void add(int number, int type, const std::vector<uint8_t>& file, bool toggle) {
        for (int i = 0; i < 2; i++) queue_.emplace_back();   // two packets of filler before each message
        MessageHead h;
        h.number = number; h.type = type; h.subject = 1; h.count = round_;
        const int bytes = gen_->coding().packetBytes;
        for (const Bits& b : splitMessage(h, file.data(), file.size(), bytes, cfg_.assume.crcData, toggle)) {
            std::vector<uint8_t> p((size_t)bytes);
            for (size_t i = 0; i < b.size(); i++) p[i / 8] = (uint8_t)(p[i / 8] << 1 | b[i]);
            queue_.push_back(std::move(p));
        }
    }

    double rate_;
    GenConfig cfg_;
    float sigma_ = 0;
    int round_ = 1;
    std::deque<std::vector<uint8_t>> queue_;
    std::unique_ptr<NavdatGenerator> gen_;
    dsp::BlockMixer mixer_;
    genutil::NoiseSource noise_;
};

} // namespace

std::unique_ptr<ModeSynth> makeNavdatSynth(const SynthConfig& cfg, double sampleRate) {
    if (!(sampleRate >= navdatTuning().minSampleRate - 1)) return nullptr;
    return std::make_unique<NavdatSynth>(cfg, sampleRate);
}

} // namespace dect2
