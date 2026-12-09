// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The previous receive path (IQ to model names) behind one call, for the test that compares it with the engine's on the same samples.
#pragma once
#include "old_decode.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>
#include <set>

extern "C" {
#include "baseband.h"
#include "pulse_data.h"
#include "pulse_detect.h"
}

namespace oldlib {

// Auto level on, one run per call, the input rate used as it is (up to 1.5 Msps).
inline std::set<std::string> receive(const std::vector<std::complex<float>>& x, uint32_t rate, std::vector<std::string>* diag = nullptr) {
    std::set<std::string> models;
    std::vector<r_device> devs;
    for (unsigned i = 0; i < onair_rtl433_device_count(); i++) {
        const r_device* src = onair_rtl433_device(i);
        if (!src || !src->decode_fn || src->disabled || src->create_fn) continue;
        r_device d = *src;
        d.protocol_num = i + 1;
        d.verbose = 0;
        d.verbose_bits = 0;
        d.log_fn = nullptr;
        d.output_ctx = &models;
        d.output_fn = [](r_device* dev, data_t* data) {
            for (const data_t* f = data; f; f = f->next)
                if (f->type == DATA_STRING && !std::strcmp(f->key, "model"))
                    static_cast<std::set<std::string>*>(dev->output_ctx)->insert((const char*)f->value.v_ptr);
            data_free(data);
        };
        devs.push_back(d);
    }

    baseband_init();
    pulse_detect_t* det = pulse_detect_create();
    pulse_data_t* ook = (pulse_data_t*)std::calloc(1, sizeof(pulse_data_t));
    pulse_data_t* fsk = (pulse_data_t*)std::calloc(1, sizeof(pulse_data_t));
    filter_state_t lp;
    demodfm_state_t fm;
    std::memset(&lp, 0, sizeof lp);
    std::memset(&fm, 0, sizeof fm);
    baseband_low_pass_filter_reset(&lp);
    baseband_demod_FM_reset(&fm);
    const float minLevel = -12.1442f, minSnr = 9.0f;
    pulse_detect_set_levels(det, 0, 0.0f, minLevel, minSnr, 0);

    auto decode = [&](const pulse_data_t* p, bool isFsk) {
        if (diag) {
            std::string t = std::string(isFsk ? "old FSK" : "old OOK") + " package: " + std::to_string(p->num_pulses) + " pulses, tones " + std::to_string(p->fsk_f1_est) + "/" + std::to_string(p->fsk_f2_est) + ":";
            for (unsigned i = 0; i < p->num_pulses && i < 8; i++) t += " " + std::to_string(p->pulse[i]) + "/" + std::to_string(p->gap[i]);
            diag->push_back(t);
        }
        int events = 0;
        unsigned next = 0;
        for (unsigned prio = 0; !events && prio < 0xffffffffu; prio = next) {
            next = 0xffffffffu;
            for (auto& d : devs) {
                if (d.priority > prio && d.priority < next) next = d.priority;
                if (d.priority != prio) continue;
                switch (d.modulation) {
                case OOK_PULSE_PCM: if (!isFsk) events += pulse_slicer_pcm(p, &d); break;
                case OOK_PULSE_PPM: if (!isFsk) events += pulse_slicer_ppm(p, &d); break;
                case OOK_PULSE_PWM: if (!isFsk) events += pulse_slicer_pwm(p, &d); break;
                case OOK_PULSE_MANCHESTER_ZEROBIT: if (!isFsk) events += pulse_slicer_manchester_zerobit(p, &d); break;
                case OOK_PULSE_PIWM_RAW: if (!isFsk) events += pulse_slicer_piwm_raw(p, &d); break;
                case OOK_PULSE_PIWM_DC: if (!isFsk) events += pulse_slicer_piwm_dc(p, &d); break;
                case OOK_PULSE_DMC: if (!isFsk) events += pulse_slicer_dmc(p, &d); break;
                case OOK_PULSE_PWM_OSV1: if (!isFsk) events += pulse_slicer_osv1(p, &d); break;
                case OOK_PULSE_NRZS: if (!isFsk) events += pulse_slicer_nrzs(p, &d); break;
                case OOK_PULSE_RZI: if (!isFsk) events += pulse_slicer_rzi(p, &d); break;
                case FSK_PULSE_PCM: if (isFsk) events += pulse_slicer_pcm(p, &d); break;
                case FSK_PULSE_PWM: if (isFsk) events += pulse_slicer_pwm(p, &d); break;
                case FSK_PULSE_MANCHESTER_ZEROBIT: if (isFsk) events += pulse_slicer_manchester_zerobit(p, &d); break;
                default: break;
                }
            }
        }
    };

    std::vector<uint8_t> u8;
    std::vector<uint16_t> env;
    std::vector<int16_t> am, fmb;
    uint64_t pos = 0;
    float autoLevel = 0, noise = 0;
    auto process = [&](size_t n) {
        if (n) {
            env.resize(n);
            am.resize(n);
            fmb.resize(n);
            const float avg = envelope_detect_nolut(u8.data(), env.data(), (uint32_t)n);
            if (autoLevel == 0.0f) autoLevel = minLevel;
            if (noise == 0.0f) noise = autoLevel - 3.0f;
            if (avg < noise + 3.0f) {
                noise = (noise * 7 + avg) / 8;
                if (noise < minLevel - 3.0f && std::fabs(autoLevel - noise - 3.0f) > 1.0f) {
                    autoLevel = noise + 3.0f;
                    pulse_detect_set_levels(det, 0, 0.0f, autoLevel, minSnr, 0);
                }
            } else noise = (noise * 31 + avg) / 32;
            baseband_low_pass_filter(&lp, env.data(), am.data(), (uint32_t)n);
            baseband_demod_FM(&fm, u8.data(), fmb.data(), (uint32_t)n, rate, FSK_PULSE_DETECT_OLD ? 0.2f : 0.1f);   // as the previous receiver chose it
        }
        for (int type = PULSE_DATA_OOK; type;) {
            type = pulse_detect_package(det, am.data(), fmb.data(), (int)n, rate, pos, ook, fsk, FSK_PULSE_DETECT_OLD);
            if (type == PULSE_DATA_OOK) decode(ook, false);
            else if (type == PULSE_DATA_FSK) decode(fsk, true);
        }
        pos += n;
        u8.clear();
    };
    auto byte = [](float v) { return (uint8_t)std::min(255.f, std::max(0.f, std::floor(v * 127.5f + 127.5f + 0.5f))); };
    for (const auto& v : x) {
        u8.push_back(byte(v.real()));
        u8.push_back(byte(v.imag()));
        if (u8.size() / 2 >= 32768) process(32768);
    }
    if (!u8.empty()) process(u8.size() / 2);
    process(0);

    pulse_detect_free(det);
    std::free(ook);
    std::free(fsk);
    return models;
}

}  // namespace oldlib
