// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "fake_hydrasdr.h"
#include <chrono>
#include <thread>

struct Transfer { void* device; void* ctx; void* samples; int count; uint64_t dropped; int type; };
struct Device {
    std::thread th;
    std::atomic<bool> run{false};
};
static FakeHydra state;
FAKE_API FakeHydra* fake_hydra() { return &state; }

static void halt(Device* d) {
    d->run = false;
    if (d->th.joinable()) d->th.join();
}
#define SET(name, field) FAKE_API int name(Device*, uint8_t v) { state.field = v; return 0; }
FAKE_API int hydrasdr_open(Device** d) { if (state.unplugged) return -5; *d = new Device; state.opens++; return 0; }
FAKE_API int hydrasdr_open_sn(Device** d, uint64_t) { return hydrasdr_open(d); }
FAKE_API int hydrasdr_close(Device* d) { halt(d); delete d; state.biasAtClose = state.bias.load(); state.closes++; return 0; }
FAKE_API int hydrasdr_list_devices(uint64_t* s, int n) { if (s && n > 0) s[0] = 0x1122334455667788ull; return 1; }
FAKE_API int hydrasdr_get_samplerates(Device*, uint32_t* b, uint32_t n) {
    const uint32_t r[3] = {10000000, 2500000, 5000000};
    if (n == 0) *b = 3;
    else for (uint32_t i = 0; i < n && i < 3; i++) b[i] = r[i];
    return 0;
}
FAKE_API int hydrasdr_set_samplerate(Device*, uint32_t r) { state.rate = (int)r; return 0; }
FAKE_API int hydrasdr_set_sample_type(Device*, int t) { return t == 0 ? 0 : -1; }
FAKE_API int hydrasdr_set_freq(Device*, uint64_t f) { state.freq = f; return 0; }
SET(hydrasdr_set_linearity_gain, linearity)
SET(hydrasdr_set_sensitivity_gain, sensitivity)
SET(hydrasdr_set_lna_gain, lna)
SET(hydrasdr_set_mixer_gain, mixer)
SET(hydrasdr_set_vga_gain, vga)
FAKE_API int hydrasdr_set_rf_bias(Device*, uint8_t v) { state.bias = v; state.biasCalls++; return 0; }
FAKE_API int hydrasdr_set_rf_port(Device*, int p) { state.port = p; state.portCalls++; return 0; }
FAKE_API int hydrasdr_start_rx(Device* d, int (*cb)(Transfer*), void* ctx) {
    halt(d);
    d->run = true;
    d->th = std::thread([d, cb, ctx] {
        static float iq[512];
        while (d->run && !state.unplugged) {
            Transfer t{d, ctx, iq, 256, 0, 0};
            cb(&t);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    return 0;
}
FAKE_API int hydrasdr_stop_rx(Device* d) { halt(d); return 0; }
FAKE_API int hydrasdr_is_streaming(Device* d) { return d->run && !state.unplugged ? 1 : 0; }
