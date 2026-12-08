// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Browser build: the radio libraries are linked into the page (tools/web/build_deps.sh builds them, patched for WebUSB), and the drivers
// (core/src/source/source_airspy.cpp, source_airspyhf.cpp) find them as on the desktop, through dlopen / dlsym: the
// browser link wraps those (core/src/codec/wasm_libs.cpp), and a dlsym on one of these libraries answers with the function here.
// Desktop builds: nothing.
#ifdef __EMSCRIPTEN__
#include <libairspy/airspy.h>
#include <libairspyhf/airspyhf.h>
#include <cstring>

namespace {
struct E { const char* n; void* f; };
#define F(x) {#x, (void*)&x}
const E kAirspy[] = {
    F(airspy_init), F(airspy_exit), F(airspy_list_devices), F(airspy_open), F(airspy_open_sn), F(airspy_open_fd), F(airspy_close),
    F(airspy_error_name), F(airspy_get_samplerates), F(airspy_set_samplerate), F(airspy_set_sample_type), F(airspy_set_packing),
    F(airspy_set_freq), F(airspy_set_lna_gain), F(airspy_set_mixer_gain), F(airspy_set_vga_gain), F(airspy_set_linearity_gain),
    F(airspy_set_sensitivity_gain), F(airspy_set_rf_bias), F(airspy_start_rx), F(airspy_stop_rx), F(airspy_is_streaming),
    F(airspy_version_string_read),
};
const E kAirspyHf[] = {
    F(airspyhf_list_devices), F(airspyhf_open_sn), F(airspyhf_open_fd), F(airspyhf_close), F(airspyhf_get_samplerates),
    F(airspyhf_set_samplerate), F(airspyhf_set_freq), F(airspyhf_start), F(airspyhf_stop), F(airspyhf_is_streaming),
    F(airspyhf_get_calibration), F(airspyhf_set_calibration), F(airspyhf_set_hf_agc), F(airspyhf_set_hf_agc_threshold),
    F(airspyhf_set_hf_att), F(airspyhf_set_hf_lna), F(airspyhf_set_lib_dsp), F(airspyhf_set_bias_tee), F(airspyhf_get_bias_tee_count),
};
#undef F
template <size_t N> void* find(const E (&t)[N], const char* name) {
    for (const E& e : t) if (std::strcmp(e.n, name) == 0) return e.f;
    return nullptr;
}
}  // namespace

// lib: "airspy" or "airspyhf". A function the library does not have (a fork's addition) answers nullptr: the driver does without.
extern "C" void* onair_native_web_symbol(const char* lib, const char* name) {
    if (std::strcmp(lib, "airspy") == 0) return find(kAirspy, name);
    if (std::strcmp(lib, "airspyhf") == 0) return find(kAirspyHf, name);
    return nullptr;
}
#endif
