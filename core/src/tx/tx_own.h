// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Own content for the modes whose generator could only send its built-in scene: each mode gives its rows for the Transmit panel and the generator made from
// what the user typed. Nothing typed: make() returns nullptr and the built-in scene is sent, as before. One file per group of modes (tx_own_*.cpp), each with
// a table; tx_own.cpp puts the tables together. Every mode needs a round trip through its own receiver in tests/tx/test_tx_own*.cpp.
#pragma once
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_params.h"
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace dect2::txown {

struct Mode {
    const char* id;
    void (*rows)(std::vector<TxParamDef>& v);
    // s: the clean signal's settings (no noise), rate: samples a second. nullptr: nothing typed, or err says what is wrong with it
    std::unique_ptr<ModeSynth> (*make)(const TxRequest& r, const SynthConfig& s, double rate, std::string& err);
};
struct Table { const Mode* modes; size_t count; };

Table textModes();      // tx_own_text.cpp: keyboard text
Table pictureModes();   // tx_own_picture.cpp: pictures
Table dataModes();      // tx_own_data.cpp: packets with an address and data
Table sensorModes();    // tx_own_sensor.cpp: sensors, meters, platforms and text messages

const Mode* find(const std::string& id);   // nullptr: the mode is not in a table

// ---- rows
TxParamDef text(const char* key, const char* label, const char* help, TxPField f, const char* testText = "");
TxParamDef file(const char* key, const char* label, const char* help);   // the file of the request; no check of the samples (the test machine has no file)
TxParamDef number(const char* key, const char* label, const char* help, const char* unit, double def, double lo, double hi, const char* fmt, double testValue);
TxParamDef choice(const char* key, const char* label, const char* help, double def, std::vector<const char*> names, std::vector<double> values, double testValue);
TxParamDef advanced(TxParamDef d, TxPGroup g);

// ---- generators
template <class Gen>
class Synth : public ModeSynth {
public:
    Synth(std::unique_ptr<Gen> g, double rate) : g_(std::move(g)), rate_(rate) {}
    double sampleRate() const override { return rate_; }
    void generate(cf32* out, size_t n) override { g_->generate(out, n); }
private:
    std::unique_ptr<Gen> g_;
    double rate_;
};
template <class Gen, class Config>
std::unique_ptr<ModeSynth> wrap(const Config& c, double rate) { return std::make_unique<Synth<Gen>>(std::make_unique<Gen>(c), rate); }

// "1A 2B 3c", "1A2B3C" or "0x1A,0x2B" to bytes; false: a character that is no hex digit, or half a byte
bool hexBytes(const std::string& s, std::vector<uint8_t>& out);

} // namespace dect2::txown
