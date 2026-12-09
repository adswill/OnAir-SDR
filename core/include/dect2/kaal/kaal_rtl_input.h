// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// rtl_tcp input of the onair-kaal app: OnAir's own rtl_tcp source (it reconnects by itself, sends the tuning commands, converts the 8-bit IQ) feeds a
// KaalDecoder, and a power spectrum of the received channel is kept for the panel. The oscillator's frequency offset is tolerated by the receiver
// (it measures the carrier offset, kaal_tel.h); ppm corrects the radio's clock in the server.
#pragma once
#include "dect2/kaal/kaal_decoder.h"
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

struct KaalRtlConfig {
    std::string host = "argon.simtx.net";
    int port = 1240;
    double freqHz = 144.8e6;
    double sampleRate = 250000;     // an RTL-SDR takes 0.225 to 0.3 Msps and 0.9 to 2.56 Msps; the decoder resamples
    double gainDb = 30;
    double ppm = 0;
    int directSampling = 0;         // 0 off, 1 I branch, 2 Q branch (rtl_tcp command 0x09): HF below 24 MHz; freqHz is then tuned as it is
    double upconverterHz = 0;       // an upconverter in front of the radio: the server is tuned to freqHz + upconverterHz (ignored with direct sampling)
};

struct KaalRtlStatus {
    enum State { Stopped, Streaming } state = Stopped;
    std::string message;            // plain words: the last error or note from the source
    uint64_t samples = 0;           // IQ samples delivered to the decoder
    uint64_t dropped = 0;           // samples the ring lost
    double rateHz = 0;
    KaalDecoderStatus rx;           // the decoder's last status
};

class KaalRtlInput {
public:
    KaalRtlInput();
    ~KaalRtlInput();
    void setDecoder(std::unique_ptr<KaalDecoder> d);          // before connect(); the default is makeKaalVoiceDecoder()
    KaalDecoder& decoder();
    bool connect(const KaalRtlConfig& c, std::string& err);   // false and err (plain words) when the server cannot be reached
    void disconnect();
    bool connected() const;
    // live changes, sent to the server at once
    bool setFrequency(double hz, std::string& err);
    bool setGain(double db, std::string& err);
    bool setPpm(double ppm, std::string& err);
    bool setDirectSampling(int mode, std::string& err);   // 0 off, 1 I, 2 Q
    bool setUpconverter(double hz, std::string& err);
    KaalRtlStatus status();
    // dB per bin, DC-centred over the sample-rate window; false until an estimate exists or when seq is already the newest
    bool spectrum(std::vector<float>& db, uint64_t& seq);
    KaalRtlConfig config() const;
    static double tunedHz(const KaalRtlConfig& c) { return c.freqHz + (c.directSampling ? 0.0 : c.upconverterHz); }   // what the server is told

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2
