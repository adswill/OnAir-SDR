// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// RF painting: a signal whose waterfall shows a picture. Every row of the picture is sent for a fixed time as a set of carriers, one group
// of them for each column, as bright as the picture is there. A waterfall draws time against frequency, so the receiver's screen shows the
// picture - whatever the receiver is, with no decoder.
//
//   The carriers are the bins of one inverse FFT (a power of two), so each has a whole number of cycles in it and keeps its phase from one
//   row to the next: a bright column is one steady line, not a row of dashes. The FFT's samples are played round and round, on through
//   the rows, so a row can last any time; rows are crossfaded (15 % of a row) so that the change of brightness does not splash outside
//   the band.
//   Every carrier has a phase of its own. With the phases of a sweep (carrier c: pi c^2 / carriers) the carriers of a row follow one
//   another in time instead of adding up: the signal is as tall as its brightest point, not as the sum of all of them. A transmitter's
//   output stage then sees nearly one frequency at a time, and its distortion does not spread a haze over the dark parts of the row. A
//   receiver whose FFT is shorter than the carriers' period (1 / spacing) sees the sweep itself; phases drawn at random show such a
//   receiver a blur instead, for peaks some 6 dB taller.
//
// What limits the picture is the transmitter, not this code: the band it can send, and band x row time = the columns a receiver can tell
// apart. 2.2 kHz through an SSB transmitter and 0.1 s a row are 220 columns; 100 kHz from a generator and 20 ms a row are 2000.
//
//   Audio  a real signal for the microphone input of an SSB transmitter (USB): the picture lies from lowHz to highHz of the audio
//   Iq     complex samples for a radio that takes them: the picture lies from lowHz to highHz above the tuned frequency, all on one side
//          of it, because such a radio leaves a carrier of its own on the tuned frequency, which would draw a line through the picture
//
// The picture is made, and written to a file, without any transmitter: PaintProfile says what a kind of transmitter takes.

#pragma once
#include "dect2/tx/tx.h"
#include "dect2/tx/tx_iqfile.h"
#include <memory>
#include <string>
#include <vector>

namespace dect2 {

// Brightness 0 .. 1, row by row, row 0 the top of the picture.
struct PaintImage {
    int w = 0, h = 0;
    std::vector<float> px;
    float at(int x, int y) const { return px[(size_t)y * w + x]; }
};

enum class PaintKind { Audio = 0, Iq = 1 };

// What a kind of transmitter can take. Rates and band edges in Hz.
struct PaintProfile {
    const char* id;           // "ssb", "hackrf", ...
    const char* name;
    PaintKind kind;
    double minRateHz, maxRateHz;   // Audio: both the rate of the sound file
    double lowHz, highHz;          // the band the picture has when this profile is picked
    double lowMinHz, highMaxHz;    // how far the operator may move them
    IqFileFormat format;           // Iq: the file format offered first
};
const std::vector<PaintProfile>& paintProfiles();
const PaintProfile* paintProfile(const std::string& id);   // nullptr: no such profile
// The sample rate for a picture that reaches highHz with this profile: the lowest the profile has that leaves the picture inside 0.4 of it.
double paintRateFor(const PaintProfile& p, double highHz);

struct PaintSettings {
    PaintKind kind = PaintKind::Audio;
    double rateHz = 48000;
    double lowHz = 500, highHz = 2700;   // the picture's left and right edge
    double rowSec = 0.1;                 // how long each row of the picture is sent
    bool bottomFirst = true;             // the bottom row first: upright on a waterfall whose newest line is at the top
    bool mirror = false;                 // left and right swapped (a receiver on the lower sideband)
    double gamma = 1.0;                  // amplitude = brightness ^ gamma
    bool blackWhite = false;             // every point full or nothing (brightness above 0.5): reads on a waterfall of any scale
    int repeats = 1;                     // how many times the picture is sent; 0: until stopped
    double pauseSec = 1.0;               // silence between two pictures
    double peak = 0.8;                   // the tallest sample, of full scale
    uint32_t seed = 1;                   // of the carriers' phases (random phases only)
    bool sweep = false;                  // the carriers' phases: true a sweep (see above), false drawn at random
};

struct PaintInfo {
    int columns = 0, rows = 0;   // what a receiver can tell apart, and the picture's rows
    int carriers = 0;            // the carriers sent (several for each column when the picture is coarser than the band allows)
    double spacingHz = 0;        // between two carriers
    double rowSec = 0;           // a row as it is really sent (a whole number of samples)
    double seconds = 0;          // one picture, without the pause
    double peakToMeanDb = 0;     // of the picture's own samples
    double meanDb = 0;           // the mean power, in dB of full scale
};

// Do these settings fit, and what comes of them. False and err when not (band outside the rate, row too short for one carrier, ...).
bool paintPlan(const PaintImage& img, const PaintSettings& s, PaintInfo& info, std::string& err);

// The signal: `repeats` pictures, then finished(). Audio: the real signal in both the real part and nothing in the imaginary one.
std::unique_ptr<TxGenerator> makePaintGenerator(const PaintImage& img, const PaintSettings& s, std::string& err);

// One picture into a file, with no radio. Audio: a 16-bit mono WAV at s.rateHz (format is not used). Iq: the format given, centerHz into
// its header where the format has one (0: left out).
bool paintExport(const PaintImage& img, const PaintSettings& s, const std::string& path, IqFileFormat format, double centerHz, PaintInfo& info, std::string& err);

// A picture file as brightness (JPEG, PNG, GIF, BMP, PPM; colours by their luma).
bool paintLoadImage(const std::string& path, PaintImage& out, std::string& err);
// Scaled to w x h (each new point the mean of the area it covers).
PaintImage paintResize(const PaintImage& in, int w, int h);

// ---- The transmit mode "paint" ----
// Options (TxRequest::opt; core/src/tx/tx_params.cpp has the rows): paint.lowKhz, paint.highKhz (the picture's edges, from the tuned
// frequency: through an SSB transmitter that is the audio frequency), paint.rowMs, paint.order (0 bottom row first, 1 top row first),
// paint.mirror, paint.tone (0 grey, 1 black and white), paint.gamma, paint.phases (0 random, 1 a sweep), paint.repeats (0: until stopped), paint.pauseSec. The picture is
// TxRequest::file; with none, a test card.
PaintSettings paintSettingsOf(const TxRequest& r, double rateHz);
// The signal of the request at this sample rate; nullptr and a reason when the picture cannot be read or does not fit the rate.
std::unique_ptr<TxGenerator> makePaintTxGenerator(const TxRequest& r, double rateHz, std::string& err);
// The lowest sample rate the request's picture fits in (its right edge / 0.4, at least 48 kHz).
double txPaintNeedRateHz(const TxRequest& r);
// A frame, a cross and a grey scale: what is sent when no picture was chosen.
PaintImage paintTestCard(int w = 96, int h = 64);

// What a receiver's waterfall shows of samples x (one picture, from its first sample): `rows` lines of `cols` points from lowHz to highHz,
// row 0 the first line received, brightness 0 .. 1 over rangeDb under the strongest point. For the preview, and for checking a file.
PaintImage paintWaterfall(const cf32* x, size_t n, const PaintSettings& s, int cols, double rangeDb = 40);

// The waterfall of a receiver that resolves the picture as well as the band allows, without making the whole signal: the same picture
// comes out when the band is moved down to just above zero and a row is no longer than the picture's columns need, which takes far
// fewer samples for a wide picture. `cols` points a line, row 0 the first line received. Empty and err when the settings do not fit.
PaintImage paintPreview(const PaintImage& img, const PaintSettings& s, int cols, std::string& err);

} // namespace dect2
