// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Digital video generator: camera, pictures, video files, a built-in test picture or an RTMP sender, with an overlay, encoded into one
// MPEG transport stream that goes to a .ts file, UDP, RTP or the transmitter's queue.
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "dect2/tv/videogen_overlay.h"
#include "dect2/tv/videogen_params.h"

namespace dect2::vgen {

enum class Source { Camera, Picture, VideoFile, Generator, Rtmp };
enum class AudioSource { Silence, Tone, FromFile, Microphone, AudioFile };   // FromFile: the sound of the video file or of the RTMP stream
enum class Output { File, Udp, Rtp, Transmitter };   // Transmitter: the transport stream waits in a queue for the transmitter (generatorSpec(instanceId))
enum class Fit { Stretch, Letterbox, Crop };

struct GenConfig {
    Source source = Source::Camera;
    std::string cameraId;              // empty = the default camera
    std::string path;                  // Picture / VideoFile: a file, or a folder (pictures = slideshow, videos = played one after the other)
    std::string audioPath;             // AudioSource::AudioFile: a sound file (or a video: its sound), or a folder of them played in order
    bool loop = true;                  // start again at the end (a folder starts over from its first file); off: the stream ends with the last file
    double slideSeconds = 10;          // a folder of pictures: how long each is shown
    int pattern = 0;                   // Source::Generator: 0 test card, 1 colour bars, 2 grey ramp
    std::string rtmpUrl = "rtmp://0.0.0.0:1935/live/stream";
    AudioSource audio = AudioSource::Tone;
    std::string micId;                 // empty = the default microphone
    double toneHz = 1000;
    Output output = Output::File;
    int instanceId = 1;                // 1..kMaxInstances: which generator this is (several run at once); names its queue for the transmitter
    std::string ffmpegArgs;            // free-text encoder options ("-preset slow -tune zerolatency -x264-params keyint=50"): see parseEncoderArgs; empty = none
    std::string tsPath;                // Output::File
    std::string host = "127.0.0.1";    // Output::Udp / Rtp
    int port = 5000;
    int ttl = 8;
    double seconds = 60;               // length of the file; a stream runs until it is stopped
    Fit fit = Fit::Letterbox;
    bool previewOnly = false;          // pictures for preview() in real time; nothing is written or sent
    Settings enc;
    Layout overlay;
    std::shared_ptr<const std::vector<uint8_t>> font;   // TrueType data for the overlay text
};

struct GenStats {
    bool running = false;
    bool finished = false;             // the file is complete, or the stream was stopped, without an error
    double seconds = 0;                // encoded time
    double progress = 0;               // Output::File: 0..1
    uint64_t frames = 0;
    uint64_t bytes = 0;
    double kbps = 0;                   // measured transport stream rate
    int lateFrames = 0;                // live sources and streams
    std::string videoEncoder, audioEncoder;   // the ones in use
    std::string input;                 // RTMP status text
    std::string notice;                // what the video encoder refused or did not use
    std::string error;
};

// Which part of the source (s*) goes to which part of the output picture (d*)
struct FitPlan { int sx = 0, sy = 0, sw = 0, sh = 0, dx = 0, dy = 0, dw = 0, dh = 0; };
FitPlan fitPlan(int srcW, int srcH, int dstW, int dstH, Fit f);

// The built-in pictures in YUV 4:2:0 (even sizes). n is the frame number; picture is GenConfig::pattern.
void drawTestCard(uint8_t* y, int ys, uint8_t* u, int us, uint8_t* v, int vs, int W, int H, int n, double fps, int picture);

// What a file is, by its extension (the drop zone uses it to put a dropped file in the right slot)
enum class MediaKind { Unknown, Picture, Video, Audio };
MediaKind mediaKind(const std::string& path);
// The sound a source should have when the user picks it: a video file or the RTMP server brings its own sound (a test tone or silence left over from
// another source would be sent instead, #545); a source without sound of its own cannot keep "sound of the file / stream". Everything else stays.
AudioSource audioForSource(Source source, AudioSource current);
// The files of a folder of that kind, sorted by name (not case sensitive); a file gives just itself (any kind); empty when nothing fits
std::vector<std::string> listMedia(const std::string& path, MediaKind kind);

// What a dropped file or folder is: a file by its extension; a folder by what it holds (pictures first, then videos, then sound)
MediaKind dropKind(const std::string& path);

std::string streamUrl(Output output, const std::string& host, int port);    // what is sent to; empty for a file or the transmitter
std::string vlcOpenUrl(Output output, const std::string& host, int port);   // what a player on the receiving machine opens
bool isMulticast(const std::string& host);
double mediaSeconds(const std::string& path);                               // 0 when unknown

// ---- several generators, and the transmitter ----
// Each running generator (instanceId 1..kMaxInstances) with Output::Transmitter queues its transport stream; the transmitter takes it as the
// "video file" generatorSpec(id) = "generator:N" (digital TV standards: generatorTsSource; analog TV: the picture, through setGeneratorFrameSink).
constexpr int kMaxInstances = 8;
std::string generatorSpec(int id);
bool parseGeneratorSpec(const std::string& s, int& id);             // "generator:3" -> 3
bool generatorTsSource(int id, std::function<void(uint8_t*)>& out);   // fills one 188 byte packet: the next queued one, else a null packet
size_t generatorQueued(int id);                                      // packets waiting
void generatorPush(int id, const uint8_t* packets, size_t n);        // (the generator) n whole packets; the oldest go when the queue is full
void generatorClear(int id);
bool generatorPop(int id, uint8_t* pk);                              // the oldest queued packet; false when there is none
void generatorSetRate(int id, double bps);                           // (the generator) its transport stream rate; 0 when it stops
double generatorRate(int id);                                        // 0 = not running with Output::Transmitter
// One multi-programme stream at outBitrate from several generators: ids[k] is programme firstServiceId + k, named names[k]
// (empty: the generator's own service name). The result fills one packet per call; empty when ids cannot work.
std::function<void(uint8_t*)> generatorMuxSource(const std::vector<int>& ids, const std::vector<std::string>& names, const std::string& provider,
                                                 int firstServiceId, double outBitrate);
using FrameSink = std::function<void(int w, int h, const uint8_t* rgb24)>;
void setGeneratorFrameSink(int id, FrameSink s);                     // the picture of every frame, RGB 8 bit packed; an empty function removes it
bool generatorHasFrameSink(int id);
void generatorPublishFrame(int id, int w, int h, const uint8_t* rgb24);
using AudioSink = std::function<void(const float* stereo, int frames, int rate)>;   // interleaved stereo at the generator's rate
void setGeneratorAudioSink(int id, AudioSink s);                     // an empty function removes it
bool generatorHasAudioSink(int id);
void generatorPublishAudio(int id, const float* stereo, int frames, int rate);

// ---- free-text FFmpeg arguments ----
// Split into an argument list (quotes group, nothing is expanded or run: there is no shell anywhere).
std::vector<std::string> splitArgs(const std::string& text, std::string& err);
struct ArgOpt { std::string key, value; };
// "-key value" pairs for the video encoder (-b:v is b). False with err for a stray word, a missing value, a stream specifier, an option that
// would change the input, output, container, codec, filters or hardware set-up, or a value that names a file or pipe.
bool parseEncoderArgs(const std::string& text, std::vector<ArgOpt>& out, std::string& err);

class VideoGenerator {
public:
    VideoGenerator();
    ~VideoGenerator();                              // stops
    VideoGenerator(const VideoGenerator&) = delete;
    VideoGenerator& operator=(const VideoGenerator&) = delete;

    bool start(const GenConfig& cfg, std::string& err);   // false with err when a run is going or cfg cannot work
    void stop();                                    // stops and waits; a .ts file is closed properly
    bool running() const;
    bool wait(double timeoutSeconds);               // true when the run has ended
    GenStats stats() const;
    void setOverlay(const Layout& layout);          // from the next picture on
    // The latest picture with its overlay, RGBA at a reduced size; false when there is none newer than serial
    bool preview(std::vector<uint8_t>& rgba, int& w, int& h, uint64_t& serial) const;

    struct Impl;

private:
    std::unique_ptr<Impl> p_;
};

} // namespace dect2::vgen
