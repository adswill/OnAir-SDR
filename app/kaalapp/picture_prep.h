// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: station picture preparation for KAAL-M (pure logic, no GUI). Any common image (PNG / JPEG / BMP / GIF) is cropped or letterboxed to 320x240,
// resized with an area-style filter and re-encoded as a BASELINE JPEG whose size is searched (quality 20..90) to meet a target, because the broadcast
// budget is about 2 kbit/s per slot. The JPEG goes out as 256-byte chunks with a CRC-16 each, repeating as a carousel.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace kaalapp {

constexpr int kPicW = 320, kPicH = 240;
constexpr int kPicChunk = 256, kPicChunkCrc = 2;   // payload bytes per chunk, CRC-16 bytes per chunk
constexpr int kPicMaxItems = 8;
constexpr int kPicMinTarget = 3000, kPicMaxTarget = 15000, kPicDefaultTarget = 10000;   // bytes
constexpr int kPicQMin = 20, kPicQMax = 90;

enum class FitMode { Crop = 0, Letterbox = 1 };

struct Rect { int x = 0, y = 0, w = 0, h = 0; };

// A plain RGBA8 picture, row-major, 4 bytes per pixel.
struct Bitmap {
    int w = 0, h = 0;
    std::vector<uint8_t> px;
    bool empty() const { return w <= 0 || h <= 0 || px.size() != size_t(w) * size_t(h) * 4; }
};

// Geometry. cropRect: the largest centred part of a src picture with the dst aspect ratio. letterboxRect: where a src picture lands inside dst when it is
// scaled to fit completely (centred, the rest is bars).
Rect cropRect(int srcW, int srcH, int dstW, int dstH);
Rect letterboxRect(int srcW, int srcH, int dstW, int dstH);

// Decode file bytes / a file (stb_image; alpha is composited over black). false and err (plain words) on failure.
bool decodeImage(const uint8_t* data, size_t n, Bitmap& out, std::string& err);
bool loadImage(const std::string& path, Bitmap& out, std::string& err);

// Resample the part `from` of src to w x h (triangle filter widened by the shrink factor, i.e. an area average when shrinking).
Bitmap resample(const Bitmap& src, Rect from, int w, int h);
// Crop or letterbox src into a kPicW x kPicH picture (letterbox bars are black).
Bitmap fitPicture(const Bitmap& src, FitMode mode);

// One baseline JPEG of a bitmap at quality 1..100 (empty on failure).
std::vector<uint8_t> encodeJpeg(const Bitmap& bmp, int quality);

// Seconds to broadcast `bytes` of JPEG at bitsPerSec: ceil(bytes / 256) chunks of 256 + 2 bytes each.
int chunkCount(size_t bytes);
double broadcastSeconds(size_t bytes, double bitsPerSec);

struct Encoded {
    std::vector<uint8_t> jpeg;
    int quality = 0;
    bool overTarget = false;   // even the lowest quality is larger than the target
};
// The highest quality in kPicQMin..kPicQMax whose JPEG is not larger than targetBytes (binary search); the lowest quality when none fits.
Encoded encodeToTarget(const Bitmap& fitted, int targetBytes);

struct PreparedPicture {
    int id = 0;               // unique per picture in a run (keys the preview texture)
    std::string source;       // the path the user picked
    std::vector<uint8_t> jpeg;
    int quality = 0;
    bool overTarget = false;
    Bitmap preview;           // the JPEG decoded: what the receiver sees
    double seconds(double bitsPerSec) const { return broadcastSeconds(jpeg.size(), bitsPerSec); }
};

// Prepare one picture from an already decoded source.
PreparedPicture preparePicture(const Bitmap& src, FitMode mode, int targetBytes);

// The station's pictures: the logo (logoIndex, sent first in the carousel) and a small slideshow.
struct PictureSet {
    std::vector<PreparedPicture> items;
    int logoIndex = 0;            // -1 = none
    int targetBytes = kPicDefaultTarget;
    FitMode fit = FitMode::Crop;

    void sanitize();
    // Add a picture from a file; false and err when it cannot be read or the list is full.
    bool add(const std::string& path, std::string& err);
    void remove(int i);
    void move(int i, int delta);   // reorder; logoIndex follows its picture
    void setLogo(int i);           // -1 clears
    // Re-encode every picture from its source file (after the target or the fit mode changed); pictures that can no longer be read keep their old data.
    void reprepare();
    // The JPEGs for the KAAL-M carousel: the logo first, then the others in list order.
    const std::vector<std::vector<uint8_t>>& jpegs() const;
    double totalSeconds(double bitsPerSec) const;   // one full carousel turn
    size_t totalBytes() const;
private:
    mutable std::vector<std::vector<uint8_t>> cache_;   // what jpegs() returns, rebuilt on every call
};

}  // namespace kaalapp
