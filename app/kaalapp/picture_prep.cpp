// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal station picture preparation, see picture_prep.h. stb_image / stb_image_write (public domain) are compiled in here, file-local.
#include "picture_prep.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#define STBI_NO_STDIO
#define STBI_NO_LINEAR
#define STBI_NO_HDR
#include "../../third_party/stb/stb_image.h"
#define STB_IMAGE_WRITE_STATIC
#define STB_IMAGE_WRITE_IMPLEMENTATION
#define STBI_WRITE_NO_STDIO
#include "../../third_party/stb/stb_image_write.h"

namespace kaalapp {

Rect cropRect(int sw, int sh, int dw, int dh) {
    Rect r;
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0) return r;
    if (int64_t(sw) * dh > int64_t(dw) * sh) {   // source is wider than the target: cut the sides
        r.h = sh;
        r.w = std::clamp(int(std::lround(double(sh) * dw / dh)), 1, sw);
    } else {
        r.w = sw;
        r.h = std::clamp(int(std::lround(double(sw) * dh / dw)), 1, sh);
    }
    r.x = (sw - r.w) / 2;
    r.y = (sh - r.h) / 2;
    return r;
}

Rect letterboxRect(int sw, int sh, int dw, int dh) {
    Rect r;
    if (sw <= 0 || sh <= 0 || dw <= 0 || dh <= 0) return r;
    double s = std::min(double(dw) / sw, double(dh) / sh);
    r.w = std::clamp(int(std::lround(sw * s)), 1, dw);
    r.h = std::clamp(int(std::lround(sh * s)), 1, dh);
    r.x = (dw - r.w) / 2;
    r.y = (dh - r.h) / 2;
    return r;
}

bool decodeImage(const uint8_t* data, size_t n, Bitmap& out, std::string& err) {
    out = Bitmap();
    int w = 0, h = 0, c = 0;
    if (!data || n == 0 || n > size_t(1) << 30) { err = "The picture file is empty."; return false; }
    uint8_t* p = stbi_load_from_memory(data, int(n), &w, &h, &c, 4);
    if (!p || w <= 0 || h <= 0) { if (p) stbi_image_free(p); err = "This picture could not be read (PNG, JPEG, BMP and GIF work)."; return false; }
    out.w = w; out.h = h;
    out.px.assign(p, p + size_t(w) * h * 4);
    stbi_image_free(p);
    for (size_t i = 0; i < out.px.size(); i += 4) {   // over black
        unsigned a = out.px[i + 3];
        if (a != 255) for (int k = 0; k < 3; k++) out.px[i + k] = uint8_t((out.px[i + k] * a + 127) / 255);
        out.px[i + 3] = 255;
    }
    return true;
}

bool loadImage(const std::string& path, Bitmap& out, std::string& err) {
    out = Bitmap();
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) { err = "The picture file cannot be opened."; return false; }
    std::vector<uint8_t> buf;
    uint8_t tmp[65536];
    size_t k;
    while ((k = fread(tmp, 1, sizeof tmp, f)) > 0) {
        buf.insert(buf.end(), tmp, tmp + k);
        if (buf.size() > (size_t(64) << 20)) { fclose(f); err = "The picture file is too large."; return false; }
    }
    fclose(f);
    return decodeImage(buf.data(), buf.size(), out, err);
}

namespace {
struct Taps { std::vector<int> first, count; std::vector<float> w; int maxN = 0; };

// Triangle taps for mapping `outN` samples onto the source span [off, off + span) of srcN pixels.
Taps makeTaps(int srcN, int off, int span, int outN) {
    Taps t;
    double scale = double(span) / outN, support = std::max(1.0, scale);
    t.maxN = int(std::ceil(support * 2)) + 2;
    t.first.resize(outN); t.count.resize(outN); t.w.assign(size_t(outN) * t.maxN, 0.f);
    for (int i = 0; i < outN; i++) {
        double c = off + (i + 0.5) * scale - 0.5;
        int lo = std::max(0, int(std::ceil(c - support))), hi = std::min(srcN - 1, int(std::floor(c + support)));
        if (hi < lo) { lo = hi = std::clamp(int(std::lround(c)), 0, srcN - 1); }
        double sum = 0;
        int n = std::min(hi - lo + 1, t.maxN);
        for (int j = 0; j < n; j++) {
            double wv = std::max(0.0, 1.0 - std::fabs(lo + j - c) / support);
            t.w[size_t(i) * t.maxN + j] = float(wv);
            sum += wv;
        }
        if (sum <= 0) { t.w[size_t(i) * t.maxN] = 1.f; sum = 1; n = std::max(n, 1); }
        for (int j = 0; j < n; j++) t.w[size_t(i) * t.maxN + j] = float(t.w[size_t(i) * t.maxN + j] / sum);
        t.first[i] = lo; t.count[i] = n;
    }
    return t;
}
}  // namespace

Bitmap resample(const Bitmap& src, Rect from, int w, int h) {
    Bitmap out;
    if (src.empty() || w <= 0 || h <= 0) return out;
    from.x = std::clamp(from.x, 0, src.w - 1); from.y = std::clamp(from.y, 0, src.h - 1);
    from.w = std::clamp(from.w, 1, src.w - from.x); from.h = std::clamp(from.h, 1, src.h - from.y);
    Taps tx = makeTaps(src.w, from.x, from.w, w), ty = makeTaps(src.h, from.y, from.h, h);
    // horizontal pass for the source rows the vertical pass needs
    int r0 = ty.first[0], r1 = r0;
    for (int i = 0; i < h; i++) { r0 = std::min(r0, ty.first[i]); r1 = std::max(r1, ty.first[i] + ty.count[i] - 1); }
    int rows = r1 - r0 + 1;
    std::vector<float> mid(size_t(rows) * w * 3);
    for (int y = 0; y < rows; y++) {
        const uint8_t* sr = &src.px[size_t(r0 + y) * src.w * 4];
        for (int x = 0; x < w; x++) {
            float a0 = 0, a1 = 0, a2 = 0;
            for (int j = 0; j < tx.count[x]; j++) {
                float wv = tx.w[size_t(x) * tx.maxN + j];
                const uint8_t* p = sr + size_t(tx.first[x] + j) * 4;
                a0 += wv * p[0]; a1 += wv * p[1]; a2 += wv * p[2];
            }
            float* m = &mid[(size_t(y) * w + x) * 3];
            m[0] = a0; m[1] = a1; m[2] = a2;
        }
    }
    out.w = w; out.h = h; out.px.assign(size_t(w) * h * 4, 255);
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            float a0 = 0, a1 = 0, a2 = 0;
            for (int j = 0; j < ty.count[y]; j++) {
                float wv = ty.w[size_t(y) * ty.maxN + j];
                const float* m = &mid[(size_t(ty.first[y] + j - r0) * w + x) * 3];
                a0 += wv * m[0]; a1 += wv * m[1]; a2 += wv * m[2];
            }
            uint8_t* o = &out.px[(size_t(y) * w + x) * 4];
            o[0] = uint8_t(std::clamp(int(a0 + 0.5f), 0, 255)); o[1] = uint8_t(std::clamp(int(a1 + 0.5f), 0, 255)); o[2] = uint8_t(std::clamp(int(a2 + 0.5f), 0, 255));
        }
    }
    return out;
}

Bitmap fitPicture(const Bitmap& src, FitMode mode) {
    if (src.empty()) return Bitmap();
    if (mode == FitMode::Crop) return resample(src, cropRect(src.w, src.h, kPicW, kPicH), kPicW, kPicH);
    Rect d = letterboxRect(src.w, src.h, kPicW, kPicH);
    Bitmap in = resample(src, Rect{0, 0, src.w, src.h}, d.w, d.h), out;
    out.w = kPicW; out.h = kPicH; out.px.assign(size_t(kPicW) * kPicH * 4, 0);
    for (size_t i = 3; i < out.px.size(); i += 4) out.px[i] = 255;
    for (int y = 0; y < d.h; y++) std::copy_n(&in.px[size_t(y) * d.w * 4], size_t(d.w) * 4, &out.px[(size_t(d.y + y) * kPicW + d.x) * 4]);
    return out;
}

std::vector<uint8_t> encodeJpeg(const Bitmap& bmp, int quality) {
    std::vector<uint8_t> out;
    if (bmp.empty()) return out;
    stbi_write_jpg_to_func([](void* ctx, void* d, int n) { auto* v = static_cast<std::vector<uint8_t>*>(ctx); v->insert(v->end(), (uint8_t*)d, (uint8_t*)d + n); },
                           &out, bmp.w, bmp.h, 4, bmp.px.data(), std::clamp(quality, 1, 100));   // the alpha byte is skipped by the encoder
    return out;
}

int chunkCount(size_t bytes) { return int((bytes + kPicChunk - 1) / kPicChunk); }

double broadcastSeconds(size_t bytes, double bitsPerSec) {
    if (bitsPerSec <= 0) return 0;
    return double(chunkCount(bytes)) * (kPicChunk + kPicChunkCrc) * 8.0 / bitsPerSec;
}

Encoded encodeToTarget(const Bitmap& fitted, int targetBytes) {
    Encoded e;
    targetBytes = std::clamp(targetBytes, kPicMinTarget, kPicMaxTarget);
    int lo = kPicQMin, hi = kPicQMax;
    e.jpeg = encodeJpeg(fitted, lo); e.quality = lo;
    if (e.jpeg.size() > size_t(targetBytes)) { e.overTarget = true; return e; }
    while (lo < hi) {   // invariant: quality lo fits (and e holds it)
        int mid = (lo + hi + 1) / 2;
        std::vector<uint8_t> j = encodeJpeg(fitted, mid);
        if (j.size() <= size_t(targetBytes)) { lo = mid; e.jpeg = std::move(j); e.quality = mid; }
        else hi = mid - 1;
    }
    return e;
}

PreparedPicture preparePicture(const Bitmap& src, FitMode mode, int targetBytes) {
    static std::atomic<int> nextId{1};
    PreparedPicture p;
    p.id = nextId++;
    Bitmap fitted = fitPicture(src, mode);
    Encoded e = encodeToTarget(fitted, targetBytes);
    p.jpeg = std::move(e.jpeg); p.quality = e.quality; p.overTarget = e.overTarget;
    std::string err;
    decodeImage(p.jpeg.data(), p.jpeg.size(), p.preview, err);
    return p;
}

void PictureSet::sanitize() {
    targetBytes = std::clamp(targetBytes, kPicMinTarget, kPicMaxTarget);
    if (fit != FitMode::Letterbox) fit = FitMode::Crop;
    if (items.size() > size_t(kPicMaxItems)) items.resize(kPicMaxItems);
    if (logoIndex < -1 || logoIndex >= int(items.size())) logoIndex = items.empty() ? -1 : 0;
}

bool PictureSet::add(const std::string& path, std::string& err) {
    if (items.size() >= size_t(kPicMaxItems)) { err = "Up to 8 pictures fit in the carousel."; return false; }
    Bitmap b;
    if (!loadImage(path, b, err)) return false;
    PreparedPicture p = preparePicture(b, fit, targetBytes);
    p.source = path;
    items.push_back(std::move(p));
    if (logoIndex < 0) logoIndex = 0;   // the first picture is the logo until the user picks another
    return true;
}

void PictureSet::remove(int i) {
    if (i < 0 || i >= int(items.size())) return;
    items.erase(items.begin() + i);
    if (logoIndex == i) logoIndex = items.empty() ? -1 : 0;
    else if (logoIndex > i) logoIndex--;
}

void PictureSet::move(int i, int delta) {
    int j = i + delta;
    if (i < 0 || j < 0 || i >= int(items.size()) || j >= int(items.size()) || i == j) return;
    std::swap(items[i], items[j]);
    if (logoIndex == i) logoIndex = j;
    else if (logoIndex == j) logoIndex = i;
}

void PictureSet::setLogo(int i) { logoIndex = (i >= 0 && i < int(items.size())) ? i : -1; }

void PictureSet::reprepare() {
    sanitize();
    for (auto& it : items) {
        Bitmap b; std::string err;
        if (!loadImage(it.source, b, err)) continue;
        int id = it.id;
        std::string src = it.source;
        it = preparePicture(b, fit, targetBytes);
        it.id = id; it.source = src;
    }
}

const std::vector<std::vector<uint8_t>>& PictureSet::jpegs() const {
    cache_.clear();
    if (logoIndex >= 0 && logoIndex < int(items.size())) cache_.push_back(items[logoIndex].jpeg);
    for (int i = 0; i < int(items.size()); i++) if (i != logoIndex) cache_.push_back(items[i].jpeg);
    return cache_;
}

size_t PictureSet::totalBytes() const {
    size_t n = 0;
    for (auto& it : items) n += it.jpeg.size();
    return n;
}

double PictureSet::totalSeconds(double bitsPerSec) const {
    double s = 0;
    for (auto& it : items) s += it.seconds(bitsPerSec);
    return s;
}

}  // namespace kaalapp
