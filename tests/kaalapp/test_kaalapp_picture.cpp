// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal station pictures: geometry, resize, JPEG size targeting, time arithmetic, picture set and its settings file. Pure logic.
#include "picture_prep.h"
#include "picture_settings.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <random>

static int fails = 0;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

using namespace kaalapp;

// gradient + noise test picture
static Bitmap synth(int w, int h, int noise = 40) {
    Bitmap b; b.w = w; b.h = h; b.px.resize(size_t(w) * h * 4);
    std::mt19937 rng(7);
    for (int y = 0; y < h; y++) for (int x = 0; x < w; x++) {
        uint8_t* p = &b.px[(size_t(y) * w + x) * 4];
        int n = int(rng() % (noise + 1)) - noise / 2;
        p[0] = uint8_t(std::clamp(255 * x / w + n, 0, 255));
        p[1] = uint8_t(std::clamp(255 * y / h + n, 0, 255));
        p[2] = uint8_t(std::clamp(128 + n, 0, 255));
        p[3] = 255;
    }
    return b;
}

static void writeBmp(const std::string& path, const Bitmap& b) {
    std::ofstream f(path, std::ios::binary);
    int rowB = (b.w * 3 + 3) & ~3, sz = 54 + rowB * b.h;
    auto w32 = [&](uint32_t v) { f.write((const char*)&v, 4); };
    auto w16 = [&](uint16_t v) { f.write((const char*)&v, 2); };
    f.write("BM", 2); w32(sz); w32(0); w32(54); w32(40); w32(b.w); w32(b.h); w16(1); w16(24); w32(0); w32(rowB * b.h); w32(2835); w32(2835); w32(0); w32(0);
    std::vector<uint8_t> row(rowB);
    for (int y = b.h - 1; y >= 0; y--) {
        for (int x = 0; x < b.w; x++) for (int k = 0; k < 3; k++) row[x * 3 + k] = b.px[(size_t(y) * b.w + x) * 4 + 2 - k];
        f.write((const char*)row.data(), rowB);
    }
}

int main() {
    {   // crop geometry: centred, target aspect
        Rect r = cropRect(1000, 500, 320, 240);   // wide: 667 x 500 centred
        CHECK(r.h == 500 && r.w == 667 && r.x == 166 && r.y == 0);
        r = cropRect(300, 600, 320, 240);         // tall: full width, 225 high
        CHECK(r.w == 300 && r.h == 225 && r.x == 0 && r.y == 187);
        r = cropRect(640, 480, 320, 240);
        CHECK(r.x == 0 && r.y == 0 && r.w == 640 && r.h == 480);
    }
    {   // letterbox geometry: whole picture inside, centred bars
        Rect r = letterboxRect(1000, 500, 320, 240);   // 320 x 160, bars top and bottom
        CHECK(r.w == 320 && r.h == 160 && r.x == 0 && r.y == 40);
        r = letterboxRect(300, 600, 320, 240);         // 120 x 240, bars left and right
        CHECK(r.w == 120 && r.h == 240 && r.x == 100 && r.y == 0);
    }
    {   // resize dimensions and fitted pictures
        Bitmap s = synth(1000, 500);
        Bitmap c = fitPicture(s, FitMode::Crop), l = fitPicture(s, FitMode::Letterbox);
        CHECK(c.w == 320 && c.h == 240 && !c.empty());
        CHECK(l.w == 320 && l.h == 240 && !l.empty());
        CHECK(l.px[(size_t(5) * 320 + 100) * 4] == 0 && l.px[(size_t(5) * 320 + 100) * 4 + 3] == 255);   // top bar is black
        CHECK(l.px[(size_t(120) * 320 + 160) * 4 + 2] > 0);                                               // picture area is not
        Bitmap up = resample(synth(40, 30), Rect{0, 0, 40, 30}, 320, 240);
        CHECK(up.w == 320 && up.h == 240);
        // a flat colour stays flat through the filter
        Bitmap flat; flat.w = 97; flat.h = 61; flat.px.assign(size_t(97) * 61 * 4, 200);
        Bitmap f2 = resample(flat, Rect{0, 0, 97, 61}, 320, 240);
        bool same = true;
        for (size_t i = 0; i < f2.px.size(); i++) if ((i & 3) != 3 && f2.px[i] != 200) same = false;
        CHECK(same);
    }
    {   // size targeting within 10% on gradient + noise; quality search is monotonic
        Bitmap fitted = fitPicture(synth(800, 600, 60), FitMode::Crop);
        for (int target : {5000, 10000, 15000}) {
            Encoded e = encodeToTarget(fitted, target);
            CHECK(!e.overTarget && e.jpeg.size() <= size_t(target));
            CHECK(e.jpeg.size() >= size_t(target * 0.9));
            CHECK(e.quality >= kPicQMin && e.quality <= kPicQMax);
        }
        size_t prev = 0;
        bool mono = true;
        for (int q = kPicQMin; q <= kPicQMax; q += 10) {
            size_t n = encodeJpeg(fitted, q).size();
            if (n < prev) mono = false;
            prev = n;
        }
        CHECK(mono);
        int q3 = encodeToTarget(fitted, 3000).quality, q15 = encodeToTarget(fitted, 15000).quality;
        CHECK(q3 <= q15);
        Encoded tiny = encodeToTarget(fitted, 3000);
        CHECK(tiny.jpeg.size() <= 3000 || tiny.overTarget);
        // a smooth picture fits at the top quality
        Bitmap smooth = fitPicture(synth(320, 240, 0), FitMode::Crop);
        CHECK(encodeToTarget(smooth, 15000).quality == kPicQMax);
    }
    {   // JPEG is baseline and decodes to 320 x 240
        PreparedPicture p = preparePicture(synth(500, 700), FitMode::Letterbox, 10000);
        CHECK(p.jpeg.size() > 2 && p.jpeg[0] == 0xFF && p.jpeg[1] == 0xD8);
        bool progressive = false;
        for (size_t i = 0; i + 1 < p.jpeg.size(); i++) if (p.jpeg[i] == 0xFF && p.jpeg[i + 1] == 0xC2) progressive = true;
        CHECK(!progressive);
        CHECK(p.preview.w == 320 && p.preview.h == 240 && !p.preview.empty());
        Bitmap back; std::string err;
        CHECK(decodeImage(p.jpeg.data(), p.jpeg.size(), back, err) && back.w == 320 && back.h == 240);
        CHECK(!decodeImage(p.jpeg.data(), 10, back, err) && !err.empty());
    }
    {   // time arithmetic: 256-byte chunks plus a 2-byte CRC
        CHECK(chunkCount(0) == 0 && chunkCount(1) == 1 && chunkCount(256) == 1 && chunkCount(257) == 2 && chunkCount(10000) == 40);
        CHECK(std::fabs(broadcastSeconds(256, 2064) - 1.0) < 1e-9);   // 258 bytes * 8 = 2064 bit
        CHECK(std::fabs(broadcastSeconds(10000, 2000) - 41.28) < 1e-9);
        CHECK(broadcastSeconds(10000, 0) == 0);
    }
    namespace fs = std::filesystem;
    fs::path dir = fs::temp_directory_path() / "kaalapp_picture_test";
    fs::remove_all(dir); fs::create_directories(dir);
    std::string a = (dir / "a.bmp").string(), b = (dir / "b.bmp").string(), c = (dir / "c.bmp").string();
    writeBmp(a, synth(640, 480)); writeBmp(b, synth(300, 600)); writeBmp(c, synth(200, 100));
    {   // picture set: add, logo, reorder, remove, carousel order, limit
        PictureSet s;
        std::string err;
        CHECK(s.add(a, err) && s.add(b, err) && s.add(c, err));
        CHECK(s.items.size() == 3 && s.logoIndex == 0);
        CHECK(!s.add((dir / "none.bmp").string(), err) && !err.empty() && s.items.size() == 3);
        s.setLogo(2);
        CHECK(s.jpegs().size() == 3 && s.jpegs()[0] == s.items[2].jpeg && s.jpegs()[1] == s.items[0].jpeg);
        s.move(2, -1);
        CHECK(s.logoIndex == 1 && s.items[1].source == c);
        s.move(0, -1);   // out of range: nothing happens
        CHECK(s.items[0].source == a);
        s.remove(0);
        CHECK(s.items.size() == 2 && s.logoIndex == 0 && s.items[0].source == c);
        CHECK(s.totalBytes() == s.items[0].jpeg.size() + s.items[1].jpeg.size());
        CHECK(std::fabs(s.totalSeconds(2000) - (s.items[0].seconds(2000) + s.items[1].seconds(2000))) < 1e-9);
        size_t before = s.totalBytes();
        s.targetBytes = 4000; s.fit = FitMode::Letterbox; s.reprepare();
        CHECK(s.totalBytes() < before && s.items[0].jpeg.size() <= 4000);
        for (int i = 0; i < 10; i++) s.add(a, err);
        CHECK(s.items.size() == size_t(kPicMaxItems));
    }
    {   // settings file round trip
        PictureSet s;
        std::string err;
        s.targetBytes = 7000; s.fit = FitMode::Letterbox;
        s.add(a, err); s.add(b, err); s.add(c, err);
        s.setLogo(1);
        std::string t = pictureSetText(s);
        std::vector<std::string> missing;
        PictureSet r = parsePictureSet(t, &missing);
        CHECK(missing.empty() && r.items.size() == 3 && r.targetBytes == 7000 && r.fit == FitMode::Letterbox && r.logoIndex == 1);
        CHECK(r.items[0].source == a && r.items[2].source == c && r.items[1].jpeg == s.items[1].jpeg);
        // a vanished file is dropped and reported; the logo follows its picture
        fs::remove(a);
        r = parsePictureSet(t, &missing);
        CHECK(missing.size() == 1 && missing[0] == a && r.items.size() == 2 && r.logoIndex == 0 && r.items[0].source == b);
        // junk is ignored and clamped
        r = parsePictureSet("target=99999999\nfit=x\nbogus\nlogo=zz\n");
        CHECK(r.targetBytes == kPicMaxTarget && r.fit == FitMode::Crop && r.items.empty() && r.logoIndex == -1);
        // file on disk, under a private config folder
        setenv("ONAIR_KAAL_CONFIG_DIR", (dir / "cfg").string().c_str(), 1);
        CHECK(savePictureSet(s));
        PictureSet l = loadPictureSet();
        CHECK(l.items.size() == 2);   // a.bmp is gone now
        CHECK(pictureSetPath() == (dir / "cfg" / "pictures.txt").string());
    }
    fs::remove_all(dir);
    if (fails) { fprintf(stderr, "%d failures\n", fails); return 1; }
    printf("kaalapp picture: all passed\n");
    return 0;
}
