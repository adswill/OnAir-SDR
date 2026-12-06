// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Weather-satellite audit fixes (G4): hostile headers must not allocate gigabytes, an X-band time-code jump must not grow a plane without bound,
// and the shared CCSDS RS(255,223) corrects up to 16 bytes and reports failure beyond.
#include "dect2/goes/goes_gen.h"
#include "dect2/goes/goes_proto.h"
#include "dect2/meteor/meteor_proto.h"
#include "dect2/wxsat/filecast.h"
#include "dect2/xband/xband_proto.h"
#include "../common/test_util.h"
#include <chrono>
#include <cstring>
#include <random>
#include <thread>
#include <vector>
using namespace dect2;

// G4-1: without the row cap, 20 jumps of 21000 rows leave 420000 rows (and 3.4 GB at 4096 wide) in the plane.
static void testXbandJump() {
    xband::Plane p; p.width = 2048;
    std::vector<uint16_t> row(2048, 7);
    int y = 0;
    for (int j = 0; j < 20; j++) { y += 21000; p.setRow(y, row.data()); p.setPixel(y, 5, 9); }
    CHECK(p.lines <= xband::kXbMaxLines, "rows %d past the cap", p.lines);
    CHECK(p.px.size() <= xband::kXbMaxPixels, "plane holds %zu pixels", p.px.size());
    p.setRow(100, row.data());
    CHECK(p.lines > 100 && p.px[(size_t)100 * 2048] == 7, "rows inside the cap still work");
}

// G4-2: without the total-pixel check, a header of 22000 x 300 x 64 segments allocates 422 MB (22000 x 22000 x 64 = 31 GB) and is accepted.
static void testMosaicHostile() {
    wxsat::HritMosaic m;
    goes::Headers h;
    h.fileType = 0; h.hasImage = true; h.bpp = 8; h.columns = 22000; h.lines = 300; h.compression = 0;
    h.annotation = "IMG_DK01IR1_202611090230_001"; h.hasSeg = true; h.segSeq = 1; h.maxSeg = 64; h.startLine = 1;
    std::vector<uint8_t> px((size_t)22000 * 300, 1);
    int images = 0;
    m.onImage = [&](const std::string&, const std::string&, int, int, const uint8_t*, int, int) { images++; };
    const std::vector<uint8_t> f = goes::makeFile(h, px, 1);
    const uint64_t before = m.bad;
    CHECK(m.push("IMG_DK01IR1_202611090230_001", f) && m.bad == before + 1, "oversized picture counted bad");
    m.flush();
    CHECK(images == 0, "no picture made from the hostile header");
}

// G4-3: without the check, a GK-2A raw picture header of 65535 x 65535 with 100 bytes of data allocates 8.6 GB before the size is compared.
static void testLritHostile() {
    GoesTestFile t;
    t.vcid = 1; t.apid = 5; t.dialect = 1;
    goes::Headers& h = t.h;
    h.fileType = 0; h.hasImage = true; h.bpp = 16; h.columns = 65535; h.lines = 65535; h.compression = 0;
    h.annotation = "IMG_FD_143_IR105_202611090230_001"; h.hasSeg = true; h.segSeq = 1; h.maxSeg = 1; h.startLine = 0;
    t.dataChunks.push_back(std::vector<uint8_t>(100, 3));
    h.dataBits = 800;
    t.file.assign(100, 0);
    goes::Mux mux(0x7E);
    mux.addFile(t.vcid, goesFileOut(t, 1));
    goes::Assembler a;
    a.setDialect(1);
    uint8_t v[goes::kVcduBytes];
    while (mux.next(v)) a.push(v);
    bool done = false;
    for (int i = 0; i < 100 && !done; i++) {
        for (const auto& p : a.products()) if (p->segsDone >= 1) done = true;
        if (!done) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    CHECK(done, "the hostile picture was refused with an error, not allocated");
}

// G4-4: shared CCSDS RS(255,223): 16 byte errors are corrected, 17 are reported as -1 (a test that only used clean frames passed with a broken corrector).
static void testRs() {
    std::mt19937 rng(5);
    for (int trial = 0; trial < 20; trial++) {
        uint8_t cw[255];
        for (int i = 0; i < 223; i++) cw[i] = (uint8_t)rng();
        meteor::rsEncode(cw, cw + 223);
        uint8_t clean[255]; std::memcpy(clean, cw, 255);
        const int ne = 1 + trial % 16;
        for (int e = 0; e < ne; e++) { int pos; do pos = (int)(rng() % 255); while (cw[pos] != clean[pos]); cw[pos] ^= (uint8_t)(1 + rng() % 255); }
        const int r = meteor::rsDecode(cw);
        CHECK(r == ne && std::memcmp(cw, clean, 255) == 0, "%d errors: returned %d", ne, r);
    }
    uint8_t cw[255], clean[255];
    for (int i = 0; i < 223; i++) cw[i] = (uint8_t)rng();
    meteor::rsEncode(cw, cw + 223);
    std::memcpy(clean, cw, 255);
    for (int e = 0; e < 17; e++) cw[e * 15] ^= (uint8_t)(1 + e);
    CHECK(meteor::rsDecode(cw) == -1, "17 errors must be reported as failure");
}

int main() {
    testXbandJump();
    testMosaicHostile();
    testLritHostile();
    testRs();
    return testSummary("g4 fix");
}
