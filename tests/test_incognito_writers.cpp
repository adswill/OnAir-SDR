// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Every shared writer, tried in incognito: no file may appear.
#include "dect2/audio/audio_rec.h"
#include "dect2/common/incognito.h"
#include "dect2/common/u8file.h"
#include "dect2/net/netgate.h"
#include "dect2/skywave/skywave_client.h"
#include "dect2/source/bluefile.h"
#include "dect2/source/iq_record.h"
#include "dect2/tetrapol/tetrapol_voice.h"
#include "dect2/trunkpool/trunkpool.h"
#include "dect2/tv/ts_record.h"
#include "gfx/gfx.h"
#include <cstdio>
#include <filesystem>

using namespace dect2;
namespace fs = std::filesystem;

static int fails = 0;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); fails++; } } while (0)

static size_t files(const fs::path& d) {
    size_t n = 0;
    for (const auto& e : fs::recursive_directory_iterator(d))
        if (!e.is_directory()) { std::printf("file: %s\n", e.path().string().c_str()); n++; }
    return n;
}

// the recorders refuse everywhere, inside the throwaway folder too
static void recorders(const fs::path& dir) {
    const std::string d = dir.string() + "/";
    std::string err;
    { IqRecorder r; CHECK(!r.start(d + "a.cs8", FileFormat::CS8, 2e6, err)); }
    { AudioRecorder r; CHECK(!r.start(d + "a.wav", AudioRecOptions{}, err)); }
    { TsWriter w; CHECK(!w.open(d + "a.ts")); }
    { tetrapol::WavWriter w; CHECK(!w.open(d + "b.wav", 8000)); }
    { blue::Writer w; CHECK(!w.open(d + "a.blue", blue::WriteSpec{}, err)); }
    { tpool::CallRecorder r; CHECK(!r.begin(dir.string(), tpool::CallMeta{})); }
    const unsigned char px[4] = {0, 0, 0, 255};
    CHECK(!gfx::writePng((d + "a.png").c_str(), px, 1, 1));
}

int main() {
    const fs::path base = fs::temp_directory_path() / "onair-test-incognito-writers";
    const fs::path inside = base / "throwaway", outside = base / "users";
    fs::remove_all(base);
    fs::create_directories(inside);
    fs::create_directories(outside);
    incognito::detail::gRoot = inside.string();
    netgate::set(true);

    recorders(outside);
    recorders(inside);

    // plain file writes: refused outside the throwaway folder, however the path is written
    for (const fs::path& p : {outside / "x", inside / ".." / "users" / "y"}) {
        CHECK(saveFopen(p.string().c_str(), "wb") == nullptr);
        CHECK(saveFopen(p.string().c_str(), "ab") == nullptr);
        CHECK(u8fopen(p.string(), "wb") == nullptr);
        { SaveStream s(p); CHECK(!s); }
        { SaveStream s; s.open(p, std::ios::binary); CHECK(!s.is_open()); }
    }
    CHECK(files(base) == 0);

    skywave::Setup setup;
    std::string why;
    CHECK(!skywave::Client::instance().start(setup, why));
    CHECK(!why.empty());

    // settings and logs of the window itself still work
    { SaveStream s(inside / "own"); s << 1; CHECK(s.good()); }
    {   // copies, links, moves and SQLite
        std::error_code ec;
        const fs::path own = inside / "own", out = base / "out";
        CHECK(!saveCopyFile(own, out, ec) && ec);
        saveCopy(own, out, fs::copy_options::none, ec); CHECK(ec);
        saveHardLink(own, out, ec); CHECK(ec);
        saveRename(own, out, ec); CHECK(ec && fs::exists(own));
        saveRename(out, inside / "taken", ec); CHECK(ec);
        CHECK(saveRenameC(own.string().c_str(), out.string().c_str()) != 0 && !fs::exists(out));
        CHECK(saveCopyFile(own, inside / "own2", ec) && !ec);
        CHECK(incognito::sqlitePath(out.string()) == ":memory:" && incognito::sqlitePath(own.string()) == own.string());
    }

    {   // deletes: only inside the throwaway folder
        std::error_code ec;
        const fs::path keep = outside / "keep";
        fs::create_directories(keep / "sub");
        incognito::detail::gRoot.clear();
        { SaveStream s(keep / "sub" / "rec.wav"); s << 1; }
        incognito::detail::gRoot = inside.string();
        const fs::path rec = keep / "sub" / "rec.wav";
        CHECK(!saveRemove(rec, ec) && ec);
        CHECK(!saveRemove(rec));
        CHECK(saveRemoveC(rec.string().c_str()) != 0);
        CHECK(saveRemoveAll(keep, ec) == 0 && ec);
        CHECK(saveRemoveAll(inside / ".." / "users") == 0);
        CHECK(fs::exists(rec));
        CHECK(saveRemove(inside / "own2", ec) && !ec && !fs::exists(inside / "own2"));
    }

    // and nothing changes outside incognito
    incognito::detail::gRoot.clear();
    netgate::set(false);
    { SaveStream s(outside / "normal"); s << 1; CHECK(s.good()); }
    CHECK(saveRemove(outside / "normal"));

    fs::remove_all(base);
    return fails ? 1 : 0;
}
