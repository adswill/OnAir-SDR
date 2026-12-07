// The same signal in every sample format plays as the same samples (#841), raw names pick the right format, and a USRP with a damaged
// serial string is still opened (#804)
#include "dect2/source/iq_file.h"
#include "dect2/source/source.h"
#include "dect2/source/usrp_args.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <thread>
#include <vector>

using namespace dect2;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

template <class T> static void put(FILE* f, T v, bool be) {
    unsigned char b[sizeof(T)];
    memcpy(b, &v, sizeof(T));
    if (be) std::reverse(b, b + sizeof(T));
    fwrite(b, 1, sizeof(T), f);
}

int main() {
    const int N = 4096;
    std::vector<float> x(2 * N);
    for (int i = 0; i < 2 * N; i++) x[i] = (float)std::round(100 * std::sin(0.013 * i)) / 128.f;
    const struct { const char* name; FileFormat fmt; bool be; int header; float tol; } cases[] = {
        {"a.cs8", FileFormat::CS8, false, 0, 1e-6f},  {"a.cu8", FileFormat::CU8, false, 0, 0.01f},
        {"a.CS16", FileFormat::CI16, false, 0, 1e-6f}, {"a.cf32", FileFormat::CF32, false, 0, 1e-6f},
        {"a.cu16", FileFormat::CU16, false, 0, 1e-4f}, {"b.cs16", FileFormat::CI16, true, 44, 1e-6f},
    };
    const auto dir = std::filesystem::temp_directory_path() / "onair_test_file_formats";
    std::filesystem::create_directories(dir);
    for (const auto& c : cases) {
        const std::string path = (dir / c.name).string();
        CHECK(guessFormat(path) == c.fmt, "%s: format guessed as %d", c.name, (int)guessFormat(path));
        FILE* f = fopen(path.c_str(), "wb");
        if (!f) { CHECK(false, "%s: cannot write", c.name); continue; }
        for (int i = 0; i < c.header; i++) fputc(0x55, f);
        for (float v : x) {
            if (c.fmt == FileFormat::CS8) put(f, (int8_t)std::lround(v * 128), false);
            else if (c.fmt == FileFormat::CU8) put(f, (uint8_t)std::lround(v * 128 + 127.5f), false);
            else if (c.fmt == FileFormat::CI16) put(f, (int16_t)std::lround(v * 32768), c.be);
            else if (c.fmt == FileFormat::CU16) put(f, (uint16_t)std::lround(v * 32767.5f + 32767.5f), c.be);
            else put(f, v, c.be);
        }
        fclose(f);
        auto src = makeFileSource(path, c.fmt, 1e5, false, (uint64_t)c.header, 0, c.be);
        IqRing ring(1u << 16);
        TuneSettings t; std::string err;
        CHECK(src->start(t, ring, err), "%s: %s", c.name, err.c_str());
        for (int i = 0; i < 500 && ring.available() < (size_t)N; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        src->stop();
        std::vector<cf32> y(N);
        const size_t got = ring.read(y.data(), N);
        CHECK(got == (size_t)N, "%s: %zu samples", c.name, got);
        float worst = 0;
        for (size_t i = 0; i < got; i++) worst = std::max({worst, std::fabs(y[i].real() - x[2 * i]), std::fabs(y[i].imag() - x[2 * i + 1])});
        CHECK(worst <= c.tol, "%s: samples differ by %g", c.name, worst);
        const IqFileInfo info = iqFileSettings(path);
        CHECK(info.format == c.fmt && info.dataPath == path, "%s: settings from the path", c.name);
    }
    std::filesystem::remove_all(dir);
    CHECK(guessFormat("x.sc16") == FileFormat::CI16, "sc16");
    CHECK(guessFormat("x_cs16_8Msps.iq") == FileFormat::CI16, "word in the name");
    CHECK(guessFormat("gqrx_20260101_500000000_8000000_fc.raw") == FileFormat::CF32, "gqrx");
    CHECK(guessFormat("capture.iq") == FileFormat::CS8, "unknown stays cs8");

    CHECK(usrpCleanSerial(std::string("WEJ62DG\0\xff", 9)) == "WEJ62DG", "NUL and garbage");
    CHECK(usrpCleanSerial("WEJ62DG\xff") == "WEJ62DG", "garbage");
    CHECK(usrpCleanSerial("30C6A1B") == "30C6A1B", "clean serial kept");
    const std::string a = "type=b200,name=x,serial=WEJ62DG,product=B210";
    CHECK(usrpArgsWithoutSerial(a) == "type=b200,name=x,product=B210", "serial removed");
    CHECK(usrpOpenAttempts(a, true).size() == 2 && usrpOpenAttempts(a, true)[0] == a, "serial first, then without");
    CHECK(usrpOpenAttempts(a, false).size() == 1, "two radios: never without the serial");
    CHECK(usrpOpenAttempts("type=x300,serial=1", true).size() == 1, "B2xx only");
    printf(fails ? "file formats: FAILED\n" : "file formats: ok\n");
    return fails ? 1 : 0;
}
