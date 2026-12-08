// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FSK200/1000: figure, ASCII and file blocks with impairments, single-bit repair; nothing from other signals.
#include "x40_gen_hf.h"
#include <array>
using namespace x40hf; using namespace dect2;

using Data = std::array<uint8_t, 16>;

static uint16_t crc(const uint8_t* p) {
    uint16_t c = 0xFFFF;
    for (int i = 0; i < 16; i++) { c ^= p[i]; for (int b = 0; b < 8; b++) c = (uint16_t)((c & 1) ? (c >> 1) ^ 0x8408 : c >> 1); }
    return (uint16_t)~c;
}
static void field(std::vector<bool>& b, uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((v >> i) & 1); }
// sync, block number, four 36-bit words sent 4 bits at a time in turn, 96 parity bits
static void block(std::vector<bool>& b, int index, const Data& d, int flip = -1) {
    field(b, 0x7D12B0E6u, 32);
    field(b, (uint32_t)index, 11);
    field(b, 0x0A, 5);
    std::vector<bool> plain;
    for (uint8_t v : d) field(plain, v, 8);
    field(plain, crc(d.data()), 16);
    const size_t at = b.size();
    for (int chunk = 0; chunk < 36; chunk++)
        for (int i = 0; i < 4; i++) b.push_back(plain[(size_t)((chunk % 4) * 36 + (chunk / 4) * 4 + i)]);
    if (flip >= 0) b[at + (size_t)flip] = !b[at + (size_t)flip];
    for (int i = 0; i < 96; i++) b.push_back((i * 7 + index) % 3 == 0);
}
static Data header(int blocks, const std::vector<int>& starts) {
    Data d{};
    auto word = [&](int i, int v) { d[(size_t)(2 * i)] = (uint8_t)(v >> 8); d[(size_t)(2 * i + 1)] = (uint8_t)v; };
    word(0, (blocks << 5) | (int)starts.size());
    for (size_t i = 0; i < starts.size(); i++) word((int)i + 1, starts[i] << 5);
    return d;
}
static Data figureBlock(unsigned seed, std::string& text) {
    x40gen::Rng r(seed);
    std::vector<bool> b;
    text.clear();
    for (int i = 0; i < 12; i++) { const int v = 120 + (int)(r.r() % 880); field(b, (uint32_t)v, 10); text += std::to_string(v); }
    for (int i = 0; i < 2; i++) { const int v = (int)(r.r() % 10); field(b, (uint32_t)v, 4); text += (char)('0' + v); }
    Data d{};
    for (int i = 0; i < 128; i++) if (b[(size_t)i]) d[(size_t)(i / 8)] |= (uint8_t)(0x80 >> (i % 8));
    return d;
}

int main() {
    std::vector<bool> bits;
    std::vector<std::string> want;
    int index = 0;
    for (int i = 0; i < 20; i++, index++) {
        if (index % 16 == 0) { block(bits, index, header(20, {1})); continue; }
        std::string s;
        const Data d = figureBlock(100u + (unsigned)i, s);
        want.push_back(s);
        block(bits, index, d, i == 3 || i == 8 || i == 13 ? 17 * i % 144 : -1);
    }
    struct Case { Link l; double centre = 1900; bool reversed = false; };
    std::vector<Case> cases(8);
    for (auto& c : cases) c.l.snr = 15;
    cases[1].l.dial = -44;
    cases[2].centre = 1100;
    cases[3].centre = 2700;
    cases[4].l.ppm = 500; cases[4].l.drift = -0.5;
    cases[5].reversed = true;
    cases[6].l.fs = 250000; cases[6].l.offset = 30000;
    cases[7].l.snr = 8;
    for (size_t i = 0; i < cases.size(); i++) {
        const Case& c = cases[i];
        const double low = c.centre - 500, high = c.centre + 500;
        auto t = x40gen::run(x40::F06, tones(keyed(bits, c.reversed ? high : low, c.reversed ? low : high), 200, c.l), c.l.fs, c.l.offset);
        const int got = found(allText(t, "Block"), want), heads = x40gen::countKind(t, "Header");
        check(got >= (int)want.size() - 2, "F06", "blocks", got);
        check(heads == 2, "F06", "header rows", heads);
        if (got < (int)want.size() - 2 || heads != 2) printf("case %d\n", (int)i);
        if (i == 0) {
            const std::string all = allText(t, "Block");
            check(all.find("one bit corrected") != std::string::npos, "F06", "repair", 0);
        }
    }
    {   // an ASCII message, a file message and a divider
        std::vector<bool> b;
        Data a{}; const char* text = "46 TEST MESSAGE."; for (int i = 0; i < 16; i++) a[(size_t)i] = (uint8_t)text[i];
        block(b, 0, header(2, {1}));
        block(b, 1, a);
        field(b, 0x7D12B0E6u, 32); b.insert(b.end(), 256, false);
        Data f{}; f[3] = 12; const char* name = "REPORT"; for (int i = 0; i < 6; i++) f[(size_t)(4 + i)] = (uint8_t)name[i];
        const char* ext = ".TXT"; for (int i = 0; i < 4; i++) f[(size_t)(12 + i)] = (uint8_t)ext[i];
        Data g{}; g[0] = 0xDE; g[1] = 0xAD; g[2] = 0xBE; g[3] = 0xEF; const char* body = "HELLO\r\n"; for (int i = 0; i < 7; i++) g[(size_t)(4 + i)] = (uint8_t)body[i];
        block(b, 0, header(3, {1}));
        block(b, 1, f);
        block(b, 2, g);
        Link l; l.snr = 15;
        auto t = x40gen::run(x40::F06, tones(keyed(b, 1400, 2400), 200, l), l.fs, 0);
        check(allText(t, "Block").find("46 TEST MESSAGE.") != std::string::npos, "F06", "ASCII block", 0);
        check(x40gen::countKind(t, "Divider") == 1, "F06", "divider", x40gen::countKind(t, "Divider"));
        check(allText(t, "File").find("file named REPORT.TXT, size 12 bytes") != std::string::npos, "F06", "file name", 0);
        check(allText(t, "File").find("0xdeadbeef") != std::string::npos, "F06", "file CRC", 0);
        check(allText(t, "Block").find("HELLO<CR><LF><EOF>") != std::string::npos, "F06", "file text", 0);
    }
    quiet(x40::F06, "F06");
    Link l; l.snr = 15;
    auto t = x40gen::run(x40::F06, tones(keyed(f01Bits(lines(groups(30, 2))), 1500, 1000), 400, l), l.fs, 0);
    check(t.rows.empty(), "F06", "rows from FSK200/500", (int)t.rows.size());
    return result("x40 f06");
}
