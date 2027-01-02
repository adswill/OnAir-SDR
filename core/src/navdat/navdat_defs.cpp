// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT: cells, CRCs, the polar codes of MIS and TIS (see navdat_defs.h). Table and clause numbers are those of M.2010-3 Annexes 3 and 4.
#include "dect2/navdat/navdat_defs.h"
#include "dect2/common/crc.h"
#include "dect2/drm/drm_fec.h"
#include "dect2/nr/nr_phy.h"
#include "navdat_tables.h"
#include <algorithm>
#include <array>
#include <numeric>

namespace dect2::navdat {

const ModeParams& modeParams(Mode m) {
    static const ModeParams p[3] = {{'A', 288, 32, 15, 6, 3}, {'B', 256, 64, 15, 6, 3}, {'C', 176, 64, 20, 4, 2}};
    return p[std::min<int>((int)m, 2)];
}
int edgeCarrier(Mode m, Width w) {   // Table 2
    static const int k[3][4] = {{11, 34, 57, 114}, {9, 30, 51, 103}, {6, 20, 34, 69}};
    return k[std::min<int>((int)m, 2)][(int)w & 3];
}
int widthKhz(Width w) { static const int v[4] = {1, 3, 5, 10}; return v[(int)w & 3]; }

std::string Assumptions::describe() const {
    static const char* crcs[3] = {"ones inverted", "ones", "zero"};
    static const char* scr[4] = {"per block", "per frame", "per packet", "off"};
    std::string s;
    auto add = [&](const std::string& t) { if (!s.empty()) s += ", "; s += t; };
    const Assumptions d;
    if (crcSignal != d.crcSignal) add(std::string("signalling CRC ") + crcs[(int)crcSignal]);
    if (crcData != d.crcData) add(std::string("data CRC ") + crcs[(int)crcData]);
    if (scrambleData != d.scrambleData) add(std::string("data scrambler ") + scr[(int)scrambleData]);
    if (scrambleSignal != d.scrambleSignal) add("signalling not scrambled");
    if (tisFirst != d.tisFirst) add("TIS before MIS");
    if (cellsByCarrier != d.cellsByCarrier) add("cells by carrier");
    if (tisHalvesMixed != d.tisHalvesMixed) add("TIS halves mixed");
    if (blocksAcrossBits != d.blocksAcrossBits) add("blocks across bits");
    if (pilotsDescending != d.pilotsDescending) add("pilots descending");
    if (dataFillsStandardFrame != d.dataFillsStandardFrame) add("data fills standard frames");
    if (syncInEveryFrame != d.syncInEveryFrame) add("synchronisation symbol in every frame");
    if (packetIdFromZero != d.packetIdFromZero) add("packet ID runs on");
    return s;
}

// ---------------------------------------------------------------- cells
std::vector<int8_t> syncSequence(Mode m, Width w) {
    static const struct { const int8_t* p; int n; } t[4] = {{kSync23, 23}, {kSync69, 69}, {kSync115, 115}, {kSync229, 229}};
    const auto& s = t[(int)w & 3];
    const int n = 2 * edgeCarrier(m, w) + 1, from = (s.n - n) / 2;
    return std::vector<int8_t>(s.p + from, s.p + from + n);
}

// Figures 14 and 15 (M.2058-2 Figure 16 for mode C)
bool isPilot(Mode m, int sym, int k) {
    if (k == 0 || sym < 2) return false;
    if (m == Mode::C) return (k & 3) == ((sym & 1) ? 1 : 3);
    static const int r[3] = {3, 5, 1};
    return ((k % 6) + 6) % 6 == r[(sym - 2) % 3];
}

// Table 3: the signs in the order of the pilots of a symbol
int pilotSign(Mode m, int K, int sym, int k, const Assumptions& a) {
    const int step = modeParams(m).pilotStep;
    int j = 0;
    if (a.pilotsDescending) { for (int i = k + step; i <= K; i += step) if (isPilot(m, sym, i)) j++; }
    else for (int i = k - step; i >= -K; i -= step) if (isPilot(m, sym, i)) j++;
    return kPilotSigns[j % 38];
}

std::shared_ptr<const Layout> makeLayout(Mode m, Width w, const Assumptions& a) {
    auto l = std::make_shared<Layout>();
    l->mode = m; l->width = w; l->K = edgeCarrier(m, w);
    l->sync = syncSequence(m, w);
    const int ns = modeParams(m).ns, K = l->K;
    // Table 20: the even carriers next to the middle, 100 cells from symbol 2 on; where the last symbol needs only four they are the inner ones
    const int edge = std::min(10, K & ~1);
    std::vector<Cell> sig;
    auto taken = [&](int s, int k) {
        if (k & 1 || std::abs(k) > edge || k == 0) return false;
        const int full = 100 / edge, rest = 100 % edge;    // a symbol has `edge` of them
        return s - 2 < full || (s - 2 == full && std::abs(k) <= rest);
    };
    auto each = [&](auto&& f) {
        if (a.cellsByCarrier) { for (int k = -K; k <= K; k++) for (int s = 2; s <= ns; s++) if (k) f(s, k); }
        else for (int s = 2; s <= ns; s++) for (int k = -K; k <= K; k++) if (k) f(s, k);
    };
    each([&](int s, int k) {
        if (isPilot(m, s, k)) { l->pilots++; return; }
        const Cell c{(int16_t)s, (int16_t)k};
        l->dataStd.push_back(c);
        if (taken(s, k)) sig.push_back(c); else l->data.push_back(c);
    });
    if (!a.dataFillsStandardFrame) l->dataStd = l->data;
    const size_t mis0 = a.tisFirst ? (size_t)kTisCells : 0, tis0 = a.tisFirst ? 0 : (size_t)kMisCells;
    l->mis.assign(sig.begin() + (ptrdiff_t)mis0, sig.begin() + (ptrdiff_t)mis0 + kMisCells);
    l->tis.assign(sig.begin() + (ptrdiff_t)tis0, sig.begin() + (ptrdiff_t)tis0 + kTisCells);
    return l;
}

// ---------------------------------------------------------------- CRC, energy dispersal
static uint32_t crcOf(const uint8_t* b, size_t n, int w, uint32_t poly, Assumptions::Crc c) {
    const uint32_t ones = (1u << w) - 1;
    return crc::bits(b, n, w, poly, c == Assumptions::Crc::Zero ? 0 : ones, c == Assumptions::Crc::OnesInverted ? ones : 0);
}
uint32_t crc8(const uint8_t* b, size_t n, Assumptions::Crc c) { return crcOf(b, n, 8, 0x1D, c); }
uint32_t crc16(const uint8_t* b, size_t n, Assumptions::Crc c) { return crcOf(b, n, 16, 0x1021, c); }

void scrambleBits(uint8_t* b, size_t n, size_t from) {
    std::array<uint8_t, 511> s;            // the sequence comes back after 511 bits
    drm::prbs(s.data(), s.size());
    for (size_t i = 0, j = from % s.size(); i < n; i++) { b[i] ^= s[j]; if (++j == s.size()) j = 0; }
}

static void put(Bits& b, uint32_t v, int n) { for (int i = n - 1; i >= 0; i--) b.push_back((uint8_t)((v >> i) & 1)); }
static uint32_t get(const Bits& b, size_t at, int n) { uint32_t v = 0; for (int i = 0; i < n; i++) v = v << 1 | b[at + (size_t)i]; return v; }

// ---------------------------------------------------------------- polar codes (4.3.2 and 4.4.2)
// The information places as ranges (first and last, counted from 1), and the coded bits that are sent. x = u F^(x)n like 5G: the code of nr_polar.cpp.
namespace {
struct Range { int a, b; };
nr::PolarCode makePolar(int n, std::initializer_list<Range> info) {
    nr::PolarCode p;
    p.n = n; p.N = 1 << n; p.iil = false;
    p.frozen.assign((size_t)p.N, 1);
    for (const Range& r : info) for (int i = r.a; i <= r.b; i++) { p.frozen[(size_t)i - 1] = 0; p.info.push_back(i - 1); }
    p.K = (int)p.info.size();
    p.pil.resize(p.info.size());
    std::iota(p.pil.begin(), p.pil.end(), 0);
    return p;
}
const nr::PolarCode& misCode() {
    static const nr::PolarCode p = makePolar(6, {{31, 32}, {46, 48}, {52, 52}, {54, 56}, {58, 64}});
    return p;
}
const nr::PolarCode& tisCode() {
    static const nr::PolarCode p = makePolar(8, {{30, 32}, {44, 44}, {46, 48}, {52, 52}, {54, 56}, {58, 64}, {72, 72}, {76, 76}, {78, 80}, {84, 84},
                                                 {86, 96}, {99, 112}, {136, 136}, {140, 144}, {147, 160}, {162, 168}});
    return p;
}
// The places of the code word that are sent, in order: MIS 17 .. 64, TIS 1 .. 112 and 129 .. 168
std::vector<int> sentPlaces(bool mis) {
    std::vector<int> v;
    if (mis) for (int i = 16; i < 64; i++) v.push_back(i);
    else { for (int i = 0; i < 112; i++) v.push_back(i); for (int i = 128; i < 168; i++) v.push_back(i); }
    return v;
}
Bits polarSend(const Bits& info, bool mis) {
    const Bits d = nr::polarEncode(mis ? misCode() : tisCode(), info);
    Bits out;
    for (int i : sentPlaces(mis)) out.push_back(d[(size_t)i]);
    return out;
}
}

Bits misBits(const Mis& m, const Assumptions& a) {
    Bits b;
    put(b, (uint32_t)m.width, 2); put(b, (uint32_t)m.mode, 2);
    put(b, m.tis16, 1); put(b, (uint32_t)(m.qam / 2 - 1), 2); put(b, m.rate34, 1);
    put(b, crc8(b.data(), b.size(), a.crcSignal), 8);
    return b;
}
Bits misEncode(const Mis& m, const Assumptions& a) {
    Bits b = misBits(m, a);
    if (a.scrambleSignal) scrambleBits(b.data(), b.size(), 0);
    return polarSend(b, true);
}

float misDecode(const float* llr, const Assumptions& a, Mis& best) {
    float top = 0.f, sum = 1e-9f;
    for (int i = 0; i < 48; i++) sum += std::abs(llr[i]);
    for (int v = 0; v < 256; v++) {
        Mis m;
        m.width = (Width)(v >> 6); m.mode = (Mode)((v >> 4) & 3);
        m.tis16 = (v >> 3) & 1; m.qam = 2 * ((v >> 1) & 3) + 2; m.rate34 = v & 1;
        if (m.mode > Mode::C || m.qam > 6) continue;      // reserved
        const Bits c = misEncode(m, a);
        float s = 0.f;
        for (size_t i = 0; i < 48; i++) s += c[i] ? -llr[i] : llr[i];
        if (s > top) { top = s; best = m; }
    }
    return top / sum;
}

Bits tisEncode(const Tis& t, bool qam16, const Assumptions& a) {
    Bits b;
    put(b, 'I', 8); put(b, 'D', 8); put(b, (uint32_t)t.area, 5); put(b, (uint32_t)t.station, 11);
    put(b, (uint32_t)t.hour, 5); put(b, (uint32_t)t.minute, 6); put(b, (uint32_t)t.duration, 6);
    b.resize(b.size() + (qam16 ? 95 : 19), 0);
    put(b, crc8(b.data(), b.size(), a.crcSignal), 8);
    if (a.scrambleSignal) scrambleBits(b.data(), b.size(), 0);
    Bits c = polarSend(Bits(b.begin(), b.begin() + 76), false);
    if (!qam16) return c;
    const Bits d = polarSend(Bits(b.begin() + 76, b.end()), false);
    Bits out(304);
    for (size_t i = 0; i < 152; i++) { out[a.tisHalvesMixed ? 2 * i : i] = c[i]; out[a.tisHalvesMixed ? 2 * i + 1 : 152 + i] = d[i]; }
    return out;
}

bool tisDecode(const float* llr, bool qam16, const Assumptions& a, Tis& t) {
    const std::vector<int> places = sentPlaces(false);
    std::vector<Bits> cand[2];
    for (int h = 0; h < (qam16 ? 2 : 1); h++) {
        std::vector<float> v(256, 200.f);   // a bit that is not sent depends on frozen places only, so it is 0
        for (size_t i = 0; i < 152; i++) v[(size_t)places[i]] = llr[qam16 ? (a.tisHalvesMixed ? 2 * i + (size_t)h : 152 * (size_t)h + i) : i];
        Bits none;
        nr::polarDecode(tisCode(), v, 8, none, [](const Bits& b, void* ctx) { static_cast<std::vector<Bits>*>(ctx)->push_back(b); return false; }, &cand[h]);
    }
    if (!qam16) cand[1].assign(1, Bits());
    for (const Bits& x : cand[0]) for (const Bits& y : cand[1]) {
        Bits b = x;
        b.insert(b.end(), y.begin(), y.end());
        if (a.scrambleSignal) scrambleBits(b.data(), b.size(), 0);
        const size_t n = b.size() - 8;
        if (get(b, 0, 16) != 0x4944 || get(b, n, 8) != crc8(b.data(), n, a.crcSignal)) continue;
        t.area = (int)get(b, 16, 5); t.station = (int)get(b, 21, 11);
        t.hour = (int)get(b, 32, 5); t.minute = (int)get(b, 37, 6); t.duration = (int)get(b, 43, 6);
        if (t.hour < 24 && t.minute < 60) return true;
    }
    return false;
}

} // namespace dect2::navdat
