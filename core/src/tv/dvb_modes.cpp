// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/tv/dvb_modes.h"
#include "dect2/t2/t2profile.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace dect2::vgen {
namespace {

using Params = std::vector<ModeParam>;
using Modes = std::vector<DvbMode>;

int systemIndex(DvbSystem s) { return std::clamp((int)s, 0, kNumDvbSystems - 1); }

DvbMode makeMode(DvbSystem system, std::initializer_list<int> values) {
    DvbMode m;
    m.system = system;
    int i = 0;
    for (int v : values) m.value[i++] = (int8_t)v;
    return m;
}

// elementary period of the OFDM systems in microseconds, for 5, 6, 7 and 8 MHz channels
constexpr double kPeriod[4] = {7.0 / 40, 7.0 / 48, 1.0 / 8, 7.0 / 64};

// ---- DVB-T (EN 300 744) ----

Params paramsT() {
    return {{"Channel", {"5 MHz", "6 MHz", "7 MHz", "8 MHz"}},
            {"FFT", {"2K", "8K"}},
            {"Guard interval", {"1/4", "1/8", "1/16", "1/32"}},
            {"Modulation", {"QPSK", "16-QAM", "64-QAM"}},
            {"Code rate", {"1/2", "2/3", "3/4", "5/6", "7/8"}}};
}

Modes modesT() {
    constexpr int points[2] = {2048, 8192}, carriers[2] = {1705, 6817}, dataCarriers[2] = {1512, 6048};
    constexpr double guard[4] = {1.0 / 4, 1.0 / 8, 1.0 / 16, 1.0 / 32};
    constexpr double rate[5] = {1.0 / 2, 2.0 / 3, 3.0 / 4, 5.0 / 6, 7.0 / 8};
    constexpr double cn[3][5] = {{3.5, 5.3, 6.3, 7.3, 7.9}, {9.3, 11.4, 12.6, 13.8, 14.4}, {13.8, 16.7, 18.2, 19.4, 20.2}};
    Modes out;
    for (int ch = 0; ch < 4; ch++)
        for (int fft = 0; fft < 2; fft++)
            for (int gi = 0; gi < 4; gi++)
                for (int mod = 0; mod < 3; mod++)
                    for (int cr = 0; cr < 5; cr++) {
                        DvbMode m = makeMode(DvbSystem::T, {ch, fft, gi, mod, cr});
                        const double useful = points[fft] * kPeriod[ch], symbol = useful * (1 + guard[gi]);
                        m.bwMHz = carriers[fft] / useful;
                        m.rateMbps = dataCarriers[fft] * 2 * (mod + 1) * rate[cr] * 188.0 / 204.0 / symbol;
                        m.cnDb = cn[mod][cr];
                        out.push_back(m);
                    }
    return out;
}

// ---- DVB-T2 (EN 302 755) ----

Params paramsT2(bool narrow) {
    return {{"Channel", narrow ? std::vector<std::string>{"1.7 MHz"}
                               : std::vector<std::string>{"5 MHz", "6 MHz", "7 MHz", "8 MHz", "10 MHz"}},
            {"FFT", {"1K", "2K", "4K", "8K", "16K", "32K"}},
            {"Carriers", {"Normal", "Extended"}},
            {"Guard interval", {"1/128", "1/32", "1/16", "19/256", "1/8", "19/128", "1/4"}},
            {"Pilot pattern", {"PP1", "PP2", "PP3", "PP4", "PP5", "PP6", "PP7", "PP8"}},
            {"Modulation", {"QPSK", "16-QAM", "64-QAM", "256-QAM"}},
            {"Code rate", {"1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "1/3", "2/5"}},
            {"FEC frame", {"64 800", "16 200"}},
            {"Profile", {"T2-Base", "T2-Lite"}}};
}

// Per pilot pattern PP1..PP8: data cells of a symbol (table 48, no tone reservation; 0: no such combination) and the C/N correction
// for the pilot boost (TS 102 831 table 46)
struct Cells { int data; double corr; };
struct SymbolRow { int fft; bool extended; Cells pp[8]; };
constexpr SymbolRow kSymbols[] = {
    {0, false, {{764, .34}, {768, .32}, {798, .44}, {804, .42}, {818, .48}, {}, {}, {}}},
    {1, false, {{1522, .35}, {1532, .33}, {1596, .43}, {1602, .42}, {1632, .47}, {}, {1646, .29}, {}}},
    {2, false, {{3084, .39}, {3092, .37}, {3228, .47}, {3234, .45}, {3298, .51}, {}, {3328, .34}, {}}},
    {3, false, {{6208, .41}, {6214, .39}, {6494, .49}, {6498, .48}, {6634, .53}, {}, {6698, .37}, {6698, .37}}},
    {3, true, {{6296, .41}, {6298, .41}, {6584, .50}, {6588, .48}, {6728, .52}, {}, {6788, .39}, {6788, .38}}},
    {4, false, {{12418, .41}, {12436, .38}, {12988, .49}, {13002, .47}, {13272, .52}, {13288, .49}, {13416, .33}, {13406, .35}}},
    {4, true, {{12678, .42}, {12698, .38}, {13262, .49}, {13276, .47}, {13552, .52}, {13568, .49}, {13698, .34}, {13688, .35}}},
    {5, false, {{}, {24886, .37}, {}, {26022, .45}, {}, {26592, .48}, {26836, .33}, {26812, .35}}},
    {5, true, {{}, {25412, .37}, {}, {26572, .45}, {}, {27152, .48}, {27404, .33}, {27376, .35}}},
};

Modes modesT2(bool narrow) {
    constexpr double narrowPeriod[1] = {71.0 / 131};
    constexpr double widePeriod[5] = {kPeriod[0], kPeriod[1], kPeriod[2], kPeriod[3], 7.0 / 80};
    constexpr int points[6] = {1024, 2048, 4096, 8192, 16384, 32768};
    constexpr int carriers[6][2] = {{853, 0}, {1705, 0}, {3409, 0}, {6817, 6913}, {13633, 13921}, {27265, 27841}};
    constexpr double guard[7] = {1.0 / 128, 1.0 / 32, 1.0 / 16, 19.0 / 256, 1.0 / 8, 19.0 / 128, 1.0 / 4};
    constexpr int guardSignalled[7] = {4, 0, 1, 6, 2, 5, 3};   // the numbering of t2profile.h
    constexpr int kBch[2][8] = {{32208, 38688, 43040, 48408, 51648, 53840, 0, 0},
                                {7032, 9552, 10632, 11712, 12432, 13152, 5232, 6312}};
    constexpr int nLdpc[2] = {64800, 16200};
    // TS 102 831 tables 44 and 45, Gaussian channel
    constexpr double cn[2][4][6] = {
        {{1.0, 2.3, 3.1, 4.1, 4.7, 5.2}, {6.0, 7.6, 8.9, 10.0, 10.8, 11.4},
         {9.9, 12.0, 13.5, 15.1, 16.1, 16.8}, {13.2, 16.1, 17.8, 20.0, 21.3, 22.0}},
        {{0.7, 2.5, 3.4, 4.3, 4.9, 5.5}, {5.5, 7.9, 9.1, 10.3, 11.1, 11.7},
         {9.2, 12.3, 13.8, 15.5, 16.4, 17.1}, {12.6, 16.9, 18.1, 20.3, 21.6, 22.4}}};
    const DvbSystem system = narrow ? DvbSystem::T2Narrow : DvbSystem::T2;
    const double* period = narrow ? narrowPeriod : widePeriod;
    const int channels = narrow ? 1 : 5;
    Modes out;
    for (int ch = 0; ch < channels; ch++)
        for (const SymbolRow& row : kSymbols)
            for (int gi = 0; gi < 7; gi++)
                for (int pp = 0; pp < 8; pp++)
                    for (int mod = 0; mod < 4; mod++)
                        for (int cod = 0; cod < 8; cod++)
                            for (int frame = 0; frame < 2; frame++)
                                for (int profile = 0; profile < 2; profile++) {
                                    const bool lite = profile == 1;
                                    const Cells& cells = row.pp[pp];
                                    if (!cells.data || !kBch[frame][cod]) continue;
                                    if (lite && (frame != 1 || !t2LiteFft(points[row.fft]))) continue;
                                    if (!t2CodeRateAllowed(cod, lite) || !t2ModCodAllowed(mod, cod, lite)) continue;
                                    if (!(t2PilotMask(points[row.fft], guardSignalled[gi], false, lite) & (1 << pp))) continue;
                                    const int ext = row.extended ? 1 : 0;
                                    DvbMode m = makeMode(system, {ch, row.fft, ext, gi, pp, mod, cod, frame, profile});
                                    const double useful = points[row.fft] * period[ch], symbol = useful * (1 + guard[gi]);
                                    m.bwMHz = carriers[row.fft][ext] / useful;
                                    m.rateMbps = cells.data * 2.0 * (mod + 1) * (kBch[frame][cod] - 80) / nLdpc[frame] / symbol;
                                    // no thresholds are published for rates 1/3 and 2/5
                                    m.hasCn = cod < 6;
                                    if (m.hasCn) m.cnDb = cn[frame][mod][cod] + cells.corr;
                                    if (lite) m.capMbps = kT2LiteMaxPlpBps / 1e6;
                                    out.push_back(m);
                                }
    return out;
}

// ---- DVB-S (EN 300 421) ----

Params paramsS() { return {{"Code rate", {"1/2", "2/3", "3/4", "5/6", "7/8"}}}; }

Modes modesS() {
    constexpr double rate[5] = {1.0 / 2, 2.0 / 3, 3.0 / 4, 5.0 / 6, 7.0 / 8};
    constexpr double ebN0[5] = {4.5, 5.0, 5.5, 6.0, 6.4};
    Modes out;
    for (int cr = 0; cr < 5; cr++) {
        DvbMode m = makeMode(DvbSystem::S, {cr});
        m.bwMHz = 1.35;
        m.rateMbps = 2 * rate[cr] * 188.0 / 204.0;
        m.cnDb = ebN0[cr] + 10 * std::log10(m.rateMbps);
        out.push_back(m);
    }
    return out;
}

// ---- DVB-S2 and S2X (EN 302 307) ----

// symbols of a physical-layer frame: a header slot, the 90-symbol data slots, and with pilots 36 symbols after every 16 slots
int frameSymbols(int nLdpc, int bits, bool pilots) {
    const int slots = (nLdpc + 90 * bits - 1) / (90 * bits);
    return 90 * (slots + 1) + (pilots ? 36 * ((slots - 1) / 16) : 0);
}

constexpr double kRollOff[6] = {0.35, 0.25, 0.20, 0.15, 0.10, 0.05};
const char* const kRollOffName[6] = {"0.35", "0.25", "0.20", "0.15", "0.10", "0.05"};

Params paramsS2() {
    return {{"Modulation", {"QPSK", "8PSK", "16APSK", "32APSK"}},
            {"Code rate", {"1/4", "1/3", "2/5", "1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"}},
            {"FEC frame", {"Normal (64 800)", "Short (16 200)"}},
            {"Pilots", {"Off", "On"}},
            {"Roll-off", {kRollOffName[0], kRollOffName[1], kRollOffName[2]}}};
}

Modes modesS2() {
    constexpr int kBch[2][11] = {{16008, 21408, 25728, 32208, 38688, 43040, 48408, 51648, 53840, 57472, 58192},
                                 {3072, 5232, 6312, 7032, 9552, 10632, 11712, 12432, 13152, 14232, 0}};
    constexpr int nLdpc[2] = {64800, 16200};
    // Es/N0 of EN 302 307-1 table 13; NO: not a MODCOD
    constexpr double NO = 1000;
    constexpr double esN0[4][11] = {
        {-2.35, -1.24, -0.30, 1.00, 2.23, 3.10, 4.03, 4.68, 5.18, 6.20, 6.42},
        {NO, NO, NO, NO, 5.50, 6.62, 7.91, NO, 9.35, 10.69, 10.98},
        {NO, NO, NO, NO, NO, 8.97, 10.21, 11.03, 11.61, 12.89, 13.13},
        {NO, NO, NO, NO, NO, NO, 12.73, 13.64, 14.28, 15.69, 16.05}};
    Modes out;
    for (int mod = 0; mod < 4; mod++)
        for (int cr = 0; cr < 11; cr++)
            for (int frame = 0; frame < 2; frame++) {
                if (esN0[mod][cr] == NO || !kBch[frame][cr]) continue;
                for (int pilots = 0; pilots < 2; pilots++)
                    for (int ro = 0; ro < 3; ro++) {
                        DvbMode m = makeMode(DvbSystem::S2, {mod, cr, frame, pilots, ro});
                        m.bwMHz = 1 + kRollOff[ro];
                        m.rateMbps = double(kBch[frame][cr] - 80) / frameSymbols(nLdpc[frame], mod + 2, pilots != 0);
                        m.cnDb = esN0[mod][cr];
                        m.hasCn = frame == 0;   // the table is for normal frames
                        out.push_back(m);
                    }
            }
    return out;
}

enum Constellation { BPSK, BPSKS, QPSK, PSK8, APSK8, APSK16, APSK32, APSK64, APSK128, APSK256 };
constexpr int kBits[10] = {1, 1, 2, 3, 3, 4, 5, 6, 7, 8};
enum Frame { Normal, Short, Vl1, Vl2 };

struct ModCod { Frame frame; Constellation con; const char* rate; int kBch; double esN0; };
constexpr ModCod kS2x[] = {
    {Normal, QPSK, "13/45", 18528, -2.03}, {Normal, QPSK, "9/20", 28968, 0.22}, {Normal, QPSK, "11/20", 35448, 1.45},
    {Normal, APSK8, "5/9-L", 35808, 4.73}, {Normal, APSK8, "26/45-L", 37248, 5.13},
    {Normal, PSK8, "23/36", 41208, 6.12}, {Normal, PSK8, "25/36", 44808, 7.02}, {Normal, PSK8, "13/18", 46608, 7.49},
    {Normal, APSK16, "1/2-L", 32208, 5.97}, {Normal, APSK16, "8/15-L", 34368, 6.55}, {Normal, APSK16, "5/9-L", 35808, 6.84},
    {Normal, APSK16, "26/45", 37248, 7.51}, {Normal, APSK16, "3/5", 38688, 7.80}, {Normal, APSK16, "3/5-L", 38688, 7.41},
    {Normal, APSK16, "28/45", 40128, 8.10}, {Normal, APSK16, "23/36", 41208, 8.38}, {Normal, APSK16, "2/3-L", 43008, 8.43},
    {Normal, APSK16, "25/36", 44808, 9.27}, {Normal, APSK16, "13/18", 46608, 9.71}, {Normal, APSK16, "7/9", 50208, 10.65},
    {Normal, APSK16, "77/90", 55248, 11.99},
    {Normal, APSK32, "2/3-L", 43040, 11.10}, {Normal, APSK32, "32/45", 45888, 11.75}, {Normal, APSK32, "11/15", 47328, 12.17},
    {Normal, APSK32, "7/9", 50208, 13.05},
    {Normal, APSK64, "32/45-L", 45888, 13.98}, {Normal, APSK64, "11/15", 47328, 14.81}, {Normal, APSK64, "7/9", 50208, 15.47},
    {Normal, APSK64, "4/5", 51648, 15.87}, {Normal, APSK64, "5/6", 53840, 16.55},
    {Normal, APSK128, "3/4", 48408, 17.73}, {Normal, APSK128, "7/9", 50208, 18.53},
    {Normal, APSK256, "29/45-L", 41568, 16.98}, {Normal, APSK256, "2/3-L", 43008, 17.24}, {Normal, APSK256, "31/45-L", 44448, 18.10},
    {Normal, APSK256, "32/45", 45888, 18.59}, {Normal, APSK256, "11/15-L", 47328, 18.84}, {Normal, APSK256, "3/4", 48408, 19.57},
    {Short, QPSK, "11/45", 3792, -2.50}, {Short, QPSK, "4/15", 4152, -2.24}, {Short, QPSK, "14/45", 4872, -1.46},
    {Short, QPSK, "7/15", 7392, 0.60}, {Short, QPSK, "8/15", 8472, 1.45}, {Short, QPSK, "32/45", 11352, 3.66},
    {Short, PSK8, "7/15", 7392, 3.83}, {Short, PSK8, "8/15", 8472, 4.71}, {Short, PSK8, "26/45", 9192, 5.52},
    {Short, PSK8, "32/45", 11352, 7.54},
    {Short, APSK16, "7/15", 7392, 5.99}, {Short, APSK16, "8/15", 8472, 6.93}, {Short, APSK16, "26/45", 9192, 7.66},
    {Short, APSK16, "3/5", 9552, 8.10}, {Short, APSK16, "32/45", 11352, 9.81},
    {Short, APSK32, "2/3", 10632, 11.41}, {Short, APSK32, "32/45", 11352, 12.18},
    {Vl1, QPSK, "2/9", 14208, -2.85}, {Vl1, BPSK, "1/5", 5660, -6.85}, {Vl1, BPSK, "11/45", 7740, -5.50},
    {Vl1, BPSK, "1/3", 10620, -4.00}, {Vl1, BPSKS, "1/5", 2512, -9.90}, {Vl1, BPSKS, "11/45", 3792, -8.30},
    {Vl2, BPSK, "1/5", 3072, -6.10}, {Vl2, BPSK, "4/15", 4152, -4.90}, {Vl2, BPSK, "1/3", 5232, -3.72},
};

// every rate of the list once, by numeric value, "x-L" after "x"
std::vector<std::string> s2xRates() {
    std::vector<std::string> rates;
    for (const ModCod& mc : kS2x)
        if (std::find(rates.begin(), rates.end(), mc.rate) == rates.end()) rates.push_back(mc.rate);
    const auto key = [](const std::string& r) {
        const double num = std::atof(r.c_str()), den = std::atof(r.c_str() + r.find('/') + 1);
        return std::make_pair(num / den, r.find("-L") != std::string::npos);
    };
    std::sort(rates.begin(), rates.end(), [&](const std::string& a, const std::string& b) { return key(a) < key(b); });
    return rates;
}

Params paramsS2x() {
    return {{"Constellation", {"BPSK", "BPSK-S", "QPSK", "8PSK", "8APSK", "16APSK", "32APSK", "64APSK", "128APSK", "256APSK"}},
            {"Code rate", s2xRates()},
            {"FEC frame", {"Normal (64 800)", "Short (16 200)", "VL-SNR set 1", "VL-SNR set 2"}},
            {"Pilots", {"Off", "On", "In the VL-SNR frame"}},
            {"Roll-off", {std::begin(kRollOffName), std::end(kRollOffName)}}};
}

Modes modesS2x() {
    const std::vector<std::string> rates = s2xRates();
    Modes out;
    for (const ModCod& mc : kS2x) {
        const bool veryLow = mc.frame == Vl1 || mc.frame == Vl2;
        const int cr = (int)(std::find(rates.begin(), rates.end(), mc.rate) - rates.begin());
        for (int pilots = veryLow ? 2 : 0; pilots <= (veryLow ? 2 : 1); pilots++)
            for (int ro = 0; ro < 6; ro++) {
                DvbMode m = makeMode(DvbSystem::S2X, {mc.con, cr, mc.frame, pilots, ro});
                // a VL-SNR frame has a fixed length
                const int symbols = mc.frame == Vl1   ? 33282
                                    : mc.frame == Vl2 ? 16686
                                                      : frameSymbols(mc.frame == Normal ? 64800 : 16200, kBits[mc.con], pilots == 1);
                m.bwMHz = 1 + kRollOff[ro];
                m.rateMbps = double(mc.kBch - 80) / symbols;
                m.cnDb = mc.esN0;
                out.push_back(m);
            }
    }
    return out;
}

} // namespace

const char* dvbSystemName(DvbSystem system) {
    static const char* const names[kNumDvbSystems] = {"DVB-T", "DVB-T2", "DVB-T2 1.7 MHz", "DVB-S", "DVB-S2", "DVB-S2X"};
    const int i = (int)system;
    return i >= 0 && i < kNumDvbSystems ? names[i] : "";
}

bool isSatellite(DvbSystem system) {
    return system == DvbSystem::S || system == DvbSystem::S2 || system == DvbSystem::S2X;
}

const std::vector<ModeParam>& modeParams(DvbSystem system) {
    static const std::array<Params, kNumDvbSystems> all = {paramsT(), paramsT2(false), paramsT2(true), paramsS(), paramsS2(), paramsS2x()};
    return all[systemIndex(system)];
}

const std::vector<DvbMode>& dvbModes(DvbSystem system) {
    static const std::array<Modes, kNumDvbSystems> all = {modesT(), modesT2(false), modesT2(true), modesS(), modesS2(), modesS2x()};
    return all[systemIndex(system)];
}

std::string modeName(const DvbMode& mode) {
    const Params& params = modeParams(mode.system);
    const auto text = [&](int i) -> const std::string& { return params[i].values[mode.value[i]]; };
    const auto channel = [&] {
        std::string c = text(0);
        c.erase(std::remove(c.begin(), c.end(), ' '), c.end());
        return c;
    };
    switch (mode.system) {
    case DvbSystem::T:
        return "T-" + channel() + "-" + text(1) + "-GI" + text(2) + "-" + text(3) + "-" + text(4);
    case DvbSystem::T2:
    case DvbSystem::T2Narrow:
        return "T2-" + channel() + "-" + text(1) + (mode.value[2] ? "E" : "") + "-GI" + text(3) + "-" + text(4) + "-" + text(5) + "-" +
               text(kT2CodeRateParam) + (mode.value[7] ? "-S" : "-N") + (mode.value[kT2ProfileParam] ? "-Lite" : "");
    case DvbSystem::S:
        return "S-QPSK-" + text(0);
    case DvbSystem::S2:
        return "S2-" + text(0) + "-" + text(1) + (mode.value[2] ? "-S" : "-N") + (mode.value[3] ? "-POn" : "-POff") + "-RO" + text(4);
    case DvbSystem::S2X: {
        static const char* const frame[4] = {"-N", "-S", "-VL1", "-VL2"};
        static const char* const pilots[3] = {"-POff", "-POn", ""};
        return "S2X-" + text(0) + " " + text(1) + frame[mode.value[2]] + pilots[mode.value[3]] + "-RO" + text(4);
    }
    default:
        return {};
    }
}

ModeFilter openFilter() {
    ModeFilter f;
    f.fill(-1);
    return f;
}

bool matches(const DvbMode& mode, const ModeFilter& filter) {
    for (int i = 0; i < kMaxModeParams; i++)
        if (filter[i] >= 0 && filter[i] != mode.value[i]) return false;
    return true;
}

std::string filterText(DvbSystem system, const ModeFilter& filter) {
    std::string out;
    const size_t n = modeParams(system).size();
    for (size_t i = 0; i < n; i++) {
        if (i) out += ',';
        out += std::to_string(filter[i]);
    }
    return out;
}

void filterFromText(DvbSystem system, const std::string& text, ModeFilter& filter) {
    if (text.empty()) return;
    const Params& params = modeParams(system);
    size_t start = 0;
    for (size_t i = 0; i < params.size(); i++) {
        const size_t comma = text.find(',', start);
        const std::string field = text.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
        char* end = nullptr;
        const long v = std::strtol(field.c_str(), &end, 10);
        const bool number = !field.empty() && end == field.c_str() + field.size();
        filter[i] = number && v >= 0 && v < (long)params[i].values.size() ? (int)v : -1;
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
}

ModeFit fitMode(const DvbMode& mode, const LinkInput& link) {
    constexpr double slack = 1e-9;
    const double need = link.kbps / 1000;
    ModeFit fit;
    if (isSatellite(mode.system)) {
        // the symbol rate is free: take what the bitrate asks for
        fit.symbolRate = need / mode.rateMbps;
        fit.bwMHz = fit.symbolRate * mode.bwMHz;
        fit.capacityMbps = link.bwMHz / mode.bwMHz * mode.rateMbps;
    } else {
        fit.bwMHz = mode.bwMHz;
        fit.capacityMbps = mode.capMbps > 0 ? std::min(mode.rateMbps, mode.capMbps) : mode.rateMbps;
    }
    fit.marginDb = link.cnDb - mode.cnDb;
    fit.ok = mode.hasCn && fit.bwMHz <= link.bwMHz * (1 + slack) && fit.capacityMbps >= need * (1 - slack) && fit.marginDb >= 0;
    return fit;
}

bool betterChoice(const ModeChoice& a, const ModeChoice& b) {
    if (a.fit.bwMHz != b.fit.bwMHz) return a.fit.bwMHz < b.fit.bwMHz;
    if (a.fit.marginDb != b.fit.marginDb) return a.fit.marginDb > b.fit.marginDb;
    return a.fit.capacityMbps > b.fit.capacityMbps;
}

std::vector<ModeChoice> availableModes(DvbSystem system, const ModeFilter& filter, const LinkInput& link) {
    std::vector<ModeChoice> out;
    for (const DvbMode& m : dvbModes(system)) {
        if (!matches(m, filter)) continue;
        const ModeFit fit = fitMode(m, link);
        if (fit.ok) out.push_back({&m, fit});
    }
    std::stable_sort(out.begin(), out.end(), betterChoice);
    return out;
}

} // namespace dect2::vgen
