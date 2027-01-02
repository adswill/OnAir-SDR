// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Native driver for the SDRplay RSPs (RSP1, RSP1A, RSP1B, RSP2, RSPduo, RSPdx, RSPdx-R2) through the SDRplay API 3.x. The API is a
// service plus a library that the user installs from sdrplay.com (separately from SDRconnect; OnAir does not ship it); the library is
// loaded at run time like the other radios' libraries (native_common.h). The API's interface is in sdrplay_api_min.h.
#include "native_common.h"
#include "dect2/common/diag.h"
#define DECT2_SDRPLAY_CALL DECT2_CALL
#include "sdrplay_api_min.h"
#include "dect2/fastscan/radio_caps.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/source/offset_tune.h"
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <thread>

namespace dect2 {
namespace native {

namespace sp = dect2::sdrplay;

// Where the SDRplay API installer puts the library (SDRplay API Specification 3.15, section 6)
static std::vector<std::string> sdrplayLibNames() {
    std::vector<std::string> v;
#ifdef _WIN32
#ifdef _WIN64
    const char* arch = "\\x64\\sdrplay_api.dll";
#else
    const char* arch = "\\x86\\sdrplay_api.dll";
#endif
    // the installer records its folder (it can be changed during the install)
    for (const char* key : {"SOFTWARE\\SDRplay\\Service\\API", "SOFTWARE\\WOW6432Node\\SDRplay\\Service\\API"}) {
        HKEY h = nullptr;
        if (RegOpenKeyExA(HKEY_LOCAL_MACHINE, key, 0, KEY_QUERY_VALUE, &h) != ERROR_SUCCESS) continue;
        char dir[MAX_PATH * 2] = {0};
        DWORD size = sizeof dir - 1, type = 0;
        if (RegQueryValueExA(h, "Install_Dir", nullptr, &type, (LPBYTE)dir, &size) == ERROR_SUCCESS && (type == REG_SZ || type == REG_EXPAND_SZ) && dir[0]) {
            std::string d(dir, strnlen(dir, sizeof dir));
            while (!d.empty() && (d.back() == '\\' || d.back() == '/')) d.pop_back();
            v.push_back(d + arch);
        }
        RegCloseKey(h);
    }
    for (const char* env : {"ProgramW6432", "ProgramFiles"})
        if (const char* pf = getenv(env)) v.push_back(std::string(pf) + "\\SDRplay\\API" + arch);
    v.push_back(std::string("C:\\Program Files\\SDRplay\\API") + arch);
    {   // a copy next to the program
        const std::string dir = dect2::codec::programDir();
        if (!dir.empty()) v.push_back(dect2::codec::joinPath(dir, "sdrplay_api.dll"));
    }
    v.push_back("sdrplay_api.dll");
#else
    // the API installers for macOS and Linux both install libsdrplay_api.so.3 (also on macOS: .so, not .dylib)
    for (const char* dir : {"/usr/local/lib/", "/usr/lib/", "/opt/homebrew/lib/"}) {
        v.push_back(std::string(dir) + "libsdrplay_api.so.3");
        v.push_back(std::string(dir) + "libsdrplay_api.so");
    }
    v.push_back("libsdrplay_api.so.3");
    v.push_back("libsdrplay_api.so");
#endif
    return v;
}

struct SdrplayApi {
    sp::ErrT (DECT2_CALL* Open)(void) = nullptr;
    sp::ErrT (DECT2_CALL* Close)(void) = nullptr;
    sp::ErrT (DECT2_CALL* ApiVersion)(float*) = nullptr;
    sp::ErrT (DECT2_CALL* LockDeviceApi)(void) = nullptr;
    sp::ErrT (DECT2_CALL* UnlockDeviceApi)(void) = nullptr;
    sp::ErrT (DECT2_CALL* GetDevices)(sp::DeviceT*, unsigned int*, unsigned int) = nullptr;
    sp::ErrT (DECT2_CALL* SelectDevice)(sp::DeviceT*) = nullptr;
    sp::ErrT (DECT2_CALL* ReleaseDevice)(sp::DeviceT*) = nullptr;
    const char* (DECT2_CALL* GetErrorString)(sp::ErrT) = nullptr;
    sp::ErrorInfoT* (DECT2_CALL* GetLastError)(sp::DeviceT*) = nullptr;
    sp::ErrT (DECT2_CALL* GetDeviceParams)(void*, sp::DeviceParamsT**) = nullptr;
    sp::ErrT (DECT2_CALL* Init)(void*, sp::CallbackFnsT*, void*) = nullptr;
    sp::ErrT (DECT2_CALL* Uninit)(void*) = nullptr;
    sp::ErrT (DECT2_CALL* Update)(void*, sp::TunerSelectT, sp::ReasonForUpdateT, sp::ReasonForUpdateExtension1T) = nullptr;
    bool ok = false;        // the library is there with every function
    bool opened = false;    // sdrplay_api_Open() worked: the service answers
    float version = 0;
    std::mutex mu;
    DynLib lib;
    SdrplayApi() {
        if (nativeDisabled() || !lib.open(sdrplayLibNames())) return;
        ok = lib.get(Open, "sdrplay_api_Open") && lib.get(Close, "sdrplay_api_Close") && lib.get(ApiVersion, "sdrplay_api_ApiVersion") &&
             lib.get(LockDeviceApi, "sdrplay_api_LockDeviceApi") && lib.get(UnlockDeviceApi, "sdrplay_api_UnlockDeviceApi") &&
             lib.get(GetDevices, "sdrplay_api_GetDevices") && lib.get(SelectDevice, "sdrplay_api_SelectDevice") &&
             lib.get(ReleaseDevice, "sdrplay_api_ReleaseDevice") && lib.get(GetErrorString, "sdrplay_api_GetErrorString") &&
             lib.get(GetDeviceParams, "sdrplay_api_GetDeviceParams") && lib.get(Init, "sdrplay_api_Init") && lib.get(Uninit, "sdrplay_api_Uninit") &&
             lib.get(Update, "sdrplay_api_Update");
        if (!ok) { DIAG(720491, "The SDRplay API library %s lacks functions OnAir SDR needs, so SDRplay radios cannot be used (an API older than 3.x?).", lib.path.c_str()); fprintf(stderr, "SDRplay API library %s lacks functions OnAir SDR needs (an API older than 3.x?)\n", lib.path.c_str()); fflush(stderr); }
        if (ok) lib.opt(GetLastError, "sdrplay_api_GetLastError");
    }
    // The API wants Open() first and Close() last; it stays open while OnAir runs (a service that was not running yet is tried again on the
    // next rescan)
    // Not closed at exit: the API's own atexit/shared-memory state is already torn down by then on Linux, and sdrplay_api_Close() aborted
    // inside free() on every quit for people who only had the library installed (#319). The service drops a client when its process ends.
    ~SdrplayApi() = default;
    std::string err(sp::ErrT e) { const char* s = GetErrorString ? GetErrorString(e) : nullptr; return s ? s : "error " + std::to_string((int)e); }
    bool ensureOpen() {
        std::lock_guard<std::mutex> lk(mu);
        if (opened || !ok) return opened;
        // #828: a service started a moment ago (or woken by the first client) may not answer at once: three tries, half a second apart
        sp::ErrT e = Open();
        for (int i = 0; i < 2 && e != sp::Success; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(500)); e = Open(); }
        if (e != sp::Success) {
            // the API's own reason in the message (#828: "not running" was shown while the user had started it)
            problem = "the SDRplay API service does not answer (" + err(e) + "): start or restart it, or reinstall the SDRplay API";   // "SDRplay API service": the fix-it entry
            if (!warnedService) fprintf(stderr, "SDRplay API found but its service is not running (sdrplay_api_Open: %s): start the \"SDRplay API\" service, or reinstall the SDRplay API from sdrplay.com\n", err(e).c_str());
            warnedService = true;
            fflush(stderr);
            return false;
        }
        float v = 0;
        const sp::ErrT ve = ApiVersion(&v);
        if (ve != sp::Success) {   // InvalidServiceVersion: the library and the running service come from different installs
            problem = "SDRplay API library and service do not match: reinstall the API from sdrplay.com";
            DIAG(438831, "The SDRplay API library does not work with the running service (%s), so SDRplay radios cannot be used.", err(ve).c_str());
            fprintf(stderr, "SDRplay API: the library does not work with the running service (%s): reinstall the SDRplay API from sdrplay.com\n", err(ve).c_str());
            fflush(stderr);
            Close();
            return false;
        }
        // 3.x keeps the layouts of what OnAir uses (sdrplay_api_min.h); 3.07 is the oldest the layouts were checked against
        if (v < 3.065f || v >= 4.0f) {
            problem = "SDRplay API version not supported: install the current 3.x from sdrplay.com";
            DIAG(105794, "SDRplay API version %.2f is not supported (3.07 or a newer 3.x is needed), so SDRplay radios cannot be used.", v);
            fprintf(stderr, "SDRplay API %.2f is not supported: OnAir SDR needs SDRplay API 3.07 or a newer 3.x (install the current one from sdrplay.com)\n", v);
            fflush(stderr);
            Close();
            return false;
        }
        if (v > sp::kHeaderVersion + 0.005f) fprintf(stderr, "SDRplay API %.2f (newer than the %.2f OnAir SDR was written for; 3.x keeps its layouts, so it should work)\n", v, sp::kHeaderVersion);
        else fprintf(stderr, "SDRplay API %.2f\n", v);
        fflush(stderr);
        version = v;
        opened = true;
        problem.clear();
        return true;
    }
    std::string problem;    // why the last ensureOpen() failed, as a one-line hint ("" when it worked)
    int listed = -1;        // how many radios the last GetDevices() returned (-1: not asked yet)
    bool hasValidFlag() const { return version > 3.075f; }   // DeviceT.valid exists from 3.08 on

private:
    bool warnedService = false;
};
static SdrplayApi& sdrplayApi() { static SdrplayApi a; return a; }

// ------------------------------------------------------------------ the models

static const char* sdrplayModel(unsigned char hw) {
    switch (hw) {
    case sp::kRsp1: return "RSP1";
    case sp::kRsp1A: return "RSP1A";
    case sp::kRsp1B: return "RSP1B";
    case sp::kRsp2: return "RSP2";
    case sp::kRspDuo: return "RSPduo";
    case sp::kRspDx: return "RSPdx";
    case sp::kRspDxR2: return "RSPdx-R2";
    default: return nullptr;
    }
}

// LNA gain reduction in dB of each LNAstate, by frequency band: the tables in section 5 of the SDRplay API Specification 3.15
// (RSP2: ports A/B; RSPduo: the 50 ohm ports; RSPdx: HDR mode off). A band holds frequencies below upToHz.
struct LnaBand { double upToHz; int n; int gr[28]; };
static const LnaBand kLnaRsp1[] = {{420e6, 4, {0, 24, 19, 43}}, {1000e6, 4, {0, 7, 19, 26}}, {1e12, 4, {0, 5, 19, 24}}};
static const LnaBand kLnaRsp1A[] = {{60e6, 7, {0, 6, 12, 18, 37, 42, 61}},
                                    {420e6, 10, {0, 6, 12, 18, 20, 26, 32, 38, 57, 62}},
                                    {1000e6, 10, {0, 7, 13, 19, 20, 27, 33, 39, 45, 64}},
                                    {1e12, 9, {0, 6, 12, 20, 26, 32, 38, 43, 62}}};
static const LnaBand kLnaRsp1B[] = {{50e6, 7, {0, 6, 12, 18, 37, 42, 61}},
                                    {420e6, 10, {0, 6, 12, 18, 20, 26, 32, 38, 57, 62}},   // 50-60 and 60-420 MHz are the same
                                    {1000e6, 10, {0, 7, 13, 19, 20, 27, 33, 39, 45, 64}},
                                    {1e12, 9, {0, 6, 12, 20, 26, 32, 38, 43, 62}}};
static const LnaBand kLnaRsp2[] = {{420e6, 9, {0, 10, 15, 21, 24, 34, 39, 45, 64}}, {1000e6, 6, {0, 7, 10, 17, 22, 41}}, {1e12, 6, {0, 5, 21, 15, 15, 34}}};
static const LnaBand kLnaHiZ[] = {{1e12, 5, {0, 6, 12, 18, 37}}};   // RSP2/RSPduo AM port, API 3.15 section 5
static const LnaBand kLnaRspDx[] = {
    {12e6, 19, {0, 3, 6, 9, 12, 15, 24, 27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57, 60}},
    {50e6, 20, {0, 3, 6, 9, 12, 15, 18, 24, 27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57, 60}},
    {60e6, 25, {0, 3, 6, 9, 12, 20, 23, 26, 29, 32, 35, 38, 44, 47, 50, 53, 56, 59, 62, 65, 68, 71, 74, 77, 80}},
    {250e6, 27, {0, 3, 6, 9, 12, 15, 24, 27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57, 60, 63, 66, 69, 72, 75, 78, 81, 84}},
    {420e6, 28, {0, 3, 6, 9, 12, 15, 18, 24, 27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57, 60, 63, 66, 69, 72, 75, 78, 81, 84}},
    {1000e6, 21, {0, 7, 10, 13, 16, 19, 22, 25, 31, 34, 37, 40, 43, 46, 49, 52, 55, 58, 61, 64, 67}},
    {1e12, 19, {0, 5, 8, 11, 14, 17, 20, 32, 35, 38, 41, 44, 47, 50, 53, 56, 59, 62, 65}}};
static const LnaBand kLnaRspDxHdr[] = {{1e12, 22, {0, 3, 6, 9, 12, 15, 18, 21, 24, 25, 27, 30, 33, 36, 39, 42, 45, 48, 51, 54, 57, 60}}};   // RSPdx HDR mode

static void lnaTable(unsigned char hw, const LnaBand*& first, size_t& count, bool hiZ = false, bool hdr = false) {
    if (hiZ && (hw == sp::kRsp2 || hw == sp::kRspDuo)) { first = kLnaHiZ; count = 1; return; }
    if (hdr && (hw == sp::kRspDx || hw == sp::kRspDxR2)) { first = kLnaRspDxHdr; count = 1; return; }
    switch (hw) {
    case sp::kRsp1: first = kLnaRsp1; count = 3; return;
    case sp::kRsp1B: first = kLnaRsp1B; count = 4; return;
    case sp::kRsp2: first = kLnaRsp2; count = 3; return;
    case sp::kRspDx: case sp::kRspDxR2: first = kLnaRspDx; count = 7; return;
    default: first = kLnaRsp1A; count = 4; return;   // RSP1A, RSPduo (the same table) and models newer than this code
    }
}
static const LnaBand& lnaBand(unsigned char hw, double hz, bool hiZ = false, bool hdr = false) {
    const LnaBand* t; size_t n;
    lnaTable(hw, t, n, hiZ, hdr);
    for (size_t i = 0; i < n; i++) if (hz < t[i].upToHz) return t[i];
    return t[n - 1];
}

// The app has one gain in dB, 0..sdrplayMaxGain(): the top is the least gain reduction the radio has (LNAstate 0 and an IF gain
// reduction of 20 dB), every dB below it is one dB more reduction. The IF stage takes the first 30 dB of extra reduction (gRdB 20..50); past
// that the LNA steps in with the smallest reduction that keeps gRdB at 50 or below, so the LNA keeps its gain (and the low noise figure)
// as long as possible while the IF stage keeps some room either way.
constexpr int kGrIfMin = 20, kGrIfMax = 59, kGrIfSoft = 50;
static int sdrplayMaxGain(unsigned char hw, bool hiZ = false) {
    const LnaBand* t; size_t n;
    lnaTable(hw, t, n, hiZ);
    int top = 0;
    for (size_t i = 0; i < n; i++) for (int k = 0; k < t[i].n; k++) top = std::max(top, t[i].gr[k]);
    return top + (kGrIfMax - kGrIfMin);
}
// The RSPdx below 2 MHz: from an LNA reduction of 24 dB (LNAstate 6 of the 0-12 MHz table, past its 15 -> 24 dB step) a line the radio makes
// itself at 0 Hz RF rises about 20 dB and follows the IF gain; with gRdB under about 49 it reaches the ADC's full scale and the whole band
// fills with noise (measured on an RSPdx, API 3.15, Zero IF and Low IF). So below that step the IF stage takes all its range first, and
// past it the IF stays near its largest reduction. Either split: the linearity one reaches LNAstate 6 with the IF at gRdB 20.
// Not in HDR mode: it has its own signal path and LNA table.
constexpr int kDxLfLineLnaDb = 24;
constexpr int kDxLfSafeIfMin = 51;
static int sdrplayDxLfLna(unsigned char hw, double hz, const LnaBand& b, int reduce, int pick, bool hdr) {
    if (hdr || !(hw == sp::kRspDx || hw == sp::kRspDxR2) || hz >= 2e6 || b.gr[pick] < kDxLfLineLnaDb) return pick;
    int below = -1, past = -1;
    for (int k = 0; k < b.n; k++) {
        if (b.gr[k] < kDxLfLineLnaDb) { if (below < 0 || b.gr[k] > b.gr[below]) below = k; }
        else if (b.gr[k] >= reduce - kGrIfMax && (past < 0 || b.gr[k] < b.gr[past])) past = k;
    }
    if (below >= 0 && reduce - b.gr[below] <= kGrIfMax) return below;
    return past >= 0 ? past : pick;
}

// linearity: the same total, but the LNA takes the reduction first (the largest LNA reduction that leaves the IF stage at its minimum reduction or
// more): a strong signal reaches the mixer and the ADC through less gain. Auto gain asks for it near strong neighbours / after an overload.
// The RSPdx's HDR mode has its own LNA table (the same 60 dB at most): the gain scale stays the one of the normal mode.
static void sdrplayGain(unsigned char hw, double hz, double gainDb, int& lnaState, int& gRdB, bool hiZ = false, bool linearity = false, bool hdr = false) {
    const int gMax = sdrplayMaxGain(hw, hiZ);
    const int g = (int)std::lround(std::min<double>(gMax, std::max(0.0, gainDb)));
    const int reduce = gMax - g + kGrIfMin;   // total gain reduction wanted
    const LnaBand& b = lnaBand(hw, hz, hiZ, hdr);
    int pick = -1;
    if (linearity) {
        for (int k = 0; k < b.n; k++)
            if (b.gr[k] <= reduce - kGrIfMin && (pick < 0 || b.gr[k] > b.gr[pick])) pick = k;
        if (pick >= 0) { lnaState = pick = sdrplayDxLfLna(hw, hz, b, reduce, pick, hdr); gRdB = std::min(kGrIfMax, std::max(kGrIfMin, reduce - b.gr[pick])); return; }
    }
    for (int k = 0; k < b.n; k++)   // the smallest LNA reduction that leaves the IF stage at kGrIfSoft or below (the tables are not all sorted)
        if (b.gr[k] >= reduce - kGrIfSoft && (pick < 0 || b.gr[k] < b.gr[pick])) pick = k;
    if (pick < 0) for (int k = 0; k < b.n; k++) if (pick < 0 || b.gr[k] > b.gr[pick]) pick = k;   // past the end: the most the LNA can do
    lnaState = pick = sdrplayDxLfLna(hw, hz, b, reduce, pick, hdr);
    gRdB = std::min(kGrIfMax, std::max(kGrIfMin, reduce - b.gr[pick]));
}

// Tests (tests/source/test_autogain_split.cpp): the LNA state and IF gain reduction of an overall gain, and the total reduction they make
void sdrplayGainSplitForTest(unsigned char hw, double hz, double gainDb, bool linearity, int& lnaState, int& gRdB, int& lnaGrDb, bool hdr) {
    sdrplayGain(hw, hz, gainDb, lnaState, gRdB, false, linearity, hdr);
    lnaGrDb = lnaBand(hw, hz, false, hdr).gr[lnaState];
}

// A gain stage the user set by hand ("lnastate" = the LNA state, "ifgr" = the IF gain reduction, -1 or absent: follow the gain slider)
static void sdrplayStageOverride(unsigned char hw, double hz, const TuneSettings& s, int& lnaState, int& gRdB, bool hiZ = false, bool hdr = false) {
    const int l = (int)std::lround(atof(radioOption(s, "lnastate", "-1").c_str()));
    const int g = (int)std::lround(atof(radioOption(s, "ifgr", "-1").c_str()));
    if (l < 0 && g < 0) return;
    const LnaBand& b = lnaBand(hw, hz, hiZ, hdr);
    if (l >= 0 && g >= 0) {
        lnaState = std::min(l, b.n - 1);
        gRdB = std::min(kGrIfMax, std::max(kGrIfMin, g));
        return;
    }
    const int gMax = sdrplayMaxGain(hw, hiZ);
    const int gain = (int)std::lround(std::min<double>(gMax, std::max(0.0, s.gainDb)));
    const int reduce = gMax - gain + kGrIfMin;
    const bool dxLfGuard = !hdr && (hw == sp::kRspDx || hw == sp::kRspDxR2) && hz < 2e6;
    if (l >= 0) {
        // Only LNA pinned: let IF carry the remaining reduction, keeping non-HDR RSPdx LF ADC protection when LNA >= 24 dB (#1120).
        lnaState = std::min(l, b.n - 1);
        const int minIf = (dxLfGuard && b.gr[lnaState] >= kDxLfLineLnaDb) ? kDxLfSafeIfMin : kGrIfMin;
        gRdB = std::min(kGrIfMax, std::max(minIf, reduce - b.gr[lnaState]));
    } else {
        // Only IF pinned: pick the LNA state closest to the remaining reduction (tie: lower reduction), avoiding >= 24 dB on non-HDR RSPdx LF when IF < 51 dB (#1120).
        gRdB = std::min(kGrIfMax, std::max(kGrIfMin, g));
        const bool forbidHighLna = dxLfGuard && gRdB < kDxLfSafeIfMin;
        const int wantLna = std::max(0, reduce - gRdB);
        int best = 0;
        int bestDiff = std::abs(b.gr[0] - wantLna);
        for (int k = 1; k < b.n; k++) {
            if (forbidHighLna && b.gr[k] >= kDxLfLineLnaDb) continue;
            const int d = std::abs(b.gr[k] - wantLna);
            if (d < bestDiff || (d == bestDiff && b.gr[k] < b.gr[best])) { best = k; bestDiff = d; }
        }
        lnaState = best;
    }
}

// Antenna power (bias-tee): the RSP1A/1B, RSP2, RSPduo and RSPdx/dx-R2 have it, each in its own part of the parameters; the RSP1 has none
static bool sdrplayHasBiasT(unsigned char hw) {
    return hw == sp::kRsp1A || hw == sp::kRsp1B || hw == sp::kRsp2 || hw == sp::kRspDuo || hw == sp::kRspDx || hw == sp::kRspDxR2;
}
// The notch filters (API: rfNotchEnable, the FM/MW broadcast notch; rfDabNotchEnable, the DAB band III notch; the RSPduo's Hi-Z input has its
// own MW notch, tuner1AmNotchEnable): every model but the RSP1 has the broadcast notch, the RSP2 has no DAB notch. All are off by default
// (the API's default, which OnAir left alone before these settings).
static bool sdrplayHasNotch(unsigned char hw) { return sdrplayHasBiasT(hw); }
static bool sdrplayHasDabNotch(unsigned char hw) { return sdrplayHasNotch(hw) && hw != sp::kRsp2; }
static bool sdrplayIsDx(unsigned char hw) { return hw == sp::kRspDx || hw == sp::kRspDxR2; }
constexpr double kHdrBelowHz = 2e6;     // the RSPdx's HDR mode is for the bands below 2 MHz
constexpr double kHiZTopHz = 30e6;      // the Hi-Z inputs of the RSP2 and RSPduo: 1 kHz - 30 MHz (data sheets)

// The gain split in use (#870): the user's choice, else Auto gain's while Auto is on ("gainsplit", never saved), else sensitivity
static bool sdrplayLinearity(const TuneSettings& s) {
    const std::string m = radioOption(s, "gainsplitmode", "auto");
    if (m == "linearity" || m == "sensitivity") return m == "linearity";
    return radioOption(s, "gainsplit", "sensitivity") == "linearity";
}

// Tests (tests/source/test_autogain_models.cpp): overall gain split with manual single-stage overrides (#1120)
void sdrplayGainWithOverrideForTest(unsigned char hw, double hz, const TuneSettings& s, int& lnaState, int& gRdB, int& lnaGrDb, bool hdr = false, bool hiZ = false) {
    sdrplayGain(hw, hz, s.gainDb, lnaState, gRdB, hiZ, sdrplayLinearity(s), hdr);
    sdrplayStageOverride(hw, hz, s, lnaState, gRdB, hiZ, hdr);
    lnaGrDb = lnaBand(hw, hz, hiZ, hdr).gr[lnaState];
}

static std::vector<RadioSetting> sdrplaySettings(unsigned char hw) {
    std::vector<RadioSetting> v = {ppmSetting(0.01)};
    // #870: how one gain is spread over the LNA state and the IF gain. Auto: Auto gain may choose (its choice is not saved); a choice here
    // is kept and Auto gain leaves it alone. Sensitivity: more LNA gain (weak signals, long and medium wave); linearity: less (strong signals).
    v.push_back(choiceSetting("gainsplitmode", "Gain split",
                              "How the one gain value is spread over the LNA state and the IF gain.\n"
                              "Auto: Sensitivity, or what Auto gain picks while it runs. Sensitivity: more LNA gain, best for weak signals\n"
                              "and long / medium wave. Linearity: less LNA gain, for strong signals that overload the radio.",
                              {"auto", "sensitivity", "linearity"}, {"Auto", "Sensitivity", "Linearity"}, "auto"));
    if (sdrplayHasNotch(hw))
        v.push_back(boolSetting("rfnotch", "FM/MW notch", "The radio's notch filter for the FM broadcast band (and on most models medium wave, and the MW notch of the\nRSPduo's Hi-Z input): cuts strong broadcast stations that overload the radio elsewhere. Leave it off to receive FM or MW."));
    if (sdrplayHasDabNotch(hw))
        v.push_back(boolSetting("dabnotch", "DAB notch", "The radio's notch filter for DAB (band III, about 155-260 MHz): cuts strong DAB multiplexes. Leave it off to receive DAB."));
    if (sdrplayIsDx(hw))
        v.push_back(boolSetting("hdr", "HDR mode (below 2 MHz)", "The RSPdx's high dynamic range mode for the bands below 2 MHz (LF, MW): fewer intermodulation products and spurs.\nUsed only while tuned below 2 MHz."));
    {   // the radio's own gain control and the tuner's IF mode
        RadioSetting a;
        a.type = RadioSetting::Choice; a.key = "agc"; a.label = "Radio gain control (AGC)"; a.restart = false;
        a.values = {"off", "slow", "medium", "fast"}; a.names = {"Off (OnAir SDR's gain slider / Auto gain)", "Slow (5 Hz)", "Medium (50 Hz)", "Fast (100 Hz)"}; a.def = "off";
        a.help = "The SDRplay API's own AGC: it moves the IF gain reduction to keep the ADC level at the set point. When on, leave OnAir SDR's Auto gain off (two loops would fight); the gain slider then sets the LNA state only.";
        v.push_back(a);
        RadioSetting sp_;
        sp_.type = RadioSetting::Number; sp_.key = "agc_setpoint"; sp_.label = "AGC set point"; sp_.unit = "dBFS"; sp_.minV = -72; sp_.maxV = -20; sp_.step = 1; sp_.def = "-60";
        sp_.help = "The level the radio's AGC aims for, in dB below full scale (the API's default is -60; -72 is the quietest, -20 the loudest).";
        v.push_back(sp_);
        RadioSetting f;
        f.type = RadioSetting::Choice; f.key = "lowif"; f.label = "Tuner IF mode"; f.restart = true;
        f.values = {"zero", "450", "1620", "2048"}; f.names = {"Zero IF (default)", "Low IF 450 kHz (2 MS/s base, filters up to 600 kHz)", "Low IF 1620 kHz (6 MS/s base, 1.536 MHz filter)", "Low IF 2048 kHz (8 MS/s base, 5-8 MHz filters)"}; f.def = "zero";
        f.help = "Low IF has no DC spike at the centre of the spectrum. The sample rate and the analogue filter follow the mode (shown in the log); the rate is 2, 6 or 8 MS/s divided by a power of two. On the RSPduo both tuners can run together, each at up to 2 Msps; OnAir SDR then chooses the IF mode itself.";
        v.push_back(f);
    }
    {   // the two gain stages by hand; -1 follows the gain slider (the default)
        RadioSetting l;
        l.type = RadioSetting::Number; l.key = "lnastate"; l.label = "Gain stage: LNA state"; l.unit = ""; l.minV = -1; l.maxV = 27; l.step = 1; l.def = "-1";
        l.help = "The RF (LNA) gain reduction by hand: 0 = the most LNA gain, higher = more reduction (the steps depend on the model and the band; a value past the last one is the last). -1: follow the gain slider (the default).";
        v.push_back(l);
        RadioSetting g;
        g.type = RadioSetting::Number; g.key = "ifgr"; g.label = "Gain stage: IF gain reduction"; g.unit = "dB"; g.minV = -1; g.maxV = kGrIfMax; g.step = 1; g.def = "-1";
        g.help = "The IF gain reduction by hand, 20 to 59 dB (more = less gain). -1: follow the gain slider (the default). Set by hand it replaces what the slider gives the IF stage.";
        v.push_back(g);
    }
    return v;
}

// The analogue IF filter: the narrowest that holds the channel and what the app wants its filter to pass (a narrow channel can sit off the
// radio's centre), but never wider than the sample rate; with a rate the user chose and no filter asked for, the widest for that rate
static sp::Bw_MHzT sdrplayBandwidth(double channelHz, double filterHz, double rate, double offCentreHz, bool rateChosen = false) {
    return sp::ifBandwidth(channelHz, filterHz, rate, offCentreHz, rateChosen);
}

// The engine tunes a narrow-channel mode this far above the channel (engine_tune.cpp): the IF filter must hold the channel there
static double tuneOffsetHz(const TuneSettings& s) {
    const auto it = s.radio.find("tune_offset_hz");
    return it != s.radio.end() ? atof(it->second.c_str()) : 0;
}

// ------------------------------------------------------------------ the source

// the radios OnAir has open: GetDevices() no longer lists those, so a rescan while streaming keeps them from this list
struct InUse { DeviceInfo info; unsigned char hw; };
static std::mutex gInUseMu;
static std::vector<InUse> gInUse;

class SdrplaySource;

// The library's calls wait for the service, and a stuck service never lets them return (#319, #1101). So every call made with a session's lock
// held runs on a thread of its own and is waited for only this long: the lock is always free again after a moment, and stop() returns.
constexpr std::chrono::milliseconds kCallLimit{4000}, kInitLimit{8000};   // (Init: start() itself gives up after 5 s)
struct SdrplayCalls {   // the calls for one selection of a radio, or those for the list of radios; kept by the threads that make them
    std::mutex m;
    std::condition_variable cv;
    int late = 0;                      // calls given up on that have not returned yet
    enum { NoAck, Acking, AckLate } ack = NoAck;   // event() is in the acknowledgement of an overload (AckLate: an update gave up waiting for it)
    bool stuckLocked() const { return late > 0 || ack == AckLate; }
    bool stuck() { std::lock_guard<std::mutex> lk(m); return stuckLocked(); }
};
// False: f did not return within the limit. whenLate then runs after it, if it ever returns; both own everything they touch.
static bool sdrplayCall(const std::shared_ptr<SdrplayCalls>& c, std::chrono::milliseconds limit, std::function<void()> f, std::function<void()> whenLate = {}) {
    struct One { bool done = false, givenUp = false; };
    auto one = std::make_shared<One>();
    std::thread([c, one, f, whenLate] {
        f();
        std::unique_lock<std::mutex> lk(c->m);
        one->done = true;
        if (one->givenUp) {
            lk.unlock();
            if (whenLate) whenLate();
            lk.lock();
            c->late--;
        }
        c->cv.notify_all();
    }).detach();
    std::unique_lock<std::mutex> lk(c->m);
    if (c->cv.wait_for(lk, limit, [&] { return one->done; })) return true;
    one->givenUp = true;
    c->late++;
    return false;
}
// Those that find and select a radio: they take the lock that all programs with the API share, so one that is stuck holds up every radio
static const std::shared_ptr<SdrplayCalls>& sdrplayListCalls() {
    static auto* c = new std::shared_ptr<SdrplayCalls>(std::make_shared<SdrplayCalls>());
    return *c;
}

// One radio, shared by the sources that use it: one source, or two on an RSPduo with a receiver on each tuner (#1080). There is one per serial
// number and it lives until the program ends, because it is what the API's callbacks get and a stuck API may still call back late.
// Lock order: a source's cfg_ or devMu_, then mu, then Slot::m. Never a source's cfg_ with mu held.
struct SdrplaySession {
    std::recursive_mutex mu;           // every API call for the radio but event()'s, and everything below that is not atomic; never held for long (kCallLimit)
    std::shared_ptr<SdrplayCalls> calls = std::make_shared<SdrplayCalls>();   // a new one with each selection
    sp::DeviceT dev{};                 // as selected; its handle counts while selected is true
    sp::DeviceParamsT* params = nullptr;
    bool selected = false;
    bool streaming = false;            // between Init and Uninit
    bool switching = false;            // on its way from one tuner to both: released, and about to be selected again
    std::atomic<bool> dual{false};     // selected in dual tuner mode
    std::atomic<int> single{0};        // the member the samples belong to while not dual
    std::atomic<bool> removed{false};  // the API reported the radio as gone since it was selected
    std::atomic<bool> uninitStuck{false};
    std::chrono::steady_clock::time_point switchFailed{};   // when the last switch to both tuners failed
    SdrplaySource* member[2] = {};     // the sources that hold the radio, by SdrplaySource::idx_: the RSPduo's tuner 1 and tuner 2
    struct Applied { TuneSettings s; double rate = 0; } applied[2];   // what each member runs with (the other one must not take its cfg_ to ask)
    struct Unsent { unsigned int why = 0, why1 = 0; } unsent[2];   // update flags of what the parameters hold and the radio has not taken yet, per member; Init takes everything
    struct Slot { std::mutex m; SdrplaySource* src = nullptr; bool overloaded = false; } slot[2];   // where the callbacks deliver, and the tuner's last overload report; m is held only while they do
    std::atomic<unsigned> ackOwed{0};  // overload reports still to be acknowledged, a bit per TunerSelectT value
};
static std::shared_ptr<SdrplaySession> sdrplaySession(const std::string& serial) {
    static std::mutex mu;
    static auto* all = new std::map<std::string, std::shared_ptr<SdrplaySession>>;   // (never freed: see above)
    std::lock_guard<std::mutex> lk(mu);
    auto& p = (*all)[serial];
    if (!p) p = std::make_shared<SdrplaySession>();
    return p;
}

constexpr double kDuoAdcHz = 6e6;      // dual tuner mode: DeviceT.rspDuoSampleFreq, which goes with the low IF of 1620 kHz
constexpr double kDuoMaxRate = 2e6;    // and the most each tuner then delivers

class SdrplaySource : public NativeSource {
public:
    // args: the serial, then "#" and the antenna input for the radios that have more than one (listSdrplay)
    SdrplaySource(const std::string& args, const DeviceInfo& info) : info_(info) {
        const size_t cut = args.find('#');
        serial_ = args.substr(0, cut);
        if (cut != std::string::npos) port_ = atoi(args.c_str() + cut + 1);
        idx_ = port_ == 1 ? 1 : 0;
        ses_ = sdrplaySession(serial_);
    }
    ~SdrplaySource() override { stop(); }
    uint64_t adcOverloadSamples() const override { return overSamples_.load(std::memory_order_relaxed); }

protected:
    using Clock = std::chrono::steady_clock;
    using Lock = std::unique_lock<std::recursive_mutex>;

    bool openDevice(const TuneSettings& s, std::string& err) override {
        SdrplayApi& api = sdrplayApi();
        if (!api.ensureOpen()) { DIAG_ERROR(955729, "The SDRplay API service is not running, so the SDRplay radio cannot be opened."); err = "SDRplay: the SDRplay API service is not running (start it, or reinstall the SDRplay API from sdrplay.com)"; return false; }
        if (sdrplayListCalls()->stuck()) return noAnswer(err);
        SdrplaySession& ses = *ses_;
        Lock lk(ses.mu);
        if (!run_) capped_ = false;   // (the stream thread opening the radio again keeps the rate the receiver runs at)
        removed_ = false;
        bias_ = false;
        overloads_ = 0;
        overloaded_ = false;
        conv_.assign(8192, cf32(0, 0));   // the stream callback converts into this; no allocation there
        auto got = std::make_shared<Selected>();
        bool dual = false;
        Clock::time_point gapFrom{};
        // A radio that was just released (the receiver stopping before a scan) comes back in the service's list only after a moment
        // (up to a few seconds on Windows): look again for up to 4 s before calling it gone. The stream thread opening it again after an
        // unplug (run_ is set then) looks once: it comes back every second anyway, and stop() waits for it
        for (int tries = 0;; tries++) {
            if (ses.selected && !ses.removed && !ses.member[idx_] && ses.member[1 - idx_] && ses.dev.hwVer == sp::kRspDuo) {   // the other tuner is in use here
                if (!mayJoin(s, err)) { openFailure_ = OpenFailure::Final; return false; }
                if (ses.dual) return enter(s, err);
                gapFrom = leaveSingle();
            }
            const bool switching = ses.switching && ses.member[idx_] == this;
            if (!ses.selected && (!ses.switching || switching)) {
                dual = ses.switching && ses.member[1 - idx_];   // (the other receiver may have stopped meanwhile)
                if (!sdrplayCall(sdrplayListCalls(), kCallLimit, [got, serial = serial_, port = port_, dual] { select(*got, serial, port, dual); },
                                 [got] { if (got->ok) sdrplayApi().ReleaseDevice(&got->dev); })) {
                    abandonSwitch();
                    return noAnswer(err);
                }
                if (got->found) break;
            }
            if (tries >= 40 || (switching ? openCancelled() : run_.load())) break;
            lk.unlock();   // the source that has the radio needs the lock to let go of it
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            lk.lock();
        }
        if (!got->found) {
             DIAG_ERROR(367548, "The SDRplay radio %s is not available (in use by another program, or unplugged), so it is not opened.", serial_.c_str());
             err = "SDRplay: the radio " + serial_ + " is not available (in use by another program, or unplugged)";
            openFailure_ = OpenFailure::Final;   // the 4 s above already waited for it: start() trying again would only make the user wait longer
            abandonSwitch();
            return false;
        }
        if (!got->modeFree) {
            if (dual) {
                DIAG_ERROR(228664, "The SDRplay RSPduo does not offer both tuners at once now, so its second receiver is not opened.");
                err = "SDRplay: the RSPduo does not offer both of its tuners at once now, so only one receiver can use it";
                openFailure_ = OpenFailure::Final;   // every try interrupts the other receiver
            } else {
                DIAG_ERROR(228663, "The SDRplay RSPduo is in use by another program and only its second tuner is free, so it is not opened.");
                err = "SDRplay: the RSPduo is in use by another program (only its second tuner is free, which OnAir SDR does not use)";
            }
            abandonSwitch();
            return false;
        }
        if (!got->ok) {
            DIAG_ERROR(756867, "Opening the SDRplay radio failed (%s), so the radio stays closed.", api.err(got->e).c_str());
            err = "SDRplay: cannot open the radio (in use by another program?): " + api.err(got->e);
            if (dual) openFailure_ = OpenFailure::Final;   // every try interrupts the other receiver
            abandonSwitch();
            return false;
        }
        ses.dev = got->dev;
        ses.calls = std::make_shared<SdrplayCalls>();
        ses.selected = true;
        ses.removed = false;
        ses.uninitStuck = false;
        ses.ackOwed = 0;
        for (auto& u : ses.unsent) u = {};
        ses.dual = dual;
        ses.single = idx_;
        if (ses.dev.tuner != sp::Tuner_A && ses.dev.tuner != sp::Tuner_B && !dual) ses.dev.tuner = sp::Tuner_A;
        ses.params = got->params;
        if (!dual) { ses.switching = false; return enter(s, err, got->e); }
        return enterBoth(s, err, got->e, gapFrom);
    }
    // Finds the radio in the service's list, selects it (for both tuners or for the one the user picked) and reads where its settings are
    struct Selected {
        bool found = false, modeFree = true, ok = false;   // ok: it is selected
        sp::ErrT e = sp::Success;                          // of the last call
        sp::DeviceT dev{};
        sp::DeviceParamsT* params = nullptr;
    };
    static void select(Selected& r, const std::string& serial, int port, bool dual) {
        SdrplayApi& api = sdrplayApi();
        sp::DeviceT devs[sp::kMaxDevices];
        memset(devs, 0, sizeof devs);
        unsigned int n = 0;
        api.LockDeviceApi();   // nobody else may pick a radio between the list and the selection
        r.e = api.GetDevices(devs, &n, sp::kMaxDevices);
        for (unsigned int i = 0; r.e == sp::Success && i < n && i < (unsigned)sp::kMaxDevices; i++)
            if (trimmed(devs[i].SerNo, sizeof devs[i].SerNo) == serial && (!api.hasValidFlag() || devs[i].valid)) { r.found = true; r.dev = devs[i]; }
        if (r.found && r.dev.hwVer == sp::kRspDuo) {
            // one tuner in use: that tuner on its own, like a single-tuner RSP
            r.modeFree = r.dev.rspDuoMode & (dual ? sp::RspDuoMode_Dual_Tuner : sp::RspDuoMode_Single_Tuner);
            r.dev.tuner = dual ? sp::Tuner_Both : port == 1 ? sp::Tuner_B : sp::Tuner_A;   // the socket the user picked: "Tuner 1", "Tuner 2" or "Tuner 1 Hi-Z"
            r.dev.rspDuoMode = dual ? sp::RspDuoMode_Dual_Tuner : sp::RspDuoMode_Single_Tuner;
            r.dev.rspDuoSampleFreq = dual ? kDuoAdcHz : 0;
        }
        if (r.found && r.modeFree) { r.e = api.SelectDevice(&r.dev); r.ok = r.e == sp::Success; }
        api.UnlockDeviceApi();
        if (!r.ok) return;
        r.e = api.GetDeviceParams(r.dev.dev, &r.params);
        if (r.e != sp::Success) r.params = nullptr;
    }
    bool noAnswer(std::string& err) {
        DIAG_ERROR(367549, "The SDRplay API service does not answer, so the SDRplay radio is not opened (restart the service).");
        err = "SDRplay: the SDRplay API service does not answer: restart it, or unplug the radio and plug it in again";
        openFailure_ = OpenFailure::Final;
        return false;
    }

    // The radio is selected (its lock held): takes this source's place in it and writes its settings.
    bool enter(const TuneSettings& s, std::string& err, sp::ErrT e = sp::Success) {
        SdrplaySession& ses = *ses_;
        if (ses.member[idx_] != this) {
            ses.member[idx_] = this;
            std::lock_guard<std::mutex> lk(gInUseMu);
            gInUse.push_back({info_, ses.dev.hwVer});
        }
        takeChannel();
        if (!ch_) {
             DIAG_ERROR(982095, "Reading the SDRplay radio settings failed (API code %d), so the radio is closed again.", (int)e);
             err = "SDRplay: cannot read the radio's settings" + (e != sp::Success ? ": " + sdrplayApi().err(e) : std::string(dev_.tuner == sp::Tuner_B ? " (no settings for tuner 2)" : ""));
            return false;
        }
        ppmAsked_ = radioPpm(s);   // on a radio that the other receiver uses already, its correction stays until this one's is changed
        return configure(s, err, false);
    }
    // The settings of the tuner in use: an RSPduo opened on tuner 2 gets only rxChannelB (rxChannelA is null), so requiring
    // rxChannelA refused tuner 2 with "cannot read the radio's settings: sdrplay_api_Success" (issue #31)
    void takeChannel() {
        dev_.dev = ses_->dev.dev;
        if (dev_.hwVer != ses_->dev.hwVer) dev_.hwVer = ses_->dev.hwVer;   // (read by the source's own thread without the lock; it never changes)
        dev_.tuner = !ses_->dual ? ses_->dev.tuner : idx_ ? sp::Tuner_B : sp::Tuner_A;
        params_ = ses_->params;
        ch_ = !params_ ? nullptr : dev_.tuner == sp::Tuner_B ? params_->rxChannelB : params_->rxChannelA;
        if (!ch_) params_ = nullptr;
    }

    // ---- both tuners of an RSPduo at once (#1080): dual tuner mode, in which each gets at most 2 Msps

    // Whether the other tuner's receiver, which this one would join, leaves room for it. A refusal changes nothing.
    bool mayJoin(const TuneSettings& s, std::string& err) {
        SdrplaySession& ses = *ses_;
        if (ses.uninitStuck || ses.calls->stuck()) return noAnswer(err);
        const double other = ses.applied[1 - idx_].rate;
        if (!ses.dual && other > kDuoMaxRate + 1) {
            char b[260];
            snprintf(b, sizeof b, "SDRplay: both tuners of the RSPduo run together only at up to 2 Msps each, and the receiver on tuner %d runs at %.2f Msps. Set that one to 2 Msps or less, then start this one", 2 - idx_, other / 1e6);
            err = b;
            DIAG_ERROR(318204, "The other tuner of the SDRplay RSPduo runs at %.2f Msps and both together allow 2 Msps each, so the second receiver is refused.", other / 1e6);
            return false;
        }
        if (run_ && !capped_ && planRate(s, false).out > kDuoMaxRate + 1) {   // back after an unplug: a receiver cannot change its rate while it runs
            err = "SDRplay: the other tuner of the RSPduo is in use, which allows only 2 Msps; stop this receiver and start it again";
            DIAG_ERROR(517736, "The SDRplay RSPduo came back with its other tuner in use, which allows only 2 Msps, so the faster receiver stays closed.");
            return false;
        }
        if (run_ && !ses.dual && Clock::now() - ses.switchFailed < std::chrono::seconds(30)) {   // (each try interrupts the other receiver)
            err = "SDRplay: the RSPduo did not run with both tuners a moment ago; trying again in a while";
            return false;
        }
        return true;
    }
    // The switch, first half: the other receiver's stream ends and the radio is given back, to be selected for both tuners. The other one stays
    // a member without a channel until enterBoth() or abandonSwitch(). Returns when its samples stopped.
    Clock::time_point leaveSingle() {
        SdrplaySession& ses = *ses_;
        const auto now = ses.streaming ? Clock::now() : Clock::time_point{};
        if (ses.streaming) uninitBounded();
        ses.member[1 - idx_]->dropChannel();
        letGo();
        ses.switching = true;
        ses.member[idx_] = this;
        std::lock_guard<std::mutex> lk(gInUseMu);
        gInUse.push_back({info_, sp::kRspDuo});
        return now;
    }
    void dropChannel() { params_ = nullptr; ch_ = nullptr; }
    // Second half: both channels written, the stream started for both. The first receiver's settings come from the session's copy.
    bool enterBoth(const TuneSettings& s, std::string& err, sp::ErrT e, Clock::time_point gapFrom) {
        SdrplaySession& ses = *ses_;
        SdrplaySource& other = *ses.member[1 - idx_];
        const SdrplaySession::Applied was = ses.applied[1 - idx_];
        other.takeChannel();
        bool ok = false;
        if (other.ch_) {
            std::string note;   // (it was told when it was opened)
            unsigned int why = 0, why1 = 0;
            other.bias_ = false;
            if (ses.params->devParams) ses.params->devParams->ppm = other.ppmAsked_;
            other.writeStreamPlan(was.s, was.rate);
            other.writeSettings(was.s, was.rate, note, false, why, why1);
            ok = enter(s, err, e) && init(err);
        } else enter(s, err, e);   // (says that the settings cannot be read)
        if (!ok) {
            openFailure_ = OpenFailure::Final;
            if (err.empty()) err = "SDRplay: cannot read the radio's settings";
            abandonSwitch();
            return false;
        }
        ses.switching = false;
        ses.switchFailed = {};
        const double gap = gapFrom == Clock::time_point{} ? 0 : std::chrono::duration<double>(Clock::now() - gapFrom).count();
        if (gap > 0 && other.ring_) other.ring_->noteLost((uint64_t)std::llround(gap * was.rate));
        fprintf(stderr, "SDRplay: both tuners of the RSPduo in use (up to 2 Msps each); tuner %d was interrupted for %.0f ms\n", 2 - idx_, gap * 1e3);
        fflush(stderr);
        return true;
    }
    // The switch did not work: the radio is let go, and the first receiver opens it again for itself as after an unplug
    void abandonSwitch() {
        SdrplaySession& ses = *ses_;
        if (!ses.switching || ses.member[idx_] != this) return;
        ses.switching = false;
        ses.switchFailed = Clock::now();
        if (ses.selected) letGo();
        dropChannel();
        if (SdrplaySource* o = ses.member[1 - idx_]) { o->dropChannel(); o->removed_ = true; }
        DIAG_ERROR(640915, "The SDRplay RSPduo did not change over to both tuners, so the second receiver stays closed and the first opens the radio again.");
    }
    // After Uninit: the radio goes back to the API
    void letGo() {
        SdrplaySession& ses = *ses_;
        if (ses.streaming) uninitBounded();
        if (!ses.uninitStuck) releaseBounded();   // (after a stuck Uninit it would block as well)
        ses.uninitStuck = false;
        ses.selected = false;
        ses.dual = false;
        ses.params = nullptr;
    }
    // sdrplay_api_Init for the tuners selected; the callbacks get the session
    bool init(std::string& err) {
        SdrplaySession& ses = *ses_;
        for (auto& slot : ses.slot) {   // the API reports an overload anew from here on
            std::lock_guard<std::mutex> sl(slot.m);
            slot.overloaded = false;
            if (slot.src) slot.src->overloaded_ = false;
        }
        struct Started { sp::ErrT e = sp::Success; std::string why; };
        auto got = std::make_shared<Started>();
        const bool back = sdrplayCall(ses.calls, kInitLimit, [got, dev = ses.dev, to = &ses]() mutable {
            sp::CallbackFnsT cb;
            cb.StreamACbFn = &SdrplaySource::streamA;
            cb.StreamBCbFn = &SdrplaySource::streamB;
            cb.EventCbFn = &SdrplaySource::event;
            got->e = sdrplayApi().Init(dev.dev, &cb, to);
            if (got->e == sp::Success) return;
            got->why = sdrplayApi().err(got->e);
            if (!sdrplayApi().GetLastError) return;
            const auto* detail = sdrplayApi().GetLastError(&dev);
            if (detail && detail->message[0]) got->why += ": " + trimmed(detail->message, sizeof detail->message);
        }, [got, dev = ses.dev]() mutable {
            if (got->e == sp::Success) sdrplayApi().Uninit(dev.dev);
            sdrplayApi().ReleaseDevice(&dev);
        });
        if (back && got->e == sp::Success) {
            ses.streaming = true;
            for (auto& u : ses.unsent) u = {};
            return true;
        }
        if (!back) ses.uninitStuck = true;   // the late call gives the radio back itself
        err = "SDRplay: the radio did not start: " + (back ? got->why : std::string("the SDRplay API service does not answer"));
        fprintf(stderr, "%s\n", err.c_str());
        fflush(stderr);
        return false;
    }

    // The stream's plan for the settings: what the API runs at, and the rate that comes out
    struct RatePlan { double want, fs, out; int dec; sp::LowIfPlan low; };
    RatePlan planRate(const TuneSettings& s, bool hdr) const {
        RatePlan p;
        // API 3.x accepts ADC rates 2..10 MHz (3.15 rejects 10.66 MHz on the RSPduo).
        // Below 2 Msps the API's decimation (2..32) brings it down.
        p.want = s.rateChosen && s.sampleRate > 0 ? s.sampleRate : std::min(10e6, std::max(62.5e3, s.sampleRate > 0 ? s.sampleRate : 8e6));   // (3.4: a rate the user chose goes to the API as it is)
        if (capped_) p.want = std::min(p.want, kDuoMaxRate);
        p.dec = 1;
        while (p.dec < 32 && p.want * p.dec < 2e6 - 1) p.dec *= 2;
        p.fs = std::max(2e6, p.want * p.dec);
        // a scanner wants the widest hop: zero IF (the only mode with the 8 MHz filter); the user's low-IF choice returns when the radio is opened normally
        const std::string lowIf = s.scanMode ? std::string("zero") : hdr ? std::string("1620") : radioOption(s, "lowif", "zero");
        // at 450 kHz the filter sets the output rate (issue #860), so it is chosen here and stays until the next start
        const sp::Bw_MHzT ifBw = lowIf != "450" ? sp::BW_0_200 : p.want > 500e3 + 1 ? sp::BW_0_600 : sdrplayBandwidth(s.bandwidthMhz * 1e6, s.basebandFilterHz, p.want, tuneOffsetHz(s));
        p.low = sp::lowIfPlan(lowIf == "450" ? 450 : lowIf == "1620" ? 1620 : lowIf == "2048" ? 2048 : 0, hdr ? sp::kHdrApiRate : p.want, ifBw);
        if (p.low.ifType != sp::IF_Zero) { p.fs = p.low.fsHz; p.dec = p.low.decimation; }
        p.out = hdr ? sp::hdrOutRate(p.want) : p.low.ifType != sp::IF_Zero ? p.low.outRate : p.fs / p.dec;
        return p;
    }

    bool configure(const TuneSettings& s, std::string& err, bool live) override {
        SdrplaySession& ses = *ses_;
        Lock lk(ses.mu);
        const bool stopped = !live || !deviceOpen();   // (a change made while the radio was being opened again: its stream has not started, so all of it can be set)
        // An Uninit that was given up, or any call that still hangs: the late call may give the radio back at any moment, so nothing more is written
        // or started. The radio counts as lost, and the stream thread closes it and opens it again.
        const bool lost = stopped && ch_ && (ses.uninitStuck || !answers());
        if (lost) { dropChannel(); removed_ = true; }
        if (!live && !lost && ses.dual && ses.member[idx_] == this && !ses.member[1 - idx_]) {   // alone since the other one stopped: its restart gets the whole radio back
            lk.unlock();
            closeDevice();
            return openDevice(s, err);
        }
        if (!ch_ && !ses.switching && !removed_) return false;
        live = !stopped;
        if (!live) {
            initState_ = 0;
            hdrPlan_ = wantsHdrPlan(s);   // HDR works only on the low IF 1620 kHz plan (sdrplay_api_min.h), whatever "lowif" says
            const bool shared = ses.switching || (ses.dual && !(lost && !ses.member[1 - idx_]));   // (lost while alone: it comes back as a whole)
            if (!shared && !run_) capped_ = false;
            RatePlan p = planRate(s, hdrPlan_);
            if (shared && p.out > kDuoMaxRate + 1) { capped_ = true; p = planRate(s, false); }
            rate_ = p.out;
            requested_ = s.sampleRate;
            checkRate(s.sampleRate, err);
        }
        if (!live || !ch_) ses.applied[idx_] = {s, rate_};
        if (!ch_) return true;   // the radio is on its way to both tuners, or about to be opened again: it gets these settings then
        if (live && !answers()) {
            DIAG_ERROR(436899, "The SDRplay API service does not answer, so the new settings are not applied (restart the service).");
            err = "SDRplay: the radio did not take the new settings: the SDRplay API service does not answer";
            return false;
        }
        if (!live) writeStreamPlan(s, rate_);
        unsigned int why = sp::Update_None, why1 = sp::Update_Ext1_None;
        writeSettings(s, rate_, err, live, why, why1);
        if (!live) { ses.unsent[idx_].why |= why; ses.unsent[idx_].why1 |= why1; return true; }   // (Init takes them all; a running radio gets them in streamLoop)
        const sp::ErrT e = update(why, why1);
        if (e != sp::Success) { DIAG_ERROR(436898, "The SDRplay radio did not take the new settings (%s), so they are not applied.", sdrplayApi().err(e).c_str()); err = "SDRplay: the radio did not take the new settings: " + sdrplayApi().err(e); return false; }
        ses.applied[idx_] = {s, rate_};
        return true;
    }
    // one update for everything that changed, with what the radio refused before (the parameters still hold it); the API refuses a new one while
    // the last is still being applied
    sp::ErrT update(unsigned int why, unsigned int why1) {
        auto& unsent = ses_->unsent[idx_];
        why = unsent.why |= why;
        why1 = unsent.why1 |= why1;
        sp::ErrT e = sp::Success;
        if (why == sp::Update_None && why1 == sp::Update_Ext1_None) return e;
        for (int tries = 0; tries < 5; tries++) {
            e = updateOnce(dev_.tuner, why, why1);
            if (e != sp::RfUpdateError && e != sp::GainUpdateError && e != sp::FsUpdateError) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (e == sp::Success) unsent = {};
        return e;
    }
    // The session's lock held: whether the API can take a call, and the radio's parameters can be written. event() may be in an acknowledgement, which
    // reads them: that is waited for. False: a call is stuck.
    bool answers() {
        SdrplayCalls& calls = *ses_->calls;
        std::unique_lock<std::mutex> lk(calls.m);
        if (calls.stuckLocked()) return false;
        if (calls.cv.wait_for(lk, kCallLimit, [&] { return calls.ack == SdrplayCalls::NoAck; })) return true;
        calls.ack = SdrplayCalls::AckLate;
        return false;
    }
    // The session's lock held. ServiceNotResponding: it did not return in time, or an earlier call has not returned yet.
    sp::ErrT updateOnce(sp::TunerSelectT tuner, unsigned int why, unsigned int why1) {
        const auto calls = ses_->calls;
        const auto until = Clock::now() + kCallLimit;
        if (!answers()) return sp::ServiceNotResponding;
        auto e = std::make_shared<sp::ErrT>(sp::Success);
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(until - Clock::now());
        if (sdrplayCall(calls, left, [e, dev = ses_->dev.dev, tuner, why, why1] { *e = sdrplayApi().Update(dev, tuner, (sp::ReasonForUpdateT)why, (sp::ReasonForUpdateExtension1T)why1); })) return *e;
        DIAG(204379, "The SDRplay API did not take a change of the settings within 4 seconds, so OnAir goes on without it (unplug the radio or restart the SDRplay API service).");
        return sp::ServiceNotResponding;
    }
    // The part of the channel that is set while this source's stream is stopped: rates, IF, filters and the antenna input. rate is what the
    // receiver gets. Called for the other source too, when the radio changes to both tuners: only what the session's lock guards is touched.
    void writeStreamPlan(const TuneSettings& s, double rate) {
        sp::RxChannelParamsT& ch = *ch_;
        const bool dual = ses_->dual;
        scan_ = s.scanMode;
        const RatePlan p = planRate(s, !dual && hdrPlan_);
        const sp::LowIfPlan plan = dual ? sp::lowIfPlan(1620, rate, sp::BW_1_536) : p.low;
        const double fs = dual ? plan.fsHz : p.fs, want = p.want;
        const int dec = dual ? plan.decimation : p.dec;
        lowIfBw_ = plan.ifType != sp::IF_Zero ? plan.bw : sp::BW_Undefined;
        if (plan.ifType != sp::IF_Zero) {
            fprintf(stderr, "SDRplay: low IF %d kHz, ADC %.0f MS/s, decimation %d, output %.0f kS/s\n", (int)plan.ifType, fs / 1e6, dec, plan.outRate / 1e3);
            if (!dual && hdrPlan_) fprintf(stderr, "SDRplay: HDR mode: the tuner on the nearest HDR frequency, the stream shifted and decimated here to %.0f kS/s\n", sp::hdrOutRate(want) / 1e3);
            fflush(stderr);
        }
        {   // the callbacks leave this source alone here (the stream is stopped, or this tuner's slot is empty)
            std::lock_guard<std::mutex> lk(ses_->slot[idx_].m);
            resampleFrom_ = dual && std::fabs(plan.outRate - rate) > 1e-6 ? plan.outRate : 0;   // both tuners: 2 Msps by a power of two, brought to the exact rate here
            if (resampleFrom_ > 0) { hdrRs_.configure(resampleFrom_, rate); hdrRs_.reset(); hdrOut_.reserve(conv_.size()); }
        }
        {
            const unsigned char on = dec > 1 ? 1 : 0;
            if (ch.ctrlParams.decimation.enable != on || ch.ctrlParams.decimation.decimationFactor != dec) ses_->unsent[idx_].why |= sp::Update_Ctrl_Decimation;
            if (params_->devParams) params_->devParams->fsFreq.fsHz = fs;
            ch.ctrlParams.decimation.enable = dec > 1 ? 1 : 0;
            ch.ctrlParams.decimation.decimationFactor = (unsigned char)dec;
            ch.ctrlParams.decimation.wideBandSignal = 1;   // wide-band filters, as the API's own programs use them
            ch.tunerParams.ifType = plan.ifType;
            ch.tunerParams.loMode = sp::LO_Auto;
            ch.tunerParams.gain.minGr = sp::NORMAL_MIN_GR;
            ch.ctrlParams.dcOffset.DCenable = 1;
            ch.ctrlParams.dcOffset.IQenable = 1;
            const auto amPort = port_ == 2 ? sp::RspDuo_AMPORT_1 : sp::RspDuo_AMPORT_2;   // 50 ohm unless the Hi-Z entry
            // the antenna socket of the radios with more than one (the RSPduo picks its tuner in openDevice). The Hi-Z entries (port 2):
            // the RSP2's and the RSPduo tuner 1's high-impedance HF input (AMPORT_1), as SoapySDRPlay3 selects it
            if (dev_.hwVer == sp::kRspDuo) {
                if (ch.rspDuoTunerParams.tuner1AmPortSel != amPort) ses_->unsent[idx_].why |= sp::Update_RspDuo_AmPortSelect;
                ch.rspDuoTunerParams.tuner1AmPortSel = amPort;
            } else if (dev_.hwVer == sp::kRsp2) {
                ch.rsp2TunerParams.antennaSel = port_ == 1 ? sp::Rsp2_ANTENNA_B : sp::Rsp2_ANTENNA_A;
                ch.rsp2TunerParams.amPortSel = port_ == 2 ? sp::Rsp2_AMPORT_1 : sp::Rsp2_AMPORT_2;   // the 50 ohm sockets unless the Hi-Z entry
            } else if ((dev_.hwVer == sp::kRspDx || dev_.hwVer == sp::kRspDxR2) && params_->devParams) {
                params_->devParams->rspDxParams.antennaSel = port_ == 2 ? sp::RspDx_ANTENNA_C : port_ == 1 ? sp::RspDx_ANTENNA_B : sp::RspDx_ANTENNA_A;
            }
            if (!dual && hdrPlan_) {   // (the stream is stopped here: the callback's state can be reset)
                hdrRs_.configure(sp::kHdrApiRate, rate);
                hdrRs_.reset();
                hdrMix_ = OffsetMixer();
                hdrShiftNow_ = 0;
                hdrShift_ = 0;
                hdrOut_.reserve(conv_.size());
            }
        }
    }
    // The settings a running radio takes too: writes what differs, with its update flags. Like writeStreamPlan() it may be called for the other source.
    void writeSettings(const TuneSettings& s, double rate, std::string& err, bool live, unsigned int& why, unsigned int& why1) {
        sp::RxChannelParamsT& ch = *ch_;
        const double offHz = tuneOffsetHz(s);
        sp::Bw_MHzT bw = sdrplayBandwidth(s.bandwidthMhz * 1e6, s.basebandFilterHz, rate, offHz, s.rateChosen);
        if (lowIfBw_ != sp::BW_Undefined) {   // a low IF mode accepts only its own filters
            if (lowIfBw_ == sp::BW_1_536) bw = sp::BW_1_536;
            else if ((int)lowIfBw_ <= 600) bw = lowIfBw_;
            else bw = (int)bw < 5000 ? sp::BW_5_000 : bw;
        }
        if (scan_ && lowIfBw_ == sp::BW_Undefined) bw = sp::BW_8_000;   // scan mode: the widest analogue filter, the whole 8 MHz is one hop
        if (bw != ch.tunerParams.bwType) { ch.tunerParams.bwType = bw; why |= sp::Update_Tuner_BwType; }
        // the RSPs are specified for 1 kHz (RSP1: 10 kHz) to 2 GHz: asked as is outside that, with a note (the API says if it refuses)
        const double fMin = dev_.hwVer == sp::kRsp1 ? 10e3 : 1e3;
        const double f = std::max(0.0, s.centerHz);
        if (f < fMin || f > 2e9) addNote(err, std::string(dev_.hwVer == sp::kRsp1 ? "the SDRplay RSP1 is" : "SDRplay RSPs are") + " specified for " + (dev_.hwVer == sp::kRsp1 ? "10 kHz" : "1 kHz") + " to 2 GHz; the driver may not reach " + std::to_string((long long)std::llround(f / 1e3)) + " kHz or the signal may be weak or absent");
        // HDR mode: the tuner on the nearest HDR frequency, the stream callback shifts the rest (a retune inside its zone moves only the shift)
        const bool hdr = hdrActive(s, f);
        const double rf = hdr ? sp::hdrLoHz(f) : f;
        if (hdrPlan_) hdrShift_ = f - rf;
        if (std::fabs(rf - ch.tunerParams.rfFreq.rfHz) > 0.5) { ch.tunerParams.rfFreq.rfHz = rf; why |= sp::Update_Tuner_Frf; }
        // scan mode hops send only the frequency: the gain stays what the radio opened with (a different LNA state per band would be a second update)
        int lna = ch.tunerParams.gain.LNAstate, gr = ch.tunerParams.gain.gRdB;
        if (fastscan::sdrplayHopUpdatesGain(live, scan_)) {
            sdrplayGain(dev_.hwVer, f, s.gainDb, lna, gr, port_ == 2, sdrplayLinearity(s), hdr);
            sdrplayStageOverride(dev_.hwVer, f, s, lna, gr, port_ == 2, hdr);
        }
        if (lna != ch.tunerParams.gain.LNAstate || gr != ch.tunerParams.gain.gRdB) {
            ch.tunerParams.gain.LNAstate = (unsigned char)lna;
            ch.tunerParams.gain.gRdB = gr;
            why |= sp::Update_Tuner_Gr;
        }
        {   // the radio's own AGC: off by default (the app runs its own gain control; the API's default is on); the set point and the speed follow the settings (the API moves gRdB itself while it is on)
            const std::string mode = radioOption(s, "agc", "off");
            const sp::AgcControlT agc = mode == "slow" ? sp::AGC_5HZ : mode == "medium" ? sp::AGC_50HZ : mode == "fast" ? sp::AGC_100HZ : sp::AGC_DISABLE;
            const int sp_dB = (int)std::lround(std::min(-20.0, std::max(-72.0, radioNumber(s, "agc_setpoint", -60))));
            if (agc != ch.ctrlParams.agc.enable || (agc != sp::AGC_DISABLE && sp_dB != ch.ctrlParams.agc.setPoint_dBfs)) {
                ch.ctrlParams.agc.enable = agc;
                if (agc != sp::AGC_DISABLE) { ch.ctrlParams.agc.setPoint_dBfs = sp_dB; ch.ctrlParams.agc.attack_ms = 0; ch.ctrlParams.agc.decay_ms = 0; ch.ctrlParams.agc.decay_delay_ms = 0; ch.ctrlParams.agc.decay_threshold_dB = 0; ch.ctrlParams.agc.syncUpdate = 0; }
                why |= sp::Update_Ctrl_Agc;
            }
        }
        if (sdrplayHasBiasT(dev_.hwVer) && (!live || s.biasTee != bias_)) {
            if (setBias(s.biasTee, why, why1)) bias_ = s.biasTee;
        }
        radioSettings(s, f, why, why1);
        if (port_ == 2 && (dev_.hwVer == sp::kRsp2 || dev_.hwVer == sp::kRspDuo) && f > kHiZTopHz && err.empty()) {
            DIAG_ERROR(192547, "The SDRplay Hi-Z input only works from 1 kHz to 30 MHz, so a higher frequency is refused.");
            err = "the SDRplay Hi-Z input is for 1 kHz to 30 MHz: use a 50 ohm input above that";
        }
    }

    void closeDevice() override {
        SdrplaySession& ses = *ses_;
        Lock lk(ses.mu);
        if (ses.member[idx_] != this) return;
        { std::lock_guard<std::mutex> sl(ses.slot[idx_].m); ses.slot[idx_].src = nullptr; }
        ses.member[idx_] = nullptr;
        if (!ses.member[1 - idx_] && ses.selected) letGo();   // (else the other tuner's receiver has it, and keeps it as it is)
        dropChannel();
        std::lock_guard<std::mutex> gl(gInUseMu);
        for (auto it = gInUse.begin(); it != gInUse.end(); ++it) if (it->info.nativeArgs == info_.nativeArgs) { gInUse.erase(it); break; }
    }

    void streamLoop() override {
        SdrplaySession& ses = *ses_;
        if (!beginStream()) return;
        while (run_) {
            if (removed_ || ses.removed) {   // returning lets the base class release the radio and open it again every second until it is back
                DIAG(721652, "The SDRplay radio was unplugged or stopped working, so the stream ends.");
                fprintf(stderr, "SDRplay: the radio was unplugged or stopped working; the stream has ended\n");
                fflush(stderr);
                break;
            }
            sendOwedAcks();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        Lock lk(ses.mu);
        { std::lock_guard<std::mutex> sl(ses.slot[idx_].m); ses.slot[idx_].src = nullptr; }
        if (!ses.streaming || !ch_) return;   // (on its way to both tuners, or that failed)
        if (bias_ && answers()) {   // antenna power off while the radio can still take an update (not after Uninit)
            unsigned int why = sp::Update_None, why1 = sp::Update_Ext1_None;
            if (setBias(false, why, why1)) {
                updateOnce(dev_.tuner, why, why1);
                bias_ = false;
            }
        }
        if (!ses.member[1 - idx_]) uninitBounded();   // the other tuner's receiver goes on without a gap
    }

    // Starts the samples: Init for a radio used alone; on one that runs for both tuners already, an update of this tuner. False: refused
    // (initState_ -1), stopped meanwhile, or the radio is gone (the base class opens it again).
    bool beginStream() {
        SdrplaySession& ses = *ses_;
        Lock lk(ses.mu);
        while (ses.switching && !removed_) {   // the other tuner's receiver is starting: the radio comes back with both
            lk.unlock();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            if (!run_) return false;
            lk.lock();
        }
        if (removed_ || ses.removed || !ch_ || (!ses.streaming && (ses.uninitStuck || ses.calls->stuck()))) { initState_ = 1; return false; }   // (stuck: see configure())
        {
            std::lock_guard<std::mutex> sl(ses.slot[idx_].m);
            ses.slot[idx_].src = this;
            if (ses.streaming) noteOverload(ses.slot[idx_].overloaded);   // what was reported while this source was not there to hear it
        }
        bool ok = true;
        if (!ses.streaming) ok = init(initErr_);
        else {
            const sp::ErrT e = update(sp::Update_None, sp::Update_Ext1_None);   // what configure() wrote
            ok = e == sp::Success;
            if (!ok) {
                initErr_ = "SDRplay: the radio did not take this tuner's settings: " + sdrplayApi().err(e);
                DIAG_ERROR(872351, "The SDRplay RSPduo did not take the settings of its second receiver (%s), so that one does not start.", sdrplayApi().err(e).c_str());
            }
        }
        if (!ok) { std::lock_guard<std::mutex> sl(ses.slot[idx_].m); ses.slot[idx_].src = nullptr; }
        initState_ = ok ? 1 : -1;
        return ok;
    }
    // The overload acknowledgements that event() could not send itself
    void sendOwedAcks() {
        SdrplaySession& ses = *ses_;
        if (!ses.ackOwed) return;
        Lock lk(ses.mu, std::try_to_lock);
        if (!lk.owns_lock() || !ses.streaming || ses.calls->stuck()) return;
        const unsigned owed = ses.ackOwed.exchange(0);
        for (int t = sp::Tuner_A; t <= sp::Tuner_Both; t++)
            if (owed & (1u << t)) updateOnce((sp::TunerSelectT)t, sp::Update_Ctrl_OverloadMsgAck, sp::Update_Ext1_None);
    }

private:
    // sdrplay_api_Uninit() waits for the service; after the radio's USB stream stalled it never came back and Stop Receiver froze the whole
    // window (#319). It is given a few seconds (sdrplayCall); if it does not return, the radio is left selected (releasing
    // it would block the same way) and OnAir goes on. Needs the radio's driver state: not testable without the hardware.
    void uninitBounded() {
        ses_->streaming = false;
        if (!sdrplayCall(ses_->calls, kCallLimit, [calls = ses_->calls, dev = ses_->dev.dev] {
                {   // an acknowledgement under way in event() is let through first
                    std::unique_lock<std::mutex> lk(calls->m);
                    calls->cv.wait_for(lk, std::chrono::seconds(1), [&] { return calls->ack == SdrplayCalls::NoAck; });
                }
                sdrplayApi().Uninit(dev);
            }, [dev = ses_->dev]() mutable { sdrplayApi().ReleaseDevice(&dev); })) {   // (the service came back: the radio can be used again)
            ses_->uninitStuck = true;
             DIAG(204377, "The SDRplay API did not stop the stream within 4 seconds, so the radio is given up (unplug it or restart the SDRplay API service).");
             fprintf(stderr, "SDRplay: the API did not stop the stream within 4 s (the radio or the SDRplay service is stuck); giving up on it. Unplug the radio or restart the SDRplay API service.\n");
            fflush(stderr);
        }
    }
    // sdrplay_api_ReleaseDevice() waits for the service's lock and never came back once the radio had left the bus: the server's lock was held
    // by the thread that stopped the receiver, so its whole API stopped answering (#1101). Bounded like Uninit.
    void releaseBounded() {
        if (!sdrplayCall(ses_->calls, kCallLimit, [dev = ses_->dev]() mutable { sdrplayApi().ReleaseDevice(&dev); })) {
            DIAG(204378, "The SDRplay API did not release the radio within 4 seconds, so OnAir goes on without it (unplug it or restart the SDRplay API service).");
            fprintf(stderr, "SDRplay: the API did not release the radio within 4 s (the radio or the SDRplay service is stuck). Unplug the radio or restart the SDRplay API service.\n");
            fflush(stderr);
        }
    }
    // Init runs on the stream thread, also after a rate change. Never report a successful start before the API accepts it.
    bool waitForStreamStart(std::string& err) override {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (initState_.load() == 0 && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        if (initState_.load() == 1) return true;
         DIAG_ERROR(492336, "The SDRplay radio did not start streaming (an error, or no samples within 5 seconds), so the radio is closed again.");
         err = initState_.load() < 0 ? initErr_ : "SDRplay: timed out waiting for the radio to start";
        stop();
        return false;
    }

    // The RSPdx's HDR mode (issue #790) runs on a plan of its own, set when the stream starts: an RSPdx asked for HDR, opened below 2 MHz
    // and not by a scanner. Going below 2 MHz, or turning HDR on, outside that plan restarts the stream; above 2 MHz the plan stays, HDR off.
    bool wantsHdrPlan(const TuneSettings& s) const {
        return sdrplayIsDx(dev_.hwVer) && !s.scanMode && radioFlag(s, "hdr") && s.centerHz < kHdrBelowHz;
    }
    bool needsRestart(const TuneSettings& s) const override { return !hdrPlan_ && wantsHdrPlan(s); }
    bool hdrActive(const TuneSettings& s, double f) const { return hdrPlan_ && radioFlag(s, "hdr") && f < kHdrBelowHz; }

    // The radio settings (TuneSettings::radio): frequency correction, the notch filters, the RSPdx's HDR mode. Each field is written, with its
    // update flag, only when it differs from what the parameters hold: a setting the user never touched leaves the API's default alone.
    void radioSettings(const TuneSettings& s, double f, unsigned int& why, unsigned int& why1) {
        if (!params_ || !ch_) return;
        sp::RxChannelParamsT& ch = *ch_;
        sp::DevParamsT* dp = params_->devParams;
        auto put = [](unsigned char& field, bool on, unsigned int& flags, unsigned int flag) {
            const unsigned char v = on ? 1 : 0;
            if (field != v) { field = v; flags |= flag; }
        };
        if (dp) {   // devParams->ppm, as SoapySDRPlay3 sets it (Update_Dev_Ppm)
            const double ppm = radioPpm(s);   // (one correction for the whole radio: on both tuners, the one changed last)
            if ((!ses_->dual || std::fabs(ppm - ppmAsked_) > 1e-9) && std::fabs(dp->ppm - ppm) > 1e-9) { dp->ppm = ppm; why |= sp::Update_Dev_Ppm; }
            ppmAsked_ = ppm;
        }
        const bool rf = radioFlag(s, "rfnotch"), dab = radioFlag(s, "dabnotch");
        switch (dev_.hwVer) {
        case sp::kRsp1A: case sp::kRsp1B:
            if (dp) { put(dp->rsp1aParams.rfNotchEnable, rf, why, sp::Update_Rsp1a_RfNotchControl); put(dp->rsp1aParams.rfDabNotchEnable, dab, why, sp::Update_Rsp1a_RfDabNotchControl); }
            break;
        case sp::kRsp2:
            put(ch.rsp2TunerParams.rfNotchEnable, rf, why, sp::Update_Rsp2_RfNotchControl);
            break;
        case sp::kRspDuo:   // the Hi-Z input has its own (MW) notch
            if (port_ == 2) put(ch.rspDuoTunerParams.tuner1AmNotchEnable, rf, why, sp::Update_RspDuo_Tuner1AmNotchControl);
            else put(ch.rspDuoTunerParams.rfNotchEnable, rf, why, sp::Update_RspDuo_RfNotchControl);
            put(ch.rspDuoTunerParams.rfDabNotchEnable, dab, why, sp::Update_RspDuo_RfDabNotchControl);
            break;
        case sp::kRspDx: case sp::kRspDxR2:
            if (dp) {
                put(dp->rspDxParams.rfNotchEnable, rf, why1, sp::Update_RspDx_RfNotchControl);
                put(dp->rspDxParams.rfDabNotchEnable, dab, why1, sp::Update_RspDx_RfDabNotchControl);
                const bool hdr = hdrActive(s, f);
                put(dp->rspDxParams.hdrEnable, hdr, why1, sp::Update_RspDx_HdrEnable);
                if (hdr) {   // its own filter follows the channel, not the API's last value (issue #790), measured from the tuner, before the shift
                    double offHz = 0;
                    { auto it = s.radio.find("tune_offset_hz"); if (it != s.radio.end()) offHz = atof(it->second.c_str()); }
                    const double lo = ch.tunerParams.rfFreq.rfHz;
                    const double filterHz = s.basebandFilterHz > 0 ? s.basebandFilterHz + 2 * std::fabs(f - lo) : 0;
                    const sp::RspDx_HdrModeBwT hb = sp::hdrBandwidth(s.bandwidthMhz * 1e6 + 2 * std::fabs(f - offHz - lo), filterHz, sp::kHdrApiRate);
                    if (ch.rspDxTunerParams.hdrBw != hb) { ch.rspDxTunerParams.hdrBw = hb; why1 |= sp::Update_RspDx_HdrBw; }
                }
            }
            break;
        default: break;
        }
    }
    // writes the bias-tee flag into the part of the parameters this model uses and adds the matching update flag
    bool setBias(bool on, unsigned int& why, unsigned int& why1) {
        if (!params_ || !ch_) return false;
        const unsigned char v = on ? 1 : 0;
        switch (dev_.hwVer) {
        case sp::kRsp1A: case sp::kRsp1B: ch_->rsp1aTunerParams.biasTEnable = v; why |= sp::Update_Rsp1a_BiasTControl; return true;
        case sp::kRsp2: ch_->rsp2TunerParams.biasTEnable = v; why |= sp::Update_Rsp2_BiasTControl; return true;
        case sp::kRspDuo:
            if (dev_.tuner != sp::Tuner_B) return false;   // only tuner 2's SMA supplies antenna power
            ch_->rspDuoTunerParams.biasTEnable = v; why |= sp::Update_RspDuo_BiasTControl; return true;
        case sp::kRspDx: case sp::kRspDxR2:
            if (!params_->devParams) return false;
            params_->devParams->rspDxParams.biasTEnable = v;
            why1 |= sp::Update_RspDx_BiasTControl;
            return true;
        default: return false;
        }
    }
    // The callbacks run on the API's thread, with the session: each tuner's samples go to the source in its slot. Uninit waits for them, so they
    // never wait for the session's lock.
    static void DECT2_CALL streamA(short* xi, short* xq, sp::StreamCbParamsT*, unsigned int n, unsigned int, void* ctx) { deliver(0, xi, xq, n, ctx); }
    static void DECT2_CALL streamB(short* xi, short* xq, sp::StreamCbParamsT*, unsigned int n, unsigned int, void* ctx) { deliver(1, xi, xq, n, ctx); }
    static void deliver(int tuner, short* xi, short* xq, unsigned int n, void* ctx) {
        auto* ses = static_cast<SdrplaySession*>(ctx);
        if (!ses) return;
        // the RSPduo's tuner 2 on its own: the API may deliver it through either callback
        SdrplaySession::Slot& slot = ses->slot[ses->dual ? tuner : ses->single.load()];
        std::lock_guard<std::mutex> lk(slot.m);
        if (slot.src) slot.src->take(xi, xq, n);
    }
    // converts the int16 I and Q arrays to complex floats of +-1 into the preallocated buffer
    void take(short* xi, short* xq, unsigned int numSamples) {
        auto* self = this;
        if (!self->run_ || !xi || !xq || self->conv_.empty()) return;
        const float k = 1.0f / 32768.0f;
        // samples taken while the API says the converter is overloaded: after the radio's own filter and decimation a strong signal outside
        // the stream clips the ADC and leaves no sample near full scale, so only this report lets the gain meter / Auto Gain see it
        if (self->overloaded_.load(std::memory_order_relaxed))   // (counted at the rate delivered: the HDR plan decimates here)
            self->overSamples_.fetch_add(self->hdrPlan_ ? (uint64_t)std::llround(numSamples * self->rate_ / sp::kHdrApiRate) : self->resampleFrom_ > 0 ? (uint64_t)std::llround(numSamples / self->hdrRs_.step()) : numSamples, std::memory_order_relaxed);
        while (numSamples) {
            const unsigned int m = std::min<unsigned int>(numSamples, (unsigned int)self->conv_.size());
            cf32* o = self->conv_.data();
            for (unsigned int i = 0; i < m; i++) o[i] = cf32(xi[i] * k, xq[i] * k);
            if (self->hdrPlan_) self->pushHdr(o, m);
            else if (self->resampleFrom_ > 0) self->pushResampled(o, m);
            else self->push(o, m);
            xi += m; xq += m; numSamples -= m;
        }
    }
    // HDR plan: the API delivers 2 MS/s centred on the HDR tuner frequency; shifted to the frequency asked for, then decimated
    void pushHdr(cf32* p, size_t n) {
        const double shift = hdrShift_.load(std::memory_order_relaxed);
        if (shift != hdrShiftNow_) { hdrMix_.set(shift, sp::kHdrApiRate); hdrShiftNow_ = shift; }
        hdrMix_.mix(p, n);
        pushResampled(p, n);
    }
    void pushResampled(const cf32* p, size_t n) {
        hdrOut_.clear();
        hdrRs_.process(p, n, hdrOut_);
        push(hdrOut_.data(), hdrOut_.size());
    }
    static void DECT2_CALL event(sp::EventT id, sp::TunerSelectT tuner, sp::EventParamsT* p, void* ctx) {
        auto* ses = static_cast<SdrplaySession*>(ctx);
        if (!ses) return;
        if (id == sp::PowerOverloadChange) {
            for (int i = 0; p && i < 2; i++) {
                if (ses->dual ? tuner == (i ? sp::Tuner_A : sp::Tuner_B) : i != ses->single) continue;
                std::lock_guard<std::mutex> lk(ses->slot[i].m);
                ses->slot[i].overloaded = p->powerOverloadParams.powerOverloadChangeType == sp::Overload_Detected;
                if (ses->slot[i].src) ses->slot[i].src->noteOverload(ses->slot[i].overloaded);
            }
            // The API reports the next overload change only after this acknowledgement. Whoever has the lock may be waiting in Uninit for this
            // very callback to return: then a stream loop sends it. The call is made without the lock, because it may never return.
            std::shared_ptr<SdrplayCalls> calls;
            void* dev = nullptr;
            if (Lock lk(ses->mu, std::try_to_lock); lk.owns_lock() && ses->streaming) {
                std::lock_guard<std::mutex> cl(ses->calls->m);
                if (!ses->calls->stuckLocked() && ses->calls->ack == SdrplayCalls::NoAck) { calls = ses->calls; dev = ses->dev.dev; calls->ack = SdrplayCalls::Acking; }
            }
            if (!calls) { ses->ackOwed |= 1u << ((unsigned)tuner & 3); return; }
            sdrplayApi().Update(dev, tuner, sp::Update_Ctrl_OverloadMsgAck, sp::Update_Ext1_None);
            { std::lock_guard<std::mutex> cl(calls->m); calls->ack = SdrplayCalls::NoAck; }
            calls->cv.notify_all();
        } else if (id == sp::DeviceRemoved || id == sp::DeviceFailure) {
            ses->removed = true;
        }
    }
    void noteOverload(bool on) {
        overloaded_.store(on, std::memory_order_relaxed);
        if (!on) return;
        const unsigned n = ++overloads_;
        if (n <= 5 || n % 100 == 0) {
            fprintf(stderr, "SDRplay: power overload (%u so far): the signal is too strong for the gain; lower the gain\n", n);
            fflush(stderr);
        }
    }

    std::shared_ptr<SdrplaySession> ses_;   // the radio; set once
    bool capped_ = false;             // held to kDuoMaxRate because the other tuner was in use when it started
    double ppmAsked_ = 0;             // the correction this source's settings last asked for
    double resampleFrom_ = 0;         // both tuners in use: the API's rate, when the receiver's own differs (0: it does not)
    bool scan_ = false;   // opened by a scanner (TuneSettings::scanMode)
    sp::Bw_MHzT lowIfBw_ = sp::BW_Undefined;   // the filter class a low IF mode forces (BW_Undefined: zero IF)
    bool hdrPlan_ = false;              // the stream runs on the HDR plan (changed only while it is stopped)
    std::atomic<double> hdrShift_{0};   // HDR plan: the frequency asked for minus the tuner's, set by configure()
    double hdrShiftNow_ = 0;            // (the callback's copy)
    OffsetMixer hdrMix_;
    ExactResampler hdrRs_;
    std::vector<cf32> hdrOut_;
    std::string serial_;
    int port_ = 0;   // antenna input: RSPduo tuner 1/2/tuner 1 Hi-Z, RSP2 A/B/Hi-Z, RSPdx A/B/C
    int idx_ = 0;    // its place in the session: 1 for input 1 (the RSPduo's tuner 2; the other radios have one member at a time anyway)
    DeviceInfo info_;
    sp::DeviceT dev_{};
    sp::DeviceParamsT* params_ = nullptr;
    sp::RxChannelParamsT* ch_ = nullptr;
    bool bias_ = false;               // the antenna power is on
    std::atomic<int> initState_{0};   // 0 waiting for Init(), 1 streaming, -1 refused
    std::string initErr_;
    std::atomic<unsigned> overloads_{0};
    std::atomic<bool> overloaded_{false};        // the API reported an overload that it has not yet reported as corrected
    std::atomic<uint64_t> overSamples_{0};       // samples delivered while overloaded_ (IqSource::adcOverloadSamples)
    std::atomic<bool> removed_{false};           // the switch to both tuners failed: open the radio again
};

bool sdrplayApiInstalled() { return sdrplayApi().ok; }

// The one-line reason an SDRplay radio on the USB bus is not in the list ("" when there is none to give): the API's service is down or
// does not match, or it answers but lists no radio (#681)
std::string sdrplayApiProblem(bool radioOnBus) {
    SdrplayApi& api = sdrplayApi();
    if (!api.ok || !radioOnBus) return "";
    std::lock_guard<std::mutex> lk(api.mu);
    if (!api.problem.empty()) return api.problem;
    if (api.opened && api.listed == 0) return sp::noRadioHint(api.version);
    return "";
}

// The list's entries of one radio: one per antenna socket on the radios that have several, so the user picks the one the antenna is on (the first
// is what OnAir used before); the RSP2's and the RSPduo's high-impedance HF inputs (1 kHz - 30 MHz) come last
static std::vector<DeviceInfo> sdrplayEntries(unsigned char hw, const std::string& serial) {
    std::vector<DeviceInfo> v;
    const char* model = sdrplayModel(hw);
    std::vector<std::string> ports;
    if (hw == sp::kRspDuo) ports = {"Tuner 1", "Tuner 2", "Tuner 1 Hi-Z"};
    else if (hw == sp::kRsp2) ports = {"antenna A", "antenna B", "Hi-Z"};
    else if (hw == sp::kRspDx || hw == sp::kRspDxR2) ports = {"antenna A", "antenna B", "antenna C"};
    if (ports.empty()) ports = {""};
    for (size_t pi = 0; pi < ports.size(); pi++) {
        DeviceInfo d;
        d.kind = DeviceInfo::Native;
        d.board = "sdrplay";
        d.serial = serial;
        d.nativeArgs = ports.size() > 1 ? serial + "#" + std::to_string(pi) : serial;
        d.name = "SDRplay " + (model ? std::string(model) : "RSP (model " + std::to_string((int)hw) + ")") + (serial.empty() ? "" : " " + serial) + (ports[pi].empty() ? "" : " " + ports[pi]) + " (native, experimental)";
        d.maxRateHz = 10e6; d.minRateHz = 62.5e3;   // includes the API's decimated rates
        d.gainMinDb = 0; d.gainMaxDb = sdrplayMaxGain(hw, pi == 2);
        d.hasBiasTee = sdrplayHasBiasT(hw) && (hw != sp::kRspDuo || pi == 1);
        d.settings = sdrplaySettings(hw);
        // the RSPs tune 1 kHz (RSP1: 10 kHz) to 2 GHz (configure clamps to that): listed, so that the app warns instead
        d.minFreqHz = hw == sp::kRsp1 ? 10e3 : 1e3; d.maxFreqHz = 2e9;
        if (ports[pi].find("Hi-Z") != std::string::npos) d.maxFreqHz = kHiZTopHz;   // the high-impedance HF input
        v.push_back(d);
    }
    return v;
}

void listSdrplay(std::vector<DeviceInfo>& out) {
    SdrplayApi& api = sdrplayApi();
    if (!api.ok || !api.ensureOpen()) return;
    sp::DeviceT devs[sp::kMaxDevices];
    memset(devs, 0, sizeof devs);
    unsigned int n = 0;
    const bool ask = !sdrplayListCalls()->stuck();   // a call that hangs has the API's lock, and a rescan would hang with it: only the radios in use then
    sp::ErrT e = sp::Success;
    if (ask) {
        api.LockDeviceApi();
        e = api.GetDevices(devs, &n, sp::kMaxDevices);
        api.UnlockDeviceApi();
    }
    if (e != sp::Success) { DIAG(345999, "Listing the SDRplay radios failed (%s), so none are shown.", api.err(e).c_str()); fprintf(stderr, "SDRplay API: cannot list the radios: %s\n", api.err(e).c_str()); fflush(stderr); n = 0; }
    if (ask) { std::lock_guard<std::mutex> lk(api.mu); api.listed = (int)n; }
    std::vector<DeviceInfo> found;
    for (unsigned int i = 0; i < n && i < (unsigned)sp::kMaxDevices; i++) {
        const sp::DeviceT& dv = devs[i];
        if (api.hasValidFlag() && !dv.valid) continue;   // not ready to use (the API says so from 3.08 on)
        const std::string serial = trimmed(dv.SerNo, sizeof dv.SerNo);
        if (dv.hwVer == sp::kRspDuo && !(dv.rspDuoMode & sp::RspDuoMode_Single_Tuner)) {
            fprintf(stderr, "SDRplay RSPduo %s is in use by another program (only its second tuner is free)\n", serial.c_str());
            fflush(stderr);
            continue;
        }
        for (auto& d : sdrplayEntries(dv.hwVer, serial)) {
            fprintf(stderr, "SDRplay: found %s\n", d.name.c_str());
            found.push_back(d);
        }
    }
    {   // the ones OnAir is streaming from are not in the API's list
        std::lock_guard<std::mutex> lk(gInUseMu);
        for (const auto& u : gInUse) {
            bool dup = false;
            for (const auto& f : found) if (f.nativeArgs == u.info.nativeArgs) dup = true;
            if (dup) continue;
            if (u.hw != sp::kRspDuo) { found.push_back(u.info); continue; }
            for (const auto& d : sdrplayEntries(u.hw, u.info.serial)) found.push_back(d.nativeArgs == u.info.nativeArgs ? u.info : d);   // its other tuner is free for a second receiver (#1080)
        }
    }
    fflush(stderr);
    for (auto& d : found) out.push_back(d);
}

std::unique_ptr<IqSource> makeSdrplay(const DeviceInfo& d) {
    return std::make_unique<SdrplaySource>(d.nativeArgs, d);
}

} // namespace native
} // namespace dect2
