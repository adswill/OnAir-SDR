// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A stand-in for Signal Hound's libraries (test_signalhound.cpp copies it under their four names, so each family has its own state).
// It keeps a log of the calls ("name=value;"), answers a chosen function with a chosen status and delivers a constant I of 0.01.
#include "../../core/src/source/signalhound_api_min.h"
#include <chrono>
#include <cstdio>
#include <initializer_list>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#ifdef _WIN32
#define FAKE extern "C" __declspec(dllexport)
#else
#define FAKE extern "C" __attribute__((visibility("default")))
#endif

using namespace dect2::native::shapi;

namespace {
std::mutex mu;
std::string callLog;
std::map<std::string, int> chosen;
std::map<std::string, int> chosenOnce;   // answered once, then the chosen status (or 0) again
std::map<int, bool> opened;
double base = 40e6, vsgRate = 0;
int decim = 1;
long long submitted = 0;

int answer(const char* name) {
    std::lock_guard<std::mutex> lk(mu);
    const auto once = chosenOnce.find(name);
    if (once != chosenOnce.end()) { const int st = once->second; chosenOnce.erase(once); return st; }
    const auto it = chosen.find(name);
    return it == chosen.end() ? 0 : it->second;
}
int call(const char* name) {
    {
        std::lock_guard<std::mutex> lk(mu);
        callLog += std::string(name) + ";";
    }
    return answer(name);
}
int call(const char* name, double v) {
    char b[100];
    snprintf(b, sizeof b, "%s=%.3f;", name, v);
    {
        std::lock_guard<std::mutex> lk(mu);
        callLog += b;
    }
    return answer(name);
}
int openDev(const char* name, int* dev, int serial) {
    const int st = call(name);
    if (st >= 0) { std::lock_guard<std::mutex> lk(mu); *dev = serial; opened[serial] = true; }
    return st;
}
int closeDev(const char* name, int dev) {
    const int st = call(name);
    std::lock_guard<std::mutex> lk(mu);
    opened[dev] = false;
    return st;
}
// like the real libraries: devices this process has open are not listed
int list(const char* name, std::initializer_list<std::pair<int, int>> devices, int* serials, int* types, int* count) {
    const int st = call(name);
    std::lock_guard<std::mutex> lk(mu);
    int n = 0;
    for (const auto& d : devices)
        if (!opened[d.first]) { serials[n] = d.first; if (types) types[n] = d.second; n++; }
    *count = n;
    return st;
}
void samples(void* iq, int count) {
    float* p = static_cast<float*>(iq);
    for (int i = 0; i < count; i++) { p[2 * i] = 0.01f; p[2 * i + 1] = 0.f; }
    std::this_thread::sleep_for(std::chrono::milliseconds(3));
}
}  // namespace

// ---- controls of the test
FAKE void fake_status(const char* name, int st) { std::lock_guard<std::mutex> lk(mu); chosen[name] = st; }
FAKE void fake_status_once(const char* name, int st) { std::lock_guard<std::mutex> lk(mu); chosenOnce[name] = st; }
FAKE void fake_clear() { std::lock_guard<std::mutex> lk(mu); callLog.clear(); submitted = 0; }
FAKE void fake_log(char* out, int size) { std::lock_guard<std::mutex> lk(mu); snprintf(out, (size_t)size, "%s", callLog.c_str()); }
FAKE long long fake_submitted() { std::lock_guard<std::mutex> lk(mu); return submitted; }

// ---- bb
FAKE int bbGetSerialNumberList2(int* s, int* t, int* n) { return list("bbGetSerialNumberList2", {{1001, kBbDeviceD}, {1002, kBbDeviceA}}, s, t, n); }
FAKE int bbOpenDeviceBySerialNumber(int* d, int serial) { base = 40e6; return openDev("bbOpenDeviceBySerialNumber", d, serial); }
FAKE int bbCloseDevice(int d) { return closeDev("bbCloseDevice", d); }
FAKE int bbAbort(int) { return call("bbAbort"); }
FAKE int bbPreset(int) { return call("bbPreset"); }
FAKE int bbConfigureGainAtten(int, int, int) { return call("bbConfigureGainAtten"); }
FAKE int bbConfigureRefLevel(int, double v) { return call("bbConfigureRefLevel", v); }
FAKE int bbConfigureIQCenter(int, double v) { return call("bbConfigureIQCenter", v); }
FAKE int bbConfigureIQ(int, int d, double) { decim = d; return call("bbConfigureIQ", d); }
FAKE int bbConfigureIQDataType(int, int) { return call("bbConfigureIQDataType"); }
FAKE int bbConfigureIO(int, uint32_t p1, uint32_t) { return call("bbConfigureIO", p1); }
FAKE int bbInitiate(int, uint32_t, uint32_t) { return call("bbInitiate"); }
FAKE int bbQueryIQParameters(int, double* r, double* b) { *r = base / decim; *b = 0; return answer("bbQueryIQParameters"); }
FAKE int bbGetIQUnpacked(int, void* iq, int n, int*, int, int, int*, int*, int*, int*) { samples(iq, n); return answer("bbGetIQUnpacked"); }
FAKE const char* bbGetErrorString(int) { return "fake error text"; }

// ---- sp
FAKE int spGetDeviceList(int* s, int* n) { return list("spGetDeviceList", {{2001, 0}}, s, nullptr, n); }
FAKE int spOpenDeviceBySerial(int* d, int serial) { base = 61.44e6; return openDev("spOpenDeviceBySerial", d, serial); }
FAKE int spCloseDevice(int d) { return closeDev("spCloseDevice", d); }
FAKE int spAbort(int) { return call("spAbort"); }
FAKE int spSetAttenuator(int, int) { return call("spSetAttenuator"); }
FAKE int spSetRefLevel(int, double v) { return call("spSetRefLevel", v); }
FAKE int spSetIQCenterFreq(int, double v) { return call("spSetIQCenterFreq", v); }
FAKE int spSetIQSampleRate(int, int d) { decim = d; return call("spSetIQSampleRate", d); }
FAKE int spSetIQDataType(int, int) { return call("spSetIQDataType"); }
FAKE int spConfigure(int, int) { return call("spConfigure"); }
FAKE int spGetIQParameters(int, double* r, double* b) { *r = base / decim; *b = 0; return answer("spGetIQParameters"); }
FAKE int spGetIQ(int, void* iq, int n, double*, int, int64_t*, int, int*, int*) { samples(iq, n); return answer("spGetIQ"); }
FAKE int spSetReference(int, int v) { return call("spSetReference", v); }
FAKE int spSetPreselector(int, int) { call("spSetPreselector"); return -2; }   // the SP145A has none
FAKE int spSetIQSoftwareFilter(int, int) { return call("spSetIQSoftwareFilter"); }
FAKE int spSetIQBandwidth(int, double v) { return call("spSetIQBandwidth", v); }

// ---- sm
FAKE int smGetDeviceList2(int* s, int* t, int* n) { return list("smGetDeviceList2", {{3001, kSm200B}, {3002, 2}}, s, t, n); }
FAKE int smOpenDeviceBySerial(int* d, int serial) { base = 50e6; return openDev("smOpenDeviceBySerial", d, serial); }
FAKE int smCloseDevice(int d) { return closeDev("smCloseDevice", d); }
FAKE int smAbort(int) { return call("smAbort"); }
FAKE int smSetAttenuator(int, int) { return call("smSetAttenuator"); }
FAKE int smSetRefLevel(int, double v) { return call("smSetRefLevel", v); }
FAKE int smSetIQCenterFreq(int, double v) { return call("smSetIQCenterFreq", v); }
FAKE int smSetIQSampleRate(int, int d) { decim = d; return call("smSetIQSampleRate", d); }
FAKE int smSetIQDataType(int, int) { return call("smSetIQDataType"); }
FAKE int smConfigure(int, int) { return call("smConfigure"); }
FAKE int smGetIQParameters(int, double* r, double* b) { *r = base / decim; *b = 0; return answer("smGetIQParameters"); }
FAKE int smGetIQ(int, void* iq, int n, double*, int, int64_t*, int, int*, int*) { samples(iq, n); return answer("smGetIQ"); }
FAKE int smSetIQBandwidth(int, int, double v) { return call("smSetIQBandwidth", v); }
FAKE int smSetIQBaseSampleRate(int, int v) { base = v == kSmRateLte ? 61.44e6 : 50e6; return call("smSetIQBaseSampleRate", v); }

// ---- vsg
FAKE int vsgGetDeviceList2(int* s, int* t, int* n) { return list("vsgGetDeviceList2", {{4001, kVsgType60}}, s, t, n); }
FAKE int vsgOpenDeviceBySerial(int* d, int serial) { return openDev("vsgOpenDeviceBySerial", d, serial); }
FAKE int vsgCloseDevice(int d) { return closeDev("vsgCloseDevice", d); }
FAKE int vsgAbort(int) { return call("vsgAbort"); }
FAKE int vsgFlushAndWait(int) { return call("vsgFlushAndWait"); }
FAKE int vsgSetRFOutputState(int, int v) { return call("vsgSetRFOutputState", v); }
FAKE int vsgSetFrequency(int, double v) { return call("vsgSetFrequency", v); }
FAKE int vsgSetLevel(int, double v) { return call("vsgSetLevel", v); }
FAKE int vsgSetSampleRate(int, double v) { vsgRate = v; return call("vsgSetSampleRate", v); }
FAKE int vsgGetSampleRate(int, double* v) { *v = vsgRate; return call("vsgGetSampleRate"); }
FAKE int vsgSetTimebase(int, int v) { return call("vsgSetTimebase", v); }
FAKE int vsgSubmitIQ(int, float*, int n) {
    {
        std::lock_guard<std::mutex> lk(mu);
        if (!submitted) callLog += "vsgSubmitIQ;";
        submitted += n;
    }
    return answer("vsgSubmitIQ");
}
