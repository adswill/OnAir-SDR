// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The Signal Hound driver against signalhound_fake.cpp. argv[1]: the fake library; argv[2] "one": only bb_api is installed.
#include "signalhound_test_common.h"
#include <chrono>
#include <cmath>
#include <functional>
#include <thread>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

using namespace dect2;

namespace {

struct Fake {
    void (*status)(const char*, int) = nullptr;
    void (*statusOnce)(const char*, int) = nullptr;   // one answer, then back to normal: a read error must not repeat on the reopened stream
    void (*clear)() = nullptr;
    void (*getLog)(char*, int) = nullptr;
    long long (*submitted)() = nullptr;
    std::string log() const {
        std::vector<char> b(1 << 16);
        getLog(b.data(), (int)b.size());
        return b.data();
    }
};

Fake install(const std::filesystem::path& dir, const char* fakePath, const char* stem) {
#if defined(_WIN32)
    const std::string file = std::string(stem) + ".dll";
#elif defined(__APPLE__)
    const std::string file = std::string("lib") + stem + ".dylib";
#else
    const std::string file = std::string("lib") + stem + ".so";
#endif
    const auto to = dir / file;
    std::filesystem::copy_file(fakePath, to);
    Fake f;
#ifdef _WIN32
    HMODULE h = LoadLibraryA(to.string().c_str());
    auto sym = [&](const char* n) { return reinterpret_cast<void*>(GetProcAddress(h, n)); };
#else
    void* h = dlopen(to.string().c_str(), RTLD_NOW | RTLD_LOCAL);
    auto sym = [&](const char* n) { return dlsym(h, n); };
#endif
    if (!h) { printf("cannot load %s\n", to.string().c_str()); exit(1); }
    f.status = reinterpret_cast<void (*)(const char*, int)>(sym("fake_status"));
    f.statusOnce = reinterpret_cast<void (*)(const char*, int)>(sym("fake_status_once"));
    f.clear = reinterpret_cast<void (*)()>(sym("fake_clear"));
    f.getLog = reinterpret_cast<void (*)(char*, int)>(sym("fake_log"));
    f.submitted = reinterpret_cast<long long (*)()>(sym("fake_submitted"));
    return f;
}

bool waitFor(const std::function<bool()>& ok, int ms = 5000) {
    for (int i = 0; i < ms / 5; i++) {
        if (ok()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return ok();
}

// true when samples of this size come out of the ring (the whole backlog is taken each time)
bool delivers(IqRing& ring, double level) {
    std::vector<cf32> b(1 << 22);
    return waitFor([&] {
        const size_t n = ring.read(b.data(), b.size());
        return n && std::fabs(b[n - 1].real() - level) < level * 1e-3;
    });
}
double scaled(double gainDb) { return 0.01 * std::pow(10.0, -(20.0 - gainDb) / 20.0); }

// the parts appear in the log in this order
bool inOrder(const std::string& log, std::initializer_list<const char*> parts) {
    size_t at = 0;
    for (const char* p : parts) {
        at = log.find(p, at);
        if (at == std::string::npos) { printf("  missing in order: %s\n  log: %s\n", p, log.c_str()); return false; }
        at += 1;
    }
    return true;
}

bool hasSetting(const DeviceInfo& d, const char* key) {
    for (const auto& s : d.settings)
        if (s.key == key) return true;
    return false;
}

TuneSettings tune(double rate, double gain, double hz = 100e6) {
    TuneSettings s;
    s.sampleRate = rate;
    s.gainDb = gain;
    s.centerHz = hz;
    return s;
}

void testList() {
    std::vector<DeviceInfo> l;
    native::listSignalHound(l);
    CHECK(l.size() == 5, "%zu devices", l.size());
    if (l.size() != 5) return;
    const char* args[5] = {"bb|BB60D|1001", "bb|BB60A|1002", "sp|SP145|2001", "sm|SM200B|3001", "vsg|VSG60A|4001"};
    for (int i = 0; i < 5; i++) {
        CHECK(l[i].nativeArgs == args[i], "args %s, expected %s", l[i].nativeArgs.c_str(), args[i]);
        CHECK(l[i].board == "signalhound" && l[i].kind == DeviceInfo::Native && l[i].noAutoGain(), "entry %d", i);
        CHECK(has(l[i].name, "Signal Hound") && has(l[i].name, "experimental") && has(l[i].name, l[i].serial.c_str()), "name %s", l[i].name.c_str());
    }
    CHECK(l[0].maxRateHz == 40e6 && l[0].minRateHz == 40e6 / 8192 && l[0].gainMaxDb == 60 && l[0].maxFreqHz == 6.4e9, "BB60D ranges");
    CHECK(l[1].maxFreqHz == 6e9 && !hasSetting(l[1], "clock") && hasSetting(l[0], "clock") && hasSetting(l[0], "reset"), "BB settings");
    CHECK(l[2].maxRateHz == 61.44e6 && l[2].gainMaxDb == 50 && l[2].maxFreqHz == 15e9 && hasSetting(l[2], "presel") && !hasSetting(l[2], "lte"), "SP145");
    CHECK(l[3].maxRateHz == 61.44e6 && l[3].minRateHz == 50e6 / 4096 && l[3].maxFreqHz == 20.6e9 && hasSetting(l[3], "lte"), "SM200B");
    CHECK(has(l[4].name, "generator") && l[4].canTransmit && l[4].txFullDuplex && l[4].txMinRateHz == 12.5e3 && l[4].txMaxRateHz == 54e6, "VSG");
    CHECK(l[4].txGainMinDb == -120 && l[4].txGainMaxDb == 10 && l[4].minFreqHz == 30e6 && hasSetting(l[4], "ppm"), "VSG ranges");
}

void testRates() {
    const struct { double want, got; } cases[] = {{3e6, 5e6}, {5e6, 5e6}, {0, 2.5e6}, {100e6, 40e6}, {100, 40e6 / 8192}};
    for (const auto& c : cases) {
        auto src = native::makeSignalHound(device("bb|BB60D|1001"));
        IqRing ring(1 << 22);
        std::string err;
        CHECK(src->start(tune(c.want, 20), ring, err), "start at %g: %s", c.want, err.c_str());
        CHECK(src->sampleRate() == c.got, "asked %g got %g", c.want, src->sampleRate());
        CHECK(has(err, "only offers") == (c.want > 40e6), "note at %g: %s", c.want, err.c_str());
        src->stop();
    }
}

// A read error and a stop right after the reopen, many times: the error happens once, so the stop only aborts the new handle
void testReadErrorThenStop(Fake& bb) {
    for (int i = 0; i < 40; i++) {
        IqRing ring(1 << 22);
        auto src = native::makeSignalHound(device("bb|BB60D|1001"));
        std::string err;
        CHECK(src->start(tune(5e6, 33), ring, err), "start %d: %s", i, err.c_str());
        bb.clear();
        bb.statusOnce("bbGetIQUnpacked", -14);
        CHECK(waitFor([&] { return has(bb.log(), "bbCloseDevice") && has(bb.log(), "bbInitiate"); }), "reopen %d: %s", i, bb.log().c_str());
        CHECK(delivers(ring, scaled(33)), "samples after the reopen %d", i);
        std::this_thread::sleep_for(std::chrono::milliseconds(i % 7 * 3));
        bb.clear();
        src->stop();
        CHECK(has(bb.log(), "bbAbort") && !has(bb.log(), "bbCloseDevice"), "stop only aborts %d: %s", i, bb.log().c_str());
    }
}

void testStream(Fake& bb) {
    IqRing ring(1 << 22);
    auto src = native::makeSignalHound(device("bb|BB60D|1001"));
    std::string err;
    bb.clear();
    TuneSettings s = tune(5e6, 33);
    CHECK(src->start(s, ring, err), "start: %s", err.c_str());
    CHECK(!has(bb.log(), "bbOpenDeviceBySerialNumber"), "the handle was not kept");
    CHECK(inOrder(bb.log(), {"bbConfigureGainAtten", "bbConfigureRefLevel=-10.000", "bbConfigureIQCenter=100000000.000", "bbConfigureIQ=8", "bbConfigureIQDataType",
                             "bbConfigureIO=0.000", "bbInitiate"}), "setup order");
    CHECK(delivers(ring, scaled(33)), "scale at gain 33");

    auto second = native::makeSignalHound(device("bb|BB60D|1001"));
    IqRing ring2(1 << 16);
    CHECK(!second->start(s, ring2, err) && has(err, "already in use"), "second source: %s", err.c_str());
    CHECK(delivers(ring, scaled(33)), "the first one goes on");

    bb.clear();
    std::vector<DeviceInfo> l;
    native::listSignalHound(l);
    CHECK(!has(bb.log(), "bbGetSerialNumberList2") && l.size() == 5, "listing while streaming (%zu)", l.size());

    bb.clear();
    s.gainDb = 35;
    CHECK(src->retune(s, err), "gain 35: %s", err.c_str());
    CHECK(!has(bb.log(), "bbInitiate") && !has(bb.log(), "bbAbort"), "restart inside a step: %s", bb.log().c_str());
    CHECK(delivers(ring, scaled(35)), "scale at gain 35");
    s.gainDb = 39;
    CHECK(src->retune(s, err), "gain 39: %s", err.c_str());
    CHECK(inOrder(bb.log(), {"bbAbort", "bbConfigureRefLevel=-15.000", "bbInitiate"}), "new step");
    CHECK(delivers(ring, scaled(39)), "scale at gain 39");

    bb.clear();
    s.centerHz += 0.25;
    CHECK(src->retune(s, err) && !has(bb.log(), "bbInitiate"), "a quarter hertz restarted");
    s.centerHz = 200e6;
    s.radio["ppm"] = "10";
    CHECK(src->retune(s, err), "retune: %s", err.c_str());
    CHECK(inOrder(bb.log(), {"bbAbort", "bbConfigureIQCenter=199998000.020", "bbInitiate"}), "retune with ppm");
    s.centerHz = 7e9;
    CHECK(src->retune(s, err) && has(err, "specified for"), "out of range note: %s", err.c_str());
    s.centerHz = 100e6;
    s.radio["clock"] = "external";
    bb.clear();
    CHECK(src->retune(s, err) && has(bb.log(), "bbConfigureIO=1.000"), "external reference");

    CHECK(src->adcOverloadSamples() == 0, "overload without overflow");
    bb.status("bbGetIQUnpacked", 2);
    CHECK(waitFor([&] { return src->adcOverloadSamples() >= 100000; }), "overflow counter");
    bb.status("bbGetIQUnpacked", 0);

    bb.clear();
    bb.statusOnce("bbGetIQUnpacked", -14);
    CHECK(waitFor([&] { return has(bb.log(), "bbCloseDevice"); }), "not closed after a read error");
    CHECK(waitFor([&] { return has(bb.log(), "bbOpenDeviceBySerialNumber") && has(bb.log(), "bbInitiate"); }), "not reopened: %s", bb.log().c_str());
    CHECK(delivers(ring, scaled(39)), "samples after the reopen");

    bb.clear();
    src->stop();
    CHECK(has(bb.log(), "bbAbort") && !has(bb.log(), "bbCloseDevice"), "stop only aborts: %s", bb.log().c_str());
    bb.clear();
    l.clear();
    native::listSignalHound(l);
    CHECK(has(bb.log(), "bbGetSerialNumberList2") && l.size() == 5, "open devices stay listed (%zu)", l.size());
}

void testRefusals(Fake& bb) {
    std::string err;
    IqRing ring(1 << 22);
    {
        auto src = native::makeSignalHound(device("bb|BB60D|1001"));
        bb.status("bbConfigureRefLevel", -111);
        CHECK(src->start(tune(5e6, 30), ring, err) && has(err, "gain slider has no effect"), "ref refused: %s", err.c_str());
        CHECK(delivers(ring, 0.01), "scale left alone");
        src->stop();
        bb.status("bbConfigureRefLevel", 0);
    }
    for (const char* fn : {"bbConfigureIQCenter", "bbConfigureIQ", "bbConfigureIQDataType", "bbInitiate"}) {
        auto src = native::makeSignalHound(device("bb|BB60D|1001"));
        bb.clear();
        bb.status(fn, -4);
        CHECK(!src->start(tune(5e6, 30), ring, err), "%s refused, yet started", fn);
        CHECK(has(bb.log(), "bbCloseDevice"), "%s: device left open", fn);
        if (std::string(fn) == "bbInitiate") CHECK(has(err, "did not start"), "%s", err.c_str());
        bb.status(fn, 0);
    }
    auto src = native::makeSignalHound(device("bb|BB60D|1001"));
    bb.status("bbOpenDeviceBySerialNumber", -4);
    CHECK(!src->start(tune(5e6, 30), ring, err), "opened");
    for (const char* part : {"did not open", "BB60D", "fake error text", "code -4"}) CHECK(has(err, part), "'%s' lacks %s", err.c_str(), part);
    bb.status("bbOpenDeviceBySerialNumber", 0);
}

void testSpSm(Fake& sp, Fake& sm) {
    std::string err;
    IqRing ring(1 << 22);
    {
        auto src = native::makeSignalHound(device("sp|SP145|2001"));
        sp.clear();
        CHECK(src->start(tune(10e6, 55), ring, err), "SP start: %s", err.c_str());
        CHECK(err.empty(), "SP note: %s", err.c_str());   // the refused preselector call is not worth a message
        CHECK(src->sampleRate() == 15.36e6, "SP rate %g", src->sampleRate());
        CHECK(inOrder(sp.log(), {"spSetAttenuator", "spSetRefLevel=-30.000", "spSetIQCenterFreq", "spSetIQSampleRate=4", "spSetIQDataType", "spSetReference=0.000",
                                 "spSetPreselector", "spSetIQSoftwareFilter", "spSetIQBandwidth=10000000.000", "spConfigure"}), "SP order");
        CHECK(delivers(ring, scaled(50)), "SP gain stops at 50");
        sp.status("spGetIQ", 3);
        CHECK(waitFor([&] { return src->adcOverloadSamples() > 0; }), "SP overflow");
        sp.status("spGetIQ", 0);
    }
    {
        auto src = native::makeSignalHound(device("sm|SM200B|3001"));
        sm.clear();
        TuneSettings s = tune(61.44e6, 20);
        CHECK(src->start(s, ring, err) && has(err, "only offers"), "SM start: %s", err.c_str());
        CHECK(src->sampleRate() == 50e6, "SM rate %g", src->sampleRate());
        CHECK(inOrder(sm.log(), {"smSetIQBaseSampleRate=0.000", "smSetIQSampleRate=1", "smSetIQBandwidth=41500000.000", "smConfigure"}), "SM order");
        src->stop();
        s.radio["lte"] = "1";
        sm.clear();
        CHECK(src->start(s, ring, err) && err.empty(), "SM LTE: %s", err.c_str());
        CHECK(src->sampleRate() == 61.44e6 && has(sm.log(), "smSetIQBaseSampleRate=1.000"), "SM LTE rate %g", src->sampleRate());
    }
}

void testVsg(Fake& vsg) {
    std::string err;
    auto tx = native::makeSignalHoundTx(device("vsg|VSG60A|4001"));
    TxTune t;
    t.centerHz = 100e6;
    t.sampleRate = 2e6;
    t.gainDb = -20;
    t.radio["ppm"] = "10";
    vsg.clear();
    CHECK(tx->open(t, err) && err.empty(), "open: %s", err.c_str());
    CHECK(inOrder(vsg.log(), {"vsgOpenDeviceBySerial", "vsgAbort", "vsgSetTimebase=0.000", "vsgSetSampleRate=2000000.000", "vsgGetSampleRate", "vsgSetFrequency=99999000.010",
                              "vsgSetLevel=-20.000", "vsgSetRFOutputState=1.000", "vsgSubmitIQ"}), "open order");
    CHECK(vsg.submitted() == 300000, "primed with %lld", vsg.submitted());
    CHECK(tx->sampleRate() == 2e6 && tx->fullDuplex(), "rate %g", tx->sampleRate());

    auto other = native::makeSignalHoundTx(device("vsg|VSG60A|4001"));
    CHECK(!other->open(t, err) && has(err, "already sending"), "second sink: %s", err.c_str());

    vsg.clear();
    const std::vector<cf32> x(40000, cf32(0.5f, -2.f));
    CHECK(tx->write(x.data(), x.size(), err) && vsg.submitted() == 40000, "write: %s", err.c_str());

    t.gainDb = 50;
    vsg.clear();
    CHECK(tx->retune(t, err) && has(err, "limited") && has(vsg.log(), "vsgSetLevel=10.000"), "clamp: %s", err.c_str());
    t.gainDb = 0;
    vsg.status("vsgSetLevel", 2);
    CHECK(tx->retune(t, err) && has(err, "limited"), "library clamp: %s", err.c_str());
    vsg.status("vsgSetLevel", 0);
    t.sampleRate = 3e6;
    CHECK(!tx->retune(t, err) && has(err, "sample rate"), "rate change: %s", err.c_str());
    t.sampleRate = 2e6;

    vsg.clear();
    tx->close();
    CHECK(inOrder(vsg.log(), {"vsgFlushAndWait", "vsgSetRFOutputState=0.000"}) && !has(vsg.log(), "vsgCloseDevice"), "close");
    vsg.clear();
    tx->close();
    CHECK(vsg.log().empty(), "second close: %s", vsg.log().c_str());

    CHECK(tx->open(t, err) && !has(vsg.log(), "vsgOpenDeviceBySerial"), "the handle was not kept: %s", err.c_str());
    vsg.status("vsgSubmitIQ", -5);
    CHECK(!tx->write(x.data(), x.size(), err) && has(err, "did not take the samples"), "write error: %s", err.c_str());
    vsg.clear();
    tx->close();
    CHECK(!has(vsg.log(), "vsgFlushAndWait") && inOrder(vsg.log(), {"vsgSetRFOutputState=0.000", "vsgCloseDevice"}), "close after a failure");
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const bool one = argc > 2;
    const auto dir = libraryFolder(one ? "signalhound_one" : "signalhound_all");
    Fake bb = install(dir, argv[1], "bb_api");
    Fake sp, sm, vsg;
    if (!one) {
        sp = install(dir, argv[1], "sp_api");
        sm = install(dir, argv[1], "sm_api");
        vsg = install(dir, argv[1], "vsg_api");
    }
    CHECK(native::signalHoundApiInstalled(), "not installed");
    if (one) {
        std::vector<DeviceInfo> l;
        native::listSignalHound(l);
        CHECK(l.size() == 2 && l[0].nativeArgs == "bb|BB60D|1001", "%zu devices with bb_api alone", l.size());
        auto src = native::makeSignalHound(device("sp|SP145|2001"));
        IqRing ring(1 << 16);
        std::string err;
        CHECK(!src->start(TuneSettings(), ring, err) && has(err, "Signal Hound API is not installed"), "SP without sp_api: %s", err.c_str());
    } else {
        testList();
        testRates();
        testStream(bb);
        testReadErrorThenStop(bb);
        testRefusals(bb);
        testSpSm(sp, sm);
        testVsg(vsg);
    }
    printf(failures ? "%d failures\n" : "ok\n", failures);
    return failures ? 1 : 0;
}
