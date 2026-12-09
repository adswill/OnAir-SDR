// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Signal Hound radios through the vendor's own libraries: BB60 (bb_api), SP145 (sp_api) and SM200 / SM435 on USB (sm_api) receive,
// VSG60A / VSG200 (vsg_api) transmit. Experimental; user notes in docs/SIGNAL-HOUND.md.
//
// - The libraries are not thread safe: every call into one goes through that library's lock (first come, first served, so that a retune
//   gets its turn between two reads of the stream thread).
// - Opening takes seconds: a handle stays open for the life of the program; stop only aborts. A failed start or a dead stream closes it.
// - Gain is the reference level (+20 dBm - gain). The device takes it in 5 dB steps; the rest is done by scaling the samples, so that a
//   signal at the reference level has magnitude 1.0.
#include "native_common.h"
#include "signalhound_api_min.h"
#include "dect2/tx/tx.h"
#include <map>

namespace dect2 {
namespace native {
namespace {

using namespace shapi;

enum Family { Bb = 0, Sp = 1, Sm = 2, Vsg = 3, kFamilies = 4 };
const char* const kTag[kFamilies] = {"bb", "sp", "sm", "vsg"};
const char* const kStem[kFamilies] = {"bb_api", "sp_api", "sm_api", "vsg_api"};

// ------------------------------------------------------------------ the lock and the libraries

// A ticket lock: the stream thread takes the lock again right after each read, and a plain mutex would let it keep a retune waiting
class FairMutex {
public:
    void lock() {
        std::unique_lock<std::mutex> lk(m_);
        const uint64_t mine = next_++;
        cv_.wait(lk, [&] { return serving_ == mine; });
    }
    void unlock() {
        { std::lock_guard<std::mutex> lk(m_); serving_++; }
        cv_.notify_all();
    }

private:
    std::mutex m_;
    std::condition_variable cv_;
    uint64_t next_ = 0, serving_ = 0;
};
using Lock = std::lock_guard<FairMutex>;

struct Api {
    DynLib lib;
    bool ok = false;
    FairMutex mu;
    // all families
    Open open = nullptr;
    Handle close = nullptr, abort = nullptr, preset = nullptr;
    ErrorString errorString = nullptr;
    Version version = nullptr;
    // BB
    BbList bbList = nullptr;
    BbConfigureGainAtten gainAtten = nullptr;
    BbConfigureIq bbIq = nullptr;
    BbConfigureIo bbIo = nullptr;
    BbInitiate initiate = nullptr;
    BbGetIq bbGetIq = nullptr;
    // BB, SP, SM
    SetDouble refLevel = nullptr, center = nullptr;
    SetInt dataType = nullptr;
    GetIqParameters iqParameters = nullptr;
    // SP, SM
    SpList spList = nullptr;
    SmList smList = nullptr;
    SetInt attenuator = nullptr, decimation = nullptr, configure = nullptr, reference = nullptr, preselector = nullptr, gps = nullptr;
    SetInt softwareFilter = nullptr, baseRate = nullptr;
    SetDouble bandwidth = nullptr;
    SmSetIqBandwidth smBandwidth = nullptr;
    GetIq getIq = nullptr;
    // VSG
    VsgList vsgList = nullptr;
    Handle flushAndWait = nullptr;
    SetInt rfOutput = nullptr, timebase = nullptr;
    SetDouble frequency = nullptr, level = nullptr, setRate = nullptr;
    GetDouble getRate = nullptr;
    VsgSubmitIq submit = nullptr;

    std::string errorText(int code) const {
        const char* t = errorString ? errorString(code) : nullptr;
        return std::string(t && *t ? t : "error") + " (code " + std::to_string(code) + ")";
    }
};

std::vector<std::string> libraryPaths(const char* stem) {
#if defined(_WIN32)
    const std::string file = std::string(stem) + ".dll";
#elif defined(__APPLE__)
    const std::string file = std::string("lib") + stem + ".dylib";
#else
    const std::string file = std::string("lib") + stem + ".so";
#endif
    if (getenv("DECT2_NATIVE_LIBDIR")) return {file};
    std::vector<std::string> v;
    if (const char* d = getenv("ONAIR_SIGNALHOUND_DIR"))
        if (*d) v.push_back(std::string(d) + "/" + file);
#if defined(_WIN32)
    const char* pf = getenv("ProgramW6432");
    if (!pf) pf = getenv("ProgramFiles");
    // a full path: DynLib then also looks for the library's own needs (ftd2xx for bb_api) in that folder
    if (pf) v.push_back(std::string(pf) + "\\Signal Hound\\Spike\\" + file);
#else
    v.push_back("/usr/local/lib/" + file);
    v.push_back("/usr/lib/" + file);
#endif
    v.push_back(file);
    return v;
}

template <class F> bool need(Api& a, F& fn, const std::string& name) { return a.lib.get(fn, name.c_str()); }

void load(Api& a, Family f) {
    if (!a.lib.open(libraryPaths(kStem[f]))) return;
    const std::string p = f == Bb ? "bb" : f == Sp ? "sp" : f == Sm ? "sm" : "vsg";
    bool ok = true;
    ok &= need(a, a.close, p + "CloseDevice");
    ok &= need(a, a.abort, p + "Abort");
    a.lib.opt(a.errorString, (p + "GetErrorString").c_str());
    a.lib.opt(a.version, (p + "GetAPIVersion").c_str());
    if (f == Bb) {
        ok &= need(a, a.bbList, "bbGetSerialNumberList2");
        ok &= need(a, a.open, "bbOpenDeviceBySerialNumber");
        ok &= need(a, a.gainAtten, "bbConfigureGainAtten");
        ok &= need(a, a.refLevel, "bbConfigureRefLevel");
        ok &= need(a, a.center, "bbConfigureIQCenter");
        ok &= need(a, a.bbIq, "bbConfigureIQ");
        ok &= need(a, a.dataType, "bbConfigureIQDataType");
        ok &= need(a, a.initiate, "bbInitiate");
        ok &= need(a, a.iqParameters, "bbQueryIQParameters");
        ok &= need(a, a.bbGetIq, "bbGetIQUnpacked");
        a.lib.opt(a.bbIo, "bbConfigureIO");
        a.lib.opt(a.preset, "bbPreset");
    } else if (f == Sp || f == Sm) {
        if (f == Sp) ok &= need(a, a.spList, "spGetDeviceList");
        else ok &= need(a, a.smList, "smGetDeviceList2");
        ok &= need(a, a.open, p + "OpenDeviceBySerial");
        ok &= need(a, a.attenuator, p + "SetAttenuator");
        ok &= need(a, a.refLevel, p + "SetRefLevel");
        ok &= need(a, a.center, p + "SetIQCenterFreq");
        ok &= need(a, a.decimation, p + "SetIQSampleRate");
        ok &= need(a, a.dataType, p + "SetIQDataType");
        ok &= need(a, a.configure, p + "Configure");
        ok &= need(a, a.iqParameters, p + "GetIQParameters");
        ok &= need(a, a.getIq, p + "GetIQ");
        a.lib.opt(a.reference, (p + "SetReference").c_str());
        a.lib.opt(a.preselector, (p + "SetPreselector").c_str());
        a.lib.opt(a.gps, (p + "SetGPSTimebaseUpdate").c_str());
        a.lib.opt(a.preset, f == Sp ? "spPresetDevice" : "smPreset");
        if (f == Sp) {
            a.lib.opt(a.softwareFilter, "spSetIQSoftwareFilter");
            a.lib.opt(a.bandwidth, "spSetIQBandwidth");
        } else {
            a.lib.opt(a.smBandwidth, "smSetIQBandwidth");
            a.lib.opt(a.baseRate, "smSetIQBaseSampleRate");
        }
    } else {
        ok &= need(a, a.vsgList, "vsgGetDeviceList2");
        ok &= need(a, a.open, "vsgOpenDeviceBySerial");
        ok &= need(a, a.flushAndWait, "vsgFlushAndWait");
        ok &= need(a, a.rfOutput, "vsgSetRFOutputState");
        ok &= need(a, a.frequency, "vsgSetFrequency");
        ok &= need(a, a.level, "vsgSetLevel");
        ok &= need(a, a.setRate, "vsgSetSampleRate");
        ok &= need(a, a.getRate, "vsgGetSampleRate");
        ok &= need(a, a.submit, "vsgSubmitIQ");
        a.lib.opt(a.timebase, "vsgSetTimebase");
    }
    a.ok = ok;
    if (ok && a.version) { fprintf(stderr, "Signal Hound %s version %s\n", kStem[f], a.version()); fflush(stderr); }
}

Api& api(Family f) {
    static Api apis[kFamilies];
    static std::once_flag once[kFamilies];
    std::call_once(once[f], [f] { load(apis[f], f); });
    return apis[f];
}
bool usable(Family f) { return !nativeDisabled() && api(f).ok; }

const char* const kNotInstalled =
    "Signal Hound API is not installed: the BB60, SP145 and SM200 need Signal Hound's bb_api, sp_api or sm_api library, the VSG generators vsg_api. "
    "They come with Spike and the SDK from signalhound.com (see docs/SIGNAL-HOUND.md)";

// ------------------------------------------------------------------ the handles this program keeps open

struct Held {
    int handle = -1;
    int type = 0;       // the library's device type, for the list
    bool busy = false;  // streaming or sending
};
struct Registry {
    std::mutex mu;
    std::map<int, Held> held[kFamilies];                  // by serial
    std::vector<std::pair<int, int>> lastList[kFamilies];   // serial, type
};
Registry& registry() { static Registry r; return r; }

// Takes the serial for one source or sink; false when another one has it
bool claim(Family f, int serial, int type) {
    std::lock_guard<std::mutex> lk(registry().mu);
    Held& h = registry().held[f][serial];
    if (h.busy) return false;
    h.busy = true;
    h.type = type;
    return true;
}
int heldHandle(Family f, int serial) {
    std::lock_guard<std::mutex> lk(registry().mu);
    return registry().held[f][serial].handle;
}
void keepHandle(Family f, int serial, int handle) {
    std::lock_guard<std::mutex> lk(registry().mu);
    registry().held[f][serial].handle = handle;
}
// Gives the serial back; with `close` the handle goes too
void release(Family f, int serial, bool close) {
    int handle = -1;
    if (close) handle = heldHandle(f, serial);
    if (handle >= 0) {
        Api& a = api(f);
        Lock lk(a.mu);
        a.close(handle);
    }
    std::lock_guard<std::mutex> lk(registry().mu);
    Held& h = registry().held[f][serial];
    if (close) h.handle = -1;
    h.busy = false;
}

// ------------------------------------------------------------------ the models

struct Ident {
    Family family = Bb;
    std::string model;
    int serial = 0;
};

bool parseArgs(const std::string& args, Ident& out) {
    const size_t a = args.find('|'), b = a == std::string::npos ? a : args.find('|', a + 1);
    if (b == std::string::npos) return false;
    const std::string tag = args.substr(0, a), model = args.substr(a + 1, b - a - 1), serial = args.substr(b + 1);
    if (model.empty() || serial.empty() || serial.size() > 9) return false;
    for (char c : serial)
        if (c < '0' || c > '9') return false;
    for (int f = 0; f < kFamilies; f++)
        if (tag == kTag[f]) {
            out.family = (Family)f;
            out.model = model;
            out.serial = atoi(serial.c_str());
            return true;
        }
    return false;
}

const char* modelName(Family f, int type) {
    switch (f) {
        case Bb: return type == kBbDeviceA ? "BB60A" : type == kBbDeviceC ? "BB60C" : type == kBbDeviceD ? "BB60D" : nullptr;
        case Sp: return "SP145";
        case Sm: return type == kSm200A ? "SM200A" : type == kSm200B ? "SM200B" : type == kSm435B ? "SM435B" : nullptr;
        default: return type == kVsgType60 ? "VSG60A" : type == kVsgType200 ? "VSG200" : nullptr;
    }
}
int typeOfModel(const std::string& m) { return m == "BB60A" ? kBbDeviceA : m == "BB60C" ? kBbDeviceC : m == "BB60D" ? kBbDeviceD : 0; }

int maxDecimationLog2(Family f) { return f == Sm ? 12 : 13; }
double maxGain(Family f) { return f == Sp ? 50 : 60; }
double baseRate(Family f, bool lte) { return f == Bb ? 40e6 : f == Sp ? 61.44e6 : lte ? 61.44e6 : 50e6; }
void freqRange(const Ident& id, double& lo, double& hi) {
    if (id.family == Bb) { lo = 9e3; hi = id.model == "BB60D" ? 6.4e9 : 6e9; }
    else if (id.family == Sp) { lo = 9e3; hi = 15e9; }
    else if (id.family == Sm) { lo = 100e3; hi = id.model.rfind("SM435", 0) == 0 ? 44.2e9 : 20.6e9; }
    else if (id.model.rfind("VSG200", 0) == 0) { lo = 100e3; hi = 20e9; }
    else { lo = 30e6; hi = 6e9; }
}

// the slowest base / 2^k that still gives `want`
int decimationLog2(Family f, double base, double want) {
    int k = 0;
    while (k < maxDecimationLog2(f) && base / (double)(1 << (k + 1)) >= want * 0.999) k++;
    return k;
}

double bandwidthFor(Family f, int k) {
    static const double bb[14] = {27e6, 17.8e6, 8e6, 3.75e6, 2e6, 1e6, 500e3, 250e3, 140e3, 65e3, 30e3, 15e3, 8e3, 4e3};
    if (f == Bb) return bb[k];
    if (f == Sp) return 40e6 / (double)(1 << k);
    return k == 0 ? 41.5e6 : 38.4e6 / (double)(1 << k);
}

// ------------------------------------------------------------------ receivers

struct Setup {
    int k = 0;
    double center = 0, ref = 0;
    bool external = false, presel = true, gps = false, lte = false;
    bool same(const Setup& o) const {
        return k == o.k && std::fabs(center - o.center) <= 0.5 && ref == o.ref && external == o.external && presel == o.presel && gps == o.gps && lte == o.lte;
    }
};

class SignalHoundSource : public NativeSource {
public:
    explicit SignalHoundSource(const Ident& id) : id_(id) {}
    ~SignalHoundSource() override { stop(); }
    uint64_t adcOverloadSamples() const override { return overload_.load(std::memory_order_relaxed); }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        if (id_.family == Vsg) {
            openFailure_ = OpenFailure::Final;
            err = "the Signal Hound " + id_.model + " is a signal generator: it only transmits";
            return false;
        }
        if (!usable(id_.family)) {
            openFailure_ = OpenFailure::Final;
            err = kNotInstalled;
            return false;
        }
        if (!claim(id_.family, id_.serial, typeOfModel(id_.model))) {
            openFailure_ = OpenFailure::Final;
            err = "this Signal Hound " + id_.model + " is already in use by another receiver of this program";
            return false;
        }
        owned_ = true;
        broken_ = false;
        streaming_ = false;
        loggedOverflow_ = loggedLoss_ = false;
        scale_ = 1.f;
        handle_ = heldHandle(id_.family, id_.serial);
        if (handle_ < 0 && !openHandle(s, err)) {
            broken_ = true;
            return false;
        }
        if (!configure(s, err, false)) {
            broken_ = true;   // a failed start closes the device
            return false;
        }
        return true;
    }

    bool configure(const TuneSettings& s, std::string& err, bool) override {
        Api& a = api(id_.family);
        const double gain = std::min(std::max(s.gainDb, 0.0), maxGain(id_.family));
        const double wanted = 20.0 - gain;
        const double want = s.sampleRate > 0 ? s.sampleRate : 2.5e6;
        Setup n;
        n.lte = id_.family == Sm && a.baseRate && radioFlag(s, "lte");
        const double base = baseRate(id_.family, n.lte);
        n.k = decimationLog2(id_.family, base, want);
        n.center = std::max(0.0, ppmCorrectedHz(s.centerHz, radioPpm(s)));
        n.external = radioOption(s, "clock", "internal") == "external";
        n.presel = radioFlag(s, "presel", true);
        n.gps = radioFlag(s, "gps");
        n.ref = streaming_ && cur_.ref >= wanted && cur_.ref - wanted < 8.0 ? cur_.ref : std::min(20.0, std::ceil(wanted / 5.0) * 5.0);

        std::string note;
        if (!streaming_ || !n.same(cur_)) {
            Lock lk(a.mu);
            const Setup old = cur_;
            const bool wasStreaming = streaming_;
            if (wasStreaming) a.abort(handle_);
            streaming_ = false;
            double rate = 0;
            if (!apply(n, rate, note, err)) {
                std::string ignored, ignoredErr;
                double r = 0;
                if (wasStreaming && apply(old, r, ignored, ignoredErr)) streaming_ = true;   // keep receiving as before
                return false;
            }
            cur_ = n;
            streaming_ = true;
            rate_ = rate > 0 ? rate : base / (double)(1 << n.k);
        }
        if (!refRefused_) scale_ = (float)std::pow(10.0, -wanted / 20.0);
        requested_ = s.sampleRate;
        err.clear();
        checkRate(want, err);
        if (refRefused_) addNote(err, "the device did not take the reference level: the gain slider has no effect");
        addNote(err, note);
        double lo, hi;
        freqRange(id_, lo, hi);
        addNote(err, freqSpecNote(id_.model.c_str(), s.centerHz, lo, hi));
        return true;
    }

    void closeDevice() override {
        if (!owned_) return;
        if (streaming_ && !broken_) {
            Api& a = api(id_.family);
            Lock lk(a.mu);
            a.abort(handle_);
        }
        streaming_ = false;
        release(id_.family, id_.serial, broken_);
        owned_ = false;
        handle_ = -1;
    }

    void streamLoop() override {
        Api& a = api(id_.family);
        const int adcOverflow = id_.family == Bb ? kBbAdcOverflow : id_.family == Sp ? kSpAdcOverflow : kSmAdcOverflow;
        while (run_) {
            int n, status, loss = 0, remaining = 0;
            float scale;
            {
                Lock lk(a.mu);
                n = (int)std::min(131072.0, std::max(256.0, rate_ / 50.0));   // about 1/50 s
                conv_.resize((size_t)n);
                if (!streaming_) { status = kNoError - 1; }
                else if (id_.family == Bb) {
                    int sec = 0, nano = 0;
                    status = a.bbGetIq(handle_, conv_.data(), n, nullptr, 0, 0, &remaining, &loss, &sec, &nano);
                } else {
                    status = a.getIq(handle_, conv_.data(), n, nullptr, 0, nullptr, 0, &loss, &remaining);
                }
                scale = scale_;
            }
            if (status < 0) {
                dect2::diagLog("Signal Hound %s: reading failed: %s", id_.model.c_str(), a.errorText(status).c_str());
                broken_ = true;   // closed, so that the reopen finds the device
                return;
            }
            if (status == adcOverflow) {
                overload_.fetch_add((uint64_t)n, std::memory_order_relaxed);
                if (!loggedOverflow_) { loggedOverflow_ = true; dect2::diagLog("Signal Hound %s: the ADC overflows, lower the gain", id_.model.c_str()); }
            }
            if (loss && !loggedLoss_) { loggedLoss_ = true; dect2::diagLog("Signal Hound %s: samples were lost (USB or computer too slow)", id_.model.c_str()); }
            for (auto& v : conv_) v *= scale;
            scrubNonFinite(conv_.data(), conv_.size());
            push(conv_.data(), conv_.size());
        }
    }

private:
    bool openHandle(const TuneSettings& s, std::string& err) {
        broken_ = false;   // a fresh handle: stopping must only abort it again
        Api& a = api(id_.family);
        int handle = -1;
        int status;
        { Lock lk(a.mu); status = a.open(&handle, id_.serial); }
        if (status >= 0 && a.preset && radioFlag(s, "reset") && !resetDone_) {
            resetDone_ = true;
            {
                Lock lk(a.mu);
                a.preset(handle);
                if (id_.family == Bb) a.close(handle);   // sp and sm close the handle themselves
            }
            // the device leaves the bus and comes back
            for (int i = 0; i < 80; i++) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                if (openCancelled()) { err = "opening was cancelled"; return false; }
                Lock lk(a.mu);
                status = a.open(&handle, id_.serial);
                if (status >= 0) break;
            }
        }
        if (status < 0) {
            err = "the Signal Hound " + id_.model + " did not open: " + a.errorText(status);
            return false;
        }
        handle_ = handle;
        keepHandle(id_.family, id_.serial, handle);
        return true;
    }

    // the whole setup and the start of the stream; the library's lock is held
    bool apply(const Setup& n, double& rate, std::string& note, std::string& err) {
        Api& a = api(id_.family);
        const int h = handle_;
        const double bw = bandwidthFor(id_.family, n.k);
        int st = kNoError;
        const auto fail = [&](const char* what, int code) {
            err = "the Signal Hound " + id_.model + " " + what + ": " + a.errorText(code);
            return false;
        };
        refRefused_ = false;
        if (id_.family == Bb) {
            a.gainAtten(h, kBbAuto, kBbAuto);
            refRefused_ = a.refLevel(h, n.ref) < 0;
            if ((st = a.center(h, n.center)) < 0) return fail("did not take the frequency", st);
            if ((st = a.bbIq(h, 1 << n.k, bw)) < 0) return fail("did not take the sample rate", st);
            if ((st = a.dataType(h, kBbDataFloat)) < 0) return fail("did not take the data type", st);
            const int type = typeOfModel(id_.model);
            if (a.bbIo && (type == kBbDeviceC || type == kBbDeviceD)) {
                const uint32_t port1 = type == kBbDeviceC ? (n.external ? kBb60cPort1RefIn : kBb60cPort1IntRef)
                                                          : (n.external ? kBb60dPort1RefIn : kBb60dPort1Off);
                if (a.bbIo(h, port1, 0) < 0 && n.external) addNote(note, "the external 10 MHz reference was not taken");
            }
            if ((st = a.initiate(h, kBbModeStreaming, kBbFlagStreamIq)) < 0) return fail("did not start", st);
        } else {
            a.attenuator(h, kAutoAtten);
            refRefused_ = a.refLevel(h, n.ref) < 0;
            if ((st = a.center(h, n.center)) < 0) return fail("did not take the frequency", st);
            if (a.baseRate && (st = a.baseRate(h, n.lte ? kSmRateLte : kSmRateNative)) < 0) return fail("did not take the sample rate", st);
            if ((st = a.decimation(h, 1 << n.k)) < 0) return fail("did not take the sample rate", st);
            if ((st = a.dataType(h, kDataFloat)) < 0) return fail("did not take the data type", st);
            if (a.reference && a.reference(h, n.external ? kReferenceExternal : kReferenceInternal) < 0 && n.external)
                addNote(note, "the external 10 MHz reference was not taken");
            if (a.preselector) a.preselector(h, n.presel ? 1 : 0);   // the SP145A has none and says so: nothing to tell the user
            if (a.gps && a.gps(h, n.gps ? 1 : 0) < 0 && n.gps) addNote(note, "the GPS timebase update was not taken");
            if (a.smBandwidth) a.smBandwidth(h, 1, bw);
            if (a.softwareFilter) a.softwareFilter(h, 1);
            if (a.bandwidth) a.bandwidth(h, bw);
            if ((st = a.configure(h, kModeIqStreaming)) < 0) return fail("did not start", st);
        }
        double r = 0, got = 0;
        if (a.iqParameters(h, &r, &got) >= 0) rate = r;
        return true;
    }

    const Ident id_;
    Setup cur_;
    int handle_ = -1;
    bool owned_ = false, resetDone_ = false, refRefused_ = false;
    bool loggedOverflow_ = false, loggedLoss_ = false;
    std::atomic<bool> streaming_{false}, broken_{false};
    std::atomic<float> scale_{1.f};
    std::atomic<uint64_t> overload_{0};
};

// ------------------------------------------------------------------ the VSG generators

class VsgSink : public TxSink {
public:
    explicit VsgSink(const Ident& id) : id_(id) {}
    ~VsgSink() override { close(); }

    bool open(const TxTune& t, std::string& err) override {
        close();
        if (!usable(Vsg)) { err = kNotInstalled; return false; }
        if (!claim(Vsg, id_.serial, id_.model == "VSG200" ? kVsgType200 : kVsgType60)) {
            err = "this Signal Hound " + id_.model + " is already sending";
            return false;
        }
        Api& a = api(Vsg);
        int handle = heldHandle(Vsg, id_.serial);
        if (handle < 0) {
            int st;
            { Lock lk(a.mu); st = a.open(&handle, id_.serial); }
            if (st < 0) {
                release(Vsg, id_.serial, false);
                err = "the Signal Hound " + id_.model + " did not open: " + a.errorText(st);
                return false;
            }
            keepHandle(Vsg, id_.serial, handle);
        }
        handle_ = handle;
        failed_ = false;
        err.clear();
        std::string note;
        bool ok;
        {
            Lock lk(a.mu);
            ok = start(t, note, err);
        }
        if (!ok) {
            failed_ = true;
            close();
            return false;
        }
        // the device holds 0.2 s: with 0.15 s of silence in it, a signal made as it goes out has no gaps
        const std::vector<cf32> zeros((size_t)(rate_ * 0.15));
        if (!write(zeros.data(), zeros.size(), err)) {
            close();
            return false;
        }
        err = note;
        return true;
    }

    bool write(const cf32* x, size_t n, std::string& err) override {
        if (handle_ < 0 || failed_) { err = "the Signal Hound generator did not take the samples: it is not open"; return false; }
        Api& a = api(Vsg);
        while (n) {
            const size_t m = std::min<size_t>(n, 16384);
            buf_.resize(m * 2);
            for (size_t i = 0; i < m; i++) {
                buf_[2 * i] = clip(x[i].real());
                buf_[2 * i + 1] = clip(x[i].imag());
            }
            int st;
            { Lock lk(a.mu); st = a.submit(handle_, buf_.data(), (int)m); }   // waits while the device's queue is full
            if (st < 0) {
                failed_ = true;
                err = "the Signal Hound generator did not take the samples: " + a.errorText(st);
                return false;
            }
            x += m;
            n -= m;
        }
        return true;
    }

    bool retune(const TxTune& t, std::string& err) override {
        if (handle_ < 0) { err = "the Signal Hound generator is not open"; return false; }
        if (t.sampleRate > 0 && std::fabs(t.sampleRate - requested_) > requested_ * 1e-4 && std::fabs(t.sampleRate - rate_) > rate_ * 1e-4) {
            err = "the sample rate of the Signal Hound generator cannot change while sending";
            return false;
        }
        err.clear();
        Api& a = api(Vsg);
        std::string note;
        Lock lk(a.mu);
        if (!tune(t, note, err)) return false;
        err = note;
        return true;
    }

    void close() override {
        if (handle_ < 0) return;
        Api& a = api(Vsg);
        {
            Lock lk(a.mu);
            if (!failed_) a.flushAndWait(handle_);
            a.rfOutput(handle_, 0);
        }
        release(Vsg, id_.serial, failed_);
        handle_ = -1;
    }

    double sampleRate() const override { return rate_; }
    bool fullDuplex() const override { return true; }
    std::string name() const override { return "Signal Hound " + id_.model; }

private:
    static float clip(float v) { return std::isfinite(v) ? std::min(1.f, std::max(-1.f, v)) : 0.f; }

    bool start(const TxTune& t, std::string& note, std::string& err) {
        Api& a = api(Vsg);
        a.abort(handle_);
        const auto it = t.radio.find("clock");
        const bool external = it != t.radio.end() && it->second == "external";
        if (a.timebase && a.timebase(handle_, external ? kVsgTimebaseExternal : kVsgTimebaseInternal) < 0 && external)
            addNote(note, "the external 10 MHz reference was not taken");
        requested_ = std::min(kVsgMaxRate, std::max(kVsgMinRate, t.sampleRate > 0 ? t.sampleRate : 1e6));
        int st = a.setRate(handle_, requested_);
        if (st < 0) { err = "the Signal Hound generator did not take the sample rate: " + a.errorText(st); return false; }
        double r = 0;
        rate_ = a.getRate(handle_, &r) >= 0 && r > 0 ? r : requested_;
        if (!tune(t, note, err)) return false;
        st = a.rfOutput(handle_, 1);
        if (st < 0) { err = "the Signal Hound generator did not switch its output on: " + a.errorText(st); return false; }
        return true;
    }

    bool tune(const TxTune& t, std::string& note, std::string& err) {
        Api& a = api(Vsg);
        TuneSettings s;
        s.radio = t.radio;
        const double hz = ppmCorrectedHz(txRadioHz(t), radioPpm(s));
        const double level = std::min(kVsgMaxLevel, std::max(kVsgMinLevel, t.gainDb));
        const int fs = a.frequency(handle_, hz);
        if (fs < 0) { err = "the Signal Hound generator did not take the frequency: " + a.errorText(fs); return false; }
        const int ls = a.level(handle_, level);
        if (ls < 0) { err = "the Signal Hound generator did not take the level: " + a.errorText(ls); return false; }
        if (fs == kVsgSettingClamped) addNote(note, "the generator limited the frequency to what it can do");
        if (level != t.gainDb || ls == kVsgSettingClamped) addNote(note, "the output level was limited to what the generator can do");
        double lo, hi;
        freqRange(id_, lo, hi);
        addNote(note, freqSpecNote(id_.model.c_str(), txRadioHz(t), lo, hi));
        return true;
    }

    const Ident id_;
    int handle_ = -1;
    bool failed_ = false;
    double rate_ = 0, requested_ = 0;
    std::vector<float> buf_;
};

// ------------------------------------------------------------------ the list

std::vector<std::pair<int, int>> devicesOf(Family f) {
    Api& a = api(f);
    Registry& r = registry();
    {
        std::lock_guard<std::mutex> lk(r.mu);
        for (const auto& h : r.held[f])
            if (h.second.busy) return r.lastList[f];   // do not disturb a running stream with a bus scan
    }
    int serials[kMaxDevices] = {0}, types[kMaxDevices] = {0}, count = 0;
    int st;
    {
        Lock lk(a.mu);
        st = f == Bb ? a.bbList(serials, types, &count) : f == Sp ? a.spList(serials, &count) : f == Sm ? a.smList(serials, types, &count) : a.vsgList(serials, types, &count);
    }
    std::vector<std::pair<int, int>> out;
    if (st >= 0)
        for (int i = 0; i < count && i < kMaxDevices; i++) out.push_back({serials[i], types[i]});
    std::lock_guard<std::mutex> lk(r.mu);
    for (const auto& h : r.held[f]) {   // the libraries leave out what this program has open
        if (h.second.handle < 0) continue;
        bool there = false;
        for (const auto& d : out) there |= d.first == h.first;
        if (!there) out.push_back({h.first, h.second.type});
    }
    r.lastList[f] = out;
    return out;
}

DeviceInfo describe(const Ident& id) {
    Api& a = api(id.family);
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "signalhound";
    d.serial = std::to_string(id.serial);
    d.nativeArgs = std::string(kTag[id.family]) + "|" + id.model + "|" + d.serial;
    d.name = "Signal Hound " + id.model + (id.family == Vsg ? " generator " : " ") + d.serial + " (experimental)";
    freqRange(id, d.minFreqHz, d.maxFreqHz);
    const RadioSetting clock = choiceSetting("clock", "Reference clock", "The 10 MHz reference: the device's own or one at its reference input.",
                                             {"internal", "external"}, {"Internal", "External 10 MHz"}, "internal");
    d.settings.push_back(ppmSetting(0.01));
    if (id.family == Vsg) {
        d.canTransmit = true;
        d.txFullDuplex = true;
        d.minRateHz = d.txMinRateHz = kVsgMinRate;
        d.maxRateHz = d.txMaxRateHz = kVsgMaxRate;
        d.txGainMinDb = kVsgMinLevel;
        d.txGainMaxDb = kVsgMaxLevel;
        d.txGainNote = "Signal Hound generator: the output power in dBm of a full-scale signal";
        d.settings.push_back(clock);
        return d;
    }
    const bool lte = id.family == Sm && a.baseRate;
    d.minRateHz = baseRate(id.family, false) / (double)(1 << maxDecimationLog2(id.family));
    d.maxRateHz = baseRate(id.family, lte);
    d.gainMinDb = 0;
    d.gainMaxDb = maxGain(id.family);
    d.gainNote = "Sets the reference level: +20 dBm minus this number. The device switches in 5 dB steps; the rest is scaled in the program.";
    if (id.model != "BB60A") d.settings.push_back(clock);
    if (a.preselector)
        d.settings.push_back(boolSetting("presel", "Preselector", "Filters in front of the mixer against strong signals elsewhere (low frequencies only).", true));
    if (a.gps) d.settings.push_back(boolSetting("gps", "GPS timebase update", "Lets a connected GPS antenna discipline the device's clock."));
    if (lte)
        d.settings.push_back(boolSetting("lte", "LTE sample rates", "Sample rates derived from 61.44 Msps in place of 50 Msps.", false, true));
    if (a.preset)
        d.settings.push_back(boolSetting("reset", "Reset when opening", "Power-cycles the device before the first open (takes up to half a minute).", false, true));
    return d;
}

}  // namespace

bool signalHoundApiInstalled() {
    for (int f = 0; f < kFamilies; f++)
        if (usable((Family)f)) return true;
    return false;
}

void listSignalHound(std::vector<DeviceInfo>& out) {
    for (int f = 0; f < kFamilies; f++) {
        if (!usable((Family)f)) continue;
        for (const auto& dev : devicesOf((Family)f)) {
            const char* model = modelName((Family)f, dev.second);
            if (!model || dev.first < 0 || dev.first > 999999999) continue;
            out.push_back(describe({(Family)f, model, dev.first}));
        }
    }
}

std::unique_ptr<IqSource> makeSignalHound(const DeviceInfo& d) {
    Ident id;
    if (!parseArgs(d.nativeArgs, id)) return nullptr;
    return std::make_unique<SignalHoundSource>(id);
}

std::unique_ptr<TxSink> makeSignalHoundTx(const DeviceInfo& d) {
    Ident id;
    if (!parseArgs(d.nativeArgs, id) || id.family != Vsg) return nullptr;
    return std::make_unique<VsgSink>(id);
}

}  // namespace native
}  // namespace dect2
