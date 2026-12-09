// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HydraSDR RFOne through libhydrasdr, loaded at run time. The declarations below are our own minimal ones for the interface of
// hydrasdr.h (github.com/hydrasdr/rfone_host, MIT).
#include "native_common.h"
#include "dect2/common/diag.h"

namespace dect2 {
namespace native {
namespace {

struct hydrasdr_device;
struct hydrasdr_transfer {
    hydrasdr_device* device;
    void* ctx;
    void* samples;
    int sample_count;
    uint64_t dropped_samples;
    int sample_type;
};
using hydrasdr_cb = int (*)(hydrasdr_transfer*);
constexpr int kFloat32Iq = 0;

struct Api {
    int (DECT2_CALL* open)(hydrasdr_device**) = nullptr;
    int (DECT2_CALL* open_sn)(hydrasdr_device**, uint64_t) = nullptr;
    int (DECT2_CALL* close)(hydrasdr_device*) = nullptr;
    int (DECT2_CALL* get_samplerates)(hydrasdr_device*, uint32_t*, uint32_t) = nullptr;
    int (DECT2_CALL* set_samplerate)(hydrasdr_device*, uint32_t) = nullptr;
    int (DECT2_CALL* set_sample_type)(hydrasdr_device*, int) = nullptr;
    int (DECT2_CALL* set_freq)(hydrasdr_device*, uint64_t) = nullptr;
    int (DECT2_CALL* set_linearity_gain)(hydrasdr_device*, uint8_t) = nullptr;
    int (DECT2_CALL* start_rx)(hydrasdr_device*, hydrasdr_cb, void*) = nullptr;
    int (DECT2_CALL* stop_rx)(hydrasdr_device*) = nullptr;
    // optional
    int (DECT2_CALL* list_devices)(uint64_t*, int) = nullptr;
    int (DECT2_CALL* set_sensitivity_gain)(hydrasdr_device*, uint8_t) = nullptr;
    int (DECT2_CALL* set_lna_gain)(hydrasdr_device*, uint8_t) = nullptr;
    int (DECT2_CALL* set_mixer_gain)(hydrasdr_device*, uint8_t) = nullptr;
    int (DECT2_CALL* set_vga_gain)(hydrasdr_device*, uint8_t) = nullptr;
    int (DECT2_CALL* set_rf_bias)(hydrasdr_device*, uint8_t) = nullptr;
    int (DECT2_CALL* set_rf_port)(hydrasdr_device*, int) = nullptr;
    int (DECT2_CALL* is_streaming)(hydrasdr_device*) = nullptr;
    const char* (DECT2_CALL* error_name)(int) = nullptr;
    int (DECT2_CALL* version_string_read)(hydrasdr_device*, char*, uint8_t) = nullptr;
    bool ok = false;
    DynLib lib;
    Api() {
        if (nativeDisabled() || !lib.open(libNames("hydrasdr", {".1", ".0"}, {"hydrasdr.dll", "libhydrasdr.dll"}))) return;
        ok = lib.get(open, "hydrasdr_open") && lib.get(open_sn, "hydrasdr_open_sn") && lib.get(close, "hydrasdr_close") &&
             lib.get(get_samplerates, "hydrasdr_get_samplerates") && lib.get(set_samplerate, "hydrasdr_set_samplerate") &&
             lib.get(set_sample_type, "hydrasdr_set_sample_type") && lib.get(set_freq, "hydrasdr_set_freq") &&
             lib.get(set_linearity_gain, "hydrasdr_set_linearity_gain") && lib.get(start_rx, "hydrasdr_start_rx") && lib.get(stop_rx, "hydrasdr_stop_rx");
        lib.opt(list_devices, "hydrasdr_list_devices");
        lib.opt(set_sensitivity_gain, "hydrasdr_set_sensitivity_gain");
        lib.opt(set_lna_gain, "hydrasdr_set_lna_gain");
        lib.opt(set_mixer_gain, "hydrasdr_set_mixer_gain");
        lib.opt(set_vga_gain, "hydrasdr_set_vga_gain");
        lib.opt(set_rf_bias, "hydrasdr_set_rf_bias");
        lib.opt(set_rf_port, "hydrasdr_set_rf_port");
        lib.opt(is_streaming, "hydrasdr_is_streaming");
        lib.opt(error_name, "hydrasdr_error_name");
        lib.opt(version_string_read, "hydrasdr_version_string_read");
    }
};
Api& api() { static Api a; return a; }

std::mutex gMu;   // open, close and listing; the two below
int gOpen = 0;
std::vector<DeviceInfo> gListed;

std::vector<uint32_t> ratesOf(hydrasdr_device* dev) {
    uint32_t n = 0;
    if (api().get_samplerates(dev, &n, 0) != 0 || n == 0 || n > 256) return {};
    std::vector<uint32_t> r(n);
    if (api().get_samplerates(dev, r.data(), n) != 0) return {};
    std::sort(r.begin(), r.end());
    return r;
}

DeviceInfo describe(uint64_t serial, const std::vector<uint32_t>& rates) {
    const Api& a = api();
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "hydrasdr";
    d.nativeArgs = std::to_string(serial);
    char hex[32] = {};
    if (serial) snprintf(hex, sizeof hex, "%016llX", (unsigned long long)serial);
    d.serial = hex;
    d.name = std::string("HydraSDR RFOne") + (serial ? std::string(" [") + (hex + 8) + "]" : std::string()) + " (native, experimental)";
    d.minRateHz = 2.5e6;
    d.maxRateHz = 10e6;
    if (!rates.empty()) {
        d.minRateHz = rates.front();
        d.maxRateHz = rates.back();
        for (uint32_t r : rates) d.rateRanges.emplace_back(r, r);
    }
    d.gainMinDb = 0;
    d.gainMaxDb = 21;
    d.minFreqHz = 24e6;
    d.maxFreqHz = 1.8e9;
    d.hasBiasTee = a.set_rf_bias != nullptr;
    d.settings = {ppmSetting(0.1)};
    if (a.set_rf_port)
        d.settings.push_back(choiceSetting("rfport", "Antenna input", "Which input receives; only ANT carries the bias tee.", {"ant", "cable1", "cable2"}, {"ANT", "CABLE1", "CABLE2"}, "ant"));
    if (a.set_sensitivity_gain)
        d.settings.push_back(choiceSetting("gainmode", "Gain mode", "Which of the library's gain tables the gain slider steps through.", {"linearity", "sensitivity"}, {"Linearity", "Sensitivity"}, "linearity"));
    const struct { const char* key; const char* label; bool have; } stages[] = {
        {"gain.lna", "LNA", a.set_lna_gain != nullptr}, {"gain.mixer", "Mixer", a.set_mixer_gain != nullptr}, {"gain.vga", "VGA", a.set_vga_gain != nullptr}};
    for (const auto& st : stages) {
        if (!st.have) continue;
        RadioSetting r;
        r.type = RadioSetting::Number;
        r.key = st.key;
        r.label = std::string("Gain stage: ") + st.label;
        r.help = "-1 follows the gain slider.";
        r.minV = -1;
        r.maxV = 15;
        r.step = 1;
        r.def = "-1";
        d.settings.push_back(r);
    }
    return d;
}

class HydraSource : public NativeSource {
public:
    explicit HydraSource(const DeviceInfo& d) : serial_(strtoull(d.nativeArgs.c_str(), nullptr, 10)) {}
    ~HydraSource() override { stop(); }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        Api& a = api();
        if (!a.ok) { err = "HydraSDR: libhydrasdr is not installed"; openFailure_ = OpenFailure::Final; return false; }
        {
            std::lock_guard<std::mutex> lk(gMu);
            const int rc = serial_ ? a.open_sn(&dev_, serial_) : a.open(&dev_);
            if (rc != 0 || !dev_) {
                dev_ = nullptr;
                const char* name = a.error_name ? a.error_name(rc) : nullptr;
                DIAG_ERROR(867476, "The HydraSDR could not be opened: libhydrasdr returned code %d.", rc);
                err = "HydraSDR: cannot open the radio (busy with another program, or the driver is missing; error " + std::to_string(rc) + (name ? std::string(" ") + name : "") + ")";
                openFailure_ = OpenFailure::Retry;
                return false;
            }
            gOpen++;
        }
        {
            std::lock_guard<std::mutex> lk(io_);
            port_ = bias_ = -1;
            rxOn_ = false;
            if (a.set_sample_type(dev_, kFloat32Iq) != 0) { err = "HydraSDR: the radio refused float samples"; return false; }
        }
        if (!configure(s, err, false)) return false;
        std::lock_guard<std::mutex> lk(io_);
        stopping_ = false;
        if (!startRx()) { err = "HydraSDR: the radio did not start streaming"; return false; }
        return true;
    }

    bool configure(const TuneSettings& s, std::string& err, bool live) override {
        Api& a = api();
        std::lock_guard<std::mutex> lk(io_);
        if (!dev_) return false;
        if (!live) {
            const std::vector<uint32_t> rates = ratesOf(dev_);
            uint32_t pick = rates.empty() ? 10000000u : rates.back();
            for (uint32_t r : rates)
                if (r >= 0.999 * s.sampleRate) { pick = r; break; }
            if (a.set_samplerate(dev_, pick) != 0) {
                DIAG_ERROR(231417, "The HydraSDR refused a sample rate of %u samples per second, so it is not started.", (unsigned)pick);
                err = "HydraSDR: the radio refused " + std::to_string(pick) + " samples per second";
                openFailure_ = OpenFailure::Final;
                return false;
            }
            rate_ = pick;
            requested_ = s.sampleRate;
            checkRate(s.sampleRate, err);
        }
        const double hz = std::max(ppmCorrectedHz(s.centerHz, radioPpm(s)), 0.0);
        if (a.set_freq(dev_, (uint64_t)std::llround(hz)) != 0) {
            err = "HydraSDR: the library refused " + std::to_string((long long)std::llround(s.centerHz / 1e3)) + " kHz";
            openFailure_ = OpenFailure::Final;
            return false;
        }
        addNote(err, freqSpecNote("HydraSDR", s.centerHz, 24e6, 1.8e9));

        const uint8_t g = (uint8_t)std::lround(std::min(std::max(s.gainDb, 0.0), 21.0));
        if (a.set_sensitivity_gain && radioOption(s, "gainmode", "linearity") == "sensitivity") a.set_sensitivity_gain(dev_, g);
        else a.set_linearity_gain(dev_, g);
        const auto stage = [&](int (DECT2_CALL* set)(hydrasdr_device*, uint8_t), const char* key) {
            const double v = radioNumber(s, key, -1);
            if (set && v >= 0) set(dev_, (uint8_t)std::lround(std::min(v, 15.0)));
        };
        stage(a.set_lna_gain, "gain.lna");
        stage(a.set_mixer_gain, "gain.mixer");
        stage(a.set_vga_gain, "gain.vga");

        const std::string p = radioOption(s, "rfport", "ant");
        const int port = p == "cable1" ? 1 : p == "cable2" ? 2 : 0;
        if (a.set_rf_port && port != port_ && a.set_rf_port(dev_, port) == 0) port_ = port;
        const int bias = s.biasTee ? 1 : 0;
        if (a.set_rf_bias && bias != bias_ && a.set_rf_bias(dev_, (uint8_t)bias) == 0) bias_ = bias;
        return true;
    }

    void closeDevice() override {
        std::lock_guard<std::mutex> lk(io_);
        if (!dev_) return;
        Api& a = api();
        stopRx();
        if (a.set_rf_bias && bias_ != 0) a.set_rf_bias(dev_, 0);
        std::lock_guard<std::mutex> g(gMu);
        a.close(dev_);
        dev_ = nullptr;
        gOpen--;
    }

    void streamLoop() override {
        {
            std::lock_guard<std::mutex> lk(io_);
            stopping_ = false;
            if (!dev_ || (!rxOn_ && !startRx())) return;
        }
        while (run_) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            std::lock_guard<std::mutex> lk(io_);
            if (api().is_streaming && api().is_streaming(dev_) != 1) return;   // unplugged: the base opens it again
        }
        std::lock_guard<std::mutex> lk(io_);
        stopRx();
    }

private:
    static int onSamples(hydrasdr_transfer* t) {
        HydraSource* self = static_cast<HydraSource*>(t->ctx);
        if (!self->stopping_ && t->sample_count > 0) self->push(static_cast<const cf32*>(t->samples), (size_t)t->sample_count);
        return 0;
    }
    bool startRx() {   // io_ held
        if (api().start_rx(dev_, &HydraSource::onSamples, this) != 0) return false;
        rxOn_ = true;
        return true;
    }
    void stopRx() {   // io_ held; the callback takes no lock, so stop_rx can wait for it
        stopping_ = true;
        if (!rxOn_) return;
        api().stop_rx(dev_);
        rxOn_ = false;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));   // the library's transfers wind down
    }

    const uint64_t serial_;
    std::mutex io_;   // every call on dev_
    hydrasdr_device* dev_ = nullptr;
    std::atomic<bool> stopping_{false};
    bool rxOn_ = false;
    int port_ = -1, bias_ = -1;
};

}  // namespace

void listHydra(std::vector<DeviceInfo>& out) {
    Api& a = api();
    if (!a.ok) return;
    std::lock_guard<std::mutex> lk(gMu);
    if (gOpen == 0) {
        gListed.clear();
        const auto look = [&](uint64_t serial) {
            hydrasdr_device* dev = nullptr;
            if ((serial ? a.open_sn(&dev, serial) : a.open(&dev)) != 0 || !dev) return false;
            const std::vector<uint32_t> rates = ratesOf(dev);
            char fw[128] = {};
            if (a.version_string_read && a.version_string_read(dev, fw, sizeof fw - 1) == 0) fprintf(stderr, "HydraSDR firmware: %s\n", fw);
            a.close(dev);
            gListed.push_back(describe(serial, rates));
            return true;
        };
        if (a.list_devices) {
            uint64_t serials[16] = {};
            const int n = std::min(a.list_devices(serials, 16), 16);
            for (int i = 0; i < n; i++)
                if (!look(serials[i])) gListed.push_back(describe(serials[i], {}));
        } else {
            look(0);
        }
    }
    fprintf(stderr, "HydraSDR: %zu radio(s)\n", gListed.size());
    fflush(stderr);
    out.insert(out.end(), gListed.begin(), gListed.end());
}

std::unique_ptr<IqSource> makeHydra(const DeviceInfo& d) { return std::make_unique<HydraSource>(d); }

}  // namespace native
}  // namespace dect2
