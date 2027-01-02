// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FUNcube Dongle Pro+ and Pro: IQ from its sound card (audioin.h, as the sound-card source takes it), control over USB HID
// (funcube_proto.h). HID without another library: /dev/hidraw on Linux, IOHIDDevice on macOS, setupapi and the HID class driver on
// Windows (setupapi loaded by name). Android, iOS and the browser have none of these here, so no dongle is listed there.
// Never tried on a real device.
#include "funcube_proto.h"
#include "dect2/audio/audioin.h"
#include "dect2/common/diag.h"
#include "native_common.h"

#if defined(__APPLE__)
#include <TargetConditionals.h>
#endif
#if defined(__EMSCRIPTEN__) || defined(__ANDROID__) || (defined(__APPLE__) && TARGET_OS_IPHONE)
#define ONAIR_FUNCUBE_HID 0
#elif defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
#define ONAIR_FUNCUBE_HID 1
#else
#define ONAIR_FUNCUBE_HID 0
#endif

#if ONAIR_FUNCUBE_HID
#if defined(_WIN32)
#include <setupapi.h>
#elif defined(__APPLE__)
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/hid/IOHIDDevice.h>
#include <IOKit/hid/IOHIDKeys.h>
#include <IOKit/hid/IOHIDManager.h>
#else
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#endif
#endif

namespace dect2 {
namespace native {

namespace {

namespace fc = dect2::funcube;

[[maybe_unused]] constexpr int kReplyMs = 500;
constexpr int kStallMs = 3000;   // no sound for this long: the dongle is gone, or its card is

struct HidEntry {
    fc::Model model;
    std::string path;   // Linux: /dev/hidrawN; macOS: the location id; Windows: the device interface path
};

#if !ONAIR_FUNCUBE_HID

std::vector<HidEntry> hidList() { return {}; }
class Hid {
public:
    bool open(const HidEntry&, std::string& err) { err = "not available on this system"; return false; }
    void close() {}
    int exchange(const uint8_t*, uint8_t*) { return -1; }
};

#elif defined(_WIN32)

std::vector<HidEntry> hidList() {
    std::vector<HidEntry> out;
    HMODULE mod = LoadLibraryW(L"setupapi.dll");
    if (!mod) return out;
    struct Guard { HMODULE m; ~Guard() { FreeLibrary(m); } } guard{mod};
    auto pGet = reinterpret_cast<decltype(&SetupDiGetClassDevsW)>(reinterpret_cast<void*>(GetProcAddress(mod, "SetupDiGetClassDevsW")));
    auto pEnum = reinterpret_cast<decltype(&SetupDiEnumDeviceInterfaces)>(reinterpret_cast<void*>(GetProcAddress(mod, "SetupDiEnumDeviceInterfaces")));
    auto pDetail = reinterpret_cast<decltype(&SetupDiGetDeviceInterfaceDetailW)>(reinterpret_cast<void*>(GetProcAddress(mod, "SetupDiGetDeviceInterfaceDetailW")));
    auto pDestroy = reinterpret_cast<decltype(&SetupDiDestroyDeviceInfoList)>(reinterpret_cast<void*>(GetProcAddress(mod, "SetupDiDestroyDeviceInfoList")));
    if (!pGet || !pEnum || !pDetail || !pDestroy) return out;
    const GUID hidClass = {0x4D1E55B2, 0xF16F, 0x11CF, {0x88, 0xCB, 0x00, 0x11, 0x11, 0x00, 0x00, 0x30}};   // GUID_DEVINTERFACE_HID
    HDEVINFO info = pGet(&hidClass, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (info == INVALID_HANDLE_VALUE) return out;
    SP_DEVICE_INTERFACE_DATA itf{};
    itf.cbSize = sizeof itf;
    for (DWORD i = 0; pEnum(info, nullptr, &hidClass, i, &itf); i++) {
        DWORD need = 0;
        pDetail(info, &itf, nullptr, 0, &need, nullptr);
        if (need < sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W)) continue;
        std::vector<uint64_t> buf(need / sizeof(uint64_t) + 1);   // aligned
        auto* d = reinterpret_cast<SP_DEVICE_INTERFACE_DETAIL_DATA_W*>(buf.data());
        d->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
        if (!pDetail(info, &itf, d, need, nullptr, nullptr)) continue;
        std::string path;   // device paths are ASCII
        for (const WCHAR* p = d->DevicePath; *p; p++) path.push_back((char)*p);
        std::string low = path;
        for (char& c : low) c = (char)tolower((unsigned char)c);
        for (unsigned pid : {(unsigned)fc::kPidProPlus, (unsigned)fc::kPidPro}) {
            char needle[32];
            snprintf(needle, sizeof needle, "vid_%04x&pid_%04x", (unsigned)fc::kVid, pid);
            fc::Model m;
            if (low.find(needle) != std::string::npos && fc::modelOf(fc::kVid, pid, m)) out.push_back({m, path});
        }
    }
    pDestroy(info);
    return out;
}

class Hid {
public:
    ~Hid() { close(); }
    bool open(const HidEntry& e, std::string& err) {
        close();
        const std::wstring w(e.path.begin(), e.path.end());
        h_ = CreateFileW(w.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if (h_ == INVALID_HANDLE_VALUE) { err = "Windows error " + std::to_string(GetLastError()) + " (another program may be using it)"; return false; }
        ev_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        if (!ev_) { err = "Windows error " + std::to_string(GetLastError()); close(); return false; }
        return true;
    }
    void close() {
        if (h_ != INVALID_HANDLE_VALUE) CloseHandle(h_);
        if (ev_) CloseHandle(ev_);
        h_ = INVALID_HANDLE_VALUE;
        ev_ = nullptr;
    }
    int exchange(const uint8_t* report, uint8_t* reply) {
        if (h_ == INVALID_HANDLE_VALUE) return -1;
        uint8_t buf[fc::kWireBytes];
        std::memcpy(buf, report, sizeof buf);
        if (io(true, buf, kReplyMs) != fc::kWireBytes) return -1;
        const ULONGLONG end = GetTickCount64() + kReplyMs;
        while (GetTickCount64() < end) {
            const int n = io(false, buf, (DWORD)(end - std::min(end, (ULONGLONG)GetTickCount64())));
            if (n < 1) return -1;
            if (n > 2 && buf[1] == report[1]) {   // buf[0] is the report id; an older reply still queued is passed over
                const int len = std::min(n - 1, fc::kReportBytes);
                std::memcpy(reply, buf + 1, (size_t)len);
                return len;
            }
        }
        return -1;
    }

private:
    int io(bool write, uint8_t* buf, DWORD ms) {
        OVERLAPPED o{};
        o.hEvent = ev_;
        ResetEvent(ev_);
        const BOOL ok = write ? WriteFile(h_, buf, fc::kWireBytes, nullptr, &o) : ReadFile(h_, buf, fc::kWireBytes, nullptr, &o);
        if (!ok && GetLastError() != ERROR_IO_PENDING) return -1;
        const bool done = WaitForSingleObject(ev_, ms) == WAIT_OBJECT_0;
        if (!done) CancelIo(h_);
        DWORD n = 0;
        if (!GetOverlappedResult(h_, &o, &n, TRUE)) return -1;   // waits for the cancel too: the buffer is free afterwards
        return (int)n;
    }
    HANDLE h_ = INVALID_HANDLE_VALUE;
    HANDLE ev_ = nullptr;
};

#elif defined(__APPLE__)

long numberOf(IOHIDDeviceRef d, CFStringRef key) {
    long v = 0;
    CFTypeRef p = IOHIDDeviceGetProperty(d, key);
    if (p && CFGetTypeID(p) == CFNumberGetTypeID()) CFNumberGetValue((CFNumberRef)p, kCFNumberLongType, &v);
    return v;
}

// calls f(device, entry) for every dongle; the device ref is valid during the call (f may retain it)
template <class F> void forDongles(F f) {
    IOHIDManagerRef mgr = IOHIDManagerCreate(kCFAllocatorDefault, kIOHIDOptionsTypeNone);
    if (!mgr) return;
    const int vid = fc::kVid;
    CFNumberRef num = CFNumberCreate(kCFAllocatorDefault, kCFNumberIntType, &vid);
    const void* keys[] = {CFSTR(kIOHIDVendorIDKey)};
    const void* vals[] = {num};
    CFDictionaryRef match = CFDictionaryCreate(kCFAllocatorDefault, keys, vals, 1, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    IOHIDManagerSetDeviceMatching(mgr, match);
    if (CFSetRef set = IOHIDManagerCopyDevices(mgr)) {
        std::vector<const void*> devs((size_t)CFSetGetCount(set));
        CFSetGetValues(set, devs.data());
        for (const void* p : devs) {
            IOHIDDeviceRef d = (IOHIDDeviceRef)p;
            fc::Model m;
            if (!fc::modelOf((unsigned)numberOf(d, CFSTR(kIOHIDVendorIDKey)), (unsigned)numberOf(d, CFSTR(kIOHIDProductIDKey)), m)) continue;
            f(d, HidEntry{m, std::to_string(numberOf(d, CFSTR(kIOHIDLocationIDKey)))});
        }
        CFRelease(set);
    }
    CFRelease(match);
    CFRelease(num);
    CFRelease(mgr);
}

std::vector<HidEntry> hidList() {
    std::vector<HidEntry> out;
    forDongles([&](IOHIDDeviceRef, const HidEntry& e) { out.push_back(e); });
    std::sort(out.begin(), out.end(), [](const HidEntry& a, const HidEntry& b) { return a.path < b.path; });   // a CFSet has no order
    return out;
}

class Hid {
public:
    ~Hid() { close(); }
    bool open(const HidEntry& e, std::string& err) {
        close();
        forDongles([&](IOHIDDeviceRef d, const HidEntry& x) {
            if (!dev_ && x.path == e.path) dev_ = (IOHIDDeviceRef)CFRetain(d);
        });
        if (!dev_) { err = "it is not there any more"; return false; }
        const IOReturn r = IOHIDDeviceOpen(dev_, kIOHIDOptionsTypeNone);
        if (r != kIOReturnSuccess) {
            char b[96];
            snprintf(b, sizeof b, "macOS error 0x%08x (another program may be using it)", (unsigned)r);
            err = b;
            CFRelease(dev_);
            dev_ = nullptr;
            return false;
        }
        IOHIDDeviceRegisterInputReportCallback(dev_, in_, sizeof in_, &Hid::input, this);
        return true;
    }
    void close() {
        if (!dev_) return;
        IOHIDDeviceRegisterInputReportCallback(dev_, in_, sizeof in_, nullptr, nullptr);
        IOHIDDeviceClose(dev_, kIOHIDOptionsTypeNone);
        CFRelease(dev_);
        dev_ = nullptr;
    }
    // replies come through the run loop of the calling thread, in a mode of our own so that nothing else runs in it
    int exchange(const uint8_t* report, uint8_t* reply) {
        if (!dev_) return -1;
        const CFStringRef mode = CFSTR("OnAirFuncube");
        want_ = report[1];
        got_ = 0;
        IOHIDDeviceScheduleWithRunLoop(dev_, CFRunLoopGetCurrent(), mode);
        if (IOHIDDeviceSetReport(dev_, kIOHIDReportTypeOutput, 0, report + 1, fc::kReportBytes) == kIOReturnSuccess) {
            const CFAbsoluteTime end = CFAbsoluteTimeGetCurrent() + kReplyMs * 1e-3;
            while (!got_ && CFAbsoluteTimeGetCurrent() < end) CFRunLoopRunInMode(mode, 0.01, true);
        }
        IOHIDDeviceUnscheduleFromRunLoop(dev_, CFRunLoopGetCurrent(), mode);
        if (!got_) return -1;
        std::memcpy(reply, reply_, (size_t)got_);
        return got_;
    }

private:
    static void input(void* ctx, IOReturn r, void*, IOHIDReportType, uint32_t, uint8_t* data, CFIndex n) {
        Hid* h = static_cast<Hid*>(ctx);
        if (r != kIOReturnSuccess || n < 2 || data[0] != h->want_) return;
        h->got_ = (int)std::min<CFIndex>(n, fc::kReportBytes);
        std::memcpy(h->reply_, data, (size_t)h->got_);
    }
    IOHIDDeviceRef dev_ = nullptr;
    uint8_t in_[fc::kReportBytes] = {0}, reply_[fc::kReportBytes] = {0};
    uint8_t want_ = 0;
    int got_ = 0;
};

#else   // Linux: hidraw

std::vector<HidEntry> hidList() {
    std::vector<HidEntry> out;
    DIR* dir = opendir("/sys/class/hidraw");
    if (!dir) return out;
    while (dirent* de = readdir(dir)) {
        if (strncmp(de->d_name, "hidraw", 6) != 0) continue;
        const std::string uevent = std::string("/sys/class/hidraw/") + de->d_name + "/device/uevent";
        FILE* f = fopen(uevent.c_str(), "r");
        if (!f) continue;
        char line[256];
        unsigned bus = 0, vid = 0, pid = 0;
        while (fgets(line, sizeof line, f))
            if (sscanf(line, "HID_ID=%x:%x:%x", &bus, &vid, &pid) == 3) break;
        fclose(f);
        fc::Model m;
        if (fc::modelOf(vid, pid, m)) out.push_back({m, std::string("/dev/") + de->d_name});
    }
    closedir(dir);
    std::sort(out.begin(), out.end(), [](const HidEntry& a, const HidEntry& b) { return a.path < b.path; });
    return out;
}

class Hid {
public:
    ~Hid() { close(); }
    bool open(const HidEntry& e, std::string& err) {
        close();
        fd_ = ::open(e.path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
        if (fd_ >= 0) return true;
        const int code = errno;
        err = e.path + ": " + strerror(code);
        if (code == EACCES || code == EPERM)
            err += ". Install OnAir SDR's udev rules (60-onair-sdr.rules, with install-udev-rules.sh), then unplug the dongle and plug it in again";
        return false;
    }
    void close() {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }
    int exchange(const uint8_t* report, uint8_t* reply) {
        if (fd_ < 0) return -1;
        uint8_t buf[fc::kReportBytes];
        while (::read(fd_, buf, sizeof buf) > 0) {}   // replies nobody waited for
        if (::write(fd_, report, fc::kWireBytes) != fc::kWireBytes) return -1;   // hidraw wants the report id first
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(kReplyMs);
        for (;;) {
            const int ms = (int)std::chrono::duration_cast<std::chrono::milliseconds>(end - std::chrono::steady_clock::now()).count();
            pollfd p{fd_, POLLIN, 0};
            if (ms <= 0 || poll(&p, 1, ms) <= 0) return -1;
            const ssize_t n = ::read(fd_, buf, sizeof buf);
            if (n <= 0) return -1;
            if (n >= 2 && buf[0] == report[1]) { std::memcpy(reply, buf, (size_t)n); return (int)n; }
        }
    }

private:
    int fd_ = -1;
};

#endif

class FuncubeSource : public NativeSource {
public:
    explicit FuncubeSource(const DeviceInfo& d) : model_(d.nativeArgs.rfind("pro:", 0) == 0 ? fc::Model::Pro : fc::Model::ProPlus) {
        const size_t c = d.nativeArgs.find(':');
        if (c != std::string::npos) path_ = d.nativeArgs.substr(c + 1);
    }
    ~FuncubeSource() override { stop(); }
    std::string statusNote() const override { std::lock_guard<std::mutex> lk(noteMu_); return note_; }

protected:
    bool openDevice(const TuneSettings& s, std::string& err) override {
        std::vector<HidEntry> same;
        for (const HidEntry& e : hidList())
            if (e.model == model_) same.push_back(e);
        if (same.empty()) { err = "FUNcube Dongle not found"; return false; }
        int nth = 0;   // plugged in again it may have another path: then the first of its model
        for (size_t i = 0; i < same.size(); i++)
            if (same[i].path == path_) nth = (int)i;
        std::string why;
        if (!hid_.open(same[(size_t)nth], why)) {
            DIAG_ERROR(961204, "The FUNcube Dongle's control interface could not be opened (%s), so the receiver did not start.", why.c_str());
            err = "FUNcube Dongle: its control (USB HID) interface cannot be opened: " + why;
            return false;
        }
        io_ = [this](const uint8_t* report, uint8_t* reply) { return hid_.exchange(report, reply); };
        uint8_t reply[fc::kReportBytes];
        if (!fc::transact(io_, fc::kQuery, nullptr, 0, 0, reply)) { err = "FUNcube Dongle: no answer to the query command"; return false; }
        const std::string q = fc::queryText(reply);
        if (!fc::isApplication(q)) {
            openFailure_ = OpenFailure::Final;
            err = "FUNcube Dongle: its firmware is not running (the boot loader answers). Unplug it and plug it in again";
            return false;
        }
        biasTee_ = fc::hasBiasTee(model_, q);
        sent_.clear();
        biasOn_ = false;

        const std::vector<AudioInputDevice> cards = listAudioInputs();
        std::vector<std::string> names;
        for (const auto& c : cards) names.push_back(c.id.empty() ? std::string() : c.name);   // the entry "default input" is not a card of its own
        const int card = fc::pickCard(model_, names, nth);
        if (card < 0) { err = "FUNcube Dongle: its sound card was not found among the audio inputs"; return false; }
        const int want = (int)fc::sampleRateHz(model_);
        std::string ae;
        if (!audio_.start(AudioIn::Mic, want, cards[(size_t)card].id, 0, ae)) { err = "FUNcube Dongle sound card: " + ae; return false; }
        rate_ = audio_.sampleRate() > 0 ? audio_.sampleRate() : want;
        if (!configure(s, err, false)) return false;
        if (std::fabs(rate_ - want) > 1) addNote(err, "FUNcube Dongle: the sound card runs at " + std::to_string((int)rate_) + " Hz, not " + std::to_string(want) + " Hz");
        return true;
    }

    bool configure(const TuneSettings& s, std::string& err, bool) override {
        requested_ = s.sampleRate;
        std::string note;
        const double hz = std::max(ppmCorrectedHz(s.centerHz, radioPpm(s)), 0.0);
        uint8_t f[4];
        fc::put32(hz, f);
        if (!fc::transact(io_, fc::kSetFreqHz, f, 4, 4)) { err = "FUNcube Dongle: it did not take the frequency"; return false; }
        if (!fc::inRange(model_, s.centerHz))
            note = model_ == fc::Model::ProPlus ? "FUNcube Dongle Pro+ is specified for 0.15 to 240 MHz and 420 to 1900 MHz: the signal may be weak or absent here"
                                                : "FUNcube Dongle Pro is specified for 64 to 1700 MHz: the signal may be weak or absent here";
        const bool lna = radioFlag(s, "lna", true);
        for (const fc::Write& w : fc::gainWrites(model_, s.gainDb, lna, radioNumber(s, "lnagain", 20), radioFlag(s, "mixer", true)))
            if (!set(w.cmd, w.value)) { err = "FUNcube Dongle: it did not take the gain setting"; return false; }
        if (biasTee_) {
            if (!set(fc::kSetBiasTee, s.biasTee ? 1 : 0)) { err = "FUNcube Dongle: it did not take the bias tee setting"; return false; }
            biasOn_ = s.biasTee;
        } else if (s.biasTee) addNote(note, "This FUNcube Dongle Pro has no bias tee");
        { std::lock_guard<std::mutex> lk(noteMu_); note_ = note; }
        return true;
    }

    void closeDevice() override {
        if (biasOn_) set(fc::kSetBiasTee, 0);   // no power left on the antenna
        biasOn_ = false;
        audio_.stop();
        hid_.close();
        io_ = nullptr;
    }

    void streamLoop() override {
        std::vector<float> st(4096 * 2);
        std::vector<cf32> iq(4096);
        auto last = std::chrono::steady_clock::now();
        while (run_) {
            const int n = audio_.readAvailable(st.data(), 4096);
            if (n <= 0) {
                if (std::chrono::steady_clock::now() - last > std::chrono::milliseconds(kStallMs)) return;   // opened again by the base
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            last = std::chrono::steady_clock::now();
            for (int i = 0; i < n; i++) iq[(size_t)i] = cf32(st[2 * (size_t)i], st[2 * (size_t)i + 1]);   // I is left, Q is right
            push(iq.data(), (size_t)n);
        }
    }
    bool restartForRate() const override { return false; }   // one rate only

private:
    // sends a setting only when it differs from what the dongle was last given: a retune is then one report
    bool set(uint8_t cmd, uint8_t value) {
        for (const fc::Write& w : sent_)
            if (w.cmd == cmd && w.value == value) return true;
        if (!fc::transact(io_, cmd, &value, 1)) return false;
        sent_.erase(std::remove_if(sent_.begin(), sent_.end(), [cmd](const fc::Write& w) { return w.cmd == cmd; }), sent_.end());
        sent_.push_back({cmd, value});
        return true;
    }

    fc::Model model_;
    std::string path_;
    Hid hid_;
    fc::Exchange io_;
    AudioIn audio_;
    std::vector<fc::Write> sent_;
    bool biasTee_ = false, biasOn_ = false;
    mutable std::mutex noteMu_;
    std::string note_;
};

DeviceInfo describe(const HidEntry& e, int number) {
    const bool plus = e.model == fc::Model::ProPlus;
    DeviceInfo d;
    d.kind = DeviceInfo::Native;
    d.board = "funcube";
    d.nativeArgs = (plus ? "proplus:" : "pro:") + e.path;
    d.name = std::string(plus ? "FUNcube Dongle Pro+" : "FUNcube Dongle Pro") + (number > 1 ? " " + std::to_string(number) : std::string()) + " (untested on hardware)";
    const double rate = fc::sampleRateHz(e.model);
    d.minRateHz = d.maxRateHz = rate;
    d.rateRanges = {{rate, rate}};
    d.gainMinDb = fc::ifGainMinDb(e.model);
    d.gainMaxDb = fc::ifGainMaxDb(e.model);
    d.gainNote = "IF gain; the LNA and the mixer gain are in the radio settings";
    d.minFreqHz = plus ? fc::kPlusMinHz : fc::kProMinHz;
    d.maxFreqHz = plus ? fc::kPlusMaxHz : fc::kProMaxHz;
    d.hasBiasTee = true;   // a Pro of board 1.0 has none: said when it is switched on
    if (plus) d.settings.push_back(boolSetting("lna", "LNA", "The low-noise amplifier at the antenna input", true));
    else d.settings.push_back(choiceSetting("lnagain", "LNA gain", "The low-noise amplifier at the antenna input",
                                            {"-5", "-2.5", "0", "2.5", "5", "7.5", "10", "12.5", "15", "17.5", "20", "25", "30"},
                                            {"-5 dB", "-2.5 dB", "0 dB", "2.5 dB", "5 dB", "7.5 dB", "10 dB", "12.5 dB", "15 dB", "17.5 dB", "20 dB", "25 dB", "30 dB"}, "20"));
    d.settings.push_back(boolSetting("mixer", "Mixer gain", plus ? "The mixer's extra gain" : "On: 12 dB, off: 4 dB", true));
    d.settings.push_back(ppmSetting(0.1));
    return d;
}

} // namespace

void listFuncube(std::vector<DeviceInfo>& out) {
    int plus = 0, pro = 0;
    for (const HidEntry& e : hidList()) out.push_back(describe(e, e.model == fc::Model::ProPlus ? ++plus : ++pro));
}

std::unique_ptr<IqSource> makeFuncube(const DeviceInfo& d) { return std::make_unique<FuncubeSource>(d); }

} // namespace native
} // namespace dect2
