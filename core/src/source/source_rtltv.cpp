// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DVB-T through the RTL2832U's own television receiver (rust/onair_usb/src/tv.rs). The stick decodes the channel itself and sends the finished
// 188-byte transport packets, so the computer has no signal processing to do, and a channel of 6 to 8 MHz fits although the stick's raw samples
// (3.2 MHz at most) could not hold it. There are no samples in this mode: no spectrum, no waterfall.
// The engine uses it by itself for the DVB-T mode with an R820T / R828D stick (engine_start.cpp); the radio setting "tvchip" switches it off.
#include "native_common.h"
#include "dect2/common/diag.h"
#ifdef __EMSCRIPTEN__
namespace dect2 { namespace native {
std::unique_ptr<IqSource> makeRtlTv(const DeviceInfo&) { return nullptr; }   // the browser build reads its radios another way
} }
#else
#include "dect2/rs/usb_rtl.hpp"   // (this file is compiled with DECT2_RUST_USB: the protocol layer is in the Rust library of every build)
#include "dect2/source/ts_align.h"
#include "dect2/source/usb_fd.h"
#include <libusb.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

namespace dect2 {
namespace native {
namespace {

constexpr int kTransfers = 64;                  // about 0.6 s of a full 8 MHz channel: a busy computer loses nothing
constexpr int kTransferBytes = 188 * 128;       // whole packets and whole 512-byte USB packets
constexpr uint8_t kEndpoint = 0x81;
constexpr unsigned kControlMs = 300;
using Clock = std::chrono::steady_clock;

bool isRtl2832(const libusb_device_descriptor& d) { return d.idVendor == 0x0bda && (d.idProduct == 0x2838 || d.idProduct == 0x2832); }

struct Link final : rs::RtlTransport {
    libusb_context* ctx = nullptr;
    libusb_device_handle* h = nullptr;
    bool claimed = false;
    libusb_device_descriptor desc{};
    ~Link() override { close(); }
    void close() {
        if (h) {
            if (claimed) libusb_release_interface(h, 0);
            libusb_close(h);
        }
        h = nullptr; claimed = false;
        if (ctx) libusb_exit(ctx);
        ctx = nullptr;
    }
    static std::string text(libusb_device_handle* dev, uint8_t index) {
        unsigned char b[256] = {0};
        return index && libusb_get_string_descriptor_ascii(dev, index, b, sizeof b - 1) > 0 ? std::string(reinterpret_cast<char*>(b)) : std::string();
    }
    // 0, or a libusb error. The stick with that serial at the listed position, else the first with that serial.
    int open(uint32_t index, const std::string& serial) {
        if (usbFdPlatform()) libusb_set_option(nullptr, LIBUSB_OPTION_NO_DEVICE_DISCOVERY);
        if (const int r = libusb_init(&ctx); r != 0) { ctx = nullptr; return r; }
        if (usbFdPlatform()) {
#if defined(LIBUSB_API_VERSION) && LIBUSB_API_VERSION >= 0x01000107
            std::string e;
            const int r = usbFdOpen("rtlsdr", serial, [&](int fd) { return libusb_wrap_sys_device(ctx, (intptr_t)fd, &h); }, nullptr, e);
            if (r != 0 || !h) return r != 0 ? r : LIBUSB_ERROR_NO_DEVICE;
            libusb_get_device_descriptor(libusb_get_device(h), &desc);
#else
            return LIBUSB_ERROR_NOT_SUPPORTED;
#endif
        } else {
            libusb_device** list = nullptr;
            const ssize_t n = libusb_get_device_list(ctx, &list);
            if (n < 0) return (int)n;
            int last = LIBUSB_ERROR_NO_DEVICE;
            uint32_t at = 0;
            for (ssize_t i = 0; i < n; i++) {
                libusb_device_descriptor d{};
                if (libusb_get_device_descriptor(list[i], &d) != 0 || !isRtl2832(d)) continue;
                const uint32_t mine = at++;
                if (serial.empty() ? mine != index : h != nullptr && mine != index) continue;
                libusb_device_handle* t = nullptr;
                if (const int r = libusb_open(list[i], &t); r != 0) { last = r; continue; }
                std::string s = text(t, d.iSerialNumber);
                while (!s.empty() && s.back() == ' ') s.pop_back();
                if (!serial.empty() && s != serial) { libusb_close(t); continue; }
                if (h) libusb_close(h);
                h = t; desc = d;
            }
            libusb_free_device_list(list, 1);
            if (!h) return last;
            if (libusb_kernel_driver_active(h, 0) == 1) libusb_detach_kernel_driver(h, 0);   // Linux: the system's own TV driver has it
        }
        const int r = libusb_claim_interface(h, 0);
        claimed = r == 0;
        return r;
    }
    int controlIn(uint8_t t, uint8_t r, uint16_t v, uint16_t i, uint8_t* d, uint16_t n, uint32_t ms) override { return libusb_control_transfer(h, t, r, v, i, d, n, ms ? ms : kControlMs); }
    int controlOut(uint8_t t, uint8_t r, uint16_t v, uint16_t i, const uint8_t* d, uint16_t n, uint32_t ms) override {
        return libusb_control_transfer(h, t, r, v, i, const_cast<uint8_t*>(d), n, ms ? ms : kControlMs);
    }
    int bulkRead(uint8_t ep, uint8_t* d, int n, uint32_t ms) override { int got = 0; const int r = libusb_bulk_transfer(h, ep, d, n, &got, ms); return r != 0 && got == 0 ? r : got; }
    int stringDescriptor(int which, uint8_t* out, int cap) override {
        const std::string s = text(h, which == 0 ? desc.iManufacturer : which == 1 ? desc.iProduct : desc.iSerialNumber);
        const int n = std::min((int)s.size(), cap - 1);
        memcpy(out, s.data(), (size_t)n); out[n] = 0;
        return n;
    }
    int resetDevice() override { return libusb_reset_device(h); }
    void delayMs(uint32_t ms) override { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
};

uint32_t channelHz(const TuneSettings& s) {
    const double mhz = s.channelBwMhz > 0 ? s.channelBwMhz : s.bandwidthMhz;
    return (uint32_t)std::lround((mhz >= 5 && mhz <= 8 ? mhz : 8) * 1e6);
}

class RtlTvSource final : public IqSource {
public:
    RtlTvSource(uint32_t index, std::string serial) : index_(index), serial_(std::move(serial)) {}
    ~RtlTvSource() override { stop(); }

    bool start(const TuneSettings& s, IqRing&, std::string& err) override {
        stop();
        { std::lock_guard<std::mutex> lk(mu_); want_ = s; st_ = TvChipStatus(); }
        rate_ = s.sampleRate;
        if (!open(err)) { close(); return false; }
        run_ = true;
        th_ = namedThread("onair-rtl-tv", [this] { loop(); });
        return true;
    }
    void stop() override {
        run_ = false;
        if (th_.joinable()) th_.join();
        close();
    }
    bool retune(const TuneSettings& s, std::string&) override {   // done by the stream thread, so nothing here waits for the USB
        std::lock_guard<std::mutex> lk(mu_);
        const bool moved = std::fabs(s.centerHz - want_.centerHz) > 0.5 || channelHz(s) != channelHz(want_) || radioPpm(s) != radioPpm(want_);
        want_ = s;
        if (moved) { st_.locked = false; st_.stage = 0; retune_ = true; }
        return true;
    }
    double sampleRate() const override { return rate_; }
    bool realtimeHardware() const override { return true; }
    std::string statusNote() const override {
        std::lock_guard<std::mutex> lk(mu_);
        return st_.present ? std::string() : std::string("the stick is not answering (unplugged?): waiting for it to come back");
    }
    bool sendsPackets() const override { return true; }
    void setPacketSink(std::function<void(const uint8_t*, size_t, double)> f) override { sink_ = std::move(f); }
    bool tvChip(TvChipStatus& out) const override { std::lock_guard<std::mutex> lk(mu_); out = st_; return true; }

private:
    bool open(std::string& err) {
        link_ = std::make_unique<Link>();
        if (const int r = link_->open(index_, serial_); r != 0) {
            err = "RTL-SDR: cannot open the radio: " + usbErrorText(r);
            return false;
        }
        int e = 0;
        rtl_ = rs::RtlSdrRs::open(*link_, &e);
        if (!rtl_) { err = "RTL-SDR: the stick did not start (error " + std::to_string(e) + ")"; return false; }
        TuneSettings s;
        { std::lock_guard<std::mutex> lk(mu_); s = want_; retune_ = false; }
        rtl_->setFreqCorrection((int)std::lround(radioPpm(s)));
        if (s.biasTee) rtl_->setBiasTee(true);
        bias_ = s.biasTee;
        const int r = rtl_->tvStart((uint32_t)std::llround(s.centerHz), channelHz(s));
        if (r != 0) {
            if (r == -95) { std::lock_guard<std::mutex> lk(mu_); st_.unsupported = true; }
            err = r == -95 ? "this stick's tuner is not one the built-in TV receiver can be used with" : "the stick's TV receiver did not start (error " + std::to_string(r) + ")";
            return false;
        }
        std::lock_guard<std::mutex> lk(mu_);
        st_.present = true; st_.locked = false; st_.stage = 0;
        return true;
    }
    void close() {
        if (rtl_ && bias_) rtl_->setBiasTee(false);   // antenna power never stays on after OnAir lets go of the radio
        bias_ = false;
        rtl_.reset();    // leaves the TV mode: the stick is an ordinary radio again
        link_.reset();
    }

    static void LIBUSB_CALL onTransfer(libusb_transfer* t) {
        auto* self = static_cast<RtlTvSource*>(t->user_data);
        if (t->status == LIBUSB_TRANSFER_COMPLETED || t->status == LIBUSB_TRANSFER_TIMED_OUT) {
            if (t->actual_length > 0 && !self->draining_) self->align_.feed(t->buffer, (size_t)t->actual_length);
        } else if (t->status != LIBUSB_TRANSFER_CANCELLED) self->lost_ = true;
        if (!self->draining_ && !self->lost_ && libusb_submit_transfer(t) == 0) return;
        if (!self->draining_) self->lost_ = true;
        self->inflight_--;
    }

    // One life of the stream: until stop(), or until the stick is gone. false: it is gone.
    bool stream() {
        std::vector<libusb_transfer*> xf;
        std::vector<uint8_t> buf((size_t)kTransfers * kTransferBytes);
        lost_ = false; draining_ = false; inflight_ = 0;
        align_.reset();
        skip_ = true;
        for (int i = 0; i < kTransfers; i++) {
            libusb_transfer* t = libusb_alloc_transfer(0);
            if (!t) break;
            libusb_fill_bulk_transfer(t, link_->h, kEndpoint, buf.data() + (size_t)i * kTransferBytes, kTransferBytes, &RtlTvSource::onTransfer, this, 0);
            if (libusb_submit_transfer(t) != 0) { libusb_free_transfer(t); break; }
            inflight_++;
            xf.push_back(t);
        }
        if (xf.empty()) return false;
        auto nextPoll = Clock::now();
        auto lastLock = Clock::now();
        while (run_ && !lost_) {
            timeval tv{0, 50000};
            libusb_handle_events_timeout_completed(link_->ctx, &tv, nullptr);
            deliver();
            const auto now = Clock::now();
            bool move = false;
            TuneSettings s;
            { std::lock_guard<std::mutex> lk(mu_); s = want_; move = retune_; retune_ = false; }
            if (s.biasTee != bias_ && rtl_->setBiasTee(s.biasTee) == 0) bias_ = s.biasTee;
            // a receiver that lost the signal and does not find it again within 5 s is started over on the same channel
            if (move || now - lastLock > std::chrono::seconds(5)) {
                skip_ = true;
                if (move) rtl_->setFreqCorrection((int)std::lround(radioPpm(s)));
                if (rtl_->tvTune((uint32_t)std::llround(s.centerHz), channelHz(s)) != 0 && !move) lost_ = true;
                lastLock = Clock::now();
                nextPoll = lastLock + std::chrono::milliseconds(50);
            }
            if (now >= nextPoll) {
                const bool locked = poll(s);
                if (locked) lastLock = now;
                nextPoll = now + std::chrono::milliseconds(locked ? 500 : 100);
            }
        }
        draining_ = true;
        for (auto* t : xf) libusb_cancel_transfer(t);
        const auto until = Clock::now() + std::chrono::seconds(2);
        while (inflight_ > 0 && Clock::now() < until) { timeval tv{0, 20000}; libusb_handle_events_timeout_completed(link_->ctx, &tv, nullptr); }
        if (inflight_ > 0) {   // a transfer the system never gave back: its memory and the handle must outlive it, so they are kept
            DIAG(647215, "The RTL-SDR did not give %d USB transfers back within 2 seconds, so their memory is kept until OnAir SDR ends.", inflight_);
            new std::vector<uint8_t>(std::move(buf));
            for (auto* t : xf) t->callback = [](libusb_transfer*) {};
            rtl_.reset();
            (void)link_.release();
            return false;
        }
        for (auto* t : xf) libusb_free_transfer(t);
        return !lost_;
    }

    bool poll(const TuneSettings& s) {
        onair_usb_tv_status c{};
        const int r = rtl_->tvStatus(c);
        std::lock_guard<std::mutex> lk(mu_);
        if (r != 0) { st_.locked = false; return false; }
        st_.locked = c.locked != 0; st_.stage = c.stage;
        if (st_.locked) {
            st_.constellation = c.constellation; st_.hierarchy = c.hierarchy; st_.codeRate = c.code_rate; st_.guard = c.guard; st_.fft = c.fft;
            st_.bitRate = tvBitRate(channelHz(s), c.constellation, c.code_rate, c.guard);
            if (skip_) { align_.reset(); skip_ = false; }
        }
        return st_.locked;
    }
    // the packets the transfers brought, handed on outside the USB callback
    void deliver() {
        const std::vector<uint8_t>& p = align_.packets();
        const size_t n = p.size() / 188;
        if (!n) return;
        if (!skip_) {   // (after a retune: what is still on its way from the old channel is thrown away)
            size_t bad = 0;
            for (size_t i = 0; i < n; i++) bad += (p[i * 188 + 1] & 0x80) != 0;
            double rate;
            { std::lock_guard<std::mutex> lk(mu_); st_.packets += n; st_.badPackets += bad; rate = st_.bitRate; }
            if (sink_) sink_(p.data(), n, rate > 0 ? n * 1504.0 / rate : 0.0);
        }
        align_.clearPackets();
    }

    void loop() {
        setThreadPriority(ThreadPriority::Realtime);
        while (run_) {
            if (rtl_ && stream()) break;
            if (!run_) break;
            { std::lock_guard<std::mutex> lk(mu_); st_.present = false; st_.locked = false; }
            close();
            for (int i = 0; i < 10 && run_; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
            std::string e;
            if (run_ && !open(e)) close();
        }
    }

    const uint32_t index_;
    const std::string serial_;
    std::unique_ptr<Link> link_;
    std::unique_ptr<rs::RtlSdrRs> rtl_;
    std::function<void(const uint8_t*, size_t, double)> sink_;
    TsAligner align_;
    std::thread th_;
    std::atomic<bool> run_{false};
    bool lost_ = false, draining_ = false, skip_ = true, bias_ = false;   // stream thread only
    int inflight_ = 0;
    double rate_ = 0;
    mutable std::mutex mu_;
    TuneSettings want_;        // mu_
    bool retune_ = false;      // mu_
    TvChipStatus st_;          // mu_
};

} // namespace

std::unique_ptr<IqSource> makeRtlTv(const DeviceInfo& d) {
    return std::make_unique<RtlTvSource>((uint32_t)strtoul(d.nativeArgs.c_str(), nullptr, 10), d.serial);
}

} // namespace native
} // namespace dect2
#endif
