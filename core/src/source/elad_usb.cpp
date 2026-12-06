// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ELAD FDM-DUO receive over its own USB interface (issue #251): libusb vendor requests for the open sequence and the tuning word, bulk
// endpoint 0x86 for 192 kHz of 32-bit I/Q. Desktop only (bus scan); the wire facts are in dect2/source/elad.h. Facts from ELAD's gr-elad
// (GPL-3.0-or-later, THIRD_PARTY.md). UNTESTED ON HARDWARE by OnAir: the list says so until a user confirms it. The radio's CAT port and sound
// card (DEVICES.md) still work as before.
#include "dect2/source/elad.h"
#include "dect2/source/usb_fd.h"
#include "dect2/source/source.h"
#include "dect2/common/diag.h"
#include "dect2/common/platform.h"
#include "dect2/common/thread_name.h"
#include "native_common.h"
#include <libusb.h>
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <mutex>
#include <thread>
#include <vector>

namespace dect2 {
namespace native {

namespace {

constexpr int kCtrlTimeoutMs = 1000;
constexpr int kTransfers = 16;

std::mutex gCtxMu;
libusb_context* gCtx = nullptr;   // made once, never closed (libusb_exit soon after init can hang on macOS)
libusb_context* acquireContext() {
    std::lock_guard<std::mutex> lk(gCtxMu);
    if (!gCtx && libusb_init(&gCtx) != 0) gCtx = nullptr;
    return gCtx;
}

class EladSource : public IqSource {
public:
    explicit EladSource(std::string where) : where_(std::move(where)) {}
    ~EladSource() override { stop(); }

    bool start(const TuneSettings& s, IqRing& ring, std::string& err) override {
        stop();
        ctx_ = acquireContext();
        if (!ctx_) { err = DIAG_TEXT(251001, "The USB library did not start for the ELAD radio, so it cannot be opened."); return false; }
        if (!open(err)) return false;
        ring_ = &ring;
        readCalibration();
        unpack_.setScale(elad::sampleScale(globalDb_));
        unpack_.reset();
        // the order matters: stop, initialise the FIFO, tune, then start (gr-elad)
        gateway(elad::kSubFifoRun, 0);
        gateway(elad::kSubFifoInit, 0);
        if (!tune(s, err)) { finish(); return false; }
        uint8_t ack[1] = {0};
        const int r = libusb_control_transfer(h_, elad::kReqTypeIn, elad::kReqGateway, 1, elad::gatewayIndex(elad::kSubFifoRun), ack, 1, kCtrlTimeoutMs);
        if (r < 1 || !elad::fifoStartAcked(ack, r)) {
            err = DIAG_TEXT(251002, "The ELAD radio did not acknowledge the start of the sample stream (%s): unplug it, plug it in again and retry.", r < 0 ? usbErrorText(r).c_str() : "no answer");
            finish();
            return false;
        }
        if (!startStream(err)) { finish(); return false; }
        return true;
    }
    void stop() override { if (h_ || events_.joinable()) finish(); }
    bool retune(const TuneSettings& s, std::string& err) override { return h_ ? tune(s, err) : false; }
    double sampleRate() const override { return elad::kRateHz; }
    bool realtimeHardware() const override { return true; }

private:
    int gateway(uint8_t sub, uint16_t value) {
        uint8_t b[1];
        return libusb_control_transfer(h_, elad::kReqTypeIn, elad::kReqGateway, value, elad::gatewayIndex(sub), b, 1, kCtrlTimeoutMs);
    }
    bool tune(const TuneSettings& s, std::string& err) {
        const double hz = std::max(ppmCorrectedHz(s.centerHz, radioPpm(s)), 0.0);
        const elad::TuneRequest t = elad::tuneRequest(elad::tuningWord(hz, elad::kClockHz + clockCorrectionHz_));
        uint8_t d[2] = {t.data[0], t.data[1]};
        const int r = libusb_control_transfer(h_, elad::kReqTypeOut, elad::kReqGateway, t.value, t.index, d, 2, kCtrlTimeoutMs);
        if (r < 0) { err = DIAG_TEXT(251003, "The ELAD radio refused the tuning word (%s).", usbErrorText(r).c_str()); return false; }
        return true;
    }
    void readCalibration() {
        uint8_t b[4];
        int32_t c = 0; float g = 0;
        if (libusb_control_transfer(h_, elad::kReqTypeIn, elad::kReqEeprom, elad::kEepromRateCorrection.addr, elad::kEepromIndex, b, 4, kCtrlTimeoutMs) == 4 && elad::eepromI32(b, 4, c)) clockCorrectionHz_ = c;
        if (libusb_control_transfer(h_, elad::kReqTypeIn, elad::kReqEeprom, elad::kEepromGlobalDb.addr, elad::kEepromIndex, b, 4, kCtrlTimeoutMs) == 4 && elad::eepromF32(b, 4, g)) globalDb_ = g;
    }
    bool open(std::string& err) {
        libusb_device** list = nullptr;
        const ssize_t n = libusb_get_device_list(ctx_, &list);
        if (n < 0) { err = std::string("device list: ") + libusb_error_name((int)n); return false; }
        libusb_device* pick = nullptr;
        for (ssize_t i = 0; i < n && !pick; i++) {
            libusb_device_descriptor d{};
            if (libusb_get_device_descriptor(list[i], &d) != 0 || !elad::isDuo(d.idVendor, d.idProduct)) continue;
            char key[32];
            std::snprintf(key, sizeof key, "usb:%u-%u", (unsigned)libusb_get_bus_number(list[i]), (unsigned)libusb_get_device_address(list[i]));
            if (where_ == key) pick = list[i];
        }
        for (ssize_t i = 0; i < n && !pick; i++) {   // replugged: the first FDM-DUO
            libusb_device_descriptor d{};
            if (libusb_get_device_descriptor(list[i], &d) == 0 && elad::isDuo(d.idVendor, d.idProduct)) pick = list[i];
        }
        bool ok = false;
        if (!pick) err = DIAG_TEXT(251004, "No ELAD FDM-DUO was found on USB, so nothing was opened.");
        else {
            const int r = libusb_open(pick, &h_);
            if (r != 0) {
                h_ = nullptr;
                err = kOnWindows ? DIAG_TEXT(251005, "Windows did not let OnAir SDR open the ELAD radio (%s): install the WinUSB driver for its I/Q interface with Zadig.", libusb_error_name(r))
                                 : "ELAD: open: " + usbErrorText(r);
            } else {
                int cfg = 0;
                if (libusb_get_configuration(h_, &cfg) == 0 && cfg != 1) libusb_set_configuration(h_, 1);   // best effort
#ifdef __linux__
                if (libusb_kernel_driver_active(h_, 0) == 1) libusb_detach_kernel_driver(h_, 0);
#endif
                const int c = libusb_claim_interface(h_, 0);
                if (c != 0) {
                    err = DIAG_TEXT(251006, "The ELAD radio is in use by another program (%s): close the ELAD software or SDR program that has it.", usbErrorText(c).c_str());
                    libusb_close(h_); h_ = nullptr;
                } else ok = true;
            }
        }
        libusb_free_device_list(list, 1);
        return ok;
    }
    bool startStream(std::string& err) {
        stopping_ = false; inflight_ = 0; gone_ = false;
        xfers_.assign(kTransfers, nullptr);
        bufs_.assign(kTransfers, std::vector<uint8_t>(elad::kTransferBytes));
        for (int i = 0; i < kTransfers; i++) {
            xfers_[i] = libusb_alloc_transfer(0);
            if (!xfers_[i]) { err = "ELAD: out of memory for the USB transfers"; stopStream(); return false; }
            libusb_fill_bulk_transfer(xfers_[i], h_, elad::kBulkEp, bufs_[i].data(), (int)elad::kTransferBytes, &EladSource::onTransfer, this, 0);
            const int r = libusb_submit_transfer(xfers_[i]);
            if (r != 0) { err = "ELAD: submit transfer: " + usbErrorText(r); stopStream(); return false; }
            inflight_++;
        }
        events_ = dect2::namedThread("onair-elad-evt", [this] {
            timeval tv{0, 100000};
            while (!stopping_ && !gone_ && inflight_ > 0) libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
        });
        return true;
    }
    static void LIBUSB_CALL onTransfer(libusb_transfer* t) {
        auto* self = static_cast<EladSource*>(t->user_data);
        if (!self) return;
        if (t->status == LIBUSB_TRANSFER_COMPLETED && !self->stopping_ && t->actual_length > 0) {
            self->tmp_.clear();
            self->unpack_.feed(t->buffer, (size_t)t->actual_length, self->tmp_);
            if (!self->tmp_.empty()) self->ring_->write(self->tmp_.data(), self->tmp_.size());
        }
        if (t->status == LIBUSB_TRANSFER_NO_DEVICE) self->gone_ = true;
        if (self->stopping_ || self->gone_ || t->status == LIBUSB_TRANSFER_CANCELLED) { self->inflight_--; return; }
        if (libusb_submit_transfer(t) != 0) { self->inflight_--; self->gone_ = true; }
    }
    static void LIBUSB_CALL onLostTransfer(libusb_transfer*) {}
    void stopStream() {
        stopping_ = true;
        for (auto* t : xfers_) if (t) libusb_cancel_transfer(t);
        if (events_.joinable()) events_.join();
        timeval tv{0, 50000};
        for (int i = 0; i < 100 && inflight_ > 0 && ctx_; i++) libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
        if (inflight_ > 0) {   // never free a transfer the system still holds: keep it, make its callback harmless
            static std::mutex lostMu;
            static std::vector<std::vector<uint8_t>> lostBufs;
            std::lock_guard<std::mutex> lk(lostMu);
            for (auto*& t : xfers_) if (t) { t->callback = &EladSource::onLostTransfer; t->user_data = nullptr; t = nullptr; }
            for (auto& b : bufs_) lostBufs.push_back(std::move(b));
            inflight_ = 0;
        }
        for (auto*& t : xfers_) if (t) { libusb_free_transfer(t); t = nullptr; }
        xfers_.clear(); bufs_.clear();
    }
    void finish() {
        stopStream();
        if (h_) {
            gateway(elad::kSubFifoRun, 0);   // do not leave the radio pushing samples at nobody
            libusb_release_interface(h_, 0);
            libusb_close(h_);
            h_ = nullptr;
        }
        ctx_ = nullptr;
    }

    std::string where_;
    libusb_context* ctx_ = nullptr;
    libusb_device_handle* h_ = nullptr;
    IqRing* ring_ = nullptr;
    elad::Unpacker unpack_;
    std::vector<cf32> tmp_;
    int32_t clockCorrectionHz_ = 0;
    float globalDb_ = 0;
    std::vector<libusb_transfer*> xfers_;
    std::vector<std::vector<uint8_t>> bufs_;
    std::thread events_;
    std::atomic<bool> stopping_{false}, gone_{false};
    std::atomic<int> inflight_{0};
};

} // namespace

void listElad(std::vector<DeviceInfo>& out) {
    if (usbFdPlatform()) return;   // desktop only
    libusb_context* ctx = acquireContext();
    if (!ctx) return;
    libusb_device** list = nullptr;
    const ssize_t n = libusb_get_device_list(ctx, &list);
    for (ssize_t i = 0; i < n; i++) {
        libusb_device_descriptor d{};
        if (libusb_get_device_descriptor(list[i], &d) != 0 || !elad::isDuo(d.idVendor, d.idProduct)) continue;
        char key[32];
        std::snprintf(key, sizeof key, "usb:%u-%u", (unsigned)libusb_get_bus_number(list[i]), (unsigned)libusb_get_device_address(list[i]));
        DeviceInfo di;
        di.kind = DeviceInfo::Native;
        di.board = "elad";
        di.nativeArgs = key;
        di.name = "ELAD FDM-DUO (untested on hardware)";
        di.minRateHz = di.maxRateHz = elad::kRateHz;
        di.rateRanges = {{elad::kRateHz, elad::kRateHz}};
        di.gainMinDb = di.gainMaxDb = 0;
        di.gainNote = "no gain control: the radio's receiver has a fixed gain (use its own attenuator and filters)";
        di.minFreqHz = elad::kMinFreqHz; di.maxFreqHz = elad::kMaxFreqHz;
        di.settings = {ppmSetting(0.1)};
        out.push_back(di);
    }
    if (n >= 0) libusb_free_device_list(list, 1);
}

std::unique_ptr<IqSource> makeElad(const DeviceInfo& d) { return std::make_unique<EladSource>(d.nativeArgs); }

} // namespace native
} // namespace dect2
