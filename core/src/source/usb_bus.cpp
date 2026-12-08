// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "usb_bus.h"

#if defined(__ANDROID__) || defined(DECT2_IOS)

namespace dect2 {
UsbFdSys& usbBusSys() { static struct None : UsbFdSys {
        int control(int, uint8_t, uint8_t, uint16_t, uint16_t, void*, uint16_t, uint32_t) override { return -ENODEV; }
        int bulk(int, uint8_t, void*, int, uint32_t) override { return -ENODEV; }
        int claim(int, unsigned) override { return -ENODEV; }
        int release(int, unsigned) override { return 0; }
        int reset(int) override { return -ENODEV; }
        int clearHalt(int, uint8_t) override { return -ENODEV; }
        int detachKernel(int, unsigned) override { return 0; }
    } s; return s; }
std::vector<UsbFdRadio> usbBusList() { return {}; }
int usbBusOpen(size_t, UsbFdRadio&) { return kUsbNoDevice; }
void usbBusClose(int) {}
} // namespace dect2

#else

#include <libusb.h>
#include <algorithm>
#include <chrono>
#include <deque>
#include <map>
#include <memory>
#include <mutex>

namespace dect2 {
namespace {

int errnoOf(int libusbCode) {
    switch (libusbCode) {
    case LIBUSB_ERROR_INVALID_PARAM: return EINVAL;
    case LIBUSB_ERROR_ACCESS: return EACCES;
    case LIBUSB_ERROR_NO_DEVICE: case LIBUSB_ERROR_NOT_FOUND: return ENODEV;
    case LIBUSB_ERROR_BUSY: return EBUSY;
    case LIBUSB_ERROR_TIMEOUT: return ETIMEDOUT;
    case LIBUSB_ERROR_OVERFLOW: return EOVERFLOW;
    case LIBUSB_ERROR_PIPE: return EPIPE;
    default: return EIO;
    }
}

struct Open {
    libusb_context* ctx = nullptr;
    libusb_device_handle* h = nullptr;
};

// Contexts are reused and never destroyed: libusb_exit soon after libusb_init can hang on macOS. Each open dongle has its own, so the event
// handling of one stream never waits on another's.
std::mutex gMu;
std::vector<libusb_context*> gSpare;
std::map<int, Open> gOpen;
int gNextId = 1;

libusb_context* takeContext() {
    {
        std::lock_guard<std::mutex> lk(gMu);
        if (!gSpare.empty()) { libusb_context* c = gSpare.back(); gSpare.pop_back(); return c; }
    }
    libusb_context* c = nullptr;
    return libusb_init(&c) == 0 ? c : nullptr;
}
void giveContext(libusb_context* c) {
    std::lock_guard<std::mutex> lk(gMu);
    gSpare.push_back(c);
}
Open find(int id) {
    std::lock_guard<std::mutex> lk(gMu);
    const auto it = gOpen.find(id);
    return it == gOpen.end() ? Open{} : it->second;
}

// Calls f(device, descriptor) for every RTL2832U dongle in bus order until it returns false
template <class F> void forEachDongle(libusb_context* ctx, F f) {
    libusb_device** list = nullptr;
    const auto n = libusb_get_device_list(ctx, &list);
    for (long i = 0; i < (long)n; i++) {
        libusb_device_descriptor dd{};
        if (libusb_get_device_descriptor(list[i], &dd) != 0 || usbFdKindForId(dd.idVendor, dd.idProduct) != "rtlsdr") continue;
        if (!f(list[i], dd)) break;
    }
    if (list) libusb_free_device_list(list, 1);
}

void readStrings(libusb_device_handle* h, const libusb_device_descriptor& dd, UsbFdRadio& r) {
    auto get = [&](uint8_t index) {
        unsigned char b[256] = {0};
        const int n = index ? libusb_get_string_descriptor_ascii(h, index, b, sizeof b) : 0;
        return n > 0 ? std::string(reinterpret_cast<char*>(b), (size_t)n) : std::string();
    };
    r.manufacturer = get(dd.iManufacturer);
    r.product = get(dd.iProduct);
    r.serial = get(dd.iSerialNumber);
    r.name = "usb";
}

UsbFdRadio radioOf(const libusb_device_descriptor& dd) {
    UsbFdRadio r;
    r.kind = "rtlsdr";
    r.vid = dd.idVendor;
    r.pid = dd.idProduct;
    return r;
}

// A queue of bulk reads. Completions arrive on whichever thread handles the context's events (the reader, or one making a control transfer).
struct Stream {
    struct Xfer {
        Stream* owner = nullptr;
        libusb_transfer* t = nullptr;
        std::vector<uint8_t> buf;
        bool inFlight = false;
    };
    libusb_context* ctx = nullptr;
    std::mutex mu;
    std::vector<std::unique_ptr<Xfer>> all;
    std::deque<Xfer*> done;
    int inFlight = 0;
    int completed = 0;   // libusb's "something arrived" flag

    static void LIBUSB_CALL arrived(libusb_transfer* t) {
        auto* x = static_cast<Xfer*>(t->user_data);
        std::lock_guard<std::mutex> lk(x->owner->mu);
        x->inFlight = false;
        x->owner->inFlight--;
        x->owner->done.push_back(x);
        x->owner->completed = 1;
    }
    int submit(Xfer* x) {
        std::lock_guard<std::mutex> lk(mu);
        x->inFlight = true;
        inFlight++;
        const int r = libusb_submit_transfer(x->t);
        if (r != 0) { x->inFlight = false; inFlight--; }
        return r;
    }
    void handleEvents(int ms) {
        timeval tv{ms / 1000, (ms % 1000) * 1000};
        libusb_handle_events_timeout_completed(ctx, &tv, &completed);
    }
};

struct BusSys final : UsbFdSys {
    int control(int id, uint8_t type, uint8_t req, uint16_t val, uint16_t idx, void* data, uint16_t len, uint32_t ms) override {
        const Open o = find(id);
        if (!o.h) return -ENODEV;
        const int r = libusb_control_transfer(o.h, type, req, val, idx, static_cast<unsigned char*>(data), len, ms);
        return r < 0 ? -errnoOf(r) : r;
    }
    int bulk(int id, uint8_t ep, void* data, int len, uint32_t ms) override {
        const Open o = find(id);
        if (!o.h) return -ENODEV;
        int got = 0;
        const int r = libusb_bulk_transfer(o.h, ep, static_cast<unsigned char*>(data), len, &got, ms);
        return r < 0 && !(r == LIBUSB_ERROR_TIMEOUT && got > 0) ? -errnoOf(r) : got;
    }
    int claim(int id, unsigned iface) override {
        const Open o = find(id);
        if (!o.h) return -ENODEV;
        const int r = libusb_claim_interface(o.h, (int)iface);
        return r < 0 ? -errnoOf(r) : 0;
    }
    int release(int id, unsigned iface) override {
        const Open o = find(id);
        if (o.h) libusb_release_interface(o.h, (int)iface);
        return 0;
    }
    int reset(int id) override {
        const Open o = find(id);
        if (!o.h) return -ENODEV;
        const int r = libusb_reset_device(o.h);
        return r < 0 ? -errnoOf(r) : 0;
    }
    int clearHalt(int id, uint8_t ep) override {
        const Open o = find(id);
        if (!o.h) return -ENODEV;
        const int r = libusb_clear_halt(o.h, ep);
        return r < 0 ? -errnoOf(r) : 0;
    }
    int detachKernel(int id, unsigned iface) override {   // Linux: the DVB-T TV driver holds a dongle that is not blacklisted
        const Open o = find(id);
        if (o.h && libusb_kernel_driver_active(o.h, (int)iface) == 1) libusb_detach_kernel_driver(o.h, (int)iface);
        return 0;
    }
    int maxBulk() const override { return 1 << 20; }
    void streamShape(uint32_t blockBytes, int& count, int& bytes) const override {
        count = 15;
        bytes = blockBytes ? (int)blockBytes : 262144;
    }
    int streamStart(int id, uint8_t ep, int count, int bytes, void** out) override {
        const Open o = find(id);
        if (!o.h) return -ENODEV;
        auto s = std::make_unique<Stream>();
        s->ctx = o.ctx;
        int rc = 0;
        for (int i = 0; i < count; i++) {
            auto x = std::make_unique<Stream::Xfer>();
            x->owner = s.get();
            x->buf.resize((size_t)bytes);
            x->t = libusb_alloc_transfer(0);
            if (!x->t) { rc = LIBUSB_ERROR_NO_MEM; break; }
            libusb_fill_bulk_transfer(x->t, o.h, ep, x->buf.data(), bytes, &Stream::arrived, x.get(), 0);
            Stream::Xfer* raw = x.get();
            s->all.push_back(std::move(x));
            if ((rc = s->submit(raw)) != 0) break;
        }
        if (s->inFlight == 0) {   // nothing could be queued
            streamStop(s.release());
            return rc ? -errnoOf(rc) : -EIO;
        }
        *out = s.release();
        return 0;
    }
    int streamRead(void* p, uint8_t** data, int* n, uint32_t timeoutMs) override {
        auto* s = static_cast<Stream*>(p);
        const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        Stream::Xfer* x = nullptr;
        for (;;) {
            {
                std::lock_guard<std::mutex> lk(s->mu);
                if (!s->done.empty()) { x = s->done.front(); s->done.pop_front(); break; }
                s->completed = 0;
            }
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(until - std::chrono::steady_clock::now()).count();
            if (left <= 0) return -ETIMEDOUT;
            s->handleEvents((int)std::min<long long>(left, 100));
        }
        if (x->t->status == LIBUSB_TRANSFER_COMPLETED) {
            *data = x->buf.data();
            *n = x->t->actual_length;
            return 0;
        }
        const int status = x->t->status;
        if (status == LIBUSB_TRANSFER_NO_DEVICE) return -ENODEV;
        if (const int r = s->submit(x); r != 0) return -errnoOf(r);
        return status == LIBUSB_TRANSFER_STALL ? -EPIPE : status == LIBUSB_TRANSFER_OVERFLOW ? -EOVERFLOW : -EIO;
    }
    int streamRecycle(void* p, uint8_t* data) override {
        auto* s = static_cast<Stream*>(p);
        for (auto& x : s->all)
            if (x->buf.data() == data) { const int r = s->submit(x.get()); return r < 0 ? -errnoOf(r) : 0; }
        return -EINVAL;
    }
    void streamStop(void* p) override {
        auto* s = static_cast<Stream*>(p);
        {
            std::lock_guard<std::mutex> lk(s->mu);
            for (auto& x : s->all) if (x->inFlight) libusb_cancel_transfer(x->t);
        }
        // WebUSB cannot cancel a waiting transfer: it comes back with the next samples, so this waits for it
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        for (;;) {
            {
                std::lock_guard<std::mutex> lk(s->mu);
                if (s->inFlight == 0) break;
                s->completed = 0;
            }
            if (std::chrono::steady_clock::now() >= until) return;   // still owned by libusb: left allocated rather than freed under it
            s->handleEvents(50);
        }
        for (auto& x : s->all) libusb_free_transfer(x->t);
        delete s;
    }
};

} // namespace

UsbFdSys& usbBusSys() {
    static BusSys s;
    return s;
}

std::vector<UsbFdRadio> usbBusList() {
    std::vector<UsbFdRadio> out;
    libusb_context* ctx = takeContext();
    if (!ctx) return out;
    forEachDongle(ctx, [&](libusb_device* dev, const libusb_device_descriptor& dd) {
        UsbFdRadio r = radioOf(dd);
        libusb_device_handle* h = nullptr;
        if (libusb_open(dev, &h) == 0 && h) {
            readStrings(h, dd, r);
            libusb_close(h);
        }
        out.push_back(std::move(r));
        return true;
    });
    giveContext(ctx);
    return out;
}

int usbBusOpen(size_t index, UsbFdRadio& out) {
    libusb_context* ctx = takeContext();
    if (!ctx) return kUsbOther;
    int rc = kUsbNoDevice;
    libusb_device_handle* h = nullptr;
    size_t at = 0;
    forEachDongle(ctx, [&](libusb_device* dev, const libusb_device_descriptor& dd) {
        if (at++ != index) return true;
        out = radioOf(dd);
        rc = libusb_open(dev, &h);   // (LIBUSB_ERROR_NOT_SUPPORTED on Windows: no WinUSB driver installed)
        if (rc == 0) readStrings(h, dd, out);
        return false;
    });
    if (rc != 0 || !h) {
        giveContext(ctx);
        return rc != 0 ? rc : kUsbIo;
    }
    std::lock_guard<std::mutex> lk(gMu);
    out.fd = gNextId++;
    gOpen[out.fd] = {ctx, h};
    return 0;
}

void usbBusClose(int id) {
    Open o;
    {
        std::lock_guard<std::mutex> lk(gMu);
        const auto it = gOpen.find(id);
        if (it == gOpen.end()) return;
        o = it->second;
        gOpen.erase(it);
    }
    libusb_close(o.h);
    giveContext(o.ctx);
}

} // namespace dect2

#endif
