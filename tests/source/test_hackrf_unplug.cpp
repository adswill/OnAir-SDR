// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The HackRF driver against a pretend libusb (defined here, so the linker takes it before the real library): a normal stop gives everything
// back; after an unplug the transfers, the device and the context stay, because the system still reports to them; a gain step sends the gain only.
#include "dect2/source/source.h"
#include <libusb.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

namespace dect2 { std::unique_ptr<IqSource> makeUsbHackrfSource(const std::string& serial); }

struct libusb_context { int n = 0; };
struct libusb_device { int n = 0; };
struct libusb_device_handle { int n = 0; };

namespace {
std::mutex mu;
libusb_device gDev;
libusb_context gCtx;
libusb_device_handle gHandle;
int exits = 0, closes = 0;
std::atomic<bool> unplugged{false};
std::set<libusb_transfer*> flying, cancelled, freed, all;
std::vector<int> requests;
int fails = 0;
}
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL: "); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

extern "C" {
int LIBUSB_CALL libusb_init(libusb_context** c) { *c = &gCtx; return 0; }
void LIBUSB_CALL libusb_exit(libusb_context*) { exits++; }
ssize_t LIBUSB_CALL libusb_get_device_list(libusb_context*, libusb_device*** l) { static libusb_device* d[2] = {&gDev, nullptr}; *l = d; return 1; }
void LIBUSB_CALL libusb_free_device_list(libusb_device**, int) {}
int LIBUSB_CALL libusb_get_device_descriptor(libusb_device*, libusb_device_descriptor* d) { std::memset(d, 0, sizeof *d); d->idVendor = 0x1d50; d->idProduct = 0x6089; return 0; }
int LIBUSB_CALL libusb_open(libusb_device*, libusb_device_handle** h) { *h = &gHandle; return 0; }
void LIBUSB_CALL libusb_close(libusb_device_handle*) { closes++; }
int LIBUSB_CALL libusb_claim_interface(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_release_interface(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_kernel_driver_active(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_detach_kernel_driver(libusb_device_handle*, int) { return 0; }
int LIBUSB_CALL libusb_get_string_descriptor_ascii(libusb_device_handle*, uint8_t, unsigned char*, int) { return 0; }
const char* LIBUSB_CALL libusb_error_name(int) { return "LIBUSB_ERROR_NO_DEVICE"; }
int LIBUSB_CALL libusb_set_option(libusb_context*, enum libusb_option, ...) { return 0; }
int LIBUSB_CALL libusb_wrap_sys_device(libusb_context*, intptr_t, libusb_device_handle**) { return LIBUSB_ERROR_NOT_SUPPORTED; }
int LIBUSB_CALL libusb_bulk_transfer(libusb_device_handle*, unsigned char, unsigned char*, int, int*, unsigned int) { return LIBUSB_ERROR_NO_DEVICE; }
int LIBUSB_CALL libusb_control_transfer(libusb_device_handle*, uint8_t, uint8_t req, uint16_t, uint16_t, unsigned char* data, uint16_t len, unsigned int) {
    if (unplugged) return LIBUSB_ERROR_NO_DEVICE;
    { std::lock_guard<std::mutex> lk(mu); requests.push_back(req); }
    if (data && len == 1) data[0] = req == 14 ? 2 : 1;   // the board id of a HackRF One; "accepted" for a gain
    return len;
}
libusb_transfer* LIBUSB_CALL libusb_alloc_transfer(int) { auto* t = new libusb_transfer(); std::lock_guard<std::mutex> lk(mu); all.insert(t); return t; }
// (the memory is kept, so that a late report is seen as such and not as a crash)
void LIBUSB_CALL libusb_free_transfer(libusb_transfer* t) { std::lock_guard<std::mutex> lk(mu); freed.insert(t); }
int LIBUSB_CALL libusb_submit_transfer(libusb_transfer* t) { std::lock_guard<std::mutex> lk(mu); if (unplugged) return LIBUSB_ERROR_NO_DEVICE; flying.insert(t); return 0; }
int LIBUSB_CALL libusb_cancel_transfer(libusb_transfer* t) { std::lock_guard<std::mutex> lk(mu); if (!flying.count(t)) return LIBUSB_ERROR_NOT_FOUND; cancelled.insert(t); return 0; }
int LIBUSB_CALL libusb_handle_events_timeout_completed(libusb_context*, struct timeval*, int*) {
    std::vector<libusb_transfer*> end;
    {
        std::lock_guard<std::mutex> lk(mu);
        for (auto* t : flying) if (unplugged || cancelled.count(t)) end.push_back(t);
        for (auto* t : end) { flying.erase(t); cancelled.erase(t); }
    }
    for (auto* t : end) { t->status = unplugged ? LIBUSB_TRANSFER_NO_DEVICE : LIBUSB_TRANSFER_CANCELLED; t->actual_length = 0; t->callback(t); }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
    return 0;
}
}

using namespace dect2;

int main() {
    IqRing ring;
    TuneSettings s;
    s.centerHz = 554e6; s.sampleRate = 10e6; s.bandwidthMhz = 8; s.lnaDb = 16; s.vgaDb = 20; s.ampOn = false;
    std::string err;

    {   // gain live; then a normal stop
        auto src = makeUsbHackrfSource("");
        CHECK(src->start(s, ring, err), "start: %s", err.c_str());
        const auto sent = [&](const TuneSettings& t) { { std::lock_guard<std::mutex> lk(mu); requests.clear(); } CHECK(src->retune(t, err), "retune: %s", err.c_str()); std::lock_guard<std::mutex> lk(mu); return requests; };
        s.vgaDb = 22;
        CHECK((sent(s) == std::vector<int>{20}), "a VGA step sends %zu requests, not the VGA gain alone", requests.size());
        s.lnaDb = 24;
        CHECK((sent(s) == std::vector<int>{19}), "an LNA step sends %zu requests, not the LNA gain alone", requests.size());
        s.centerHz = 562e6;
        CHECK((sent(s) == std::vector<int>{16}), "a new frequency sends %zu requests", requests.size());
        CHECK(sent(s).empty(), "the same settings again send %zu requests", requests.size());
        src->stop();
        std::lock_guard<std::mutex> lk(mu);
        CHECK(!all.empty() && freed.size() == all.size(), "a normal stop frees %zu of %zu transfers", freed.size(), all.size());
        CHECK(closes == 1 && exits == 1, "a normal stop closes %d times and leaves libusb %d times", closes, exits);
        all.clear(); freed.clear();
    }
    closes = exits = 0;
    {   // the radio drops off the bus
        auto src = makeUsbHackrfSource("");
        CHECK(src->start(s, ring, err), "start: %s", err.c_str());
        unplugged = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        err.clear();
        CHECK(!src->retune(s, err) && !err.empty(), "a retune without a radio gives no reason");
        const auto t0 = std::chrono::steady_clock::now();
        src->stop();
        CHECK(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(6), "stop() waits too long for a radio that is gone");
    }   // and the source itself is gone
    CHECK(freed.empty(), "%zu transfers freed although the system still reports to them", freed.size());
    CHECK(closes == 0, "the device is closed although the system still reports to it");
    CHECK(exits == 0, "the USB library is left although the system still reports to it");
    if (freed.empty()) for (auto* t : all) { t->status = LIBUSB_TRANSFER_NO_DEVICE; t->callback(t); }   // the late reports, delivered again by the next event loop
    unplugged = false;
    {   // plugged in again: it starts as ever
        auto src = makeUsbHackrfSource("");
        CHECK(src->start(s, ring, err), "start after an unplug: %s", err.c_str());
        src->stop();
    }
    std::printf(fails ? "hackrf_unplug FAILED\n" : "hackrf_unplug passed\n");
    return fails ? 1 : 0;
}
