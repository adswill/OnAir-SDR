# onair_usb

The RTL-SDR protocol layer in Rust, as pure logic over a `UsbTransfer` trait (control transfer in/out, bulk read, optional string descriptor / reset / delay).
The same code runs over libusb on a desktop and over an Android `UsbDeviceConnection` (file descriptor or JNI callbacks); this is the first of the
"Android USB SDR drivers in Rust" (Airspy and HackRF follow as further modules of this crate).

Covered: RTL2832U register / demodulator programming (init, FIR, IF frequency, sample rate with the resampler's rounding, ppm correction, AGC, test mode,
direct sampling I/Q incl. the automatic switch below 24 MHz, offset tuning), I2C repeater, GPIO and bias-T (RTL-SDR Blog V3/V4 upconverter switch, EEPROM
"force bias-T"), EEPROM read/write, tuner probing, and the tuners **R820T / R820T2**, **R828D** (incl. the RTL-SDR Blog V4 band switching and notch filters) and
**E4000** and Fitipower **FC0013** (`fc0013.rs`). Fitipower FC0012 and FCI FC2580 dongles are probed (same transfers as the original) but not driven: `open` returns -95 for them.

## Layout

`link.rs` (vendor requests, demodulator pages, I2C and repeater, GPIO), `dongle.rs` (start-up, tuner detection, rates, tuning, direct sampling, EEPROM),
`tuner/` (one file per tuner chip). The I2C repeater is closed after every tuner operation.

## API

`RtlSdr<T: UsbTransfer>`: `open` (after the platform layer claimed interface 0), `close`, `set_center_freq`, `set_sample_rate`, `set_freq_correction`,
`set_tuner_gain_mode`, `set_tuner_gain`, `set_tuner_if_gain`, `set_tuner_bandwidth`, `set_agc_mode`, `set_direct_sampling`, `set_offset_tuning`,
`set_bias_tee[_gpio]`, `set_xtal_freq`, `reset_buffer`, `read_sync`, `read/write_eeprom`, getters, `get_tuner_gains`. 0 or a count on success, a negative libusb style code on failure. Enumeration, claiming and the transfer queue stay in the platform layer.

C ABI: `src/ffi.rs`, header `core/include/dect2/rs/usb.h`, C++ wrapper `core/include/dect2/rs/usb_rtl.hpp`. No allocation: the caller provides
`onair_usb_rtl_size()` bytes. It is the RTL-SDR driver of every build: over libusb (`core/src/source/usb_bus.cpp`) on desktops and in the browser, over usbfs on Android.

## Tests

* `cargo test -p onair_usb` (ctest name `rust_usb`): register values for each tuner against the fake dongle, error paths, the C interface.
* Fuzz of the transfer layer: `fuzz::run(&[u8])`.

## NOT verified without hardware

Everything above runs against fakes: real timing, PLL lock and calibration, input switching, E4000 and FC0013 reception, USB error codes on Android
and the descriptor hand-over all need a dongle.

## Linking into the Android app (sketch; `~/onair-android` is not touched)

Kotlin: `UsbManager.requestPermission` -> `openDevice(device)` -> `UsbDeviceConnection`; `connection.claimInterface(iface, true)`; pass `connection.fileDescriptor`
and the endpoint number to JNI. Native side, option A (usbdevfs, no Java calls per transfer):

```cpp
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include "dect2/rs/usb_rtl.hpp"
struct FdUsb : dect2::rs::RtlTransport {                       // fd from UsbDeviceConnection.getFileDescriptor()
    int fd;
    int controlIn(uint8_t rt, uint8_t rq, uint16_t v, uint16_t i, uint8_t* d, uint16_t n, uint32_t t) override {
        usbdevfs_ctrltransfer c{rt, rq, v, i, n, t, d};  return ioctl(fd, USBDEVFS_CONTROL, &c);   // bytes or -1 (errno)
    }
    int controlOut(uint8_t rt, uint8_t rq, uint16_t v, uint16_t i, const uint8_t* d, uint16_t n, uint32_t t) override {
        usbdevfs_ctrltransfer c{rt, rq, v, i, n, t, const_cast<uint8_t*>(d)};  return ioctl(fd, USBDEVFS_CONTROL, &c);
    }
    int bulkRead(uint8_t ep, uint8_t* d, int n, uint32_t t) override {
        usbdevfs_bulktransfer b{ep, (unsigned)n, t, d};  return ioctl(fd, USBDEVFS_BULK, &b);
    }
    int resetDevice() override { return ioctl(fd, USBDEVFS_RESET, nullptr); }
    void delayMs(uint32_t ms) override { usleep(ms * 1000); }
    // stringDescriptor: USBDEVFS_CONTROL GET_DESCRIPTOR (0x80, 6, (3<<8)|index, langid 0x0409) or pass the strings from Kotlin (UsbDevice.manufacturerName)
};
extern "C" JNIEXPORT jlong JNICALL Java_..._nativeOpen(JNIEnv*, jobject, jint fd) {
    auto* u = new FdUsb; u->fd = fd; int err = 0;
    auto rtl = dect2::rs::RtlSdrRs::open(*u, &err);      // -95: FC0012/FC2580 tuner
    ...                                                  // keep {u, rtl}; the sample thread loops rtl->readSync(buf, 262144) (a multiple of 512)
}
```

Option B: libusb with `libusb_wrap_sys_device(ctx, fd, &handle)` (libusb >= 1.0.23, `LIBUSB_OPTION_NO_DEVICE_DISCOVERY`) and the three transfer functions forwarding to
`libusb_control_transfer` / `libusb_bulk_transfer` (what a desktop build does with `libusb_open`). Build the Rust library for the NDK target
(`cargo build --release -p onair --features bare --target aarch64-linux-android`, linker = NDK clang) and link `libonair_rs.a` into the JNI library with
the header `dect2/rs/usb_rtl.hpp`. Use `read_sync` on a worker thread with blocks of 16 KiB multiples; call `reset_buffer` first; stop the thread before `close`.
