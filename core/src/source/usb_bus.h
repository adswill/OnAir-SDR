// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// RTL2832U dongles found on the USB bus with libusb (Windows, macOS, Linux, the browser's WebUSB), behind the same transfer interface as a
// descriptor handed over by the platform (usb_fd_io.h). Empty on Android and iOS, where there is no bus to scan.
#pragma once
#include "usb_fd_io.h"
#include "dect2/source/usb_fd.h"
#include <cstddef>
#include <vector>

namespace dect2 {

// Takes the handle id from usbBusOpen where usb_fd_io.h has a descriptor
UsbFdSys& usbBusSys();
// The dongles in bus order with their USB strings. `name` is empty when the strings could not be read.
std::vector<UsbFdRadio> usbBusList();
// Opens dongle `index` of that order: 0 and out.fd = the handle id, or a libusb error code
int usbBusOpen(size_t index, UsbFdRadio& out);
void usbBusClose(int id);

} // namespace dect2
