// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// A HackRF with a PortaPack screen (H1 to H4M) running the Mayhem firmware. In its normal mode it is a USB serial port (1d50:6018), not a
// radio; the shell command "hackrf" on that port does what its own HackRF button does, and it comes back as a HackRF (1d50:6089).
#pragma once
#include <cstdint>
#include <string>

namespace dect2 {
namespace portapack {

constexpr uint16_t kVid = 0x1d50, kPid = 0x6018;
constexpr uint16_t kHackrfPid = 0x6089;

bool present();                 // one is plugged in, in its normal mode
const char* hint();             // the sentence for the radio list and Help > Hardware
// Its serial port ("/dev/cu.usbmodem...", "/dev/ttyACM0", "COM5"), found by the USB id and never by the name; empty when there is none.
std::string port();
std::string portUnder(const std::string& root);   // the Linux lookup under another root folder (tests)
// Sends the command. false with err filled when the port cannot be opened or written.
bool sendSwitch(const std::string& port, std::string& err);

enum class Result { Ok, NoPort, NoAccess, NotBack };   // NotBack: the command went out, no HackRF appeared
// The whole switch: finds the port, sends the command and waits (up to 10 s) for the HackRF. Blocks: call it from a worker thread.
Result toHackrf(std::string& err);

} // namespace portapack
} // namespace dect2
