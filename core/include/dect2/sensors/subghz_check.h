// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Checksums, bit utilities, line codes and unit conversions for the sub-GHz decoders.
#pragma once
#include "dect2/sensors/subghz.h"

namespace dect2::subghz {

// CRCs over whole bytes with no final XOR; polynomials are written without their top term.
uint8_t crc4(const uint8_t* d, size_t n, uint8_t poly, uint8_t init);       // MSB first
uint8_t crc7(const uint8_t* d, size_t n, uint8_t poly, uint8_t init);       // MSB first
uint8_t crc8(const uint8_t* d, size_t n, uint8_t poly, uint8_t init);       // MSB first
uint16_t crc16(const uint8_t* d, size_t n, uint16_t poly, uint16_t init);   // MSB first
uint8_t crc8Reflected(const uint8_t* d, size_t n, uint8_t poly, uint8_t init);   // LSB first; poly and init in normal form
uint16_t crc16Lsb(const uint8_t* d, size_t n, uint16_t poly, uint16_t init);     // LSB first; poly and init already reflected

// LFSR digests: each 1 bit of the message adds the running key to the sum
uint8_t lfsrDigest8(const uint8_t* d, size_t n, uint8_t gen, uint8_t key);
uint16_t lfsrDigest16(const uint8_t* d, size_t n, uint16_t gen, uint16_t key);
uint8_t lfsrDigest8Reverse(const uint8_t* d, size_t n, uint8_t gen, uint8_t key);   // bytes last to first
uint8_t lfsrDigest8Reflect(const uint8_t* d, size_t n, uint8_t gen, uint8_t key);   // bytes last to first, bits LSB first, key shifts left

int parity8(uint8_t b);                          // 1 when the number of ones is odd
int parityBytes(const uint8_t* d, size_t n);
uint8_t xorBytes(const uint8_t* d, size_t n);
unsigned sumBytes(const uint8_t* d, size_t n);
unsigned sumNibbles(const uint8_t* d, size_t n);

uint8_t reverse8(uint8_t b);
uint32_t reverse32(uint32_t v);
uint8_t reverseNibbles(uint8_t b);               // reverses the bits of each nibble, the nibbles stay in place
void reverseBuffer(uint8_t* d, size_t n);        // reverse8 on every byte
void reverseNibbleBuffer(uint8_t* d, size_t n);

// XOR with the 9-bit whitening sequence (x^9 + x^5 + 1, all ones seed); the CCITT form applies each key byte bit reversed
void whitenIbm(uint8_t* d, size_t n);
void whitenCcitt(uint8_t* d, size_t n);

// Line codes: decode from bit `from` and stop at the first violation
Row unstuff4b1s(const Row& in, unsigned from = 0);                    // 4 data bits then a 1
std::vector<uint8_t> uart8n1(const Row& in, unsigned from = 0);       // start 0, 8 data LSB first, stop 1
std::vector<uint8_t> uart8n2(const Row& in, unsigned from = 0);       // leading ones skipped; two stop bits
std::vector<uint8_t> uart8o1(const Row& in, unsigned from = 0);       // start 1, 8 data MSB first, parity, stop 0
// Patterns of up to 27 bits for zero, one and an optional (empty) sync, which is skipped
Row symbolDecode(const Row& in, const Row& zero, const Row& one, const Row& sync, unsigned from = 0);

inline double celsiusToFahrenheit(double c) { return c * 1.8 + 32.0; }
inline double fahrenheitToCelsius(double f) { return (f - 32.0) / 1.8; }
inline double kmhToMph(double v) { return v / 1.609344; }
inline double msToMph(double v) { return v * 3.6 / 1.609344; }
inline double mmToInch(double v) { return v / 25.4; }
inline double inchToMm(double v) { return v * 25.4; }
inline double kpaToPsi(double v) { return v / 6.894757293; }
inline double psiToKpa(double v) { return v * 6.894757293; }
inline double hpaToInhg(double v) { return v / 33.8638866667; }
inline double inhgToHpa(double v) { return v * 33.8638866667; }

}  // namespace dect2::subghz
