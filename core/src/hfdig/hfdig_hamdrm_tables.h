// Tables of the HamDRM carrier mapping, taken from QSSTV 9.5.8 (drmtx/common/tables/TableCarMap.h and TableCarrier.h).
// Copyright (c) 2001 Technische Universitaet Darmstadt, Institut fuer Nachrichtentechnik (Dream); author Volker Fischer; adapted for amateur
// SSTV use by Ties Bos PA0MBO; part of QSSTV by Johan Maes ON4QZ.
// SPDX-License-Identifier: GPL-2.0-or-later
//
// This program is free software; you can redistribute it and/or modify it under the terms of the GNU General Public License as published by
// the Free Software Foundation; either version 2 of the License, or (at your option) any later version. It is distributed WITHOUT ANY
// WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General Public License.
// Used here under GPL version 3 or later.
// Changed for OnAir: the arrays are flattened and indexed by mode (0 A, 1 B, 2 E), in a namespace.
#pragma once

namespace dect2 { namespace hamdrm { namespace tab {

constexpr int kFacCells = 45, kFreqPilots = 3, kBoosted = 4;
// {mode}
constexpr int kKmin[3] = {2, 1, 1};
constexpr int kKmax[2][3] = {{54, 45, 29}, {58, 51, 31}};   // [2.3 / 2.5 kHz]

// mode A: {symbol, carrier} of the FAC cells; {carrier, phase / 1024} of the time and frequency pilots; the scattered pilots
constexpr int kFacA[90] = {
    1, 10, 1, 22, 1, 30, 1, 50, 2, 14, 2, 26, 2, 34, 3, 18,
    3, 30, 3, 38, 4, 22, 4, 34, 4, 42, 5, 18, 5, 26, 5, 38,
    5, 46, 6, 22, 6, 30, 6, 42, 6, 50, 7, 26, 7, 34, 7, 46,
    8, 10, 8, 30, 8, 38, 8, 50, 9, 14, 9, 34, 9, 42, 10, 18,
    10, 38, 10, 46, 11, 10, 11, 22, 11, 42, 11, 50, 12, 14, 12, 26,
    12, 46, 13, 18, 13, 30, 14, 22, 14, 34};
constexpr int kTimeA[32] = {
    6, 973, 7, 205, 11, 717, 12, 264, 15, 357, 16, 357, 23, 952, 29, 440,
    30, 856, 33, 88, 34, 88, 38, 68, 39, 836, 41, 836, 45, 836, 46, 1008};
constexpr int kFreqA[6] = {
    9, 205, 27, 836, 36, 215};
constexpr int kScatConstA[3] = {
    4, 5, 2};
constexpr int kWA[15] = {
    228, 341, 455, 455, 569, 683, 683, 796, 910, 910, 0, 114, 114, 228, 341};
constexpr int kZA[15] = {
    0, 81, 248, 18, 106, 106, 122, 116, 31, 129, 129, 39, 33, 32, 111};
constexpr int kBoostA[8] = {
    2, 4, 50, 54, 2, 6, 54, 58};
constexpr int kQA = 36;

// mode B: {symbol, carrier} of the FAC cells; {carrier, phase / 1024} of the time and frequency pilots; the scattered pilots
constexpr int kFacB[90] = {
    0, 21, 1, 11, 1, 23, 1, 35, 2, 13, 2, 25, 2, 37, 3, 15,
    3, 27, 3, 39, 4, 5, 4, 17, 4, 29, 4, 41, 5, 7, 5, 19,
    5, 31, 6, 9, 6, 21, 6, 33, 7, 11, 7, 23, 7, 35, 8, 13,
    8, 25, 8, 37, 9, 15, 9, 27, 9, 39, 10, 5, 10, 17, 10, 29,
    10, 41, 11, 7, 11, 19, 11, 31, 12, 9, 12, 21, 12, 33, 13, 11,
    13, 23, 13, 35, 14, 13, 14, 25, 14, 37};
constexpr int kTimeB[30] = {
    6, 304, 10, 331, 11, 108, 14, 620, 17, 192, 18, 704, 27, 44, 28, 432,
    30, 588, 33, 844, 34, 651, 38, 651, 40, 651, 41, 460, 44, 944};
constexpr int kFreqB[6] = {
    8, 331, 24, 651, 32, 555};
constexpr int kScatConstB[3] = {
    2, 3, 1};
constexpr int kWB[15] = {
    512, 0, 512, 0, 512, 0, 512, 0, 512, 0, 512, 0, 512, 0, 512};
constexpr int kZB[15] = {
    0, 57, 164, 64, 12, 168, 255, 161, 106, 118, 25, 232, 132, 233, 38};
constexpr int kBoostB[8] = {
    1, 3, 43, 45, 1, 3, 49, 51};
constexpr int kQB = 12;

// mode E: {symbol, carrier} of the FAC cells; {carrier, phase / 1024} of the time and frequency pilots; the scattered pilots
constexpr int kFacE[90] = {
    1, 7, 1, 23, 2, 8, 2, 16, 2, 24, 3, 9, 3, 17, 4, 10,
    4, 18, 5, 11, 5, 19, 6, 4, 6, 12, 7, 13, 7, 21, 8, 6,
    8, 14, 8, 22, 9, 7, 9, 23, 10, 8, 10, 16, 10, 24, 11, 9,
    11, 13, 11, 17, 12, 10, 12, 18, 13, 11, 13, 19, 14, 4, 14, 12,
    14, 16, 15, 13, 15, 21, 16, 6, 16, 14, 16, 22, 17, 7, 17, 23,
    18, 8, 18, 16, 18, 24, 19, 9, 19, 17};
constexpr int kTimeE[16] = {
    7, 432, 8, 331, 13, 108, 14, 620, 21, 192, 22, 704, 26, 44, 27, 304};
constexpr int kFreqE[6] = {
    5, 788, 15, 1014, 20, 332};
constexpr int kScatConstE[3] = {
    1, 4, 1};
constexpr int kWE[20] = {
    512, 0, 512, 0, 512, 0, 512, 0, 512, 0, 512, 0, 512, 0, 512, 0,
    512, 0, 512, 0};
constexpr int kZE[20] = {
    0, 57, 164, 64, 12, 168, 255, 161, 106, 118, 25, 232, 132, 233, 38, 168,
    255, 161, 106, 118};
constexpr int kBoostE[8] = {
    1, 29, 0, 0, 1, 31, 0, 0};
constexpr int kQE = 10;

}}} // namespace dect2::hamdrm::tab
