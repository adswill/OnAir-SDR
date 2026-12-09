// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The part of Signal Hound's BB, SP, SM and VSG device APIs that OnAir calls, declared here from the vendor's published API reference
// (signalhound.com/sigdownloads/SDK/online_docs). Only names, argument types and constant values needed to talk to the libraries the user
// installs; no vendor header or library is part of OnAir. C enums are passed as int.
#pragma once
#include <cstdint>

namespace dect2 {
namespace native {
namespace shapi {

// every call returns a status: 0 done, above 0 a warning, below 0 an error
constexpr int kNoError = 0;

// ---- BB60 (bb_api)
constexpr int kBbMaxDevices = 8;
constexpr int kBbDeviceA = 1, kBbDeviceC = 2, kBbDeviceD = 3;
constexpr int kBbAuto = -1;                      // gain and attenuation
constexpr unsigned kBbModeStreaming = 4, kBbFlagStreamIq = 0;
constexpr int kBbDataFloat = 0;                  // bbDataType32fc
constexpr int kBbAdcOverflow = 2;
constexpr unsigned kBb60cPort1IntRef = 0x00, kBb60cPort1RefIn = 0x08;
constexpr unsigned kBb60dPort1Off = 0, kBb60dPort1RefIn = 1;

using BbList = int (*)(int* serials, int* types, int* count);
using BbConfigureGainAtten = int (*)(int dev, int gain, int atten);
using BbConfigureIq = int (*)(int dev, int decimation, double bandwidth);
using BbConfigureIo = int (*)(int dev, uint32_t port1, uint32_t port2);
using BbInitiate = int (*)(int dev, uint32_t mode, uint32_t flag);
using BbGetIq = int (*)(int dev, void* iq, int count, int* triggers, int triggerCount, int purge, int* remaining, int* sampleLoss, int* sec, int* nano);

// ---- shared shapes
using Open = int (*)(int* dev, int serial);
using Handle = int (*)(int dev);                          // close, abort, preset, flush
using SetDouble = int (*)(int dev, double v);
using SetInt = int (*)(int dev, int v);                   // also every enum and bool argument
using GetDouble = int (*)(int dev, double* v);
using GetIqParameters = int (*)(int dev, double* sampleRate, double* bandwidth);
using ErrorString = const char* (*)(int status);
using Version = const char* (*)();

// ---- SP145 (sp_api) and SM200 / SM435 (sm_api)
constexpr int kMaxDevices = 16;                   // list buffers (SP allows 9, SM 16)
constexpr int kAutoAtten = -1;
constexpr int kDataFloat = 0;
constexpr int kModeIqStreaming = 3;
constexpr int kReferenceInternal = 0, kReferenceExternal = 1;
constexpr int kSpAdcOverflow = 3;
constexpr int kSmAdcOverflow = 2;
constexpr int kSm200A = 0, kSm200B = 1, kSm435B = 3;   // the 10 GbE models (2, 4) are not used
constexpr int kSmRateNative = 0, kSmRateLte = 1;

using SpList = int (*)(int* serials, int* count);
using SmList = int (*)(int* serials, int* types, int* count);
using GetIq = int (*)(int dev, void* iq, int count, double* triggers, int triggerCount, int64_t* nsSinceEpoch, int purge, int* sampleLoss, int* remaining);
using SmSetIqBandwidth = int (*)(int dev, int softwareFilter, double bandwidth);

// ---- VSG60 / VSG200 (vsg_api)
constexpr int kVsgMaxDevices = 8;
constexpr int kVsgType60 = 0, kVsgType200 = 1;
constexpr int kVsgSettingClamped = 2;
constexpr int kVsgTimebaseInternal = 0, kVsgTimebaseExternal = 1;
constexpr double kVsgMinRate = 12.5e3, kVsgMaxRate = 54.0e6;
constexpr double kVsgMinLevel = -120.0, kVsgMaxLevel = 10.0;

using VsgList = int (*)(int* serials, int* types, int* count);
using VsgSubmitIq = int (*)(int dev, float* iq, int pairs);

}  // namespace shapi
}  // namespace native
}  // namespace dect2
