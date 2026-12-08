// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#pragma once
// The transmit destination "Skywave": the signal goes into the HF sky simulator, not to a radio (docs/SKYWAVE-ENGINE.md).
#include "dect2/tx/tx.h"
#include <memory>

namespace dect2::skywave {

// The sink for one TxSession::start of this request. The Skywave link must be online when it is opened. Signals up to kMaxIqRate go as
// samples, centred on the signal's own frequency; wider ones as the mode id and the request's settings. powerW is clamped to the band's limit.
std::unique_ptr<TxSink> makeSkywaveTxSink(const TxRequest& r, double powerW);

// The settings of a wide transmission as they travel, and the request a receiver makes from them. The text comes from another user:
// only the settings the mode's own panel offers are taken, each held inside its range, and never a file or a device.
std::string paramsJson(const TxRequest& r);
TxRequest wideRequest(const std::string& modeId, const std::string& from, const std::string& params);

}  // namespace dect2::skywave
