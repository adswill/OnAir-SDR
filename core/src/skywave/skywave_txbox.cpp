// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#include "dect2/skywave/skywave_txbox.h"
#include <cstring>

namespace dect2::skywave {
namespace {
bool has(const std::vector<TxParamDef>& rows, TxPField f) {
    for (const auto& d : rows) if (d.field == f) return true;
    return false;
}
}  // namespace

BoxFields boxFields(const TxModeSpec& m) {
    const auto& rows = txParams(m, TxParamCtx{});
    BoxFields f;
    f.text = has(rows, TxPField::Text);
    f.dest = has(rows, TxPField::Dest);
    f.sound = txParamFind(rows, "audio.source") != nullptr;
    const TxPayloadKind k = txPayloadKind(m.id);
    f.file = !f.sound && (has(rows, TxPField::File) || k == TxPayloadKind::TvFile);
    return f;
}

TxRequest boxRequest(const TxModeSpec& m, const BoxInputs& in) {
    const auto& rows = txParams(m, TxParamCtx{});
    const BoxFields f = boxFields(m);
    TxRequest r;
    r.modeId = m.id;
    txParamsApplyNumbers(rows, {}, r);
    r.tune.centerHz = in.freqHz;
    if (has(rows, TxPField::Callsign)) r.callsign = in.callsign;
    if (has(rows, TxPField::Grid)) r.grid = in.grid;
    if (f.text) r.text = in.text;
    if (f.dest) r.dest = in.dest;
    if (f.sound) r.audioSrc = in.audioSrc;
    if (f.file || (f.sound && in.audioSrc == 1)) r.file = in.file;
    if (std::strcmp(m.id, "mesh") == 0) r.mesh.callsign = in.callsign;
    if (txParamFind(rows, "atv.picture") && !in.file.empty()) r.videoSrc = 1;
    return r;
}

}  // namespace dect2::skywave
