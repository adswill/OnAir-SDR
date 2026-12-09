// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the station picture editor widget. Other panels call drawPictureEditor() inside their own window; it does no layout of its own.
#pragma once
#include "picture_prep.h"

namespace gfx { struct Backend; }

namespace kaalapp {

// Draws the editor: Add picture..., the list (thumbnail, size / time, logo, up, down, remove), the target size slider, the fit choice and the carousel
// total. bitsPerSec is the picture budget of the slot (about 2000). backend makes the thumbnails (null: no thumbnails). Returns true when the set changed.
bool drawPictureEditor(PictureSet& set, gfx::Backend* backend, double bitsPerSec);

}  // namespace kaalapp
