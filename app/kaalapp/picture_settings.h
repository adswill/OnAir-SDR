// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// onair-kaal: the picture set in its own small "key=value" file (pictures.txt in configDir()). Only the SOURCE paths and the settings are stored; the JPEGs are
// re-made on load.
#pragma once
#include "picture_prep.h"
#include <string>
#include <vector>

namespace kaalapp {

std::string pictureSetText(const PictureSet& s);
// Unknown keys are ignored; pictures that cannot be read are dropped (their paths are put in `missing` when given).
PictureSet parsePictureSet(const std::string& text, std::vector<std::string>* missing = nullptr);
std::string pictureSetPath();   // configDir() + "/pictures.txt"
bool savePictureSet(const PictureSet& s);
PictureSet loadPictureSet();

}  // namespace kaalapp
