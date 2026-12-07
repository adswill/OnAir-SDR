// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The fonts installed on this computer, by name, for the SSTV picture editor. Only each file's table directory and name table are read,
// with every offset checked, so broken files are left out instead of reaching the renderer.
#pragma once
#include <string>
#include <vector>

namespace dect2::ham::sstved {

struct SystemFont {
    std::string name;   // "Arial Bold"; a regular face is just the family
    std::string spec;   // the file path, with "#n" for face n > 0 of a collection
    bool bold = false;
};

std::vector<std::string> systemFontDirs();
// Sorted by name, one entry per name. Hidden system faces and files that are not usable are skipped.
std::vector<SystemFont> listFonts(const std::vector<std::string>& dirs);
// A heavy face that stays readable after SSTV; -1 when the list is empty
int defaultBoldFont(const std::vector<SystemFont>& f);
// "path#2" -> path and 2
void splitFontSpec(const std::string& spec, std::string& path, int& face);

}  // namespace dect2::ham::sstved
