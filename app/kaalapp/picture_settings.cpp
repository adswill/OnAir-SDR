// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "picture_settings.h"
#include "settings.h"
#include "dect2/common/incognito.h"
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace kaalapp {

std::string pictureSetText(const PictureSet& s) {
    std::ostringstream o;
    o << "target=" << s.targetBytes << "\n";
    o << "fit=" << (s.fit == FitMode::Letterbox ? "letterbox" : "crop") << "\n";
    o << "logo=" << s.logoIndex << "\n";
    for (auto& it : s.items) o << "pic=" << it.source << "\n";
    return o.str();
}

PictureSet parsePictureSet(const std::string& text, std::vector<std::string>* missing) {
    PictureSet s;
    std::vector<std::string> paths;
    int logo = 0;
    std::istringstream in(text);
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        if (k == "target") { char* e; long n = strtol(v.c_str(), &e, 10); if (e != v.c_str()) s.targetBytes = int(n); }
        else if (k == "fit") s.fit = v == "letterbox" ? FitMode::Letterbox : FitMode::Crop;
        else if (k == "logo") { char* e; long n = strtol(v.c_str(), &e, 10); if (e != v.c_str()) logo = int(n); }
        else if (k == "pic" && !v.empty()) paths.push_back(v);
    }
    s.sanitize();
    s.logoIndex = -1;   // add() sets 0; the saved index is applied once the readable pictures are known
    int keptLogo = -1;
    for (size_t i = 0; i < paths.size(); i++) {
        std::string err;
        if (s.add(paths[i], err)) { if (int(i) == logo) keptLogo = int(s.items.size()) - 1; }
        else if (missing) missing->push_back(paths[i]);
    }
    s.logoIndex = keptLogo >= 0 ? keptLogo : (logo < 0 ? -1 : (s.items.empty() ? -1 : 0));
    return s;
}

std::string pictureSetPath() { return configDir() + "/pictures.txt"; }

bool savePictureSet(const PictureSet& s) {
    std::error_code ec;
    std::filesystem::create_directories(configDir(), ec);
    dect2::SaveStream f(pictureSetPath(), std::ios::trunc);
    if (!f) return false;
    f << pictureSetText(s);
    return bool(f);
}

PictureSet loadPictureSet() {
    std::ifstream f(pictureSetPath());
    if (!f) return PictureSet();
    std::stringstream ss;
    ss << f.rdbuf();
    return parsePictureSet(ss.str());
}

}  // namespace kaalapp
