// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "dect2/hdr/hdr_names.h"
#include "dect2/hdr/hdr_tel.h"

namespace dect2 {

const char* hdr::mimeName(uint32_t mime) {
    switch (mime) {
    case kMimePrimaryImage: return "Primary image";
    case kMimeStationLogo: return "Station logo";
    case kMimeHdc: return "HDC audio";
    case kMimeText: return "Text";
    case kMimeJpeg: return "JPEG image";
    case kMimePng: return "PNG image";
    case kMimeTtnTraffic: return "TTN traffic";
    case kMimeTtnWeather: return "TTN weather";
    case kMimeNavteqTraffic: return "NAVTEQ traffic";
    case kMimeHereTpeg: return "HERE TPEG traffic";
    case kMimeHereImages: return "HERE traffic images";
    case kMimeHdTmc: return "HD TMC traffic";
    case kMimeTtnTpeg1: case kMimeTtnTpeg2: case kMimeTtnTpeg3: return "TTN TPEG traffic";
    default: return "";
    }
}

// Codes 0 to 31 are the RBDS program types (NRSC-4); the others are from SY_IDD_1020s table 4-11
const char* hdrProgramTypeName(int type) {
    static const char* const rbds[32] = {
        "None", "News", "Information", "Sports", "Talk", "Rock", "Classic rock", "Adult hits", "Soft rock", "Top 40", "Country",
        "Oldies", "Soft", "Nostalgia", "Jazz", "Classical", "Rhythm and blues", "Soft rhythm and blues", "Foreign language",
        "Religious music", "Religious talk", "Personality", "Public", "College", "Spanish talk", "Spanish music", "Hip hop",
        "", "", "Weather", "Emergency test", "Emergency"};
    if (type >= 0 && type < 32) return rbds[type];
    if (type == 65) return "Traffic";
    if (type == 76) return "Reading services";
    return "";
}

// SY_IDD_1020s table 4-13
const char* hdrDataTypeName(int type) {
    switch (type) {
    case 0: return "Non-specific";
    case 1: return "News";
    case 3: return "Sports";
    case 29: return "Weather";
    case 31: return "Emergency";
    case 65: return "Traffic";
    case 66: return "Image maps";
    case 80: return "Text";
    case 256: return "Advertising";
    case 257: return "Financial";
    case 258: return "Stock ticker";
    case 259: return "Navigation";
    case 260: return "Program guide";
    case 261: return "Audio";
    case 262: return "Private data network";
    case 263: return "Service maintenance";
    case 264: return "HD Radio system services";
    case 265: return "Audio-related objects";
    case 511: return "Special tests";
    default: return "";
    }
}

const char* hdrAlertCategoryName(int category) {
    static const char* const names[12] = {"Non-specific", "Geophysical", "Weather", "Safety", "Security", "Rescue",
                                          "Fire", "Health", "Environmental", "Transportation", "Utilities", "Hazmat"};
    if (category >= 1 && category <= 12) return names[category - 1];
    return category == 30 ? "Test" : "";
}

}
