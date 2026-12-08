// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The code tables of ETSI TS 101 756 and the names of the FIGs (EN 300 401 clause 5.2.2.5).
#include "dab_fig_reader.h"
#include <cstdio>
#include <iterator>

namespace dect2 {

const char* dabLanguageName(int code) {
    // tables 9 and 10
    static const char* const europe[] = {"Unknown", "Albanian", "Breton", "Catalan", "Croatian", "Welsh", "Czech", "Danish", "German", "English", "Spanish",
        "Esperanto", "Estonian", "Basque", "Faroese", "French", "Frisian", "Irish", "Gaelic", "Galician", "Icelandic", "Italian", "Sami", "Latin", "Latvian",
        "Luxembourgian", "Lithuanian", "Hungarian", "Maltese", "Dutch", "Norwegian", "Occitan", "Polish", "Portuguese", "Romanian", "Romansh", "Serbian",
        "Slovak", "Slovene", "Finnish", "Swedish", "Turkish", "Flemish", "Walloon"};
    static const char* const other[] = {   // from 0x45 upwards
        "Zulu", "Vietnamese", "Uzbek", "Urdu", "Ukrainian", "Thai", "Telugu", "Tatar", "Tamil", "Tajik", "Swahili", "Sranan Tongo", "Somali", "Sinhalese",
        "Shona", "Serbo-Croat", "Rusyn", "Russian", "Quechua", "Pushtu", "Punjabi", "Persian", "Papiamento", "Oriya", "Nepali", "Ndebele", "Marathi",
        "Moldavian", "Malaysian", "Malagasy", "Macedonian", "Laotian", "Korean", "Khmer", "Kazakh", "Kannada", "Japanese", "Indonesian", "Hindi", "Hebrew",
        "Hausa", "Gurani", "Gujarati", "Greek", "Georgian", "Fulani", "Dari", "Chuvash", "Chinese", "Burmese", "Bulgarian", "Bengali", "Belarusian",
        "Bambara", "Azerbaijani", "Assamese", "Armenian", "Arabic", "Amharic"};
    if (code >= 0 && code < (int)std::size(europe)) return europe[code];
    if (code >= 0x30 && code <= 0x3F) return "National assignment";
    if (code == 0x40) return "Background sound / clean feed";
    if (code >= 0x45 && code < 0x45 + (int)std::size(other)) return other[code - 0x45];
    return "Reserved";
}

const char* dabPtyName(int table, int pty) {
    // table 12 (international table 1) and table 13 (international table 2, North America)
    static const char* const world[] = {"No programme type", "News", "Current Affairs", "Information", "Sport", "Education", "Drama", "Culture", "Science",
        "Varied", "Pop Music", "Rock Music", "Easy Listening Music", "Light Classical", "Serious Classical", "Other Music", "Weather", "Finance/Business",
        "Children's programmes", "Social Affairs", "Religion", "Phone In", "Travel", "Leisure", "Jazz Music", "Country Music", "National Music",
        "Oldies Music", "Folk Music", "Documentary"};
    static const char* const america[] = {"No program type", "News", "Information", "Sports", "Talk", "Rock", "Classic Rock", "Adult Hits", "Soft Rock",
        "Top 40", "Country", "Oldies", "Soft", "Nostalgia", "Jazz", "Classical", "Rhythm and Blues", "Soft Rhythm and Blues", "Foreign Language",
        "Religious Music", "Religious Talk", "Personality", "Public", "College", "Reserved", "Reserved", "Reserved", "Reserved", "Reserved", "Weather"};
    if (pty < 0 || pty >= 30) return "Not used";
    return table == 2 ? america[pty] : world[pty];
}

const char* dabAnnouncementName(int bit) {
    // table 14
    static const char* const names[] = {"Alarm", "Road Traffic flash", "Transport flash", "Warning/Service", "News flash", "Area weather flash",
        "Event announcement", "Special event", "Programme Information", "Sport report", "Financial report"};
    return bit >= 0 && bit < (int)std::size(names) ? names[bit] : "Reserved";
}

std::string dabUserAppName(int type) {
    // table 16
    switch (type) {
        case 0x002: return "SlideShow";
        case 0x004: return "TPEG";
        case 0x007: return "SPI";
        case 0x009: return "DMB";
        case 0x00D: return "Filecasting";
        case 0x00E: return "FIS";
        case 0x44A: return "Journaline";
        default: return "Reserved";
    }
}

const char* dabFigName(int type, int ext) {
    if (type == 0) {
        switch (ext) {
            case 0: return "Ensemble information";
            case 1: return "Sub-channel organization";
            case 2: return "Service organization";
            case 3: return "Service component in packet mode";
            case 4: return "Service component with conditional access";
            case 5: return "Service component language";
            case 6: return "Service linking information";
            case 7: return "Configuration information";
            case 8: return "Service component global definition";
            case 9: return "Country, LTO and international table";
            case 10: return "Date and time";
            case 11: return "Region definition";
            case 13: return "User application information";
            case 14: return "FEC sub-channel organization";
            case 16: return "Programme number";
            case 17: return "Programme type";
            case 18: return "Announcement support";
            case 19: return "Announcement switching";
            case 20: return "Service component information";
            case 21: return "Frequency information";
            case 22: return "Transmitter identification database";
            case 24: return "Other ensemble services";
            case 25: return "Other ensemble announcement support";
            case 26: return "Other ensemble announcement switching";
            case 27: return "FM announcement support";
            case 28: return "FM announcement switching";
            case 31: return "FIC re-direction";
            default: return "Reserved";
        }
    }
    if (type == 1 || type == 2) {
        const bool extended = type == 2;
        switch (ext) {
            case 0: return extended ? "Extended ensemble label" : "Ensemble label";
            case 1: return extended ? "Extended programme service label" : "Programme service label";
            case 3: return extended ? "Extended region label" : "Region label";
            case 4: return extended ? "Extended service component label" : "Service component label";
            case 5: return extended ? "Extended data service label" : "Data service label";
            case 6: return extended ? "Extended X-PAD user application label" : "X-PAD user application label";
            default: return "Reserved";
        }
    }
    if (type == 5) return "Fast information data channel";
    if (type == 6) return "Conditional access";
    return "Reserved";
}

namespace figdec {

// table 2a
std::string audioTypeName(int ascty) {
    const char* n = ascty == 0 ? "MPEG Layer II sound" : ascty == 63 ? "AAC sound" : "reserved";
    return std::string(n) + " (" + std::to_string(ascty) + ")";
}

// table 2b
std::string dataTypeName(int dscty) {
    const char* n = dscty == 5 ? "Transparent data channel" : dscty == 24 ? "MPEG-2 transport stream" : dscty == 60 ? "Multimedia object transfer"
                  : dscty == 61 ? "Proprietary service" : "reserved";
    return std::string(n) + " (" + std::to_string(dscty) + ")";
}

} // namespace figdec
} // namespace dect2
