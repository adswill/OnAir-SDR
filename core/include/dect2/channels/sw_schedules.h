// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The published shortwave broadcast schedules (EiBi, HFCC, AOKI / NDXC): season, addresses and parsers. No list ships with the program;
// the app downloads them from the publisher when the user asks. No UI, no network.
#pragma once
#include <string>
#include <vector>
#include "dect2/channels/freq_db.h"
#include "dect2/general/sw_ident.h"

namespace dect2 {

enum class SwList { Eibi = 0, Hfcc = 1, Aoki = 2 };
const char* swListName(SwList l);                     // "EiBi", "HFCC", "AOKI"
const char* swListCredit(SwList l);                   // who publishes it
// the broadcast season of a UTC date: "a26" from the last Sunday of March 2026, "b26" from the last Sunday of October until the next March
std::string swSeason(int year, int month, int day);
// the address to fetch. AOKI has no fixed file name: this is the publisher's index page, and swAokiLink() finds the season's zip in it ("" when absent)
std::string swListUrl(SwList l, const std::string& season);
std::string swAokiLink(const std::string& indexPage, const std::string& season);
// the downloaded file as it came (EiBi CSV; HFCC zip or text; AOKI zip or text) -> entries in UTF-8. listDate: the date the file states ("" if none).
std::vector<SwSchedEntry> parseSwList(SwList l, const std::string& file, const std::string& season, std::string* listDate = nullptr, size_t* dataLines = nullptr);
// the entries as frequency-database rows, every field kept in the notes
std::vector<FreqEntry> swToFreqEntries(const std::vector<SwSchedEntry>& v);

} // namespace dect2
