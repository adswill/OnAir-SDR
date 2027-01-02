// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The EiBi, HFCC and AOKI shortwave schedules on this computer: downloaded from the publisher on a click, the file kept as it came in the
// data folder, read at start on a thread of its own. sw_lists.cpp has no interface code; sw_lists_ui.cpp draws the button.
#pragma once
#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "dect2/channels/sw_schedules.h"

namespace swlists {

constexpr int kLists = 3;   // the order of dect2::SwList

struct List {
    std::string season, downloaded, fileDate;   // "b26", "2027-01-02", the date the file itself states
    std::vector<dect2::SwSchedEntry> entries;
};
// what is loaded now; replaced as a whole, never changed in place
struct Snapshot {
    std::shared_ptr<const List> list[kLists];   // null: not downloaded
    std::vector<dect2::FreqEntry> rows;         // all of them as frequency-database rows
};
enum class Err { None, Download, NoLink, NoEntries, Save };

// (url, body, error, cancel) -> true when the whole file came
using Fetch = std::function<bool(const std::string&, std::string&, std::string&, std::atomic<bool>&)>;

std::string today();           // UTC "yyyy-mm-dd"
std::string currentSeason();   // of today
const char* website(dect2::SwList l);
bool loadList(const std::string& dir, dect2::SwList l, List& out);
// downloads one list and replaces its file. A failed download or a file without entries changes nothing; Err::Save still fills `out`.
Err fetchList(const std::string& dir, dect2::SwList l, const std::string& season, const std::string& day, const Fetch& fetch, std::atomic<bool>& cancel, List& out, std::string& detail);
// the user's own schedule file, whichever of the three formats it is
std::vector<dect2::SwSchedEntry> parseUserFile(const std::string& file, const std::string& season);

class Store {
public:
    ~Store() { stop(); }
    void init(const std::string& dir, Fetch fetch = {});   // once: reads the saved lists in the background
    void get(unsigned pick);                               // downloads the lists of this bit mask (bit = SwList); ignored while busy
    void stop();                                           // cancels and joins
    bool busy() const { return busy_; }
    int working() const { return working_; }               // the list being downloaded, -1 none
    uint32_t generation() const { return gen_; }           // changes with every new snapshot
    std::shared_ptr<const Snapshot> snapshot() const;
    Err error(int i, std::string* detail = nullptr) const;
private:
    void publish(int i, std::shared_ptr<const List> l);
    std::string dir_;
    Fetch fetch_;
    std::thread th_;
    std::atomic<bool> cancel_{false}, busy_{false};
    std::atomic<int> working_{-1};
    std::atomic<uint32_t> gen_{0};
    mutable std::mutex m_;
    std::shared_ptr<const Snapshot> snap_ = std::make_shared<Snapshot>();
    Err err_[kLists] = {};
    std::string detail_[kLists];
};
Store& store();

// sw_lists_ui.cpp: the "Get shortwave schedules" button, its ticks, progress, dates and credits (the Frequencies window and the station card)
void panel();
void ensureLoaded();

} // namespace swlists
