// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

#include "sw_lists.h"
#include "dect2/common/diag.h"
#include "dect2/common/exit_stop.h"
#include "dect2/common/thread_name.h"
#include "dect2/common/u8file.h"
#include "dect2/tv/iptv.h"
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace swlists {
namespace {

using dect2::SwList;

constexpr const char* kMagic = "OnAirSw1";

std::string path(const std::string& dir, SwList l) {
    return dir + (l == SwList::Eibi ? "/swsched_eibi.dat" : l == SwList::Hfcc ? "/swsched_hfcc.dat" : "/swsched_aoki.dat");
}

std::tm utcNow() { const std::time_t t = std::time(nullptr); return *std::gmtime(&t); }

// one file: a header line (season, download day), then the download byte for byte, so a newer parser reads it again
bool saveRaw(const std::string& dir, SwList l, const std::string& season, const std::string& day, const std::string& raw) {
    const std::string to = path(dir, l), tmp = to + ".tmp";
    std::error_code ec;
    {
        dect2::SaveStream f(dect2::u8file(tmp), std::ios::binary);
        f << kMagic << ' ' << season << ' ' << day << '\n';
        f.write(raw.data(), (std::streamsize)raw.size());
        f.close();
        if (!f) return false;
    }
    dect2::saveRename(dect2::u8file(tmp), dect2::u8file(to), ec);
    return !ec;
}

bool webFetch(const std::string& url, std::string& body, std::string& err, std::atomic<bool>& cancel) {
    dect2::iptv::HttpOptions o;   // the plain User-Agent "OnAir", nothing about the user
    o.cancel = &cancel;
    dect2::iptv::HttpResult r;
    if (dect2::iptv::httpGetAll(url, o, body, r, 32u << 20)) return true;
    err = r.error;
    return false;
}

}  // namespace

std::string today() {
    const std::tm u = utcNow();
    char b[32];
    std::snprintf(b, sizeof b, "%04d-%02d-%02d", u.tm_year + 1900, u.tm_mon + 1, u.tm_mday);
    return b;
}

std::string currentSeason() {
    const std::tm u = utcNow();
    return dect2::swSeason(u.tm_year + 1900, u.tm_mon + 1, u.tm_mday);
}

const char* website(SwList l) {
    return l == SwList::Eibi ? "http://www.eibispace.de" : l == SwList::Hfcc ? "https://hfcc.org" : "https://www1.s2.starcat.ne.jp/ndxc/";
}

bool loadList(const std::string& dir, SwList l, List& out) {
    std::ifstream f(dect2::u8file(path(dir, l)), std::ios::binary);
    std::string head;
    if (!f || !std::getline(f, head)) return false;
    std::istringstream h(head);
    std::string magic;
    List x;
    if (!(h >> magic >> x.season >> x.downloaded) || magic != kMagic) return false;
    std::stringstream raw;
    raw << f.rdbuf();
    x.entries = dect2::parseSwList(l, raw.str(), x.season, &x.fileDate);
    if (x.entries.empty()) return false;
    out = std::move(x);
    return true;
}

Err fetchList(const std::string& dir, SwList l, const std::string& season, const std::string& day, const Fetch& fetch, std::atomic<bool>& cancel, List& out, std::string& detail) {
    std::string url = dect2::swListUrl(l, season), body;
    detail.clear();
    if (l == SwList::Aoki) {   // the publisher's index page names this season's file
        if (!fetch(url, body, detail, cancel)) return Err::Download;
        url = dect2::swAokiLink(body, season);
        if (url.empty()) return Err::NoLink;
        body.clear();
    }
    if (!fetch(url, body, detail, cancel)) return Err::Download;
    List x;
    x.season = season; x.downloaded = day;
    x.entries = dect2::parseSwList(l, body, season, &x.fileDate);
    if (x.entries.empty()) return Err::NoEntries;   // an error page or a cut archive: the old file stays
    out = std::move(x);
    return saveRaw(dir, l, season, day, body) ? Err::None : Err::Save;
}

std::vector<dect2::SwSchedEntry> parseUserFile(const std::string& file, const std::string& season) {
    std::vector<dect2::SwSchedEntry> out;
    if (file.compare(0, 2, "PK") == 0) {
        out = dect2::parseSwList(SwList::Hfcc, file, season);
        if (!out.empty()) return out;
        // an AOKI archive names its file after its own season, which need not be the present one
        for (size_t p = file.find(".txt"); p != std::string::npos; p = file.find(".txt", p + 4)) {
            if (p < 3) continue;
            std::string s = file.substr(p - 3, 3);
            s[0] = (char)std::tolower((unsigned char)s[0]);
            if ((s[0] != 'a' && s[0] != 'b') || !std::isdigit((unsigned char)s[1]) || !std::isdigit((unsigned char)s[2])) continue;
            out = dect2::parseSwList(SwList::Aoki, file, s);
            if (!out.empty()) return out;
        }
        return out;
    }
    if (file.find("Frequecy List") != std::string::npos) return dect2::parseSwList(SwList::Aoki, file, season);
    size_t lines = 0;
    out = dect2::parseSwList(SwList::Eibi, file, season, nullptr, &lines);
    if (out.size() * 2 > lines) return out;
    for (SwList l : {SwList::Hfcc, SwList::Aoki}) {
        auto v = dect2::parseSwList(l, file, season);
        if (v.size() > out.size()) out = std::move(v);
    }
    return out;
}

void Store::publish(int i, std::shared_ptr<const List> l) {
    auto next = std::make_shared<Snapshot>();
    {
        std::lock_guard<std::mutex> lk(m_);
        for (int k = 0; k < kLists; k++) next->list[k] = snap_->list[k];
    }
    next->list[i] = std::move(l);
    for (const auto& x : next->list) {
        if (!x) continue;
        auto rows = dect2::swToFreqEntries(x->entries);
        next->rows.insert(next->rows.end(), std::make_move_iterator(rows.begin()), std::make_move_iterator(rows.end()));
    }
    std::lock_guard<std::mutex> lk(m_);
    snap_ = std::move(next);
    gen_++;
}

void Store::init(const std::string& dir, Fetch fetch) {
    if (!dir_.empty()) return;
    dir_ = dir;
    fetch_ = fetch ? std::move(fetch) : Fetch(webFetch);
    busy_ = true;
    th_ = dect2::namedThread("onair-swlist", [this] {
        for (int i = 0; i < kLists && !cancel_; i++) {
            auto l = std::make_shared<List>();
            if (loadList(dir_, (SwList)i, *l)) publish(i, std::move(l));
        }
        busy_ = false;
    });
}

void Store::get(unsigned pick) {
    if (dir_.empty() || busy_) return;
    if (th_.joinable()) th_.join();
    cancel_ = false;
    busy_ = true;
    {
        std::lock_guard<std::mutex> lk(m_);
        for (int i = 0; i < kLists; i++) if (pick >> i & 1) { err_[i] = Err::None; detail_[i].clear(); }
    }
    th_ = dect2::namedThread("onair-swlist", [this, pick] {
        for (int i = 0; i < kLists && !cancel_; i++) {
            if (!(pick >> i & 1)) continue;
            working_ = i;
            auto l = std::make_shared<List>();
            std::string detail;
            const Err e = fetchList(dir_, (SwList)i, currentSeason(), today(), fetch_, cancel_, *l, detail);
            if (cancel_) break;
            {
                std::lock_guard<std::mutex> lk(m_);
                err_[i] = e; detail_[i] = detail;
            }
            if (e == Err::Save) DIAG(590357, "The downloaded %s shortwave schedule could not be written to the data folder, so it is gone when the program closes.", dect2::swListName((SwList)i));
            else if (e != Err::None) DIAG(548466, "The %s shortwave schedule was not downloaded (%s), so the list that was there stays.", dect2::swListName((SwList)i), detail.empty() ? "no schedule in the answer" : detail.c_str());
            if (e == Err::None || e == Err::Save) publish(i, std::move(l));
        }
        working_ = -1;
        busy_ = false;
    });
}

void Store::stop() {
    cancel_ = true;
    if (th_.joinable()) th_.join();
    busy_ = false;
}

std::shared_ptr<const Snapshot> Store::snapshot() const {
    std::lock_guard<std::mutex> lk(m_);
    return snap_;
}

Err Store::error(int i, std::string* detail) const {
    std::lock_guard<std::mutex> lk(m_);
    if (detail) *detail = detail_[i];
    return err_[i];
}

Store& store() {
    static Store s;
    static const dect2::exitstop::AtExit stop([] { store().stop(); });   // the thread ends before anything it uses goes away
    return s;
}

} // namespace swlists
