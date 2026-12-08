// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Service information, EN 300 401 clause 8.1. Clause numbers are those of V2.1.1; "V1.4.1" marks the features only that edition describes.
#include "dab_fig_reader.h"
#include "dect2/dab/dab_fm_ann.h"
#include <algorithm>
#include <cstdlib>

namespace dect2::figdec {
namespace {

template <class T> void addOnce(std::vector<T>& v, const T& x) {
    if (std::find(v.begin(), v.end(), x) == v.end()) v.push_back(x);
}

std::string announcementList(unsigned flags) {
    std::string s;
    for (int i = 0; i < 16; i++)
        if (flags >> i & 1) s += (s.empty() ? "" : ", ") + std::string(dabAnnouncementName(i));
    return s.empty() ? "none" : s;
}

int signed16(uint32_t v) { return (int)(v & 0x7FFF) - (int)(v & 0x8000); }

// 8.1.2 Service component language
void language(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t h = b.u8();
        const bool longForm = (h & 0x80) != 0;
        const uint32_t id = longForm ? (h & 0x0F) << 8 | b.u8() : h & 0x3F;
        const uint32_t lang = b.u8();
        if (!b.ok()) return;
        f.line(0, "%s=0x%02X, Language=0x%X %s", longForm ? "SCId" : "SubChannel ID", id, lang, dabLanguageName((int)lang));
        if (f.info && !longForm) f.info->subLanguage[(int)id] = (int)lang;
    }
}

// 8.1.15 Service linking information
void linking(Fig& f, Bytes& b) {
    const bool wide = f.rec.pd != 0;
    while (b.left()) {
        const uint32_t w = b.u16();
        if (!b.ok()) return;
        const bool listed = (w & 0x8000) != 0, active = (w & 0x4000) != 0, hard = (w & 0x2000) != 0, intl = (w & 0x1000) != 0;
        const int lsn = (int)(w & 0x0FFF);
        f.line(0, "LSN=0x%03X, %s, %s link, %s", lsn, active ? "active" : "inactive", hard ? "hard" : "soft", intl ? "international" : "national");
        DabFicInfo::Link* link = nullptr;
        if (f.info) {
            for (auto& l : f.info->links)
                if (l.lsn == lsn && l.hard == hard && l.intl == intl) link = &l;
            if (!link) { f.info->links.push_back({lsn, active, hard, intl, {}}); link = &f.info->links.back(); }
            else link->active = active;
        }
        if (!listed) continue;   // a change event or a database with no list
        const uint32_t q = b.u8();
        if (!b.ok()) return;
        f.line(1, "IdLQ=%u, identifiers=%u", q >> 5 & 3, q & 0x0F);
        for (unsigned i = 0; i < (q & 0x0F); i++) {
            const bool withEcc = !wide && intl;
            const uint32_t ecc = withEcc ? b.u8() : 0, id = b.sid(wide);
            if (!b.ok()) return;
            if (withEcc) f.line(2, "ECC=0x%02X, Id=0x%04X", ecc, id);
            else f.line(2, "Id=0x%0*X", wide ? 8 : 4, id);
            if (link) addOnce(link->ids, id);
        }
    }
}

// 8.1.3.2 Country, LTO and International table
void country(Fig& f, Bytes& b) {
    const uint32_t h = b.u8(), ecc = b.u8(), table = b.u8();
    if (!b.ok()) return;
    const uint32_t lto = h & 0x3F;
    const int half = (lto & 0x20) ? -(int)(lto & 0x1F) : (int)(lto & 0x1F);
    f.line(0, "Ensemble LTO=0x%X UTC%c%d:%02d", lto, half < 0 ? '-' : '+', std::abs(half) / 2, std::abs(half) % 2 * 30);
    f.line(0, "Ensemble ECC=0x%02X", ecc);
    f.line(0, "International table=%u", table);
    if (std::abs(half) > 31 || table == 0) f.error("reserved country or time offset value");
    if (f.info) {
        f.info->hasLto = f.info->hasEcc = true;
        f.info->ltoHalfHours = half;
        f.info->ecc = (int)ecc;
        f.info->intlTable = (int)table;
    }
    if (!(h & 0x80)) return;
    while (b.left()) {   // services whose ECC is not the ensemble's
        const uint32_t n = b.u8() >> 6, other = b.u8();
        if (!b.ok()) return;
        f.line(0, "Extended field: ECC=0x%02X", other);
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t sid = b.u16();
            if (!b.ok()) return;
            f.line(1, "Service ID=0x%04X", sid);
        }
    }
}

// 8.1.3.1 Date and time
void dateTime(Fig& f, Bytes& b) {
    const uint32_t w = b.u32();
    if (!b.ok()) return;
    const int mjd = (int)(w >> 14 & 0x1FFFF);
    const bool longForm = (w >> 11 & 1) != 0;
    const int hour = (int)(w >> 6 & 0x1F), minute = (int)(w & 0x3F);
    int second = -1, ms = 0;
    if (longForm) {
        const uint32_t s = b.u16();
        if (!b.ok()) return;
        second = (int)(s >> 10);
        ms = (int)(s & 0x3FF);
    }
    // calendar date from the day count; MJD 40587 is 1 January 1970, a Thursday
    const long days = (long)mjd - 40587;
    const long z = days + 719468, era = (z >= 0 ? z : z - 146096) / 146097;
    const long doe = z - era * 146097, yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long doy = doe - (365 * yoe + yoe / 4 - yoe / 100), mp = (5 * doy + 2) / 153;
    const int day = (int)(doy - (153 * mp + 2) / 5 + 1), month = (int)(mp < 10 ? mp + 3 : mp - 9);
    const int year = (int)(yoe + era * 400 + (month <= 2));
    static const char* const dayNames[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};
    static const char* const monthNames[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    f.line(0, "MJD=%d %s %s %d %d", mjd, dayNames[((days + 4) % 7 + 7) % 7], monthNames[month - 1], day, year);
    f.line(0, "LSI=%u", w >> 13 & 1);
    if (longForm) f.line(0, "UTC Time=%02d:%02d:%02d.%d", hour, minute, second, ms);
    else f.line(0, "UTC Time=%02d:%02d", hour, minute);
    if (hour > 23 || minute > 59 || second > 60 || ms > 999) f.error("time of day out of range");
    if (f.info) {
        f.info->hasTime = true;
        f.info->mjd = mjd;
        f.info->hour = hour;
        f.info->minute = minute;
        f.info->second = second;
    }
}

double latitude(int steps, int bits) { return steps * 90.0 / (double)(1 << bits); }
double longitude(int steps, int bits) { return steps * 180.0 / (double)(1 << bits); }

// V1.4.1 8.1.16.1 Region definition
void region(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t w = b.u16();
        if (!b.ok()) return;
        const uint32_t gaty = w >> 12;
        DabFicInfo::Region g;
        g.global = (w >> 11 & 1) != 0;
        g.id = (int)(w & 0x7FF);
        f.line(0, "RegionId=0x%03X, %s coverage, GATy=%u", g.id, g.global ? "global" : "ensemble", gaty);
        if (gaty == 0) {   // TII list
            const uint32_t len = b.u8() & 0x1F;
            Bytes list = b.take(len);
            while (list.left()) {
                const int mainId = (int)(list.u8() & 0x7F);
                Bytes subs = list.take(list.u8() & 0x1F);
                if (!list.ok()) break;
                uint32_t acc = 0;
                int have = 0;
                while (subs.left()) {
                    acc = (acc << 8 | subs.u8()) & 0xFFFF;
                    for (have += 8; have >= 5; have -= 5) {
                        const int sub = (int)(acc >> (have - 5) & 0x1F);
                        if (!sub) continue;   // padding: no transmitter has SubId 0
                        f.line(1, "MainId=%d, SubId=%d", mainId, sub);
                        g.tii.push_back({mainId, sub});
                    }
                }
            }
            if (!b.ok() || !list.ok()) { f.error("TII list cut short"); return; }
        } else if (gaty == 1) {   // rectangle
            const int lat = signed16(b.u16()), lng = signed16(b.u16());
            const uint32_t a = b.u8(), m = b.u8(), c = b.u8();
            if (!b.ok()) return;
            g.hasBox = true;
            g.lat = latitude(lat, 15);
            g.lng = longitude(lng, 15);
            g.extLat = latitude((int)(a << 4 | m >> 4), 15);
            g.extLng = longitude((int)((m & 0x0F) << 8 | c), 15);
            f.line(1, "latitude=%.4f, longitude=%.4f", g.lat, g.lng);
            f.line(1, "extent: latitude=%.4f, longitude=%.4f", g.extLat, g.extLng);
        } else {
            f.error("reserved geographical area type");
            return;
        }
        if (!f.info || (g.tii.empty() && !g.hasBox)) continue;
        auto it = std::find_if(f.info->regions.begin(), f.info->regions.end(), [&](const DabFicInfo::Region& r) { return r.id == g.id; });
        if (it == f.info->regions.end()) { f.info->regions.push_back(g); continue; }
        for (const auto& t : g.tii) addOnce(it->tii, t);
        if (g.hasBox) { it->hasBox = true; it->lat = g.lat; it->lng = g.lng; it->extLat = g.extLat; it->extLng = g.extLng; }
    }
}

// V1.4.1 8.1.4 Programme number
void programmeNumber(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t sid = b.u16(), pnum = b.u16(), flags = b.u8();
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%04X", sid);
        f.line(1, "PNum: day=%u %02u:%02u", pnum >> 11, pnum >> 6 & 0x1F, pnum & 0x3F);
        f.line(1, "continuation=%u, update=%u", flags >> 1 & 1, flags & 1);
        if (flags & 1) {
            const uint32_t newSid = b.u16(), newPnum = b.u16();
            if (!b.ok()) return;
            f.line(1, "new Service ID=0x%04X, new PNum: day=%u %02u:%02u", newSid, newPnum >> 11, newPnum >> 6 & 0x1F, newPnum & 0x3F);
        }
    }
}

// 8.1.5 Programme type (the language and coarse code bytes are the V1.4.1 form)
void programmeType(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t sid = b.u16(), h = b.u8();
        const bool hasLang = (h & 0x20) != 0, hasCoarse = (h & 0x10) != 0;
        const uint32_t lang = hasLang ? b.u8() : 0, code = b.u8() & 0x1F, coarse = hasCoarse ? b.u8() : 0;
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%04X, %s", sid, (h & 0x80) ? "dynamic" : "static");
        if (hasLang) f.line(1, "Language=0x%X %s", lang, dabLanguageName((int)lang));
        f.line(1, "Int code=%u %s", code, dabPtyName(f.ctx.intlTable, (int)code));
        if (hasCoarse) f.line(1, "Coarse code=%u", coarse & 0x1F);
        if (f.info) {
            f.info->pty[sid] = (int)code;
            if (hasLang) f.info->language[sid] = (int)lang;
        }
    }
}

// 8.1.6.1 Announcement support
void announcementSupport(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t sid = b.u16(), asu = b.u16(), n = b.u8() & 7;
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%04X", sid);
        f.line(1, "ASu=0x%04X %s", asu, announcementList(asu).c_str());
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t c = b.u8();
            if (!b.ok()) return;
            f.line(1, "Cluster ID=0x%02X", c);
        }
        if (f.info) f.info->announce[sid] = asu;
    }
}

// 8.1.6.2 Announcement switching
void announcementSwitching(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t cluster = b.u8(), asw = b.u16(), s = b.u8();
        const uint32_t reg = (s & 0x40) ? b.u8() & 0x3F : 0;
        if (!b.ok()) return;
        f.line(0, "Cluster ID=0x%02X", cluster);
        f.line(1, "ASw=0x%04X %s", asw, announcementList(asw).c_str());
        f.line(1, "%s, SubChannel ID=0x%02X", (s & 0x80) ? "new" : "ongoing", s & 0x3F);
        if (s & 0x40) f.line(1, "RegionId lower part=%u", reg);
    }
}

// 8.1.4 Service component information
void componentInformation(Fig& f, Bytes& b) {
    const bool wide = f.rec.pd != 0;
    static const char* const changes[] = {"identity change", "addition", "removal", "removal from all ensembles"};
    while (b.left()) {
        const uint32_t sid = b.sid(wide), h = b.u8();
        const uint32_t sc = (h & 1) ? b.u8() : 0;
        const uint32_t hi = b.u8(), when = hi << 16 | b.u16();
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%0*X, SCIdS=%u", wide ? 8 : 4, sid, h >> 4);
        f.line(1, "change: %s, part time=%u", changes[h >> 2 & 3], h >> 1 & 1);
        if (h & 1) {
            const int ty = (int)(sc & 0x3F);
            f.line(1, "CA=%u, %s", sc >> 7, (sc & 0x40) ? ("DSCTy=" + dataTypeName(ty)).c_str() : ("ASCTy=" + audioTypeName(ty)).c_str());
        }
        f.line(1, "date=%u, time=%02u:%02u:%02u", when >> 19, when >> 14 & 0x1F, when >> 8 & 0x3F, when >> 2 & 0x3F);
        if (when & 2) {
            const uint32_t to = b.sid(wide);
            if (!b.ok()) return;
            f.line(1, "transfer Service ID=0x%0*X", wide ? 8 : 4, to);
        }
        if (when & 1) {
            const uint32_t eid = b.u16();
            if (!b.ok()) return;
            f.line(1, "transfer Ensemble ID=0x%04X", eid);
        }
    }
}

// 8.1.8 Frequency information (R&M values 9, 10 and 12 are V1.4.1)
void frequencies(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t len = b.u16() & 0x1F;   // Rfa, length of the FI list
        Bytes list = b.take(len);
        while (list.left() >= 3) {
            const uint32_t id = list.u16(), h = list.u8();
            const int rm = (int)(h >> 4);
            Bytes freqs = list.take(std::min<size_t>(h & 7, list.left()));
            DabFicInfo::Freq entry;
            entry.rm = rm;
            entry.id = id;
            if (rm == 6 || rm == 14) {   // DRM and AMSS: the high byte of the service identifier comes first
                if (freqs.left()) entry.id |= freqs.u8() << 16;
            }
            const char* what = rm == 0 ? "EId" : rm == 8 ? "RDS PI" : rm == 6 ? "DRM service" : rm == 14 ? "AMSS service" : "identifier";
            f.line(0, "ID field=0x%0*X %s, R&M=%d, continuity=%u", entry.id > 0xFFFF ? 6 : 4, entry.id, what, rm, h >> 3 & 1);
            while (freqs.left()) {
                double khz = 0;
                if (rm == 0) {
                    const uint32_t top = freqs.u8(), v = (top & 7) << 16 | freqs.u16();
                    if (!freqs.ok()) break;
                    khz = v * 16.0;
                    f.line(1, "%.0f kHz, control field=%u", khz, top >> 3);
                } else {
                    if (rm == 8 || rm == 9) khz = 87500.0 + 100.0 * freqs.u8();
                    else if (rm == 10) { const uint32_t v = freqs.u8(); khz = (v < 16 ? 144.0 : 387.0) + 9.0 * v; }
                    else if (rm == 12) khz = 5.0 * freqs.u16();
                    else if (rm == 6) { const uint32_t v = freqs.u16(); khz = (v & 0x7FFF) * ((v & 0x8000) ? 10.0 : 1.0); }
                    else if (rm == 14) khz = freqs.u16() & 0x7FFF;
                    else break;
                    if (!freqs.ok()) break;
                    f.line(1, "%.0f kHz", khz);
                }
                entry.kHz.push_back(khz);
            }
            if (!freqs.ok()) f.error("frequency list cut short");
            if (!f.info || entry.kHz.empty()) continue;
            auto it = std::find_if(f.info->freqs.begin(), f.info->freqs.end(),
                                   [&](const DabFicInfo::Freq& x) { return x.rm == entry.rm && x.id == entry.id; });
            if (it == f.info->freqs.end()) f.info->freqs.push_back(entry);
            else for (double k : entry.kHz) addOnce(it->kHz, k);
        }
    }
}

// V1.4.1 8.1.9 Transmitter identification information database
void transmitters(Fig& f, Bytes& b) {
    const int base = f.rec.oe << 8 | f.rec.pd << 7;
    while (b.left()) {
        const uint32_t h = b.u8();
        const int mainId = (int)(h & 0x7F);
        if (mainId > (f.ctx.mode == 3 ? 5 : 69)) f.error("MainId out of range for the transmission mode");
        if (!(h & 0x80)) {
            const int lat = signed16(b.u16()), lng = signed16(b.u16());
            const uint32_t fine = b.u8();
            if (!b.ok()) return;
            const double la = latitude(lat * 16 + (int)(fine >> 4), 19), lo = longitude(lng * 16 + (int)(fine & 0x0F), 19);
            f.line(0, "MainId=%d", mainId);
            f.line(1, "latitude=%.5f, longitude=%.5f", la, lo);
            if (f.info && !f.rec.oe) {
                auto it = std::find_if(f.info->transmitters.begin(), f.info->transmitters.end(),
                                       [&](const DabFicInfo::Tx& t) { return t.mainId == mainId; });
                if (it == f.info->transmitters.end()) f.info->transmitters.push_back({mainId, la, lo});
                else *it = {mainId, la, lo};
            }
            continue;
        }
        const uint32_t n = b.u8() & 7;
        if (!b.ok()) return;
        f.line(0, "MainId=%d, SubId fields=%u", mainId, n);
        const auto ref = f.ctx.mainPos.find(base | mainId);
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t w = b.u16();
            const int dLat = signed16(b.u16()), dLng = signed16(b.u16());
            if (!b.ok()) return;
            DabFicInfo::SubTx s;
            s.mainId = mainId;
            s.subId = (int)(w >> 11);
            s.delayUs = (int)(w & 0x7FF);
            s.placed = ref != f.ctx.mainPos.end();
            f.line(1, "SubId=%d, TD=%d us", s.subId, s.delayUs);
            f.line(2, "latitude offset=%.5f, longitude offset=%.5f", latitude(dLat, 19), longitude(dLng, 19));
            if (s.placed) {
                s.lat = ref->second.first + latitude(dLat, 19);
                s.lng = ref->second.second + longitude(dLng, 19);
                f.line(2, "latitude=%.5f, longitude=%.5f", s.lat, s.lng);
            }
            if (f.info && !f.rec.oe) {
                auto it = std::find_if(f.info->subTransmitters.begin(), f.info->subTransmitters.end(),
                                       [&](const DabFicInfo::SubTx& t) { return t.mainId == s.mainId && t.subId == s.subId; });
                if (it == f.info->subTransmitters.end()) f.info->subTransmitters.push_back(s);
                else *it = s;
            }
        }
    }
}

// 8.1.10 OE services
void otherEnsembleServices(Fig& f, Bytes& b) {
    const bool wide = f.rec.pd != 0;
    while (b.left()) {
        const uint32_t sid = b.sid(wide), h = b.u8();
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%0*X, CAId=%u", wide ? 8 : 4, sid, h >> 4 & 7);
        for (unsigned i = 0; i < (h & 0x0F); i++) {
            const uint32_t eid = b.u16();
            if (!b.ok()) return;
            f.line(1, "Ensemble ID=0x%04X", eid);
            if (f.info) addOnce(f.info->otherEnsembles[sid], (uint16_t)eid);
        }
    }
}

// 8.1.6.3 OE announcement support
void otherAnnouncementSupport(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t sid = b.u16(), asu = b.u16(), n = (b.u8() & 3) + 1;
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%04X", sid);
        f.line(1, "ASu=0x%04X %s", asu, announcementList(asu).c_str());
        for (uint32_t i = 0; i < n; i++) {
            const uint32_t cluster = b.u8(), eid = b.u16();
            if (!b.ok()) return;
            f.line(1, "OE Cluster ID=0x%02X, Ensemble ID=0x%04X", cluster, eid);
        }
    }
}

// 8.1.6.4 OE announcement switching
void otherAnnouncementSwitching(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t cluster = b.u8(), asw = b.u16(), s = b.u8(), sid = b.u16();
        if (!b.ok()) return;
        f.line(0, "OE Cluster ID=0x%02X", cluster);
        f.line(1, "ASw=0x%04X %s", asw, announcementList(asw).c_str());
        f.line(1, "%s, target Service ID=0x%04X, SCIdS=%u", (s & 0x80) ? "new" : "ongoing", sid, s & 0x0F);
    }
}

// V1.4.1 8.1.11.2.1 FM announcement support
void fmSupport(Fig& f, Bytes& b) {
    // the parser wants the whole data field, header byte included
    for (const auto& s : parseFmSupport(f.rec.data.data(), f.rec.data.size())) {
        f.line(0, "Service ID=0x%04X", s.first);
        for (int pi : s.second.pi) f.line(1, "PI=0x%04X", (unsigned)pi);
        b.take(3 + 2 * s.second.pi.size());
    }
    if (b.left()) f.error("FM announcement support record cut short");
}

// V1.4.1 8.1.11.2.2 FM announcement switching
void fmSwitching(Fig& f, Bytes& b) {
    for (const DabFmSwitch& w : parseFmSwitch(f.rec.data.data(), f.rec.data.size())) {
        f.line(0, "Cluster ID=0x%02X, %s, RegionId lower part=%d, PI=0x%04X", (unsigned)w.cluster, w.newFlag ? "new" : "ongoing", (int)w.region, (unsigned)w.pi);
        b.take(4);
    }
    if (b.left()) f.error("FM announcement switching record cut short");
}

// V1.4.1 8.1.12 FIC re-direction
void redirection(Fig& f, Bytes&) {
    DabFicRedirect r;
    if (!parseFicRedirect(f.rec.data.data(), f.rec.data.size(), r)) { f.error("FIC re-direction field has the wrong length"); return; }
    f.line(0, "FIG type 0 flags=0x%08X", (unsigned)r.type0);
    f.line(0, "FIG type 1 flags=0x%02X", (unsigned)r.type1);
    f.line(0, "FIG type 2 flags=0x%02X", (unsigned)r.type2);
}

} // namespace

bool decodeService(Fig& f, Bytes& b) {
    switch (f.rec.ext) {
        case 5: language(f, b); return true;
        case 6: linking(f, b); return true;
        case 9: country(f, b); return true;
        case 10: dateTime(f, b); return true;
        case 11: region(f, b); return true;
        case 16: programmeNumber(f, b); return true;
        case 17: programmeType(f, b); return true;
        case 18: announcementSupport(f, b); return true;
        case 19: announcementSwitching(f, b); return true;
        case 20: componentInformation(f, b); return true;
        case 21: frequencies(f, b); return true;
        case 22: transmitters(f, b); return true;
        case 24: otherEnsembleServices(f, b); return true;
        case 25: otherAnnouncementSupport(f, b); return true;
        case 26: otherAnnouncementSwitching(f, b); return true;
        case 27: fmSupport(f, b); return true;
        case 28: fmSwitching(f, b); return true;
        case 31: redirection(f, b); return true;
        default: return false;
    }
}

} // namespace dect2::figdec
