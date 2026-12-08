// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Multiplex configuration information, EN 300 401 clause 6.
#include "dab_fig_reader.h"
#include <algorithm>

namespace dect2::figdec {
namespace {

// 6.4.1 Ensemble information
void ensemble(Fig& f, Bytes& b) {
    const uint32_t eid = b.u16(), hi = b.u8(), low = b.u8();
    if (!b.ok()) return;
    const int change = (int)(hi >> 6), alarm = (int)(hi >> 5 & 1), cifHigh = (int)(hi & 0x1F);
    f.line(0, "Ensemble ID=0x%04X", eid);
    f.line(1, "Country ID=%u", eid >> 12);
    f.line(1, "Ensemble reference=%u", eid & 0xFFF);
    f.line(0, "Change flags=%d", change);
    f.line(0, "Alarm flag=%d", alarm);
    f.line(0, "CIF Count=%d/%u", cifHigh, low);
    if (cifHigh >= 20 || low >= 250) f.error("CIF count out of range");
    if (change) {
        const uint32_t at = b.u8();
        if (b.ok()) f.line(0, "Occurrence change=%u", at);
    }
    if (f.info) {
        f.info->country = (int)(eid >> 12);
        f.info->eref = (int)(eid & 0xFFF);
        f.info->alarm = alarm != 0;
        f.info->cifHigh = cifHigh;
        f.info->cifLow = (int)low;
    }
}

// 6.2.1 Basic sub-channel organization
void subChannels(Fig& f, Bytes& b) {
    // Table 8, the short form: size in capacity units, protection level and kbit/s per table index
    static const struct { uint16_t size; uint8_t level; uint16_t kbps; } uep[64] = {
        {16,5,32},{21,4,32},{24,3,32},{29,2,32},{35,1,32},{24,5,48},{29,4,48},{35,3,48},{42,2,48},{52,1,48},{29,5,56},{35,4,56},{42,3,56},{52,2,56},
        {32,5,64},{42,4,64},{48,3,64},{58,2,64},{70,1,64},{40,5,80},{52,4,80},{58,3,80},{70,2,80},{84,1,80},{48,5,96},{58,4,96},{70,3,96},{84,2,96},
        {104,1,96},{58,5,112},{70,4,112},{84,3,112},{104,2,112},{64,5,128},{84,4,128},{96,3,128},{116,2,128},{140,1,128},{80,5,160},{104,4,160},
        {116,3,160},{140,2,160},{168,1,160},{96,5,192},{116,4,192},{140,3,192},{168,2,192},{208,1,192},{116,5,224},{140,4,224},{168,3,224},
        {208,2,224},{232,1,224},{128,5,256},{168,4,256},{192,3,256},{232,2,256},{280,1,256},{160,5,320},{208,4,320},{280,2,320},{192,5,384},
        {280,3,384},{416,1,384}};
    while (b.left()) {
        const uint32_t w = b.u16(), p = b.u8();
        const unsigned id = w >> 10, start = w & 0x3FF;
        unsigned size = 0;
        if (p & 0x80) {
            const unsigned option = p >> 4 & 7, level = p >> 2 & 3;
            size = (p & 3) << 8 | b.u8();
            if (!b.ok()) return;
            if (option > 1) {
                f.line(0, "Subch=0x%X, start_addr=%u, long form, option=%u (reserved)", id, start, option);
                f.error("reserved protection option");
                continue;
            }
            f.line(0, "Subch=0x%X, start_addr=%u, long form, EEP=%u-%c, subch size=%u", id, start, level + 1, option ? 'B' : 'A', size);
            // capacity units per step of 8 kbit/s (set A) or 32 kbit/s (set B), tables 9 and 10
            static const unsigned cu[2][4] = {{12, 8, 6, 4}, {27, 21, 18, 15}};
            if (size && size % cu[option][level] == 0) f.line(1, "bit rate=%u kbit/s", size / cu[option][level] * (option ? 32 : 8));
            else f.error("sub-channel size does not fit its protection level");
        } else {
            if (!b.ok()) return;
            const unsigned index = p & 0x3F;
            if (p & 0x40) {
                f.line(0, "Subch=0x%X, start_addr=%u, short form, table switch=1 (reserved), index=%u", id, start, index);
                continue;
            }
            size = uep[index].size;
            f.line(0, "Subch=0x%X, start_addr=%u, short form, UEP=%u, subch size=%u", id, start, uep[index].level, size);
            f.line(1, "table index=%u, bit rate=%u kbit/s", index, uep[index].kbps);
        }
        if (start + size > 864) f.error("sub-channel ends beyond the 864 capacity units");
    }
}

// 6.3.1 Basic service and service component definition
void services(Fig& f, Bytes& b) {
    const bool wide = f.rec.pd != 0;
    while (b.left()) {
        const uint32_t sid = b.sid(wide), h = b.u8();
        if (!b.ok()) return;
        const unsigned count = h & 0x0F;
        f.line(0, "Service ID=0x%0*X", wide ? 8 : 4, sid);
        f.line(1, "CAId=%u, components=%u", h >> 4 & 7, count);
        for (unsigned i = 0; i < count; i++) {
            const uint32_t w = b.u16();
            if (!b.ok()) return;
            const unsigned tmid = w >> 14;
            const char* primary = (w & 2) ? "true" : "false";
            f.line(1, "Component %u: TMId=%u", i, tmid);
            if (tmid == 0 || tmid == 1) {
                if (tmid == 0) f.line(2, "ASCTy=%s", audioTypeName((int)(w >> 8 & 0x3F)).c_str());
                else f.line(2, "DSCTy=%s", dataTypeName((int)(w >> 8 & 0x3F)).c_str());
                f.line(2, "SubChannel ID=0x%02X", w >> 2 & 0x3F);
            } else if (tmid == 3) {
                f.line(2, "SCId=0x%03X", w >> 2 & 0xFFF);
            } else {
                f.line(2, "reserved transport");
            }
            f.line(2, "primary=%s, CA=%u", primary, w & 1);
        }
    }
}

// 6.3.2 Service component in packet mode
void packetComponents(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t a = b.u16(), t = b.u8(), w = b.u16();
        const uint32_t caorg = (a & 1) ? b.u16() : 0;
        if (!b.ok()) return;
        f.line(0, "SCId=0x%03X", a >> 4);
        f.line(1, "data groups=%s, DSCTy=%s", (t & 0x80) ? "no" : "yes", dataTypeName((int)(t & 0x3F)).c_str());
        f.line(1, "SubChannel ID=0x%02X, packet address=%u", w >> 10, w & 0x3FF);
        if (a & 1) f.line(1, "CAOrg=0x%04X", caorg);
    }
}

// 6.3.3 Service component with conditional access in stream mode
void streamCa(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t s = b.u8(), caorg = b.u16();
        if (!b.ok()) return;
        f.line(0, "SubChannel ID=0x%02X, CAOrg=0x%04X", s & 0x3F, caorg);
    }
}

// 6.4.2 Configuration information
void configuration(Fig& f, Bytes& b) {
    const uint32_t w = b.u16();
    if (!b.ok()) return;
    f.line(0, "Services=%u", w >> 10);
    f.line(0, "Reconfiguration count=%u", w & 0x3FF);
    if (f.info && !f.rec.cn) {
        f.info->services = (int)(w >> 10);
        f.info->reconfCount = (int)(w & 0x3FF);
    }
}

// 6.3.5 Service component global definition
void globalDefinition(Fig& f, Bytes& b) {
    const bool wide = f.rec.pd != 0;
    while (b.left()) {
        const uint32_t sid = b.sid(wide), h = b.u8(), s = b.u8();
        const bool longForm = (s & 0x80) != 0;
        const uint32_t low = longForm ? b.u8() : 0;
        if (h & 0x80) b.u8();   // Rfa
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%0*X, SCIdS=%u", wide ? 8 : 4, sid, h & 0x0F);
        if (longForm) f.line(1, "SCId=0x%03X", (s & 0x0F) << 8 | low);
        else f.line(1, "SubChannel ID=0x%02X", s & 0x3F);
    }
}

// 6.3.6 User application information
void userApplications(Fig& f, Bytes& b) {
    const bool wide = f.rec.pd != 0;
    while (b.left()) {
        const uint32_t sid = b.sid(wide), h = b.u8();
        if (!b.ok()) return;
        f.line(0, "Service ID=0x%0*X, SCIdS=%u", wide ? 8 : 4, sid, h >> 4);
        for (unsigned i = 0; i < (h & 0x0F); i++) {
            const uint32_t w = b.u16();
            Bytes data = b.take(w & 0x1F);
            if (!b.ok()) return;
            const int type = (int)(w >> 5);
            f.line(1, "User application 0x%03X %s, %u data bytes", type, dabUserAppName(type).c_str(), w & 0x1F);
            // programme services carry the application in X-PAD, so the data starts with how it is carried there
            if (!wide && data.left() >= 2) {
                const uint32_t x = data.u8(), y = data.u8();
                f.line(2, "X-PAD application type=%u, data groups=%s, DSCTy=%s, CA=%u", x & 0x1F, (y & 0x80) ? "no" : "yes",
                       dataTypeName((int)(y & 0x3F)).c_str(), x >> 7);
                if ((x & 0x40) && data.left() >= 2) f.line(2, "CAOrg=0x%04X", data.u16());
            }
            if (data.left()) {
                std::string hex;
                static const char digits[] = "0123456789ABCDEF";
                while (data.left()) { const uint32_t v = data.u8(); hex += ' '; hex += digits[v >> 4]; hex += digits[v & 15]; }
                f.line(2, "application data:%s", hex.c_str());
            }
            if (f.info && !f.rec.cn) {
                auto& apps = f.info->userApps[sid];
                if (std::find(apps.begin(), apps.end(), type) == apps.end()) apps.push_back(type);
            }
        }
    }
}

// 6.2.2 FEC sub-channel organization
void packetFec(Fig& f, Bytes& b) {
    while (b.left()) {
        const uint32_t v = b.u8();
        f.line(0, "SubChannel ID=0x%02X, FEC scheme=%u", v >> 2, v & 3);
        if (f.info && !f.rec.cn) f.info->subFec[(int)(v >> 2)] = (int)(v & 3);
    }
}

} // namespace

bool decodeMux(Fig& f, Bytes& b) {
    switch (f.rec.ext) {
        case 0: ensemble(f, b); return true;
        case 1: subChannels(f, b); return true;
        case 2: services(f, b); return true;
        case 3: packetComponents(f, b); return true;
        case 4: streamCa(f, b); return true;
        case 7: configuration(f, b); return true;
        case 8: globalDefinition(f, b); return true;
        case 13: userApplications(f, b); return true;
        case 14: packetFec(f, b); return true;
        default: return false;
    }
}

} // namespace dect2::figdec
