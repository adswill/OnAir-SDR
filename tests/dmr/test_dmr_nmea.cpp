// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NMEA 0183 RMC/GGA sentences and the LOCN text position inside DMR short-data messages.
#include "dect2/dmr/dmr_nmea.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
using namespace dect2;

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } } while (0)

static bool near(double a, double b, double eps) { return std::fabs(a - b) <= eps; }
static bool parse(const std::string& s, DmrLocation& l) { return parseDmrNmea(s.data(), s.size(), l); }

int main() {
    DmrLocation l;
    {   // LOCN, from a DSDPlus hex line (radio 10136)
        std::vector<uint8_t> d = {0x00, 0x48, 0x01, 0x5F, 0x5F, 0x08, 0xC0, 0x03, 0x00, 0x38, 0x00, 0x00, 0x00, 0x44, 0x0C, 0x00, 0x27, 0x98,
                                  0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
        const char* t = "A231051311026N4523.0419E00909.88341.5319";
        d.insert(d.end(), t, t + strlen(t));
        d.push_back(0x01);
        d.push_back(0x03);
        CHECK(parseDmrLocn(d.data(), d.size(), l) && l.hasFix, "LOCN not parsed");
        CHECK(near(l.lat, 45.38403, 1e-4) && near(l.lon, 9.16472, 1e-4), "LOCN position %.5f %.5f", l.lat, l.lon);
        CHECK(!parseDmrLocn(d.data(), 30, l), "truncated LOCN parsed");
        const std::string s = "xxS4523.0419W00909.8834yy";
        const std::string pad = "0123456789" + s;
        CHECK(parseDmrLocn((const uint8_t*)pad.data(), pad.size(), l) && l.lat < 0 && l.lon < 0, "S/W letters");
        const std::string junk = "N 45 deg and 1234 digits, E 9 and then more text, nothing here";
        CHECK(!parseDmrLocn((const uint8_t*)junk.data(), junk.size(), l), "text with N and digits parsed as a position");
    }
    {   // a real log message, prefix and quotes around the sentence
        CHECK(parse("DMR TEXT: \"$GNRMC,093919.000,A,5315.93271,N,08332.15710,E,0.00,93.55,241026,,,A*46\"", l), "log sentence not parsed");
        CHECK(near(l.lat, 53.2655452, 1e-5) && near(l.lon, 83.5359517, 1e-5), "position %.7f %.7f", l.lat, l.lon);
        CHECK(near(l.lat, 53.26550, 1e-4) && near(l.lon, 83.53600, 1e-4), "position near the reported one");
        CHECK(l.hasSpeed && near(l.speedMs, 0, 1e-3) && l.hasHeading && near(l.headingDeg, 93.55, 1e-2), "speed %.3f heading %.2f", l.speedMs, l.headingDeg);
        CHECK(!parse("$GNRMC,093919.000,A,5315.93271,N,08332.15710,E,0.00,93.55,241026,,,A*00", l), "wrong checksum accepted");
    }
    {
        CHECK(parse("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W", l), "Trimble example");
        CHECK(near(l.lat, 48.1173, 1e-4) && near(l.lon, 11.5166667, 1e-4), "position %.5f %.5f", l.lat, l.lon);
        CHECK(near(l.speedMs, 11.52355, 1e-3) && near(l.headingDeg, 84.4, 1e-2), "speed %.4f heading %.2f", l.speedMs, l.headingDeg);
    }
    const std::string gga = "$GPGGA,172814.0,3723.46587704,N,12202.26957864,W,2,6,1.2,18.893,M,-25.669,M,2.0,0031";
    {
        CHECK(parse(gga, l), "GGA not parsed");
        CHECK(near(l.lat, 37.3910979, 1e-5) && near(l.lon, -122.0378263, 1e-5), "GGA position %.7f %.7f", l.lat, l.lon);
        CHECK(!l.hasSpeed && !l.hasHeading, "GGA has no speed or heading");
        std::string q0 = gga;
        q0.replace(q0.find(",W,2,"), 5, ",W,0,");
        CHECK(!parse(q0, l), "GGA quality 0 accepted");
        std::string qf = gga;
        qf.replace(qf.find(",W,2,"), 5, ",W,1.5,");
        CHECK(!parse(qf, l), "GGA quality 1.5 accepted");
        CHECK(!parse("$GPRMC,123519,V,4807.038,N,01131.000,E,0,0,230394,,", l), "status V accepted");
    }
    {
        const std::string base = "$GPRMC,123519,A,4807.038,N,01131.000,E,0,0,230394,,";
        for (const char* tail : {"*", "*4", "*ZZ"}) CHECK(!parse(base + tail, l), "malformed checksum '%s' accepted", tail);
        CHECK(!parse("no position here", l), "text without a sentence parsed");
        CHECK(parse("$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39 $GPRMC,123519,A,4807.038,N,01131.000,E,0,0,230394,,", l), "second sentence");
        CHECK(near(l.lat, 48.1173, 1e-4) && near(l.lon, 11.5166667, 1e-4), "second sentence position");
        CHECK(!parse("$GPRMC,123519,A,0000.000,N,00000.000,E,0,0,230394,,", l), "zero position accepted");
        CHECK(!parse("$GPRMC,123519,A,9500.000,N,01131.000,E,0,0,230394,,", l), "latitude 95 accepted");
        CHECK(!parse("$GPRMC,123519,A,5365.000,N,01131.000,E,0,0,230394,,", l), "65 minutes accepted");
        CHECK(!parse("$GPRMC,123519,A,4807.038,N,01199.000,E,0,0,230394,,", l), "longitude 99 minutes accepted");
        CHECK(!parse("$GPRMC,123519,A,nan,N,01131.000,E,0,0,230394,,", l), "nan accepted");
        CHECK(!parse("$GPRMC,123519,A,5315.93X,N,01131.000,E,0,0,230394,,", l), "5315.93X accepted");
        CHECK(!parse("$GPRMC,123519,A,4807.038,,01131.000,,0,0,230394,,", l), "missing hemispheres accepted");
        CHECK(!parseDmrNmea(nullptr, 20, l) && !parse("$GPR", l), "null or short input");
    }
    {   // a buffer with no terminating NUL
        const std::string s = "$GPRMC,123519,A,4807.038,N,01131.000,E,0,0,230394,,";
        char buf[64];
        memset(buf, 'x', sizeof buf);
        memcpy(buf, s.data(), s.size());
        CHECK(parseDmrNmea(buf, s.size(), l) && near(l.lat, 48.1173, 1e-4), "bounded buffer");
    }
    if (fails) { printf("%d nmea checks failed\n", fails); return 1; }
    printf("nmea ok\n");
    return 0;
}
