// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The text form of user defined decoders.
#include "dect2/sensors/subghz_flex.h"
#include "../common/test_util.h"
#include <clocale>
using namespace dect2::subghz;

// feeds the code text to a decoder built from the spec; returns the JSON of its record, or the rejection as text
static std::string run(const std::string& spec, const std::string& code) {
    Device d;
    std::string why;
    if (!makeFlex(spec, d, &why)) return "bad: " + why;
    BitRows rows;
    if (!BitRows::parse(code, rows)) return "bad code";
    std::string json;
    const int got = d.decode(rows, [&](const Record& r) { json = r.json(); });
    return got > 0 ? json : std::to_string(got);
}

int main() {
    std::setlocale(LC_ALL, "de_DE.UTF-8");   // when installed, its decimal comma must not matter
    const std::string base = "n=x,m=OOK_PWM,s=400,l=800,r=7000";

    Device d;
    CHECK(makeFlex("n=x,m=OOK_PPM,s=500,l=1500,r=5000", d), "plain spec");
    CHECK(d.coding == Coding::OokPpm && d.name == "x" && d.num == 0 && d.timing.resetUs == 5000, "device");
    CHECK(makeFlex(" N = y , M = fsk_mc_zerobit , S = 52.5 , R=800 ", d) && d.timing.shortUs == 52.5f && d.coding == Coding::FskMcZerobit, "aliases and case");
    for (const char* bad : {"", "help", "?", "this is not a decoder", "n=x,m=NOPE,s=1,l=2,r=3", "n=x,m=OOK_PPM,s=500us,l=1500,r=5000",
                            "n=x,m=OOK_PPM,s=500,5,l=1500,r=5000", "m=OOK_PPM,s=500,l=1500,r=5000", "n=x,m=OOK_PPM,s=500,l=1500",
                            "n=x,m=OOK_DMC,s=500,l=1000,r=5000", "n=x,m=OOK_PPM,s=1,l=2,r=3,decode_uart=7n1", "n=x,m=OOK_PPM,s=1,l=2,r=3,symbol_one={2}c"}) {
        std::string why;
        Device keep;
        keep.name = "untouched";
        CHECK(!makeFlex(bad, keep, &why) && !why.empty() && keep.name == "untouched", "accepted '%s'", bad);
    }

    // unsafe formats never get as far as printf
    for (const char* fmt : {"%s", "%n", "%*d", "%d%d", "%p", "%100d", "%", "%5.100f"})
        CHECK(!makeFlex(base + ",get=@0:{8}:id:" + fmt, d), "format %s", fmt);
    std::string r = run(base + ",unique,get=@0:{8}:id:%04lX%%", "{16}a5c3");
    CHECK(r == "{\"model\":\"x\",\"count\":1,\"num_rows\":1,\"len\":16,\"data\":\"a5c3\",\"id\":\"00A5%\"}", "format: %s", r.c_str());
    r = run(base + ",unique,get=@0:{8}:v:%.1f", "{8}0a");
    CHECK(r.find("\"v\":\"10.0\"") != std::string::npos, "float format: %s", r.c_str());

    // a map holds ':' of its own; masks collect only the bits under their ones
    r = run(base + ",unique,get=@8:{4}:button:[1:on 0x2:off],get={16}0xf00f:@0:m,get=@8:{4}:other:[7:no]", "{16}a523");
    CHECK(r.find("\"button\":\"off\"") != std::string::npos && r.find("\"m\":163") != std::string::npos && r.find("\"other\":2") != std::string::npos, "get: %s", r.c_str());
    CHECK(!makeFlex(base + ",get=@0:{8}", d) && !makeFlex(base + ",get=@0:name", d), "a get needs a name and bits");
    std::string many = base;
    for (int i = 0; i < 13; i++) many += ",get={4}:a";
    CHECK(!makeFlex(many, d), "13 getters");

    r = run(base, "{8}ab/{0}0");
    CHECK(r == "{\"model\":\"x\",\"count\":2,\"num_rows\":2,\"rows\":[{\"len\":8,\"data\":\"ab\"},{\"len\":0,\"data\":\"\"}],\"codes\":[\"{8}ab\",\"{0}0\"]}", "default: %s", r.c_str());
    r = run(base + ",match={8}0xab,repeats>=2,countonly", "{8}ab/{8}ab/{8}cd");
    CHECK(r == "{\"model\":\"x\",\"count\":2}", "match: %s", r.c_str());
    CHECK(run(base + ",match={8}0xab", "{8}cd") == std::to_string(kRejectNotMine), "no match");
    CHECK(run(base + ",repeats>=3", "{8}ab/{8}ab") == std::to_string(kRejectLength), "too few repeats");
    CHECK(run(base + ",bits>=9", "{8}ab") == std::to_string(kRejectLength) && run(base + ",bits<=7", "{8}ab") == std::to_string(kRejectLength), "bits");
    CHECK(run(base + ",rows=2", "{8}ab") == std::to_string(kRejectLength), "rows");
    r = run(base + ",unique,invert,preamble={4}5", "{16}a5c3");   // inverted 5a3c, cut after the first 0101
    CHECK(r.find("\"len\":12,\"data\":\"a3c\"") != std::string::npos, "preamble: %s", r.c_str());
    r = run(base + ",unique,decode_mc", "{8}59");
    CHECK(r.find("\"len\":4,\"data\":\"d\"") != std::string::npos, "manchester: %s", r.c_str());
    return testSummary("sensors_sg_flex");
}
