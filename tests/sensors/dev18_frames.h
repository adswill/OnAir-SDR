// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Frames of the batch18 devices as code text, with the record each must give.
#pragma once
#include "dev17_frames.h"

namespace dev18 {

using dev17::bits;
using dev17::num;

struct Frame { unsigned num; std::string code, json; };

inline std::string flip(std::string s) {
    for (char& c : s) c = c == '1' ? '0' : '1';
    return s;
}
inline std::string lsb(unsigned v, int n) {
    std::string s;
    for (int i = 0; i < n; i++) s += (v >> i) & 1 ? '1' : '0';
    return s;
}
inline std::string times(const std::string& s, int n) {
    std::string o = s;
    while (--n) o += "/" + s;
    return o;
}

// ten nibbles as line symbols, then the line code and the slicer sense undone
inline std::string lightwave(const std::vector<int>& nibbles) {
    const int symbols[16] = {0xf6, 0xee, 0xed, 0xeb, 0xde, 0xdd, 0xdb, 0xbe, 0xbd, 0xbb, 0xb7, 0x7e, 0x7d, 0x7b, 0x77, 0x6f};
    std::string line = "1", air;
    for (const int n : nibbles) line += "1" + num((unsigned)symbols[n], 8);
    for (size_t i = 0; i < line.size(); i++)
        if (i + 1 >= line.size() || line[i + 1] != '0') air += line[i];
    return bits(flip(air));
}

inline std::string fs20(const std::vector<unsigned>& bytes) {
    std::string s = num(1, 13);
    for (const unsigned b : bytes) {
        unsigned p = 0;
        for (int i = 0; i < 8; i++) p ^= (b >> i) & 1;
        s += num(b, 8) + num(p, 1);
    }
    return bits(flip(s + "0"));
}

inline std::string insteon(const std::vector<unsigned>& bytes) {
    std::string s = "1100111";
    unsigned index = 31;
    for (const unsigned b : bytes) {
        for (const char c : lsb(index, 5) + lsb(b, 8)) s += c == '1' ? "01" : "10";
        s += "11";
        index = index == 31 ? (unsigned)bytes.size() - 2 : index - 1;
    }
    return bits(flip(s + "00000000"));
}

inline std::string funkbus() {
    std::string s = lsb(4, 4) + lsb(3, 4) + lsb(0x12345, 20) + "00" + "0" + "00" + lsb(5, 3) + lsb(1, 2) + "0" + lsb(2, 2) + "1" + "0";
    unsigned parity = 0, x = 0;
    for (size_t k = 0; k < s.size(); k++) {
        const unsigned bit = s[k] == '1';
        parity ^= bit;
        x ^= bit << (7 - (k & 7));
    }
    const unsigned n = (x >> 4) ^ (x & 15);
    const unsigned check = (n & 8 ? 0xc : 0) ^ (n & 4 ? 0x2 : 0) ^ (n & 2 ? 0x8 : 0) ^ (n & 1 ? 0x3 : 0);
    return bits(s + num(parity, 1) + num(check, 4));
}

inline std::vector<Frame> frames() {
    std::vector<Frame> f;
    f.push_back({58, "{33}ce8e2a6c8", R"({"model":"Blyss-DC5ukwh","id":"ce8e2a6c"})"});
    f.push_back({61, lightwave({1, 2, 3, 1, 0xa, 0xb, 0xc, 0xd, 0xe, 0xf}), R"({"model":"Lightwave-RF","id":"abcdef","subunit":3,"command":1,"parameter":18})"});
    f.push_back({122, fs20({0x12, 0x34, 0x56, 0x11, 0x12 + 0x34 + 0x56 + 0x11 + 6}),
                 R"j({"model":"FS20","housecode":"12131421","address":"2223","command":"on, last value","flags":"(none)","ext":"0","mic":"PARITY"})j"});
    f.push_back({159, insteon({0x43, 0x3f, 0x6b, 0x22, 0x11, 0x78, 0x2b, 0x13, 0x01, 0x35}),
                 R"({"model":"Insteon","from_id":"2B7811","to_id":"226B3F","msg_type":2,"msg_str":"Group Cleanup Direct Message","extended":0,"hopsmax":3,"hopsleft":0,"formatted":"43 : 226B3F : 2B7811 : 13 01  35","payload":"433F6B2211782B130135","cmd_dat":[19,1],"mic":"CRC"})"});
    f.push_back({202, funkbus(), R"({"model":"Funkbus-Remote","id":74565,"battery_ok":1,"command":5,"group":1,"action":2,"repeat":1,"longpress":0,"mic":"CHECKSUM"})"});
    // id 0x1237, whose two low bits belong to the four ones that end the code
    f.push_back({49, times(bits(flip(num(0x1237, 16) + "11")), 5), R"({"model":"Quhwa-Doorbell","id":4663})"});
    f.push_back({62, times("{33}37f62a6c8", 5), R"({"model":"Elro-DB286A","id":"37f62a6c"})"});
    const std::string bell = R"({"model":"Honeywell-ActivLink","subtype":"Doorbell","id":"12345","battery_ok":1,"alert":"Normal","secret_knock":1,"open":-1,"tampered":0,"relay":0,"mic":"PARITY"})";
    f.push_back({115, times("{48}edcbafdfffee", 4), bell});
    f.push_back({116, times("{48}edcbafdfffee", 4), bell});
    f.push_back({46, bits("10101" + num(0x12a34, 20) + "10" "11" "00" "10" "00" "11" "1010"),
                 R"({"model":"HT680-Remote","id":"0x012A34","button1":"PRESSED","button2":"","button3":"","button4":"PRESSED","tristate":"0X0ZZZ01X0Z10Z01ZZ"})"});
    f.push_back({332, bits("1" + num(1234, 12) + "100" "1" "0" "0" "1" "1"), R"({"model":"TR-502MSV","id":1234,"socket_id":"2","command":"ON","mic":"CHECKSUM"})"});
    return f;
}

}  // namespace dev18
