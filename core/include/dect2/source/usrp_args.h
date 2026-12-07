// UHD device-argument handling for radios with a damaged USB serial string (#804): pure functions, no UHD needed
#pragma once
#include <string>
#include <vector>

namespace dect2 {

// the value up to the first byte that is not printable ASCII, without trailing spaces or '?' (what libusb puts for a non-ASCII byte)
inline std::string usrpCleanSerial(const std::string& s) {
    size_t n = 0;
    while (n < s.size() && (unsigned char)s[n] >= 0x20 && (unsigned char)s[n] < 0x7f) n++;
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '?')) n--;
    return s.substr(0, n);
}

inline std::string usrpArgsWithoutSerial(const std::string& args) {
    std::string out;
    for (size_t p = 0; p <= args.size();) {
        size_t e = args.find(',', p);
        if (e == std::string::npos) e = args.size();
        const std::string kv = args.substr(p, e - p);
        if (!kv.empty() && kv.rfind("serial=", 0) != 0) out += (out.empty() ? "" : ",") + kv;
        p = e + 1;
    }
    return out;
}

// What to try, in order. UHD compares the serial byte for byte with the radio's, so a damaged descriptor never matches even when the text looks
// clean: a B2xx is then opened without it. Only when it is the one B2xx attached, so another radio is never opened by mistake.
inline std::vector<std::string> usrpOpenAttempts(const std::string& args, bool onlyOneB200) {
    std::vector<std::string> v{args};
    const std::string bare = usrpArgsWithoutSerial(args);
    if (onlyOneB200 && bare != args && ("," + args + ",").find(",type=b200,") != std::string::npos) v.push_back(bare);
    return v;
}

} // namespace dect2
