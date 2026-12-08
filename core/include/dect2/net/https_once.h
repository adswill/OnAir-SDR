// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// One https request that stays where it was sent: redirects are never followed, and neither the body nor the headers are written to disk or put
// on a command line. Windows: WinHTTP. Elsewhere: the curl program, fed through pipes.
#pragma once
#include <cstddef>
#include <string>
#include <vector>

namespace dect2 {

struct HttpsOnceRequest {
    std::string method, url, body, contentType, userAgent;
    std::vector<std::string> headers;   // "Name: value"
    int timeoutSec = 20;
    size_t maxReply = 65536;
    bool plainLoopback = false;         // for tests: also take http://127.0.0.1
};

// status 0: no answer (net: 1 name not found, 2 no connection, 3 timed out, 4 other). location: the Location header of the answer, if any.
// body holds at most maxReply + 1 bytes (one more than allowed: too large).
struct HttpsOnceReply { int status = 0; int net = 0; std::string body, detail, location; };

HttpsOnceReply httpsOnce(const HttpsOnceRequest& q);

}  // namespace dect2
