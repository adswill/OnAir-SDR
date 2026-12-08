// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The sensor decoder program onair-rtl433 that ships next to OnAir: starting it, feeding it and reading its lines.
// Its command line and text protocol are described in the README of its source folder; only text and sample bytes cross the pipes.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace dect2::sensors {

std::string helperPath();   // "" when it is not there ($ONAIR_RTL433 overrides the search)

// One short run: input goes to stdin, output is everything it printed. False (with err) when it could not be started.
bool helperRun(const std::vector<std::string>& args, const std::string& input, std::string& output, std::string& err);

// A running "onair-rtl433 --pipe". It is started by the first send(), and again after it ends. No call except sync() waits for it.
class HelperLink {
public:
    HelperLink();
    ~HelperLink();
    // the commands that put a program into the wanted state: sent before the next data when they changed, and after a restart
    void setSettings(const std::string& commands);
    // queues commands or data. mayDrop: given up (false) while the program is far behind
    bool send(std::string bytes, bool mayDrop);
    void sendIfRunning(const std::string& commands);
    // sends `commands` and waits until the program has done everything queued so far. False: it is not there, or ended
    bool sync(const std::string& commands, int timeoutMs);
    void take(std::vector<std::string>& lines);   // the lines it printed since the last call
    void clearQueue();                            // drops what has not been written yet
    std::string problem() const;                  // why nothing is decoded, "" when all is well
    void kill();                                  // ends the program (the next send starts a new one)
private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

} // namespace dect2::sensors
