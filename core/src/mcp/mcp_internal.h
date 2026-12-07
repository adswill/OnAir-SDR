// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Shared by mcp_server.cpp (protocol) and mcp_tools.cpp (the tools).
#pragma once
#include "dect2/mcp/mcp.h"
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace dect2 {
namespace mcp {

struct ToolError : std::runtime_error { using std::runtime_error::runtime_error; };

struct ToolCtx {
    RemoteApiHost& host;
    Engine* eng;
    Options opt;
    std::function<void(double)> recordingLimit;   // seconds > 0: stop the recording by itself then; 0: forget it (set by the server)
};

struct Tool {
    std::string name, title, description;
    Json schema;                 // JSON Schema of the arguments
    bool readOnly = false;       // annotations (MCP 2025-03-26)
    bool destructive = false;
    bool idempotent = false;
    bool openWorld = false;
    bool needsTx = false;        // listed and callable only when Options::allowTx
    std::function<Json(ToolCtx&, const Json&)> fn;
};

const std::vector<Tool>& allTools();
Json hostJson(const std::string& text);          // parses a host's JSON answer; null on failure
std::string guideText();                          // onair://guide: how an assistant should use the tools
Json modesTable(ToolCtx& c);                      // [{number, id, name, sub, ...}] merged from the host and the mode tables
Json resourceModeInfo(ToolCtx& c, const std::string& idOrName, bool& found);
// What the band plans say about a frequency. want: a plan id or a country code, "none", or "" for the host's setting (RemoteApiHost::bandPlanId),
// then the system language and region. The user's plan answers in "bands"; the other plans only in "other_plans", since plans of different ITU
// regions disagree (70 cm is 430-440 MHz in region 1, 420-450 MHz in region 2). With no plan known, "bands" holds every plan's entry, each with its region.
Json bandPlanAt(ToolCtx& c, double hz, const std::string& want);
// The radio's own DC spike (zero-IF offset, LO leak: HackRF, RTL-SDR) sits on the exact tuned centre. dcGuardHz: how far from the centre a
// narrow line counts as that spike (a HackRF's is about 4 kHz wide with its skirts, wider than a few FFT bins); dcSpikeAt: is a line at
// offsetHz from the centre, bwHz wide, that spike.
double dcGuardHz(double rateHz);
bool dcSpikeAt(double offsetHz, double bwHz, double rateHz);

} // namespace mcp
} // namespace dect2
