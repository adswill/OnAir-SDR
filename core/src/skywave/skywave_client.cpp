// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Placeholder until the engine link is written: behaves as an installation without the engine.
#include "dect2/skywave/skywave_client.h"

namespace dect2::skywave {

Client& Client::instance() { static Client c; return c; }
std::string Client::enginePath() { return {}; }
bool Client::start(const Setup&, std::string& err) { err = "This installation has no Skywave engine."; return false; }
void Client::stop() {}
bool Client::running() const { return false; }
void Client::configure(const Setup&) {}
void Client::tune(double, double) {}
size_t Client::readIq(std::vector<std::complex<float>>&, double&, double&, int) { return 0; }
void Client::txStart(const TxStart&) {}
void Client::txIq(const std::complex<float>*, size_t) {}
void Client::txKey(bool) {}
void Client::txStop() {}
void Client::sendChat(const std::string&, const std::string&) {}
Snapshot Client::snapshot() const { return {}; }
std::vector<WideSignal> Client::wideSignals() const { return {}; }

}  // namespace dect2::skywave
