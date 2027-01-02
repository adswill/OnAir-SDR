// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// "IF output of another receiver": the radio's antenna input is fed by the IF output of a bigger receiver (a Rohde & Schwarz PR100, an
// Icom with an IF output, ...). The radio stays on the IF; OnAir tunes the outside receiver to the frequency on the dial and shows the true
// frequency. The mapping between the two is the converter (converter.h, preset "ifrx"); this file is the link that tunes the receiver and
// reads back where it is: R&S SCPI over the network, or any receiver Hamlib knows. Receive only: nothing here can key a transmitter.
//
// One thread per link does all the talking. tune(), takeKnob() and state() never wait for the receiver, and destroying a link does not wait
// for one that is silent. Who tuned last wins: a new tune() is sent at once; a receiver found somewhere else later was turned at its own
// knob, takeKnob() hands that frequency out, and the tune() that brings it back is taken as the answer and not sent.
#pragma once
#include <map>
#include <memory>
#include <string>
#include <thread>

namespace dect2 {

struct RigCat;   // rig_control.h

// What the link needs from a receiver. Only the link's thread calls open / close / setHz / getHz; abort() comes from any thread and ends a
// wait for the receiver early, where that is possible.
struct IfRxDevice {
    virtual ~IfRxDevice() = default;
    virtual bool open(std::string& err) = 0;
    virtual void close() = 0;
    virtual bool setHz(double hz, std::string& err) = 0;
    virtual bool getHz(double& hz, std::string& err) = 0;
    virtual void abort() {}
};

std::unique_ptr<IfRxDevice> makeScpiReceiver(const std::string& host, int port);
std::unique_ptr<IfRxDevice> makeRigReceiver(std::unique_ptr<RigCat> cat, int model, const std::string& path, int baud);   // only ever sets and reads the frequency

constexpr int kScpiPort = 5555;
// "host", "host:port", "[::1]", "[::1]:port"; no port = 5555
bool splitReceiverAddress(const std::string& addr, std::string& host, int& port);
// An SCPI answer to "FREQ?": a number in Hz, or with a unit ("145.5 MHz"); 0 when it is not one
double parseScpiHz(const std::string& line);

struct IfRxState {
    enum Phase { Off, Connecting, Up, Down };
    Phase phase = Off;
    double hz = 0;         // where the receiver says it is (0: not read yet)
    std::string status;    // "" when fine, else what is wrong
};

struct IfRxTiming {
    int pollMs = 500;      // how often the receiver is asked where it is
    int graceMs = 800;     // after a frequency was sent: a receiver still on the old one is given this long
    int retryMs = 1000;    // first wait before connecting again; doubles up to maxRetryMs
    int maxRetryMs = 15000;
    int stopMs = 200;      // the longest the destructor waits for the thread; after that the thread ends by itself
};

class IfRxLink {
public:
    explicit IfRxLink(std::unique_ptr<IfRxDevice> dev, const IfRxTiming& t = {});
    ~IfRxLink();
    IfRxLink(const IfRxLink&) = delete;
    IfRxLink& operator=(const IfRxLink&) = delete;
    void tune(double hz);                                      // the receiver goes there; the same frequency again sends nothing
    bool tuneAndWait(double hz, int ms, std::string& err);     // for a scan, on its own thread: true once the receiver says it is there
    bool takeKnob(double& hz);                                 // the receiver was tuned by somebody else; each finding is handed out once
    IfRxState state() const;
private:
    struct Shared;
    static void run(std::shared_ptr<Shared> s);
    std::shared_ptr<Shared> s_;
    std::thread th_;
};

// The receiver chosen in a radio's settings (TuneSettings::radio) is tuned by OnAir; false for "by hand" and for every other converter
bool ifReceiverSteered(const std::map<std::string, std::string>& radio);
// Which receiver that is ("" when none), to see whether the settings changed
std::string ifReceiverKey(const std::map<std::string, std::string>& radio);
// The link to it. Two users of one receiver (the engine, a scan) share a link; it closes with the last of them.
std::shared_ptr<IfRxLink> ifReceiverLink(const std::map<std::string, std::string>& radio);
// The rule for the two settings that name a place to connect to; "" is allowed (not filled in yet)
bool ifReceiverAddressOk(const std::string& key, const std::string& value);

} // namespace dect2
