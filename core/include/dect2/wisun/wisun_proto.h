// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-SUN FAN over the IEEE 802.15.4g SUN FSK PHY: PHR, whitening and FCS, the regional channel plans,
// the 802.15.4-2015 MAC frame with the Wi-SUN information elements, and a frame builder.
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace dect2 {
namespace wisun {

// ---- PHY ----
constexpr uint16_t kSfdUncoded = 0x904E;   // sent most significant bit first
constexpr uint16_t kSfdCoded = 0x6F4E;     // the SFD of a FEC-coded PPDU
constexpr int kUttTypes = 12;

struct Phr {
    bool modeSwitch = false;
    bool fcs2 = false;        // 2-octet FCS instead of 4
    bool whitened = true;
    int length = 0;           // PSDU octets, FCS included
};

Phr parsePhr(uint16_t phr);              // bit 15 is the first on air
uint16_t buildPhr(const Phr& p);
void whiten(uint8_t* d, size_t n);       // PN9, self-inverse
uint32_t crc32(const uint8_t* d, size_t n);
uint16_t crc16(const uint8_t* d, size_t n);
bool fcsOk(const uint8_t* psdu, size_t n, bool fcs2);   // n includes the FCS
void addFcs(std::vector<uint8_t>& psdu, bool fcs2);     // appends the FCS, least significant octet first

// ---- regional band and channel plans ----
struct BandPlan {
    const char* id;
    const char* name;
    int regDomain;
    double loMhz, hiMhz;
    double gapLoMhz, gapHiMhz;   // 0 / 0: no gap
};
const std::vector<BandPlan>& bandPlans();
const BandPlan* bandPlan(const std::string& id);   // nullptr when unknown
const BandPlan& bandPlanFor(double mhz);

struct PhyRate {
    int bitRate = 0;          // bit/s, 0: none
    double modIndex = 0.5;
};
struct ChannelPlan {
    const char* region;       // BandPlan id
    int opClass;
    double ch0Mhz, spacingKhz;
    int channels;
    PhyRate rates[2];
};
const std::vector<ChannelPlan>& channelPlans();
std::vector<ChannelPlan> plansOf(const std::string& region);
int channelOf(const ChannelPlan& p, double mhz);        // -1: no usable channel there
inline double channelMhz(const ChannelPlan& p, int ch) { return p.ch0Mhz + ch * p.spacingKhz / 1000.0; }
bool channelUsable(const ChannelPlan& p, int ch);
const char* regDomainName(int code);

// ---- MAC ----
enum FrameType { Beacon = 0, Data = 1, Ack = 2, Command = 3, Multipurpose = 5, Fragment = 6, Extended = 7 };
const char* frameTypeName(int t);

// Wi-SUN frame type carried in the UTT-IE
enum Utt { PA = 0, PAS = 1, PC = 2, PCS = 3, DataFrame = 4, AckFrame = 5, Eapol = 6, LPA = 7, LPAS = 8, LPC = 9, LPCS = 10, ExtData = 11 };
const char* uttName(int t);
const char* uttShort(int t);

// unicast (US-IE) or broadcast (BS-IE) hopping schedule
struct Schedule {
    bool present = false;
    uint32_t bcastIntervalMs = 0;
    int bsi = -1;                // broadcast schedule identifier
    int dwellMs = 0;
    int clockDrift = 0;
    int timingAccuracy = 0;
    int chPlan = 0;              // 0 domain + operating class, 1 explicit, 2 domain + plan id
    int chFunction = 0;          // 0 fixed, 1 TR51CF, 2 DH1CF, 3 vendor
    int excluded = 0;            // 0 none, 1 ranges, 2 mask
    int regDomain = -1;
    int opClass = -1;
    int chPlanId = -1;
    double ch0Mhz = 0;
    int spacingCode = -1;        // 0: 200, 1: 400, 2: 600, 3: 100 kHz
    int numChannels = 0;
    int fixedChannel = -1;
    int excludedCount = 0;
};
const char* chFunctionName(int f);
std::string scheduleText(const Schedule& s);

struct Frame {
    bool ok = false;
    int type = 0, version = 0;
    bool secured = false, pending = false, ackReq = false, panCompress = false, seqSuppressed = false, ieList = false;
    int destMode = 0, srcMode = 0;       // 0 none, 2 short, 3 extended
    int seq = -1;
    bool hasDestPan = false, hasSrcPan = false;
    uint16_t destPan = 0, srcPan = 0, destShort = 0, srcShort = 0;
    uint64_t destExt = 0, srcExt = 0;    // EUI-64 values (little endian on air)
    int secLevel = -1, keyIdMode = -1, keyIndex = -1;
    uint32_t frameCounter = 0;
    int utt = -1;
    uint32_t ufsi = 0;
    bool hasBt = false;
    int bsn = 0;
    uint32_t bio = 0;
    int rslDbm = -999;
    bool hasFc = false;
    int txFlow = 0, rxFlow = 0;
    uint64_t eaEui = 0;
    bool hasLbc = false;
    uint32_t lfnBcastMs = 0;
    Schedule us, bs;
    bool hasPanIe = false;
    int panSize = -1, routingCost = -1, tpsVersion = -1;
    bool useParentBs = false, rplRouting = false;
    std::string netName;
    bool hasNetName = false;
    int panVersion = -1;
    bool hasGtkHash = false;
    int lfnVersion = -1;
    std::vector<int> phyModes;
    int mpxId = -1, kmpId = -1, eapolType = -1, eapCode = -1, eapType = -1;
    std::string ies;                     // names of the information elements
    size_t payloadAt = 0, payloadLen = 0;   // inside the MPDU, FCS excluded
    bool encrypted = false;
    std::string info;
};

Frame parse(const uint8_t* mpdu, size_t n);     // MPDU without the FCS
bool decryptFrame(const uint8_t* mpdu, size_t n, const Frame& f, const uint8_t key[16], std::vector<uint8_t>& plain);
std::string srcText(const Frame& f);
std::string dstText(const Frame& f);
std::string euiText(uint64_t eui);

// What to put into a data frame (frame version 2). Used by the test signal and the tests.
struct Build {
    int utt = DataFrame;
    bool secured = false;
    int keyIndex = 1;
    uint32_t frameCounter = 0;
    int seq = -1;                    // -1: sequence number suppressed
    uint64_t src = 0, dst = 0;       // 0: absent
    bool srcPanPresent = false;
    uint16_t pan = 0xFFFF;
    bool ackReq = false;
    uint32_t ufsi = 0;
    bool bt = false;
    int bsn = 0;
    uint32_t bio = 0;
    int rslDbm = -999;
    uint64_t ea = 0;
    bool lbc = false;
    uint32_t lfnBcastMs = 60000;
    Schedule us, bs;
    bool panIe = false;
    int panSize = 0, routingCost = 0, tpsVersion = 1;
    bool useParentBs = true;
    std::string netName;
    int panVersion = -1;
    bool gtkHash = false;
    std::vector<int> phyModes;
    int mpxId = -1, kmpId = -1;
    std::vector<uint8_t> payload;
};
std::vector<uint8_t> buildMpdu(const Build& b);

} // namespace wisun
} // namespace dect2
