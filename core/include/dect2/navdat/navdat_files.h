// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NAVDAT messages out of packets and back (ITU-R M.2010-3 Annex 5): the message head and the file follow each other and are cut into packets.
// A packet that was lost is filled in from a repeat of the same message. There is no check over the whole file, so two warnings that look alike must
// not be mixed: a repeat is merged only when every packet both have is the same.
#pragma once
#include "dect2/navdat/navdat_defs.h"
#include <map>
#include <optional>
#include <utility>

namespace dect2::navdat {

// How many packets of `bytes` bytes hold n bytes: a remainder of bytes - 5 needs two, it fits neither without nor with the padding mark
int packetCount(size_t n, int bytes);
// A message as packets, all with the same toggle bit (invert it for the next message, keep it for a repeat). length and packets of the head are set
// here. Empty when a field of the head is out of range, the file is empty or too long, or the head does not fit in one packet.
std::vector<Bits> splitMessage(MessageHead h, const uint8_t* file, size_t n, int bytes, Assumptions::Crc c, bool toggle, int firstId = 0);

struct Received {
    uint32_t id = 0;                   // stays the same when a repeat adds to it; 0 while it is on the air for the first time
    bool hasHead = false;              // false: a fragment, its first packet was lost and nothing that is known fits
    MessageHead head;                  // of the last broadcast heard
    int count = 0;                     // packets of the message, 0 for a fragment
    int packetBytes = 0;
    std::map<int, std::vector<uint8_t>> parts;   // the bytes of the file by packet, without the head. A fragment: by packet ID, running on after 1023
    size_t held = 0;                   // bytes in parts
    int heard = 1;                     // broadcasts it was put together from
    bool complete = false;
    bool ended = false;                // a fragment: it has the last packet
    int firstId = 0;                   // packet ID of its first packet
    uint64_t firstSlot = 0, lastSlot = 0;        // packet slots since the start
    int missing() const { return count - (int)parts.size(); }
    std::vector<uint8_t> data() const;           // the file; what there is of it when it is not complete
    // The text, with `gap` where packets are missing. "" for a file, an encrypted message (it is kept as it was received) and a fragment (its kind is unknown)
    std::string text(Assumptions::Text t, const std::string& gap = " [...] ") const;
};

class Reassembler {
public:
    struct Limits { size_t maxBytes = 64u << 20, maxMessages = 200, maxFragments = 16; };
    Reassembler() = default;
    explicit Reassembler(const Limits& l) : lim_(l) {}

    enum class Slot : uint8_t { Bad, Filler, Packet };
    // Every packet slot in turn, also the bad ones: the place of a packet in its file comes from counting. bits: bytes * 8, or null when there are none
    Slot slot(const uint8_t* bits, int bytes, Assumptions::Crc c);
    void gap();                        // an unknown number of slots was lost, or the broadcast ended: what was on the air is put away as it is

    const Received* current() const { return cur_ ? &cur_->m : nullptr; }       // on the air now; moves to messages() after its last slot
    const std::vector<Received>& messages() const { return messages_; }         // the last one heard is at the end
    const std::vector<Received>& fragments() const { return fragments_; }
    const Received* find(uint32_t id) const;
    std::vector<uint32_t> takeCompleted() { return std::exchange(completed_, {}); }   // messages complete since the last call, each once
    uint64_t revision() const { return rev_; }                                  // changes with everything above
    void clear();
    void restore(std::vector<Received> messages, std::vector<Received> fragments);   // from a file, instead of what is there; what cannot be is left out
private:
    struct Run { Received m; bool toggle = false; uint64_t slot0 = 0; };        // one broadcast of a message
    void take(const PacketHeader& h, std::vector<uint8_t>& useful, int bytes, Assumptions::Crc c);
    bool add(Run& r, const PacketHeader& h, std::vector<uint8_t>& useful);
    bool over(const Run& r) const;
    void finish(std::optional<Run>& r);
    void storeMessage(Received m);
    void storeFragment(Received f);
    bool place(Received& f);
    void merge(size_t at, Received& m, int shift);
    void settle(Received& m);
    void tidy();
    void trim();

    Limits lim_;
    std::optional<Run> cur_, alt_;     // alt_: packets that do not belong to cur_; it takes over with its second one
    std::vector<Received> messages_, fragments_;
    std::vector<uint32_t> completed_;
    uint64_t slots_ = 0, rev_ = 0;
    uint32_t lastId_ = 0;
};

} // namespace dect2::navdat
