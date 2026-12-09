// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Sub-GHz sensor decoding engine: bit rows, records, pulse packages, device descriptions and the protocol registry.
//
// Chain: 8-bit IQ -> amplitude envelope and FM discriminator -> pulse packages (subghz_pulse.h) -> each enabled protocol slices a package
// into bit rows according to its coding and timings -> its decoder checks the rows and emits records. Checksum helpers are in
// subghz_check.h, user defined decoders in subghz_flex.h. Times are in microseconds unless stated.
#pragma once
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace dect2::subghz {

// ---------------------------------------------------------------- bit rows

constexpr unsigned kMaxRows = 50;          // storage slots of one message
constexpr unsigned kSlotBits = 1024;       // bits held by one slot; a longer row takes the following slots too
constexpr unsigned kMaxRowBits = 65535;

// One row of bits, MSB first within bytes. Unused bits of the last byte are always zero.
class Row {
public:
    unsigned size() const { return bits_; }
    bool empty() const { return bits_ == 0; }
    unsigned syncs() const { return syncs_; }              // sync markers that preceded this row
    void addSyncMark() { syncs_++; }
    const std::vector<uint8_t>& bytes() const { return data_; }

    void push(int bit);
    void pushBits(uint32_t value, unsigned count);          // the low `count` bits of value, highest first
    void appendNibble(unsigned value);                      // four bits of typed code text, not subject to the noise cut
    void truncate(unsigned bits);
    void resize(unsigned bits);                             // truncates, or pads with zeros
    void clear() { truncate(0); }

    int bit(unsigned pos) const { return pos < bits_ ? (data_[pos >> 3] >> (7 - (pos & 7))) & 1 : 0; }
    uint8_t byteAt(unsigned pos) const;                     // eight bits from any position, zeros past the end
    // `count` bits from `pos` into out, left aligned, unused low bits zero; out holds (count + 7) / 8 bytes
    void extract(unsigned pos, unsigned count, uint8_t* out) const;
    std::vector<uint8_t> extract(unsigned pos, unsigned count) const;

    void invert();
    void reflectBytes();                                    // reverses the bit order within each group of eight (a shorter last group within itself)
    void nrzsDecode();                                      // 1 = same level as the previous bit (the bit before the row is 0)
    void nrzmDecode();                                      // 1 = the level changed

    // position of the first match of the `count` bit pattern at or after `from`, size() when there is none
    unsigned find(const uint8_t* pattern, unsigned count, unsigned from = 0) const;
    unsigned find(const Row& pattern, unsigned from = 0) const;

    // pairs 01 -> 1, 10 -> 0, stops at an equal pair or after maxBits; appends to out and returns the input position reached
    unsigned manchesterDecode(unsigned from, Row& out, unsigned maxBits = kMaxRowBits) const;
    // no change inside a period = 1, a change = 0; `from` may be one bit early; after that, stops where the boundary change is missing
    unsigned diffManchesterDecode(unsigned from, Row& out, unsigned maxBits = kMaxRowBits) const;

    bool sameAs(const Row& other) const;                    // same length and content
    bool samePrefix(const Row& other, unsigned count) const;   // both have at least `count` bits and the first `count` agree

    std::string hex() const;                                // lowercase, one digit per started nibble
    std::string code() const;                               // "{len}hex", "{0}0" when empty

private:
    std::vector<uint8_t> data_;
    unsigned bits_ = 0, syncs_ = 0;
};

// The rows of one message.
class BitRows {
public:
    unsigned size() const { return (unsigned)rows_.size(); }
    bool empty() const { return rows_.empty(); }
    Row& operator[](unsigned i) { return rows_[i]; }
    const Row& operator[](unsigned i) const { return rows_[i]; }
    bool hasData() const;                                   // some row has at least one bit

    void clear() { rows_.clear(); }
    void addBit(int bit);                                   // to the last row, which is created when there is none
    void addRow();                                          // when no slot is free the last row starts again
    void addSync();                                         // starts a new row if the current one has bits, then counts the marker
    void append(Row row);
    bool rowHasBits() const { return !rows_.empty() && !rows_.back().empty(); }

    void invert();
    unsigned countEqual(unsigned row) const;                // rows equal to this one, itself included
    // first row of at least minBits that occurs at least minRepeats times, -1 when there is none
    int findRepeated(unsigned minRepeats, unsigned minBits) const;
    int findRepeatedPrefix(unsigned minRepeats, unsigned minBits) const;   // compares only the first minBits bits

    // Code text: hex digits, spaces ignored, 0x skipped, {N} sets a row's length, '/' and a '{' after a row each
    // start a new row, so "/{" leaves an empty row between the two.
    static bool parse(const std::string& text, BitRows& out);
    std::string code() const;                               // rows joined with '/'

private:
    unsigned slotsUsed() const;
    std::vector<Row> rows_;
};

// ---------------------------------------------------------------- records

struct Field;

// A value of a decoded record: integer, number, text, ordered object or array.
struct Value {
    enum class Kind { Int, Real, Text, Object, Array };
    Kind kind = Kind::Object;
    int64_t i = 0;
    double d = 0;
    std::string s;
    std::vector<Field> fields;      // Object, in the order they were added
    std::vector<Value> items;       // Array

    // The constructors are defined below Field: std::vector<Field> needs the complete type where they are compiled.
    Value();
    Value(int v);
    Value(unsigned v);
    Value(long v);
    Value(unsigned long v);
    Value(long long v);
    Value(unsigned long long v);
    Value(double v);
    Value(const char* v);
    Value(std::string v);
    static Value array();

    Value& add(std::string key, Value v);          // appends a field to an object
    Value& addIf(bool present, std::string key, Value v);
    Value& push(Value v);                          // appends an item to an array
    const Value* get(const std::string& key) const;
    std::string json() const;                      // numbers that are not integers carry exactly three decimals
};

struct Field { std::string key; Value value; };

inline Value::Value() = default;
inline Value::Value(int v) : kind(Kind::Int), i(v) {}
inline Value::Value(unsigned v) : kind(Kind::Int), i(v) {}
inline Value::Value(long v) : kind(Kind::Int), i(v) {}
inline Value::Value(unsigned long v) : kind(Kind::Int), i((int64_t)v) {}
inline Value::Value(long long v) : kind(Kind::Int), i(v) {}
inline Value::Value(unsigned long long v) : kind(Kind::Int), i((int64_t)v) {}
inline Value::Value(double v) : kind(Kind::Real), d(v) {}
inline Value::Value(const char* v) : kind(Kind::Text), s(v) {}
inline Value::Value(std::string v) : kind(Kind::Text), s(std::move(v)) {}
inline Value Value::array() { Value v; v.kind = Kind::Array; return v; }

using Record = Value;                                      // a record is an object
using RecordSink = std::function<void(const Record&)>;     // the record is only valid during the call

// ---------------------------------------------------------------- pulse packages

// One transmission as pulse and gap widths in samples. A pulse is carrier on (OOK) or the upper tone (FSK).
struct Package {
    bool fsk = false;
    std::vector<int> pulse, gap;     // the same length; the last gap may be 0
    uint32_t rate = 0;               // samples per second
    uint64_t start = 0;              // sample number of the first pulse
    int noise = 0, carrier = 0;      // level estimates in envelope power units (16384 = 0 dB)
    int tone1 = 0, tone2 = 0;        // FM estimates (32767 = half the sample rate): OOK carrier offset, FSK upper and lower tone
};

// ---------------------------------------------------------------- protocols

enum class Coding { OokPcm, OokPpm, OokPwm, OokMcZerobit, OokDmc, OokPiwmRaw, OokPiwmDc, OokNrzs, OokMcOsv1, OokRzi, FskPcm, FskPwm, FskMcZerobit };

inline bool isFsk(Coding c) { return c == Coding::FskPcm || c == Coding::FskPwm || c == Coding::FskMcZerobit; }

// What a decoder returns when it takes nothing; otherwise it returns the number of records it emitted.
enum Reject : int { kRejectLength = -1, kRejectNotMine = -2, kRejectIntegrity = -3, kRejectContent = -4 };

using DecodeFn = std::function<int(BitRows&, const RecordSink&)>;

struct Timing { float shortUs = 0, longUs = 0, resetUs = 0, gapUs = 0, syncUs = 0, toleranceUs = 0; };

enum class DefaultState : uint8_t { On = 0, Off = 1, Disabled = 2, Hidden = 3 };

struct Device {
    unsigned num = 0;                // 1 based protocol number, 0 for a custom decoder
    std::string name;
    Coding coding = Coding::OokPcm;
    Timing timing;
    unsigned priority = 0;
    DefaultState state = DefaultState::On;
    std::string fields;              // output keys it can emit, comma separated
    DecodeFn decode;                 // empty when there is no decoder yet
};

// Calls deliver once for each message the package holds, sliced by the device's coding and timings.
void slice(const Package& p, Coding coding, const Timing& timing, const std::function<void(BitRows&)>& deliver);

// Seeds that let the Vivint sensor decoder read the status byte: "0019-0507610=05c9,..." (id = 16-bit hex seed, up to 8).
// Replaces the earlier list; shared by all receivers.
void setVivintSeeds(const std::string& text);

// The built-in protocols, numbered from 1 in a fixed order (number = index + 1). Read only.
size_t protocolCount();
const Device& protocol(size_t index);

struct DeviceStats { unsigned tries = 0, successes = 0, records = 0, badLength = 0, notMine = 0, badIntegrity = 0, badContent = 0; };

// One receiver's working set: which protocols are on, its custom decoders and its counters. Independent instances share nothing mutable.
class DeviceSet {
public:
    DeviceSet();
    bool enabled(unsigned num) const;
    void setEnabled(unsigned num, bool on);                 // hidden protocols stay off
    void select(const std::vector<unsigned>& nums);         // exactly these
    void enableAll(bool includeDefaultOff);
    void resetToDefaults();

    void addCustom(Device d);
    void clearCustom();
    size_t customCount() const { return custom_.size(); }

    DeviceStats stats(unsigned num) const;
    DeviceStats customStats(size_t index) const;
    void resetStats();

    // Runs the enabled decoders of the package's kind, tier by tier of ascending priority; a higher tier runs only when no lower one
    // produced a record. Returns the number of records.
    int decode(const Package& p, const RecordSink& sink);
    // The same rows to the enabled decoders, whatever their coding, with the same priority tiers.
    int decodeRows(const BitRows& rows, const RecordSink& sink);

private:
    struct Entry { const Device* dev; DeviceStats* stats; };
    std::vector<Entry> active();
    static int runOne(const Entry& e, BitRows& rows, const RecordSink& sink);
    std::vector<char> on_;
    std::vector<DeviceStats> stats_;
    std::vector<Device> custom_;
    std::vector<DeviceStats> customStats_;
};

}  // namespace dect2::subghz
