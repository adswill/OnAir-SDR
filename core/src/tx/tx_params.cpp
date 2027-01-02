// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The per-mode transmit parameter table (tx_params.h). One builder per kind of signal; every row names where its value goes, and the rows that do not change
// the samples say so (meta). docs/TX-4.0.md has the audit that this table came from.
#include "dect2/tx/tx_params.h"
#include "tx_own.h"
#include "dect2/tx/tx_paint.h"
#include "dect2/audio/audio_control.h"
#include "dect2/engine/mode_tuning.h"
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/loraraw/loraraw_bw.h"
#include "dect2/mesh/mesh_rx.h"
#include "dect2/hfdig/hfdig_sstv.h"
#include "dect2/pager/pager_tel.h"
#include "dect2/psk/psk_tel.h"
#include "dect2/t2/t2.h"
#include "dect2/t2/t2gen.h"
#include "dect2/t2/t2profile.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <cstdlib>
#include <cstring>
#include <mutex>

namespace dect2 {

thread_local std::vector<std::string>* TxRequest::txKeyTrace = nullptr;
void txTraceKeys(std::vector<std::string>* sink) { TxRequest::txKeyTrace = sink; }

namespace {

using D = TxParamDef;

// ---------------------------------------------------------------- row makers
D num(const char* key, const char* label, const char* help, const char* unit, double def, double lo, double hi, const char* fmt) {
    D d; d.key = key; d.label = label; d.help = help; d.unit = unit; d.type = TxPType::Float; d.def = def; d.lo = lo; d.hi = hi; d.fmt = fmt;
    return d;
}
D intr(const char* key, const char* label, const char* help, const char* unit, double def, double lo, double hi) {
    D d = num(key, label, help, unit, def, lo, hi, "%.0f");
    d.type = TxPType::Int;
    return d;
}
D hexr(const char* key, const char* label, const char* help, double def, double lo, double hi, const char* fmt) {
    D d = num(key, label, help, "", def, lo, hi, fmt);
    d.type = TxPType::Hex;
    return d;
}
D flag(const char* key, const char* label, const char* help, bool def) {
    D d = num(key, label, help, "", def ? 1 : 0, 0, 1, "");
    d.type = TxPType::Bool;
    return d;
}
D pick(const char* key, const char* label, const char* help, double defIdx, std::vector<const char*> names, double base = 0, std::vector<double> values = {}) {
    D d = num(key, label, help, "", defIdx, 0, (double)names.size() - 1, "");
    d.type = TxPType::Choice; d.choices = std::move(names); d.base = base; d.values = std::move(values);
    return d;
}
// ISO 3166-1 codes and names, by name
struct CountryRow { const char* code; const char* name; };
constexpr CountryRow kCountries[] = {
    {"af", "Afghanistan"}, {"al", "Albania"}, {"dz", "Algeria"}, {"ad", "Andorra"}, {"ao", "Angola"}, {"aq", "Antarctica"}, {"ar", "Argentina"}, {"am", "Armenia"},
    {"au", "Australia"}, {"at", "Austria"}, {"az", "Azerbaijan"}, {"bs", "Bahamas"}, {"bh", "Bahrain"}, {"bd", "Bangladesh"}, {"bb", "Barbados"}, {"by", "Belarus"},
    {"be", "Belgium"}, {"bz", "Belize"}, {"bj", "Benin"}, {"bm", "Bermuda"}, {"bt", "Bhutan"}, {"bo", "Bolivia"}, {"ba", "Bosnia and Herzegovina"},
    {"bw", "Botswana"}, {"br", "Brazil"}, {"bn", "Brunei"}, {"bg", "Bulgaria"}, {"bf", "Burkina Faso"}, {"bi", "Burundi"}, {"kh", "Cambodia"}, {"cm", "Cameroon"},
    {"ca", "Canada"}, {"cv", "Cape Verde"}, {"cf", "Central African Republic"}, {"td", "Chad"}, {"cl", "Chile"}, {"cn", "China"}, {"co", "Colombia"},
    {"km", "Comoros"}, {"cg", "Congo"}, {"cd", "Congo (DR)"}, {"cr", "Costa Rica"}, {"hr", "Croatia"}, {"cu", "Cuba"}, {"cy", "Cyprus"}, {"cz", "Czechia"},
    {"dk", "Denmark"}, {"dj", "Djibouti"}, {"do", "Dominican Republic"}, {"ec", "Ecuador"}, {"eg", "Egypt"}, {"sv", "El Salvador"}, {"gq", "Equatorial Guinea"},
    {"er", "Eritrea"}, {"ee", "Estonia"}, {"sz", "Eswatini"}, {"et", "Ethiopia"}, {"fj", "Fiji"}, {"fi", "Finland"}, {"fr", "France"}, {"gf", "French Guiana"},
    {"pf", "French Polynesia"}, {"ga", "Gabon"}, {"gm", "Gambia"}, {"ge", "Georgia"}, {"de", "Germany"}, {"gh", "Ghana"}, {"gi", "Gibraltar"}, {"gr", "Greece"},
    {"gl", "Greenland"}, {"gu", "Guam"}, {"gt", "Guatemala"}, {"gn", "Guinea"}, {"gw", "Guinea-Bissau"}, {"gy", "Guyana"}, {"ht", "Haiti"}, {"hn", "Honduras"},
    {"hk", "Hong Kong"}, {"hu", "Hungary"}, {"is", "Iceland"}, {"in", "India"}, {"id", "Indonesia"}, {"ir", "Iran"}, {"iq", "Iraq"}, {"ie", "Ireland"},
    {"il", "Israel"}, {"it", "Italy"}, {"ci", "Ivory Coast"}, {"jm", "Jamaica"}, {"jp", "Japan"}, {"jo", "Jordan"}, {"kz", "Kazakhstan"}, {"ke", "Kenya"},
    {"ki", "Kiribati"}, {"kw", "Kuwait"}, {"kg", "Kyrgyzstan"}, {"la", "Laos"}, {"lv", "Latvia"}, {"lb", "Lebanon"}, {"ls", "Lesotho"}, {"lr", "Liberia"},
    {"ly", "Libya"}, {"li", "Liechtenstein"}, {"lt", "Lithuania"}, {"lu", "Luxembourg"}, {"mo", "Macao"}, {"mg", "Madagascar"}, {"mw", "Malawi"}, {"my", "Malaysia"},
    {"mv", "Maldives"}, {"ml", "Mali"}, {"mt", "Malta"}, {"mh", "Marshall Islands"}, {"mr", "Mauritania"}, {"mu", "Mauritius"}, {"mx", "Mexico"},
    {"fm", "Micronesia"}, {"md", "Moldova"}, {"mc", "Monaco"}, {"mn", "Mongolia"}, {"me", "Montenegro"}, {"ma", "Morocco"}, {"mz", "Mozambique"}, {"mm", "Myanmar"},
    {"na", "Namibia"}, {"nr", "Nauru"}, {"np", "Nepal"}, {"nl", "Netherlands"}, {"nc", "New Caledonia"}, {"nz", "New Zealand"}, {"ni", "Nicaragua"}, {"ne", "Niger"},
    {"ng", "Nigeria"}, {"kp", "North Korea"}, {"mk", "North Macedonia"}, {"mp", "Northern Mariana Islands"}, {"no", "Norway"}, {"om", "Oman"}, {"pk", "Pakistan"},
    {"pw", "Palau"}, {"ps", "Palestine"}, {"pa", "Panama"}, {"pg", "Papua New Guinea"}, {"py", "Paraguay"}, {"pe", "Peru"}, {"ph", "Philippines"}, {"pl", "Poland"},
    {"pt", "Portugal"}, {"pr", "Puerto Rico"}, {"qa", "Qatar"}, {"ro", "Romania"}, {"ru", "Russia"}, {"rw", "Rwanda"}, {"ws", "Samoa"}, {"sm", "San Marino"},
    {"st", "Sao Tome and Principe"}, {"sa", "Saudi Arabia"}, {"sn", "Senegal"}, {"rs", "Serbia"}, {"sc", "Seychelles"}, {"sl", "Sierra Leone"}, {"sg", "Singapore"},
    {"sk", "Slovakia"}, {"si", "Slovenia"}, {"sb", "Solomon Islands"}, {"so", "Somalia"}, {"za", "South Africa"}, {"kr", "South Korea"}, {"ss", "South Sudan"},
    {"es", "Spain"}, {"lk", "Sri Lanka"}, {"sd", "Sudan"}, {"sr", "Suriname"}, {"se", "Sweden"}, {"ch", "Switzerland"}, {"sy", "Syria"}, {"tw", "Taiwan"},
    {"tj", "Tajikistan"}, {"tz", "Tanzania"}, {"th", "Thailand"}, {"tl", "Timor-Leste"}, {"tg", "Togo"}, {"to", "Tonga"}, {"tt", "Trinidad and Tobago"},
    {"tn", "Tunisia"}, {"tr", "Turkey"}, {"tm", "Turkmenistan"}, {"tv", "Tuvalu"}, {"ug", "Uganda"}, {"ua", "Ukraine"}, {"ae", "United Arab Emirates"},
    {"gb", "United Kingdom"}, {"us", "United States"}, {"uy", "Uruguay"}, {"uz", "Uzbekistan"}, {"vu", "Vanuatu"}, {"va", "Vatican City"}, {"ve", "Venezuela"},
    {"vn", "Vietnam"}, {"ye", "Yemen"}, {"zm", "Zambia"}, {"zw", "Zimbabwe"},
};
// The value of the row is the code itself, (first letter) * 26 + (second letter) + 1, so a longer list never changes what a saved preset means
D country(const char* key, const char* label, const char* help) {
    std::vector<const char*> names = {"not given"};
    std::vector<double> values = {0};
    for (const CountryRow& c : kCountries) { names.push_back(c.name); values.push_back((c.code[0] - 'a') * 26 + (c.code[1] - 'a') + 1); }
    return pick(key, label, help, 0, std::move(names), 0, std::move(values));
}
D text(const char* key, const char* label, const char* help, TxPField f) {
    D d; d.key = key; d.label = label; d.help = help; d.type = TxPType::Text; d.field = f; d.group = TxPGroup::Payload; d.level = TxPLevel::Simple;
    return d;
}
D file(const char* key, const char* label, const char* help) {
    D d = text(key, label, help, TxPField::File);
    d.type = TxPType::File;
    return d;
}
D logoFile(const char* key, const char* label, const char* help) {
    D d = file(key, label, help);
    d.field = TxPField::Logo;
    return d;
}
D custom(const char* key, const char* label, const char* help, TxPField f = TxPField::None) {
    D d; d.key = key; d.label = label; d.help = help; d.custom = true; d.field = f; d.group = TxPGroup::Payload; d.level = TxPLevel::Simple;
    d.meta = "drawn by the mode's own widget; checked by that mode's own tests";
    return d;
}

// modifiers
D G(D d, TxPGroup g) { d.group = g; return d; }
D S(D d) { d.level = TxPLevel::Simple; return d; }
D A(D d, TxPGroup g) { d.level = TxPLevel::Advanced; d.group = g; return d; }
D FLD(D d, TxPField f) { d.field = f; return d; }
D ML(D d) { d.multiline = true; return d; }
D SET(D d, void (*f)(TxRequest&, double)) { d.set = f; return d; }
D W(D d, const char* when) { d.when = when; return d; }
D META(D d, const char* why) { d.meta = why; return d; }
D TV(D d, double v) { d.testValue = v; d.hasTestValue = true; return d; }
D TT(D d, const char* t) { d.testText = t; return d; }
D PROBE(D d, double s) { d.probeSec = s; return d; }
D AUD(D d) { d.needsAudio = true; return d; }
D HID(D d) { d.hidden = true; return d; }

void add(std::vector<D>& v, std::initializer_list<D> l) { v.insert(v.end(), l.begin(), l.end()); }

// What broadcast television carries besides the picture and the first sound: the rows of the analog TV transmitter and of amateur AM-TV (`when`: the row that shows them; null: always)
void tvServiceRows(std::vector<D>& v, const char* when) {
    auto w = [when](D d) { return when ? W(d, when) : d; };
    add(v, {
        w(S(G(pick("atv.stereo", "Stereo and second language", "A second sound channel beside the normal sound, from the two channels of the file or the microphone. A2 and NICAM are for the 625-line systems (A2: B/G and D/K; NICAM: B/G, I, D/K and L), BTSC, EIAJ and the Korean A2 for system M. A system that never had the chosen one is sent in mono.", 0,
                   {"mono", "A2 stereo", "A2 two languages", "A2 pilot only (mono)", "NICAM stereo", "NICAM two languages", "BTSC stereo (NTSC)", "BTSC second programme (SAP)", "EIAJ stereo (Japan)", "EIAJ two languages (Japan)",
                    "A2 stereo (Korea)", "A2 two languages (Korea)", "A2 stereo, D/K1", "A2 stereo, D/K3"}), TxPGroup::Payload))),
        w(S(G(flag("atv.textOn", "Teletext or captions", "Sends the text below as teletext from page 100 on (625 lines) or as closed captions (525 lines).", false), TxPGroup::Payload))),
        W(text("atv.text", "Text", "The text of the teletext pages or the captions. Empty: a test page.", TxPField::Text), "atv.textOn>0"),
        w(G(flag("atv.station", "Station name and clock", "Sends the name on the card and the time in the blanking lines, as real stations do: teletext packet 8/30 and VPS for video recorders (625 lines), or the extended data service (525 lines).", false), TxPGroup::Payload)),
        W(A(TV(hexr("atv.cni", "VPS station code", "The number a video recorder knows the station by, 000 to FFF. EEE is not given to any station.", 0xEEE, 0, 0xFFF, "%03X"), 0x123), TxPGroup::Payload), "atv.station>0"),
        w(A(flag("atv.vitc", "Time code (VITC)", "Sends the time of day with the frame number on two blanking lines of each field, as studio recorders do.", false), TxPGroup::Payload)),
        w(A(pick("atv.copy", "Copy protection flag", "What a recorder is told: in the wide screen signalling (625 lines) or in CGMS-A (525 lines). It is only a flag; the picture is not changed.", 0, {"not sent", "copying free", "no more copies", "one copy", "never copy"}), TxPGroup::Payload)),
        w(A(flag("atv.vits", "Test lines", "Sends a white bar and a multiburst on blanking lines 17 and 18 of both fields, for measuring a receiver or a link.", false), TxPGroup::Payload)),
        w(A(TV(num("atv.sndDev", "Sound deviation", "The peak swing of the FM sound. 0 is the usual one for the system: 50 kHz, or 25 kHz in M and N.", "kHz", 0, 0, 100, "%.0f"), 40), TxPGroup::Modulation)),
        w(A(TV(num("atv.sndDb", "Sound level", "The sound carrier against the picture's peak. 0 is the usual one for the system (-13 dB, or -10 dB in I, M and N).", "dB", 0, -40, 0, "%.0f"), -20), TxPGroup::Modulation)),
        w(A(flag("atv.nyquist", "Nyquist slope in the transmitter", "Sends the picture with the receiver's sloped filter already applied, as simple modulators with a SAW filter do. Off is right for ordinary receivers.", false), TxPGroup::Modulation)),
        w(A(flag("atv.noGd", "No colour delay correction", "Leaves out the 170 ns by which stations send the colour early, to make up for the receiver's filter.", false), TxPGroup::Modulation)),
    });
}

const char* const kSideband[] = {"Upper sideband (USB)", "Lower sideband (LSB)"};

std::vector<const char*> ctcssNames() {
    static std::vector<std::string> names;
    static std::vector<const char*> ptrs;
    static std::once_flag once;
    std::call_once(once, [] {
        names.push_back("Off");
        for (float f : actl::kCtcssHz) { char b[24]; snprintf(b, sizeof b, "%.1f Hz", f); names.push_back(b); }
        for (const auto& n : names) ptrs.push_back(n.c_str());
    });
    return ptrs;
}
std::vector<const char*> dcsNames() {
    static std::vector<std::string> names;
    static std::vector<const char*> ptrs;
    static std::once_flag once;
    std::call_once(once, [] {
        names.push_back("Off");
        for (int c : txDcsCodes()) { char b[16]; snprintf(b, sizeof b, "D%03d", c); names.push_back(b); }
        for (const auto& n : names) ptrs.push_back(n.c_str());
    });
    return ptrs;
}

// ---------------------------------------------------------------- shared groups of rows

// the audio input: microphone, file, test tone or silence (the panel's audio-source widget; the file name is the request's file)
void audioSource(std::vector<D>& v) {
    v.push_back(custom("audio.source", "Audio input", "The microphone, a sound file (MP3, WAV, FLAC, OGG, M4A and the other formats FFmpeg reads), the test tone or silence.", TxPField::File));
}

// ---------------------------------------------------------------- DAB: the ensemble and up to four services, each with its own sound and coding
const char* keepKey(const std::string& k) {
    static std::mutex mu;
    static std::deque<std::string> pool;
    std::lock_guard<std::mutex> lk(mu);
    pool.push_back(k);
    return pool.back().c_str();
}
const std::vector<const char*> kDabPty = {"none", "News", "Current affairs", "Information", "Sport", "Education", "Drama", "Culture", "Science", "Varied",
    "Pop music", "Rock music", "Easy listening", "Light classical", "Serious classical", "Other music", "Weather", "Finance", "Children's", "Social affairs",
    "Religion", "Phone-in", "Travel", "Leisure", "Jazz", "Country", "National music", "Oldies", "Folk", "Documentary"};
const std::vector<double> kDabKbps = {8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 128, 144, 160, 176, 192, 224, 256, 288, 320, 384};
const std::vector<const char*> kDabKbpsNames = {"8", "16", "24", "32", "40", "48", "56", "64", "72", "80", "88", "96", "104", "112", "128", "144", "160",
    "176", "192", "224", "256", "288", "320", "384"};
double dabNum(const std::map<std::string, double>& n, const std::string& k, double def) { const auto it = n.find(k); return it == n.end() ? def : it->second; }
// what MPEG Layer II allows (ISO 11172-3 at 48 kHz, ISO 13818-3 at 24 kHz) and what the B profiles need (a multiple of 32 kbit/s)
template <int I> const char* dabKbpsBlock(const std::map<std::string, double>& n, int idx) {
    const std::string p = "dab.s" + std::to_string(I) + ".";
    const int kb = (int)kDabKbps[(size_t)idx];
    const bool mp2 = dabNum(n, p + "codec", 0) >= 0.5, half = dabNum(n, p + "rate", 0) >= 1.5, b = dabNum(n, p + "prot", 2) >= 3.5;
    if (b && kb % 32) return "The B protection profiles take only multiples of 32 kbit/s (EN 300 401, 6.2.1).";
    if (mp2 && !half) { static const int ok[] = {32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384}; for (int x : ok) if (x == kb) return nullptr; return "MPEG Layer II at 48 kHz has no such bit rate."; }
    if (mp2 && half) { if (kb > 160 || kb == 72 || kb == 88 || kb == 104) return "MPEG Layer II at 24 kHz has no such bit rate."; }
    return nullptr;
}
template <int I> const char* dabRateBlock(const std::map<std::string, double>& n, int idx) {
    const bool mp2 = dabNum(n, "dab.s" + std::to_string(I) + ".codec", 0) >= 0.5;
    if (idx == 1 && mp2) return "32 kHz is a DAB+ rate; DAB (MP2) has 48 and 24 kHz.";
    if (idx == 2 && !mp2) return "24 kHz is a DAB (MP2) rate; DAB+ has 48 and 32 kHz.";
    return nullptr;
}
template <int I> void dabService(std::vector<D>& v) {
    const std::string p = "dab.s" + std::to_string(I) + ".";
    auto K = [&](const char* k) { return keepKey(p + k); };
    const std::string w = I == 1 ? std::string() : "dab.n>" + std::to_string(I - 1);
    const char* when = I == 1 ? nullptr : keepKey(w);
    const char* whenTone = keepKey(p + "sound=1");
    const char* whenAac = keepKey(p + "codec=0");
    D sound = TV(pick(K("sound"), keepKey("Service " + std::to_string(I) + ": sound"), "What this service plays: the audio input (microphone or file), two test tones, a melody or silence.", 0,
                      {"Audio input", "Two tones", "Melody", "Silence"}), 1);
    D codec = TV(pick(K("codec"), keepKey("Service " + std::to_string(I) + ": coding"), "DAB+ (AAC) is the modern one and sounds better at a lower bit rate; DAB (MPEG Layer II) is what old receivers play.", 0,
                      {"DAB+ (AAC)", "DAB (MPEG Layer II)"}), 1);
    D kbps = pick(K("kbps"), keepKey("Service " + std::to_string(I) + ": bit rate"), "The sub-channel's bit rate. Higher sounds better and takes more of the 1.5 MHz multiplex (all services together must fit).", 7, kDabKbpsNames, 0, kDabKbps);
    kbps.unit = "kbit/s"; kbps.block = dabKbpsBlock<I>; kbps = TV(kbps, 11);
    D rate = pick(K("rate"), keepKey("Service " + std::to_string(I) + ": sample rate"), "48 kHz is the usual one. 32 kHz (DAB+) and 24 kHz (DAB) leave more of the bit rate to the sound at low rates.", 0, {"48 kHz", "32 kHz (DAB+)", "24 kHz (DAB)"});
    rate.block = dabRateBlock<I>; rate = TV(rate, 1);
    D ch = TV(pick(K("mono"), keepKey("Service " + std::to_string(I) + ": channels"), "Stereo or mono. Mono sounds better at low bit rates.", 0, {"Stereo", "Mono"}), 1);
    D prot = TV(pick(K("prot"), keepKey("Service " + std::to_string(I) + ": protection"), "Error protection (EEP): 1 is the strongest and takes the most capacity, 4 the weakest. 3-A is what most stations use.", 2,
                     {"EEP 1-A", "EEP 2-A", "EEP 3-A", "EEP 4-A", "EEP 1-B", "EEP 2-B", "EEP 3-B", "EEP 4-B"}), 0);
    D sid = TV(hexr(K("sid"), keepKey("Service " + std::to_string(I) + ": service ID"), "The 16-bit service identifier (SId); the first digit is the country code.", 0xCE00 + I, 1, 0xFFFF, "%04X"), 0xC123);
    D pty = TV(pick(K("pty"), keepKey("Service " + std::to_string(I) + ": programme type"), "The programme type receivers show and search by (FIG 0/17).", 0, kDabPty), 10);
    D slide = TV(flag(K("slide"), keepKey("Service " + std::to_string(I) + ": slide show"), "Send the station picture as a slide show (MOT in the PAD).", false), 1);
    D left = TV(num(K("leftHz"), keepKey("Service " + std::to_string(I) + ": left tone"), "The pitch of the left channel's tone.", "Hz", 1000, 50, 15000, "%.0f"), 2000);
    D right = TV(num(K("rightHz"), keepKey("Service " + std::to_string(I) + ": right tone"), "The pitch of the right channel's tone.", "Hz", 3000, 50, 15000, "%.0f"), 400);
    add(v, {
        S(W(sound, when)), A(W(codec, when), TxPGroup::Audio), S(W(kbps, when)), A(W(rate, when), TxPGroup::Audio), A(W(ch, when), TxPGroup::Audio),
        A(W(prot, when), TxPGroup::Framing), A(W(sid, when), TxPGroup::Framing), A(W(pty, when), TxPGroup::Payload),
        A(W(slide, whenAac), TxPGroup::Payload),
        A(W(left, whenTone), TxPGroup::Audio), A(W(right, whenTone), TxPGroup::Audio),
    });
}
void dabRows(std::vector<D>& v) {
    add(v, {
        TT(text("dab.ensemble", "Ensemble name", "The ensemble label (up to 16 characters) in the FIC.", TxPField::Network), "ONAIR ENS"),
        S(TV(intr("dab.n", "Services", "How many services the ensemble carries (1 to 4); each has its own sound, coding and bit rate below.", "", 1, 1, 4), 2)),
        custom("dab.services", "Service names", "The name of every service (up to 16 characters each).", TxPField::Name),
    });
    audioSource(v);
    add(v, {
        A(FLD(num("audio.tone", "Test tone", "The pitch of the test tone, used when the audio input is the test tone.", "Hz", 1000, 100, 15000, "%.0f"), TxPField::ToneHz), TxPGroup::Audio),
    });
    dabService<1>(v); dabService<2>(v); dabService<3>(v); dabService<4>(v);
    add(v, {
        A(TV(hexr("dab.eid", "Ensemble ID", "The 16-bit ensemble identifier (EId); the first digit is the country code.", 0xCE15, 1, 0xFFFF, "%04X"), 0xC321), TxPGroup::Framing),
        A(TV(flag("dab.utf8", "Labels in UTF-8", "Send the labels as UTF-8 (FIG 2), so any language's letters show on newer receivers. Old receivers then show no label.", false), 1), TxPGroup::Framing),
        A(TV(flag("dab.tii", "Transmitter identification (TII)", "Mark the null symbol with this transmitter's TII code, as networks do.", false), 1), TxPGroup::Framing),
        W(A(TV(intr("dab.tiiMain", "TII main ID", "The pattern number (0 to 69).", "", 1, 0, 69), 5), TxPGroup::Framing), "dab.tii=1"),
        W(A(TV(intr("dab.tiiSub", "TII sub ID", "The transmitter within the pattern (1 to 23).", "", 1, 1, 23), 9), TxPGroup::Framing), "dab.tii=1"),
    });
}

// the audio chain every analog voice shares (tx_voice.cpp AnalogVoice)
void voiceAudio(std::vector<D>& v, double hp, double lp, double lpMax = 12000) {
    add(v, {
        A(FLD(num("audio.tone", "Test tone", "The pitch of the test tone, used when the audio input is the test tone.", "Hz", 1000, 100, std::max(5000.0, lpMax > 12000 ? lpMax : 0), "%.0f"), TxPField::ToneHz), TxPGroup::Audio),
        A(num("audio.toneLevelPct", "Test tone level", "How loud the test tone is, as a share of full audio.", "%", 50, 0, 100, "%.0f"), TxPGroup::Audio),
        A(num("audio.tone2Hz", "Second test tone", "A second tone added to the first (0 = off): a two-tone linearity test.", "Hz", 0, 0, 5000, "%.0f"), TxPGroup::Audio),
        A(flag("audio.compOn", "Speech compressor", "Evens out loud and quiet speech so the signal stays strong without over-modulating.", false), TxPGroup::Audio),
        W(A(num("audio.compThreshDb", "Threshold", "Audio above this level is turned down.", "dB", -18, -40, 0, "%.0f"), TxPGroup::Audio), "audio.compOn=1"),
        W(A(num("audio.compRatio", "Ratio", "How strongly audio above the threshold is turned down; 20 is close to a hard limiter.", ": 1", 4, 1, 20, "%.1f"), TxPGroup::Audio), "audio.compOn=1"),
        W(A(num("audio.compMakeupDb", "Make-up gain", "Gain added after the compressor.", "dB", 0, 0, 20, "%.0f"), TxPGroup::Audio), "audio.compOn=1"),
        W(A(num("audio.compReleaseMs", "Release", "How fast the compressor lets go after a loud passage.", "ms", 200, 20, 2000, "%.0f"), TxPGroup::Audio), "audio.compOn=1"),
        A(num("audio.hpHz", "High-pass (low cut)", "Removes rumble and hum below this pitch (0 = off).", "Hz", hp, 0, 1000, "%.0f"), TxPGroup::Filters),
        A(num("audio.lpHz", "Low-pass (audio bandwidth)", "Cuts the audio above this pitch, which sets how wide the signal is (0 = off). AM is twice as wide as this.", "Hz", lp, 0, lpMax, "%.0f"), TxPGroup::Filters),
        META(A(flag("vox.on", "VOX (transmit on voice)", "The signal goes out only while there is sound on the audio input.", false), TxPGroup::Timing),
             "opens and closes with the audio level; a steady test tone keeps it open (tests/tx/test_tx_params.cpp checks it with speech gaps)"),
        W(META(A(num("vox.threshDb", "VOX threshold", "How loud the audio must be to open the VOX.", "dB", -35, -60, 0, "%.0f"), TxPGroup::Timing), "with VOX on and speech gaps only (test_tx_params)"), "vox.on=1"),
        W(META(A(num("vox.hangMs", "VOX hang time", "How long the VOX stays open after the sound stops.", "ms", 500, 50, 3000, "%.0f"), TxPGroup::Timing), "with VOX on and speech gaps only (test_tx_params)"), "vox.on=1"),
        META(A(flag("dtmf.off", "Ignore the DTMF keypad", "The keypad's tones are not mixed into this transmission.", false), TxPGroup::Audio), "only while keypad keys are pressed (tests/tx/test_tx_dtmf.cpp)"),
    });
}

// narrow FM voice (the analog fall-back of the digital modes and the scene generators)
void nfmVoice(std::vector<D>& v) {
    audioSource(v);
    add(v, {
        A(FLD(num("fm.deviation", "Deviation", "How far the audio swings the frequency. 2.5 kHz is a 12.5 kHz channel, 5 kHz a 25 kHz channel.", "Hz", 5000, 500, 25000, "%.0f"), TxPField::Deviation), TxPGroup::Modulation),
        AUD(A(num("fm.preemphUs", "Pre-emphasis", "Boosts the high notes of the microphone or file before sending (0 = off). The test tone is sent flat.", "µs", 50, 0, 150, "%.0f"), TxPGroup::Modulation)),
        A(pick("fm.ctcssIdx", "CTCSS tone", "A sub-audible tone that opens a receiver's squelch: one of the 50 standard tones (67.0 to 254.1 Hz). Off sends none.", 0, ctcssNames()), TxPGroup::Modulation),
        W(A(num("fm.ctcssHz", "Own CTCSS tone", "A tone that is not on the standard list (0 = none). The list above wins when it is set.", "Hz", 0, 0, 300, "%.1f"), TxPGroup::Modulation), "fm.ctcssIdx=0"),
        W(A(num("fm.ctcssPct", "CTCSS level", "The tone's deviation as a share of the full deviation (12 % is the usual 600 Hz at 5 kHz).", "%", 12, 2, 30, "%.0f"), TxPGroup::Modulation), "fm.ctcssIdx>0"),
        A(pick("fm.dcsIdx", "DCS code", "Digital-coded squelch: a 23-bit code word at 134.4 bit/s below the voice. It replaces the CTCSS tone when both are set.", 0, dcsNames()), TxPGroup::Modulation),
        W(TV(A(intr("fm.dcsCode", "Own DCS code", "A code that is not on the list, written as its three octal digits (0 = none). The list above wins when it is set.", "", 0, 0, 777), TxPGroup::Modulation), 23), "fm.dcsIdx=0"),
        W(A(flag("fm.dcsInv", "DCS inverted", "Sends the code with the opposite polarity (the codes written with I instead of N).", false), TxPGroup::Modulation), "fm.dcsIdx>0"),
        W(A(num("fm.dcsPct", "DCS level", "The code's deviation as a share of the full deviation.", "%", 12, 2, 30, "%.0f"), TxPGroup::Modulation), "fm.dcsIdx>0"),
        A(num("fm.level", "RF level", "The size of the signal as a share of full scale.", "", 0.4, 0.05, 1.0, "%.2f"), TxPGroup::Output),
    });
    voiceAudio(v, 300, 3000);
}

constexpr double kAmAudioMax = 20000;   // AM up to 40 kHz wide

void amRows(std::vector<D>& v, const char* when) {
    add(v, {
        A(num("am.depthPct", "Modulation depth", "How far the audio swings the signal; more than 100 % over-modulates.", "%", 85, 0, 120, "%.0f"), TxPGroup::Modulation),
        A(num("am.carrierLevel", "Carrier level", "The carrier as a share of full scale (at 85 % depth the peaks reach about full scale).", "", 0.55, 0.05, 1.0, "%.2f"), TxPGroup::Output),
    });
    if (when) for (size_t i = v.size() - 2; i < v.size(); i++) v[i].when = when;
}

// AMSS on an AM carrier (amss.h); `when`: the modulation that is plain AM
void amssRows(std::vector<D>& v, const char* when) {
    add(v, {
        PROBE(W(A(flag("amss.on", "AMSS data", "Sends the station's name and ID on the AM carrier (the AM signalling system). An ordinary radio does not hear it.", false), TxPGroup::Framing), when), 1.5),
        PROBE(W(TV(A(hexr("amss.id", "AMSS service ID", "The station's 24-bit identifier.", 0xE1C0DE, 0, 0xFFFFFF, "%06X"), TxPGroup::Framing), 0x123456), "amss.on=1"), 1.5),
        PROBE(W(text("amss.label", "AMSS station name", "The name receivers show, up to 16 characters.", TxPField::Name), "amss.on=1"), 4),
    });
}

// the microphone or a file as AM, for the AM broadcast entry
void amVoice(std::vector<D>& v) {
    audioSource(v);
    v.push_back(HID(pick("am.type", "Type", "AM or DSB.", 0, {"AM", "DSB"})));
    amRows(v, nullptr);
    voiceAudio(v, 0, 10000, kAmAudioMax);
}

// "send analog NFM of the microphone or a file instead": the switch is the panel's own (it changes this table)
void analogSwitch(std::vector<D>& v, const TxParamCtx& c) {
    if (c.subId == "am") {
        v.push_back(custom("analog.voice", "Send a microphone or a file", "Sends the microphone, a sound file or the test tone as AM instead of the built-in test scene."));
        if (c.analogVoice) amVoice(v);
        return;
    }
    v.push_back(custom("analog.voice", "Send analog voice instead", "Sends analog NFM of the microphone or a file instead of the mode's own signal."));
    if (c.analogVoice) nfmVoice(v);
}

void outputCommon(std::vector<D>& v) {
    add(v, {
        A(num("out.trimDb", "Output trim", "Gain applied to the whole signal just before the radio. Lower it when the meter shows clipping.", "dB", 0, -40, 6, "%.1f"), TxPGroup::Output),
        A(flag("out.swapIq", "Mirror the spectrum", "Swaps I and Q so the signal is turned over: an upper sideband becomes a lower one. For a radio or mixer that inverts.", false), TxPGroup::Output),
        TV(A(num("out.rampMs", "Soft start (fade-in)", "The signal fades in over this time after TRANSMIT (and out at Stop): a few ms stop the key click, a few seconds bring an amplifier up gently.", "ms", kTxDefaultRampMs, 0, 10000, "%.0f"), TxPGroup::Timing), 5000),
        META(A(num("tx.totSec", "Timeout timer", "Ends the transmission by itself after this many seconds, with the key-down fade (0 = off). Your own limit: OnAir SDR sets none.", "s", 0, 0, 3600, "%.0f"), TxPGroup::Timing),
             "ends the session; tests/tx/test_tx_control.cpp checks it"),
    });
}

void hfAudioPos(std::vector<D>& v, double def, const char* label, const char* lsbKey) {
    v.push_back(A(FLD(num("audio.tone", label, "Where the signal sits in the audio passband, as an offset from the dial frequency.", "Hz", def, 200, 3000, "%.0f"), TxPField::ToneHz), TxPGroup::Modulation));
    if (lsbKey) v.push_back(A(pick(lsbKey, "Sideband", "Upper sideband puts the signal above the dial frequency, lower sideband below it.", 0, {kSideband[0], kSideband[1]}), TxPGroup::Modulation));
}

// ---------------------------------------------------------------- the DVB / ISDB / DVB-S rows


// DVB-T2: what the standard forbids with the other values (EN 302 755, annex I for T2-Lite). The values in the map are choice indices.
using Values = std::map<std::string, double>;

int valueOf(const Values& v, const char* key) {
    const auto it = v.find(key);
    return it == v.end() ? 0 : (int)std::lround(it->second);
}
bool isLite(const Values& v) { return valueOf(v, "t2.profile") == 1; }
int fftSize(const Values& v) { return 1024 << std::max(0, std::min(5, valueOf(v, "t2.fft"))); }
int pilotMask(const Values& v, int gi) { return t2PilotMask(fftSize(v), gi, valueOf(v, "t2.miso") == 1, true); }

const char* const kLite256 = "T2-Lite does not use 256-QAM with code rate 2/3 or 3/4 (EN 302 755 annex I.5, table I.4).";

const char* blockFft(const Values& v, int i) {
    if (isLite(v) && !t2LiteFft(1024 << i)) return "T2-Lite has no 1K or 32K FFT (EN 302 755 annex I.7.1).";
    return nullptr;
}
const char* blockGi(const Values& v, int i) {
    if (!isLite(v) || pilotMask(v, i)) return nullptr;
    return valueOf(v, "t2.miso") == 1 ? "T2-Lite does not allow this guard interval with this FFT size in MISO (EN 302 755 annex I.7.3, table I.6)."
                                      : "T2-Lite does not allow this guard interval with this FFT size (EN 302 755 annex I.7.3, table I.5).";
}
const char* blockPp(const Values& v, int i) {
    if (!isLite(v)) return nullptr;
    if (i == 7) return "T2-Lite does not use pilot pattern PP8 (EN 302 755 annex I.7.2).";
    if (pilotMask(v, valueOf(v, "t2.gi")) >> i & 1) return nullptr;
    return valueOf(v, "t2.miso") == 1
               ? "T2-Lite does not allow this pilot pattern with this FFT size and guard interval in MISO (EN 302 755 annex I.7.3, table I.6)."
               : "T2-Lite does not allow this pilot pattern with this FFT size and guard interval (EN 302 755 annex I.7.3, table I.5).";
}
const char* blockMod(const Values& v, int i) {
    const int cod = valueOf(v, "t2.plpCod");
    if (isLite(v) && t2CodeRateAllowed(cod, true) && !t2ModCodAllowed(i, cod, true)) return kLite256;
    return nullptr;
}
const char* blockCod(const Values& v, int i) {
    const bool lite = isLite(v);
    if (!t2CodeRateAllowed(i, lite))
        return lite ? "T2-Lite has no code rate 4/5 or 5/6 (EN 302 755 annex I.3, table I.1)."
                    : "1/3 and 2/5 are code rates of T2-Lite only (EN 302 755 annex I.3, table I.1): choose the T2-Lite profile.";
    if (!t2ModCodAllowed(valueOf(v, "t2.plpMod"), i, lite)) return kLite256;
    return nullptr;
}
const char* blockRot(const Values& v, int i) {
    if (i == 1 && !t2RotationAllowed(valueOf(v, "t2.plpMod"), isLite(v))) return "T2-Lite never rotates 256-QAM (EN 302 755 annex I.5, table I.4).";
    return nullptr;
}
const char* blockShort(const Values& v, int i) {
    if (i == 0 && isLite(v)) return "T2-Lite uses only short 16200-bit FEC frames (EN 302 755 annex I.3): always on.";
    return nullptr;
}
D BLK(D d, const char* (*f)(const Values&, int)) { d.block = f; return d; }

void dvbt2Rows(std::vector<D>& v) {
    add(v, {
        PROBE(S(G(SET(pick("t2.profile", "Profile", "T2-Base, or T2-Lite for simple mobile and handheld receivers (EN 302 755 annex I): no 1K / 32K FFT, no PP8, short FEC frames only, the extra code rates 1/3 and 2/5, at most 4 Mbit/s for the programme. Choices T2-Lite does not allow are greyed out. A T2-Base signal that keeps to every T2-Lite rule tells T2-Lite receivers so (T2_BASE_LITE).", 0, {"T2-Base", "T2-Lite"}),
                      [](TxRequest& r, double x) { const int s1 = r.synth.tx.s1; r.synth.tx.s1 = (x > 0.5 ? 3 : 0) + (s1 == 1 || s1 == 4 ? 1 : 0); }), TxPGroup::Modulation)), 0.12),
        PROBE(A(SET(pick("t2.miso", "Transmitter groups", "SISO: one transmitter. MISO: the Alamouti code for two transmitter groups of a single-frequency network (EN 302 755 cl. 9.1); this transmitter sends group 1, which a receiver decodes on its own.", 0, {"SISO", "MISO"}),
                    [](TxRequest& r, double x) { r.synth.tx.s1 = (r.synth.tx.s1 >= 3 ? 3 : 0) + (x > 0.5 ? 1 : 0); }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(pick("t2.fft", "FFT size", "The number of carriers: larger sizes carry more and stand longer echoes, smaller ones cope better with movement.", 3, {"1K", "2K", "4K", "8K", "16K", "32K"}, 0,
                             {(double)fftModeFromSize(1024)->code, (double)fftModeFromSize(2048)->code, (double)fftModeFromSize(4096)->code, (double)fftModeFromSize(8192)->code, (double)fftModeFromSize(16384)->code, (double)fftModeFromSize(32768)->code}), blockFft),
                    [](TxRequest& r, double x) { r.synth.tx.s2field1 = (int)x; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(pick("t2.gi", "Guard interval", "The pause before each symbol that absorbs echoes. Not every pilot pattern is allowed with every guard (EN 302 755 tables 58 and 59; T2-Lite tables I.5 and I.6).", 4, {"1/32", "1/16", "1/8", "1/4", "1/128", "19/128", "19/256"}), blockGi),
                    [](TxRequest& r, double x) { r.synth.tx.giIdx = (int)x; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(pick("t2.pp", "Pilot pattern", "How densely the reference carriers are spread: denser patterns follow a changing channel better and carry less.", 6, {"PP1", "PP2", "PP3", "PP4", "PP5", "PP6", "PP7", "PP8"}), blockPp),
                    [](TxRequest& r, double x) { r.synth.tx.pp = (int)x; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(pick("t2.plpMod", "Constellation", "The modulation of the data PLP: more points carry more and need a stronger signal.", 2, {"QPSK", "16-QAM", "64-QAM", "256-QAM"}), blockMod),
                    [](TxRequest& r, double x) { r.synth.tx.plpMod = (int)x; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(pick("t2.plpCod", "Code rate", "The LDPC code rate of the data PLP. 1/3 and 2/5 are T2-Lite only; T2-Lite has no 4/5 and 5/6.", 2, {"1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "1/3", "2/5"}), blockCod),
                    [](TxRequest& r, double x) { r.synth.tx.plpCod = (int)x; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(flag("t2.rot", "Rotated constellation", "Turns the constellation so each point is spread over both axes, which helps against deep fades.", true), blockRot),
                    [](TxRequest& r, double x) { r.synth.tx.plpRot = x > 0.5; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(BLK(flag("t2.short", "Short FEC frames", "16200-bit FEC frames instead of 64800: lower latency, a little less efficient. T2-Lite always uses them.", false), blockShort),
                    [](TxRequest& r, double x) { r.synth.tx.plpShort = x > 0.5; }), TxPGroup::Framing), 0.12),
        PROBE(A(SET(flag("t2.ext", "Extended carriers", "More carriers at the band edges (8K, 16K and 32K only).", false),
                    [](TxRequest& r, double x) { r.synth.tx.ext = x > 0.5; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(flag("t2.tr", "Tone reservation (PAPR)", "Reserves carriers for peak-power reduction (L1-pre PAPR field = TR): the carriers are left empty, so a receiver ignores them.", false),
                    [](TxRequest& r, double x) { r.synth.tx.tr = x > 0.5; }), TxPGroup::Modulation), 0.12),
        PROBE(A(SET(TV(intr("t2.frameSyms", "Frame length", "OFDM symbols in a T2 frame including the P2 symbols (0 = about 60 ms). EN 302 755 allows a frame up to 250 ms; a longer one is sent as asked.", "symbols", 0, 0, 250), 40),
                    [](TxRequest& r, double x) { r.synth.tx.dataSymbols = x <= 0 ? 0 : std::max(18, (int)x); }), TxPGroup::Framing), 0.25),
        PROBE(A(SET(TV(intr("t2.ti", "Time-interleaver blocks", "Time-interleaver blocks per frame (0 = none). More spreads a burst error wider. T2-Lite: each block holds at most 2^18 cells (annex I.8); fewer FEC blocks are sent when they would not fit.", "", 3, 0, 255), 1),
                    [](TxRequest& r, double x) { r.synth.tx.plpTi = (int)x; }), TxPGroup::Framing), 0.12),
        PROBE(A(SET(pick("t2.l1Mod", "L1 signalling modulation", "The modulation of the L1-post signalling.", 1, {"BPSK", "QPSK", "16-QAM", "64-QAM"}),
                    [](TxRequest& r, double x) { r.synth.tx.l1Mod = (int)x; }), TxPGroup::Framing), 0.12),
        PROBE(A(SET(hexr("t2.cellId", "Cell ID", "CELL_ID of the L1 signalling (16 bits).", 0x1001, 0, 0xFFFF, "0x%04X"),
                    [](TxRequest& r, double x) { r.synth.tx.cellId = (int)x; }), TxPGroup::Framing), 0.12),
        PROBE(A(SET(intr("t2.plpId", "PLP ID", "PLP_ID of the data PLP (0 - 255).", "", 0, 0, 255),
                    [](TxRequest& r, double x) { r.synth.tx.plpId = (int)x; }), TxPGroup::Framing), 0.12),
        PROBE(A(SET(pick("t2.version", "T2 version", "T2_VERSION of the L1 signalling: 1.1.1, 1.2.1 or 1.3.1.", 2, {"1.1.1", "1.2.1", "1.3.1"}),
                    [](TxRequest& r, double x) { r.synth.tx.t2Version = (int)x; }), TxPGroup::Framing), 0.12),
        PROBE(W(A(SET(flag("t2.l1Scr", "Scramble L1-post", "Sets the L1_POST_SCRAMBLED bit and scrambles the L1-post (version 1.3.1 only).", true),
                    [](TxRequest& r, double x) { r.synth.tx.l1Scrambled = x > 0.5; }), TxPGroup::Framing), "t2.version=2"), 0.12),
        PROBE(A(SET(hexr("t2.networkId", "Network ID", "NETWORK_ID of the L1 signalling (16 bits).", 0x3085, 0, 0xFFFF, "0x%04X"),
                    [](TxRequest& r, double x) { r.synth.tx.networkId = (int)x; }), TxPGroup::Framing), 0.12),
        PROBE(A(SET(hexr("t2.systemId", "T2 system ID", "T2_SYSTEM_ID of the L1 signalling (16 bits).", 0x8001, 0, 0xFFFF, "0x%04X"),
                    [](TxRequest& r, double x) { r.synth.tx.systemId = (int)x; }), TxPGroup::Framing), 0.12),
    });
}

void dvbtRows(std::vector<D>& v) {
    add(v, {
        PROBE(A(SET(pick("dvbt.mode", "FFT mode", "2K or 8K carriers; 4K is the DVB-H mode of annex F.", 1, {"2K", "8K", "4K (DVB-H)"}, 0, {0, 1, 2}), [](TxRequest& r, double x) { r.synth.dvbtMode = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("dvbt.guard", "Guard interval", "The pause before each symbol that absorbs echoes.", 2, {"1/32", "1/16", "1/8", "1/4"}),
                    [](TxRequest& r, double x) { r.synth.dvbtGuard = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("dvbt.mod", "Constellation", "The modulation of the carriers (a hierarchy needs 16-QAM or 64-QAM).", 2, {"QPSK", "16-QAM", "64-QAM"}), [](TxRequest& r, double x) { r.synth.dvbtMod = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("dvbt.rate", "Code rate (FEC)", "The convolutional code rate (of the high-priority stream when a hierarchy is on).", 1, {"1/2", "2/3", "3/4", "5/6", "7/8"}), [](TxRequest& r, double x) { r.synth.dvbtRate = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("dvbt.hier", "Hierarchy", "Hierarchical modulation: a robust high-priority stream (QPSK) and a low-priority one on top. Alpha is the distance between the constellation quadrants.", 0, {"none", "alpha = 1", "alpha = 2", "alpha = 4"}),
                    [](TxRequest& r, double x) { r.synth.dvbtHier = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(W(A(SET(pick("dvbt.rateLp", "Low-priority code rate", "The code rate of the low-priority stream.", 1, {"1/2", "2/3", "3/4", "5/6", "7/8"}), [](TxRequest& r, double x) { r.synth.dvbtRateLp = (int)x; }), TxPGroup::Modulation), "dvbt.hier>0"), 0.05),
        PROBE(A(SET(flag("dvbt.cellOn", "Send the cell ID", "Puts the cell ID into the TPS signalling (the length indicator changes from 23 to 31 bits).", false), [](TxRequest& r, double x) { r.synth.dvbtCellOn = x > 0.5; }), TxPGroup::Framing), 0.12),
        PROBE(W(A(SET(hexr("dvbt.cellId", "Cell ID", "The cell identifier in the TPS (16 bits).", 0x1001, 0, 0xFFFF, "0x%04X"), [](TxRequest& r, double x) { r.synth.dvbtCellId = (int)x; }), TxPGroup::Framing), "dvbt.cellOn=1"), 0.12),
        PROBE(W(A(SET(flag("dvbt.indepth", "In-depth interleaver", "The longer symbol interleaver of annex F (2K and 4K only).", false), [](TxRequest& r, double x) { r.synth.dvbtInDepth = x > 0.5; }), TxPGroup::Framing), "dvbt.mode!=1"), 0.05),
        PROBE(A(SET(flag("dvbt.dvbh", "DVB-H signalling", "Sends the DVB-H length indicator (33 TPS bits) with the two service bits below.", false), [](TxRequest& r, double x) { r.synth.dvbtDvbh = x > 0.5; }), TxPGroup::Framing), 0.12),
        PROBE(W(A(SET(flag("dvbt.timeSlicing", "Time slicing", "The DVB-H service indication: time slicing is in use.", false), [](TxRequest& r, double x) { r.synth.dvbtTimeSlicing = x > 0.5; }), TxPGroup::Framing), "dvbt.dvbh=1"), 0.12),
        PROBE(W(A(SET(flag("dvbt.mpeFec", "MPE-FEC", "The DVB-H service indication: MPE-FEC is in use.", false), [](TxRequest& r, double x) { r.synth.dvbtMpeFec = x > 0.5; }), TxPGroup::Framing), "dvbt.dvbh=1"), 0.12),
    });
}

void isdbtRows(std::vector<D>& v) {
    add(v, {
        PROBE(S(SET(pick("isdbt.bw", "Channel width", "6 MHz in Japan and the Americas, 7 or 8 MHz elsewhere.", 0, {"6 MHz", "7 MHz", "8 MHz"}, 6), [](TxRequest& r, double x) { r.synth.isdbtBwMhz = (int)x; })), 0.05),
        PROBE(A(SET(pick("isdbt.mode", "FFT mode", "Mode 1 (2K), 2 (4K) or 3 (8K) carriers.", 2, {"mode 1 (2K)", "mode 2 (4K)", "mode 3 (8K)"}, 1),
                    [](TxRequest& r, double x) { r.synth.isdbtMode = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("isdbt.guard", "Guard interval", "The pause before each symbol that absorbs echoes.", 2, {"1/32", "1/16", "1/8", "1/4"}),
                    [](TxRequest& r, double x) { r.synth.isdbtGuard = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("isdbt.mod", "Constellation (layer B)", "The modulation of the programme layer; the one-segment layer A stays QPSK 2/3.", 3, {"DQPSK", "QPSK", "16-QAM", "64-QAM"}),
                    [](TxRequest& r, double x) { r.synth.isdbtMod = (int)x; }), TxPGroup::Modulation), 0.05),
        PROBE(A(SET(pick("isdbt.rate", "Code rate (layer B)", "The convolutional code rate of the programme layer.", 2, {"1/2", "2/3", "3/4", "5/6", "7/8"}),
                    [](TxRequest& r, double x) { r.synth.isdbtRate = (int)x; }), TxPGroup::Modulation), 0.05),
    });
}

void dvbc2Rows(std::vector<D>& v) {
    add(v, {
        PROBE(A(SET(pick("dvbc2.mcs", "Modulation and code rate", "The data PLP's constellation and LDPC rate (EN 302 769 table).", 0,
                         {"256-QAM 5/6", "16-QAM 4/5", "64-QAM 2/3", "256-QAM 3/4", "64-QAM 9/10", "256-QAM 9/10", "1024-QAM 3/4", "4096-QAM 5/6"}),
                    [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; }), TxPGroup::Modulation), 0.25),
        PROBE(A(SET(pick("dvbc2.gi", "Guard interval", "1/64 or 1/128 of the symbol.", 0, {"1/64", "1/128"}),
                    [](TxRequest& r, double x) { r.synth.modeOpt[1] = (int)x; }), TxPGroup::Modulation), 0.25),
        PROBE(A(SET(pick("dvbc2.slice", "Data slice type", "Type 1, or Type 2 with the robust or the high-efficiency FECFRAME header.", 0, {"Type 1", "Type 2 robust header", "Type 2 high-efficiency header"}),
                    [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Framing), 0.25),
        PROBE(A(SET(pick("dvbc2.ti", "Time interleaving", "Symbols the data is spread over.", 0, {"none", "4 symbols", "8 symbols", "16 symbols"}),
                    [](TxRequest& r, double x) { r.synth.modeOpt[3] = (int)x; }), TxPGroup::Framing), 0.25),
        PROBE(A(SET(flag("dvbc2.notch", "Narrowband notch", "Leaves a narrow band of carriers empty (a protected service in the cable).", false),
                    [](TxRequest& r, double x) { r.synth.modeOpt[4] = x > 0.5 ? 1 : 0; }), TxPGroup::Modulation), 0.25),
        PROBE(A(SET(flag("dvbc2.short", "Short FEC frames", "16200-bit FEC frames instead of 64800.", false),
                    [](TxRequest& r, double x) { r.synth.modeOpt[5] = x > 0.5 ? 1 : 0; }), TxPGroup::Framing), 0.25),
        PROBE(W(A(SET(flag("dvbc2.plp2", "Second PLP", "A second data PLP in the Type 2 slice.", false),
                    [](TxRequest& r, double x) { r.synth.modeOpt[6] = x > 0.5 ? 1 : 0; }), TxPGroup::Framing), "dvbc2.slice>0"), 0.25),
    });
}

void dvbsRows(std::vector<D>& v, double symDef = 5e6) {
    add(v, {
        S(SET(TV(num("dvbs.symrate", "Symbol rate", "Symbols a second (QO-100 DATV uses 333 k to 2 M, satellites 22 M to 30 M).", "sym/s", symDef, 25e3, 60e6, "%.0f"), symDef * 0.5),
              [](TxRequest& r, double x) { r.synth.modeVal[0] = x; })),
        A(SET(pick("dvbs.std", "Standard", "DVB-S2, the older DVB-S, or DVB-S2X.", 0, {"DVB-S2", "DVB-S", "DVB-S2X"}), [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; }), TxPGroup::Modulation),
        W(A(SET(pick("dvbs.mod", "Modulation", "QPSK is the most robust; the APSK constellations carry more.", 0, {"QPSK", "8PSK", "16APSK", "32APSK", "64APSK (S2X)", "128APSK (S2X)", "256APSK (S2X)"}),
                [](TxRequest& r, double x) { r.synth.modeOpt[1] = (int)x; }), TxPGroup::Modulation), "dvbs.std!=1"),
        W(TV(A(SET(pick("dvbs.cr", "Code rate", "The DVB-S2 LDPC code rate (2/3 when set to default).", 0, {"default (2/3)", "1/4", "1/3", "2/5", "1/2", "3/5", "2/3", "3/4", "4/5", "5/6", "8/9", "9/10"}),
                [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation), 4), "dvbs.std!=1"),
        W(TV(A(SET(pick("dvbs.crS", "Code rate", "The DVB-S convolutional code rate.", 0, {"default (2/3)", "1/2", "2/3", "3/4", "5/6", "7/8"}),
                   [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation), 3), "dvbs.std=1"),
        A(SET(pick("dvbs.rolloff", "Roll-off", "The spectrum's edge: smaller is narrower and needs a better receiver.", 0, {"0.35", "0.25", "0.20", "0.15", "0.10", "0.05"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[3] = (int)x; }), TxPGroup::Filters),
        W(A(SET(pick("dvbs.frame", "Frame size", "Normal (64800 bits) or short (16200 bits) FEC frames.", 0, {"normal", "short"}), [](TxRequest& r, double x) { r.synth.modeOpt[4] = (int)x; }), TxPGroup::Framing), "dvbs.std!=1"),
        W(A(SET(flag("dvbs.pilots", "Pilots", "Pilot blocks in the frame help a receiver with phase noise and low SNR.", false), [](TxRequest& r, double x) { r.synth.modeOpt[5] = x > 0.5 ? 1 : 0; }), TxPGroup::Framing), "dvbs.std!=1"),
        W(A(SET(pick("dvbs.vcm", "Frame mix / phase noise", "Off, a different MODCOD frame by frame (VCM), or the LNB phase noise of EN 302 307-1 annex H.8 (typical or critical).", 0, {"off", "VCM", "phase noise typical", "phase noise critical"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[7] = (int)x; }), TxPGroup::Framing), "dvbs.std!=1"),
        W(A(SET(TV(num("dvbs.plscr", "PL scrambling code", "Gold code number n of the physical-layer scrambling (0 is the default; others select a stream when several share a transponder).", "", 0, 0, 262141, "%.0f"), 5),
              [](TxRequest& r, double x) { r.synth.modeVal[2] = x; }), TxPGroup::Framing), "dvbs.std!=1"),
        W(A(SET(TV(num("dvbs.dummy", "Dummy frames", "Send a dummy PLFRAME after this many data frames (0 = never).", "frames", 0, 0, 1000, "%.0f"), 2),
              [](TxRequest& r, double x) { r.synth.modeOpt[8] = (int)x; }), TxPGroup::Framing), "dvbs.std!=1"),
        W(A(SET(flag("dvbs.npd", "Null packet deletion", "Drops the null packets from the stream and sends their count in the DNP byte (EN 302 307-1 annex D.3).", false),
              [](TxRequest& r, double x) { r.synth.modeOpt[9] = x > 0.5 ? 1 : 0; }), TxPGroup::Framing), "dvbs.std!=1"),
        A(SET(num("dvbs.clockppm", "Clock offset", "Transmitter symbol clock error.", "ppm", 0, -200, 200, "%.0f"),
              [](TxRequest& r, double x) { r.synth.modeVal[1] = x; }), TxPGroup::Output),
        A(SET(flag("dvbs.invert", "Spectral inversion", "Turns the spectrum over (for an up-converter with a high-side oscillator).", false), [](TxRequest& r, double x) { r.synth.modeOpt[6] = x > 0.5 ? 1 : 0; }), TxPGroup::Output),
    });
}

// the TV payload: a transport stream file or the test card with the names of the multiplex
void tvPayload(std::vector<D>& v, const std::string& id) {
    if (id == "atsc3") {   // ATSC 3.0: the file is encoded into its ROUTE / fMP4 programme (HEVC or H.264 and AAC), up to 64 s of it going round
        v.push_back(META(file("tv.file", "Picture or video file", "Your picture or video with its sound, encoded into the ATSC 3.0 programme (up to 64 s of it go round). Empty: the test card and tones."),
                         "a file of the test machine; tests/atsc3/test_atsc3_synth_basic.cpp encodes a file"));
        return;
    }
    v.push_back(META(file("tv.file", "MPEG-TS / video file", "Your .ts / .m2ts is sent as it is; other video is remuxed when FFmpeg can. A live stream: udp://@:1234 (or a multicast group). Empty: a test card with the names below."),
                     "a file of the test machine; tests/tx/test_tx_mux.cpp sends files"));
    v.push_back(custom("tv.mux", "Multiplex", "Network, provider, first service ID and up to four programmes (name and picture source each).", TxPField::Name));
    v.push_back(HID(custom("tv.network", "Network name", "", TxPField::Network)));
}

// ---------------------------------------------------------------- the builder

void digitalTvRows(std::vector<D>& v, const std::string& id) {
    if (id == "dvbt2" || id == "dvbt") {
        if (id == "dvbt2")
            v.push_back(S(FLD(pick("dvb.bw", "Channel width", "The width of the channel the multiplex is sent in. 1.7 MHz is the narrow DVB-T2 channel (Band III, L-band, amateur TV); 1 MHz down to 125 kHz are the narrow amateur widths (the timing scales with the width).", 0, {"8 MHz", "7 MHz", "6 MHz", "5 MHz", "1.7 MHz", "1 MHz", "500 kHz", "333 kHz", "250 kHz", "125 kHz"}, 0, {8, 7, 6, 5, 1.7, 1, 0.5, 1.0 / 3, 0.25, 0.125}), TxPField::BandwidthMhz)));
        else
            v.push_back(S(FLD(pick("dvb.bw", "Channel width", "The width of the channel the multiplex is sent in. 1 MHz down to 125 kHz are the narrow amateur widths (the timing scales with the width).", 0, {"8 MHz", "7 MHz", "6 MHz", "5 MHz", "1 MHz", "500 kHz", "333 kHz", "250 kHz", "125 kHz"}, 0, {8, 7, 6, 5, 1, 0.5, 1.0 / 3, 0.25, 0.125}), TxPField::BandwidthMhz)));
        v.back().probeSec = 0.05;
    }
    tvPayload(v, id);
    if (id == "dvbt2") dvbt2Rows(v);
    if (id == "dvbt") dvbtRows(v);
    if (id == "isdbt") isdbtRows(v);
    if (id == "dvbs") dvbsRows(v);
    if (id == "dvbc2") dvbc2Rows(v);
    if (id == "dtmb")   // 8 MHz: 7.56 Msym/s; 6 MHz (Cuba): 5.67 Msym/s, the same choice the receiver makes (modeOpt[7] = 1)
        v.push_back(A(SET(pick("dtmb.bw", "Channel width", "8 MHz in China, Hong Kong and Macau, 6 MHz in Cuba. The symbol rate follows it (7.56 or 5.67 Msym/s); a receiver must be set to the same width.", 0, {"8 MHz", "6 MHz (Cuba)"}),
                          [](TxRequest& r, double x) { r.synth.modeOpt[7] = x >= 1 ? 1 : 0; }), TxPGroup::Modulation));
    if (id == "dtmb" || id == "dvbc" || id == "atsc3" || id == "atsc" || id == "dvbsh" || id == "isdbs")
        v.push_back(A(custom("scene.options", "Generator settings", "The generator's own settings (shared with the receiver's test signal); its noise and offset controls do not apply here."), TxPGroup::Modulation));
}

void hamTvRows(std::vector<D>& v) {
    add(v, {
        S(G(pick("hamtv.signal", "Kind of signal", "FM-ATV is the usual one on 23 cm and above, with the sound on a subcarrier; run the radio at 20 Msps. AM-TV is sent like broadcast TV, for 70 cm and an ordinary analog TV set. Narrow band TV (24 to 1000 lines, the sound on a carrier of its own if you want) starts at about 20 kHz; on USB, LSB or VSB it takes about half the width of AM.", 0, {"FM-ATV", "AM-TV", "Narrow band TV, AM", "Narrow band TV, FM", "Narrow band TV, USB", "Narrow band TV, LSB", "Narrow band TV, VSB"}), TxPGroup::Payload)),
        custom("atv.picture", "Picture source", "The test card, a video file or a camera / capture card.", TxPField::File),
        text("atv.ident", "Callsign on the card", "Your callsign, drawn on the test card or, in narrow band TV, on the picture (empty: ONAIR TEST).", TxPField::Callsign),
        custom("atv.sound", "Sound", "A tone, a melody, an unmodulated carrier, none, the microphone or a file."),
        W(S(G(pick("hamtv.lines", "Lines", "625 lines at 50 Hz with PAL colour, or 525 lines at 60 Hz with NTSC colour.", 0, {"625 (PAL)", "525 (NTSC)"}), TxPGroup::Payload)), "hamtv.signal<2"),
        W(S(G(TV(intr("hamtv.nbLines", "Lines", "Lines in a picture; 32 is the usual narrow band TV. Twice the lines need four times the width. The receiver must be set to the same.", "", 32, 24, 1000), 60), TxPGroup::Payload)), "hamtv.signal>1"),
        W(S(G(TV(num("hamtv.nbFps", "Pictures a second", "12.5 is usual. Fewer pictures need less width, and movement becomes jerky. The receiver must be set to the same.", "", 12.5, 1, 30, "%.1f"), 5), TxPGroup::Payload)), "hamtv.signal>1"),
        W(S(G(pick("hamtv.nbScan", "Scan", "Down: the lines run top to bottom, side by side, as mechanical television. Across: left to right at 4:3, as television. The receiver must be set to the same.", 0, {"Down (NBTV)", "Across (TV)"}), TxPGroup::Payload)), "hamtv.signal>1"),
        W(S(G(pick("hamtv.nbPicture", "Picture", "The test picture sent when no camera or video file is chosen. The test card is the one analog TV sends (with the moving box, the frame strip and the clock); it needs about 100 lines or more to be read.", 0, {"Bars and grey band", "Bars", "Grey ramp", "Chessboard", "Ramp across", "Test card (as analog TV)"}), TxPGroup::Payload)), "hamtv.signal>1"),
        W(S(G(flag("hamtv.nbColour", "Colour", "Sends the picture in colour, on AM, FM, USB, LSB and VSB alike: the colour follows the brightness inside every line. It takes 1.7 times the width. OnAir SDR from 5.6 on shows it by itself; other receivers show a squeezed grey picture.", false), TxPGroup::Payload)), "hamtv.signal>1"),
        W(META(S(G(pick("hamtv.nbFit", "Camera or file shape", "What happens to a camera or video file of another shape, such as 16:9. Fill: the sides are cut off. Black bars: the whole picture, with bars. Squeeze: the whole picture, pressed into the shape of the frame.", 0, {"Fill (cut the sides)", "Black bars (letterbox)", "Squeeze to fit"}), TxPGroup::Payload)), "only with a camera or a video file (tests/atv/test_atv_raster.cpp)"), "hamtv.signal>1"),
        W(G(flag("hamtv.nbText", "Callsign on the picture", "Writes your callsign (or the station name) in white on a black band near the bottom of the picture. Needs about 60 lines or more to be read.", true), TxPGroup::Payload), "hamtv.signal>1"),
        W(S(G(TV(pick("hamtv.nbSound", "Sound carrier", "The sound on a carrier of its own beside the picture, in wide FM or AM, as a second transmitter would send it (the Sound row above picks what it plays). Listen with a second receiver set to WFM or AM on its frequency.", 0, {"none", "WFM", "AM"}), 1), TxPGroup::Payload)), "hamtv.signal>1"),
        W(A(TV(num("hamtv.nbSndKhz", "Sound carrier offset", "Where the sound carrier sits from the picture carrier. 0 puts it just above the picture; a negative offset puts it below.", "kHz", 0, -5000, 5000, "%.1f"), 40), TxPGroup::Modulation), "hamtv.nbSound>0"),
        W(A(TV(num("hamtv.nbSndBwKhz", "Sound bandwidth", "The audio bandwidth of the sound. On AM the carrier takes twice this; on WFM twice this plus twice the deviation.", "kHz", 5, 0.3, 20, "%.1f"), 2), TxPGroup::Modulation), "hamtv.nbSound>0"),
        W(A(TV(num("hamtv.nbSndDevKhz", "Sound deviation", "WFM: the peak swing of the sound carrier. 75 kHz is broadcast FM; less makes a narrower carrier.", "kHz", 25, 1, 100, "%.1f"), 60), TxPGroup::Modulation), "hamtv.nbSound=1"),
        W(A(TV(num("hamtv.nbSndDb", "Sound level", "The sound carrier against the picture's peak.", "dB", -10, -40, 0, "%.0f"), -3), TxPGroup::Modulation), "hamtv.nbSound>0"),
        W(A(TV(num("hamtv.nbSyncMs", "Sound timing", "Moves the sound against the picture until lips and sound meet on the receiver: positive sends the sound later, negative sends the picture later.", "ms", 0, -2000, 2000, "%.0f"), 300), TxPGroup::Modulation), "hamtv.nbSound>0"),
        W(A(num("hamtv.nbDevKhz", "Video deviation", "Narrow band TV on FM: the peak swing. The receiver must be set to the same.", "kHz", 5, 1, 5000, "%.1f"), TxPGroup::Modulation), "hamtv.signal=3"),
        W(A(TV(num("hamtv.nbOppKhz", "Other sideband", "How much of the other sideband is sent: -1 by the modulation (none for USB and LSB, a fifth of the picture's width for VSB, all for AM). Less than the picture's width on AM makes an asymmetric signal.", "kHz", -1, -1, 5000, "%.1f"), 0.3), TxPGroup::Modulation), "hamtv.signal=2|4|5|6"),
        W(A(flag("hamtv.colour", "Colour", "Off sends a black and white picture, which goes a little further.", true), TxPGroup::Modulation), "hamtv.signal<2"),
        W(A(num("hamtv.devMhz", "Video deviation", "FM-ATV: the swing from the sync tip to white.", "MHz", 7, 1, 14, "%.1f"), TxPGroup::Modulation), "hamtv.signal=0"),
        W(A(pick("hamtv.soundMhz", "Sound subcarrier", "FM-ATV: where the sound sits above the picture. The receiver must be set to the same.", 0, {"6.5 MHz", "6.0 MHz", "5.5 MHz", "4.5 MHz (NTSC)", "none"}, 0, {6.5, 6.0, 5.5, 4.5, 0}), TxPGroup::Modulation), "hamtv.signal=0"),
        W(A(flag("hamtv.emph", "Video pre-emphasis", "FM-ATV: the CCIR 405 curve satellite and most 23 cm receivers expect. Turn it off for FPV receivers.", true), TxPGroup::Modulation), "hamtv.signal=0"),
        W(A(TV(pick("atv.aspect", "Picture format", "How the picture is fitted into the frame. Auto: 16:9 for a wide camera or file, else 4:3. Two more fill a 4:3 picture without bars. PALplus (625 lines, PAL): a letterbox on 4:3 sets, the full 16:9 picture on PALplus ones.", 0, {"Auto", "4:3", "16:9", "4:3, sides cut off", "4:3, squeezed", "16:9 PALplus"}), 2), TxPGroup::Modulation), "hamtv.signal<2"),
        A(SET(pick("atv.pattern", "Test picture", "What the test card source draws.", 0, {"test card", "colour bars", "grey ramp"}), [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation),
    });
    tvServiceRows(v, "hamtv.signal=1");
    for (auto& d : v) if (!d.custom) d.probeSec = 0.03;
}

void analogTvRows(std::vector<D>& v) {
    add(v, {
        custom("atv.picture", "Picture source", "The test card, a video file or a camera / capture card.", TxPField::File),
        text("atv.ident", "Ident on the card", "The station name drawn on the test card (empty: ONAIR TEST).", TxPField::Name),
        custom("atv.sound", "Sound carrier", "A tone, a melody, an unmodulated carrier, none, the microphone or a file."),
        A(SET(pick("atv.system", "System", "The line standard and the channel: B/G, I, D/K, M (NTSC) ...", 0, {"B/G", "B (7 MHz)", "I", "D/K", "M (NTSC)", "N", "A (405)", "C", "E (819)", "H", "K'", "L", "L'", "FM-ATV (23 cm, 625 lines)",
                   "525 lines, PAL-60 / NTSC 4.43", "441 lines, Germany", "441 lines, France", "455 lines, France", "375 lines, Germany", "441 lines, USA", "343 lines, USA", "343 lines, Moscow", "567 lines, Philips"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[0] = x >= 13 ? 2 + (int)x : (int)x; }), TxPGroup::Modulation),   // from FM-ATV on: system options 15 .. (13 and 14 are NBTV)
        A(SET(TV(pick("atv.colour", "Colour", "The colour system; usual for the system is PAL, or NTSC for M.", 0, {"usual for the system", "PAL", "NTSC", "SECAM", "monochrome"}), 2),
              [](TxRequest& r, double x) { r.synth.modeOpt[1] = (int)x; }), TxPGroup::Modulation),
        A(TV(pick("atv.aspect", "Picture format", "How the picture is fitted into the frame. 4:3: a wider picture gets bars above and below. 16:9: the anamorphic frame of 16:9 receivers and transceivers such as the Icom IC-905 (a 4:3 picture gets bars at the sides); the wide screen signalling (625 lines, line 23) says which. Auto: 16:9 for a wide camera or file, else 4:3. Two more fill a 4:3 picture without bars. PALplus (625 lines, PAL): a letterbox on 4:3 sets, the full 16:9 picture on PALplus ones.", 0, {"Auto", "4:3", "16:9", "4:3, sides cut off", "4:3, squeezed", "16:9 PALplus"}), 2), TxPGroup::Modulation),
        A(SET(pick("atv.pattern", "Test picture", "What the test card source draws.", 0, {"test card", "colour bars", "grey ramp"}), [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation),
        W(A(pick("atv.setup", "Black level", "NTSC sends black a little above the blanking level (7.5 IRE); Japan sends both at the same level.", 0, {"7.5 IRE (America)", "0 IRE (Japan)"}), TxPGroup::Modulation), "atv.system=4"),
        W(A(pick("atv.secam", "SECAM line identification", "How the receiver tells the two colour lines apart: by the subcarrier before the picture of each line, by nine lines in the field blanking, or both.", 0, {"lines and fields", "lines only", "fields only"}), TxPGroup::Modulation), "atv.colour=3"),
    });
    tvServiceRows(v, nullptr);
    for (auto& d : v) if (!d.custom) d.probeSec = 0.03;
}

// a full DRM transmitter: live sound (our own AAC-LC encoder), the whole channel coding, the SDC, a slide show
void drmRows(std::vector<D>& v, const TxModeSpec& m) {
    add(v, {
        TT(text("drm.label", "Station label", "The station label in the SDC (up to 16 characters).", TxPField::Name), "ONAIR DRM"),
        text("drm.text", "Text message", "The text message the receiver shows. Several messages, with | between them, take turns.", TxPField::Text),
    });
    audioSource(v);
    D width = SET(pick("drm.width", "Bandwidth", "The channel the signal fills: 9 or 10 kHz are the usual short wave channels, 18 or 20 kHz double ones. DRM+ (mode E) is always 100 kHz.", 3,
                       {"4.5 kHz", "5 kHz", "9 kHz", "10 kHz", "18 kHz", "20 kHz"}), [](TxRequest& r, double x) { r.synth.modeOpt[1] = (int)x + 1; });
    width.block = [](const std::map<std::string, double>& n, int idx) -> const char* {
        const auto it = n.find("drm.mode");
        const int m = it == n.end() ? 1 : (int)it->second;
        return (m == 2 || m == 3) && idx != 3 && idx != 5 ? "Robustness modes C and D have only 10 and 20 kHz (ES 201 980, table 48)." : nullptr;
    };
    add(v, {
        S(SET(pick("drm.mode", "Robustness mode", "B is the usual one for short wave (sky wave). A: ground wave and local short wave, the most data. C and D: hard paths (long distance, near vertical incidence). E: DRM+ for the VHF bands, 100 kHz wide.", 1,
                   {"A", "B", "C", "D", "E (DRM+, VHF)"}), [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x + 1; })),
        A(W(width, "drm.mode<4"), TxPGroup::Modulation),
        A(SET(pick("drm.qam", "Modulation", "The data carriers (MSC): 64-QAM carries the most, 16-QAM is more robust. DRM+: 16-QAM or 4-QAM.", 0, {"64-QAM (DRM+: 16-QAM)", "16-QAM (DRM+: 4-QAM)"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation),
        A(SET(pick("drm.prot", "Protection", "The error correction of the data carriers. Usual: level 1 (64-QAM) or 0 (16-QAM). Level 0 is the most robust, level 3 carries the most; 16-QAM has levels 0 and 1 only.", 0,
                   {"usual", "level 0 (most robust)", "level 1", "level 2", "level 3 (most data)"}), [](TxRequest& r, double x) { r.synth.modeOpt[3] = (int)x; }), TxPGroup::Modulation),
        A(W(TV(pick("drm.uep", "Protection of the sound's main part", "Sends the start of every sound frame with its own, stronger protection, so the sound breaks up later when the signal gets weak (unequal error protection). Pick a lower level than the one above; it costs some bit rate.", 0,
               {"same as the rest", "level 0 (most robust)", "level 1", "level 2"}), 1), "drm.mode<4"), TxPGroup::Modulation),
        A(pick("drm.sdcq", "Modulation of the service data", "The SDC: label, text settings and service list. The second choice is more robust and carries half as much, so names come more slowly.", 0, {"16-QAM (DRM+: 4-QAM)", "4-QAM (DRM+: 4-QAM, stronger code)"}), TxPGroup::Modulation),
        A(SET(pick("drm.interleave", "Time interleaving", "Long (2 s) rides through the fades of short wave; short (400 ms) starts faster at the receiver.", 0, {"long (2 s)", "short (400 ms)"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[4] = (int)x; }), TxPGroup::Modulation),
        META(S(pick("drm.codec", "Audio coding", "AAC: OnAir's own encoder, nothing to install. xHE-AAC: much better sound at the same bit rate, coded by exhale, which you get once with the button below (it is not part of OnAir). xHE-AAC needs about 19 kbit/s: a 10 kHz channel with 64-QAM, or wider.", 0,
               {"AAC (built in)", "xHE-AAC (exhale)"})), "only with the user-installed exhale encoder and sound from the microphone or a file (tests/drm/test_drm_xhe_enc.cpp)"),
        W(custom("drm.xhe", "xHE-AAC encoder", "Whether exhale was found, and the button to get it."), "drm.codec>0"),
        A(W(pick("drm.stereo", "AAC channels", "Stereo needs more bits: use it from 18 kHz of bandwidth on, or in DRM+.", 0, {"mono", "stereo"}), "drm.codec<1"), TxPGroup::Audio),
        META(A(W(pick("drm.xhech", "xHE-AAC channels", "Auto: stereo when the channel has room for it (about 50 kbit/s), else mono.", 0, {"auto", "mono", "stereo"}), "drm.codec>0"), TxPGroup::Audio), "only with the user-installed exhale encoder (tests/drm/test_drm_xhe_enc.cpp)"),
        A(pick("drm.rate", "Audio sampling rate", "24 kHz sounds better; 12 kHz needs fewer bits (narrow channels, strong protection). DRM+ always uses 24 kHz.", 0, {"24 kHz", "12 kHz"}), TxPGroup::Audio),
        A(SET(pick("drm.sound", "Test sound", "What is sent when the audio input is the test tone.", 0, {"melody", "1 kHz tone", "silence"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[5] = (int)x; }), TxPGroup::Audio),
        A(W(FLD(num("audio.tone", "Test tone", "The pitch of the test tone.", "Hz", 1000, 50, 10000, "%.0f"), TxPField::ToneHz), "drm.sound=1"), TxPGroup::Audio),
        A(W(num("drm.toneDb", "Test tone level", "The peak of the test tone against full scale.", "dB", -6, -60, 0, "%.0f"), "drm.sound=1"), TxPGroup::Audio),
        A(hexr("drm.sid", "Service ID", "The 24 bit service identifier: receivers keep the station under it. Use your own, not a broadcaster's.", 0xE12345, 1, 0xFFFFFF, "%06X"), TxPGroup::Payload),
        A(pick("drm.lang", "Language", "The language of the programme (SDC).", 5, {"none", "Arabic", "Bengali", "Chinese", "Dutch", "English", "French", "German", "Hindi", "Japanese", "Javanese", "Korean", "Portuguese", "Russian", "Spanish", "other"}), TxPGroup::Payload),
        A(pick("drm.ptype", "Programme type", "What the station carries (SDC), like the RDS programme type.", 10,
               {"none", "news", "current affairs", "information", "sport", "education", "drama", "culture", "science", "varied", "pop music", "rock music", "easy listening", "light classical", "serious classical", "other music"}), TxPGroup::Payload),
        PROBE(TV(A(country("drm.country", "Country", "The country of the station (SDC)."), TxPGroup::Payload), 5), 3),
        PROBE(A(flag("drm.time", "Date and time", "Sends the date and time (UTC) of this computer.", true), TxPGroup::Payload), 3),
        A(flag("drm.textOn", "Send the text message", "Off: no text message, 80 bit/s more for the sound.", true), TxPGroup::Payload),
        PROBE(A(num("drm.af1", "Other frequency 1", "Another frequency of the same programme: a receiver can change to it by itself. 0: none.", "kHz", 0, 0, 300000, "%.0f"), TxPGroup::Payload), 3),
        PROBE(A(W(num("drm.af2", "Other frequency 2", "Another frequency of the same programme. 0: none.", "kHz", 0, 0, 300000, "%.0f"), "drm.af1>0"), TxPGroup::Payload), 3),
        PROBE(A(W(num("drm.af3", "Other frequency 3", "Another frequency of the same programme. 0: none.", "kHz", 0, 0, 300000, "%.0f"), "drm.af2>0"), TxPGroup::Payload), 3),
        A(META(FLD(file("drm.slides", "Slide show or website", "A JPEG or PNG picture (at most 50 kB) or a folder of them: a slide show next to the sound. The index.html of a website, or its folder: a broadcast website. Empty: neither."), TxPField::Path),
               "a file of the test machine; tests/drm/test_drm_txdata.cpp sends them"), TxPGroup::Payload),
        A(META(FLD(file("drm.news", "News pages (Journaline)", "A text file. The first line is the name of the service; a line that starts with # is the title of a page, the lines below it are its text. Empty: no news pages."), TxPField::Logo),
               "a file of the test machine; tests/drm/test_drm_txdata.cpp sends one"), TxPGroup::Payload),
        A(META(text("drm.dataName", "Name of the data services", "Up to 16 characters. Empty: the station label.", TxPField::Network), "only with a slide show, a website or news pages (tests/drm/test_drm_txdata.cpp)"), TxPGroup::Payload),
        A(META(pick("drm.dataRate", "Slide show or website: speed", "What the pictures or pages take from the channel, in bit/s (DRM+: four times as much). A 20 kB picture takes 45 s at 3600.", 2, {"900", "1800", "3600", "7200", "10800"}, 0, {1, 2, 4, 8, 12}),
               "only with a slide show or a website (tests/drm/test_drm_txdata.cpp)"), TxPGroup::Payload),
        A(META(pick("drm.newsRate", "News pages: speed", "What the news pages take from the channel, in bit/s (DRM+: four times as much).", 1, {"900", "1800", "3600", "7200"}, 0, {1, 2, 4, 8}),
               "only with news pages (tests/drm/test_drm_txdata.cpp)"), TxPGroup::Payload),
        A(flag("drm.st2", "Second station", "A second station with its own name and sound in the same signal. The two share the bits for sound, so use a wide channel (18 or 20 kHz, or DRM+).", false), TxPGroup::Payload),
        PROBE(TT(A(W(text("drm.st2name", "Second station: name", "Up to 16 characters. Empty: the name of the first station and a 2.", TxPField::KeyedText), "drm.st2=1"), TxPGroup::Payload), "SECOND"), 6),
        A(W(META(FLD(file("drm.st2file", "Second station: sound file", "A WAV, MP3 or other sound file. It plays over and over (its first 10 minutes). Empty: the test melody."), TxPField::KeyedText),
                 "a file of the test machine; tests/drm/test_drm_txservices.cpp sends one"), "drm.st2=1"), TxPGroup::Payload),
        A(W(intr("drm.st2share", "Second station: share of the sound", "How much of the bits for sound the second station gets. The first station has the rest.", "%", 50, 10, 90), "drm.st2=1"), TxPGroup::Payload),
        A(W(hexr("drm.st2sid", "Second station: ID", "The 24 bit service identifier of the second station. It must not be the ID of the first station or one of the three after it: the data services use those.", 0xE12340, 1, 0xFFFFFF, "%06X"), "drm.st2=1"), TxPGroup::Payload),
        A(W(pick("drm.st2stereo", "Second station: channels", "Stereo needs more bits.", 0, {"mono", "stereo"}), "drm.st2=1"), TxPGroup::Payload),
        META(A(flag("drm.more", "More data services", "A programme guide, TPEG traffic data and a second slide show or website. A signal has room for three data services, or two beside a second station.", false), TxPGroup::Payload),
             "only shows the rows below"),
        TT(A(W(ML(text("drm.guide", "Programme guide", "One programme on each line: start (UTC), length in minutes, title, and after a | what it is about. Example: 20:00 60 Evening news | The day in the world. A line with a date (2026-12-24) sets the day of the lines below it; without one it is today.", TxPField::KeyedText)), "drm.more=1"), TxPGroup::Payload), "20:00 60 Evening news"),
        A(W(META(FLD(file("drm.tpeg", "TPEG file", "A file of TPEG traffic data (at most 1 MB). It is sent over and over. Empty: no TPEG."), TxPField::KeyedText),
                 "a file of the test machine; tests/drm/test_drm_txservices.cpp sends one"), "drm.more=1"), TxPGroup::Payload),
        A(W(META(FLD(file("drm.slides2", "Second slide show or website", "A picture, a folder of pictures or a website, sent beside the first one. Empty: none."), TxPField::KeyedText),
                 "a file of the test machine; tests/drm/test_drm_txservices.cpp sends one"), "drm.more=1"), TxPGroup::Payload),
        A(W(META(pick("drm.moreRate", "Guide, TPEG, second slide show: speed", "What each of them takes from the channel, in bit/s (DRM+: four times as much).", 1, {"900", "1800", "3600", "7200"}, 0, {1, 2, 4, 8}),
                 "only with one of the three services above (tests/drm/test_drm_txservices.cpp)"), "drm.more=1"), TxPGroup::Payload),
    });
}

// AM stereo: C-QUAM of the microphone or a file, or plain AM
void cquamRows(std::vector<D>& v) {
    audioSource(v);
    add(v, {
        S(pick("cquam.stereo", "Stereo", "C-QUAM stereo: left and right on one AM carrier with the 25 Hz pilot; a mono radio hears both. Mono: plain AM.", 0,
               {"C-QUAM stereo", "mono (plain AM)"})),
        A(num("cquam.depthPct", "Modulation depth", "How far a full-scale sound swings the carrier. 90 % is usual; over 100 % the positive peaks go higher (C-QUAM allows 125 %), the negative ones are cut.", "%", 90, 10, 125, "%.0f"), TxPGroup::Modulation),
        A(pick("cquam.bw", "Audio bandwidth", "How high the sound goes. 4.5 kHz fits the 9 kHz channels of Europe, Africa, Asia and Australia; 10 kHz is the NRSC limit of the 10 kHz channels of the Americas. 15 and 20 kHz are high fidelity and 30 to 40 kHz wide on the air.", 1,
               {"4.5 kHz", "5 kHz", "7.5 kHz", "10 kHz", "15 kHz", "20 kHz"}), TxPGroup::Modulation),
        A(W(num("cquam.pilotPct", "Pilot level", "The 25 Hz tone that tells a receiver the station is in stereo, in percent of the carrier. 0: no pilot, receivers stay mono.", "%", 5, 0, 10, "%.1f"), "cquam.stereo=0"), TxPGroup::Modulation),
        A(pick("cquam.sound", "Test sound", "What is sent when the audio input is the test tone: tones on the left (440 Hz) and right (660 Hz) for a separation check.", 0,
               {"left 440 Hz, right 660 Hz", "left only", "right only"}), TxPGroup::Audio),
    });
    amssRows(v, "cquam.stereo=1");   // both use the carrier's phase: plain AM only
}

// CDR: the station and the signal (cdr_gen.h). The rows of the signal write the generator's own options
void cdrRows(std::vector<D>& v) {
    add(v, {
        TT(text("cdr.name", "Station name", "The network name receivers show: plain Latin letters, digits and signs.", TxPField::Name), "MY STATION"),
        text("cdr.text", "Text", "A text of your own, sent all the time beside the sound. Every language works.", TxPField::Text),
    });
    audioSource(v);
    add(v, {
        custom("cdr.enc", "DRA+ encoder", "Whether the encoder for the digital sound was found, and how to add it."),
        META(FLD(file("cdr.stream", "Saved DRA+ file", "A .dra file (Save stream on the CDR screen writes one). It is sent as the digital sound over and over, and needs no encoder. Empty: the audio input."), TxPField::KeyedText),
             "a file of the test machine; tests/tx/test_tx_cdr.cpp sends one"),
        S(SET(pick("cdr.sm", "Spectrum mode", "The first two are digital only. The others put digital blocks on both sides of a normal FM programme, which every FM radio plays.", 0,
                   {"1: digital, 100 kHz", "2: digital, 200 kHz", "9: digital beside stereo FM", "10: digital beside stereo FM, wider", "22: digital beside mono FM", "23: digital beside mono FM, wider"}, 0, {1, 2, 3, 4, 5, 6}),
              [](TxRequest& r, double x) { r.synth.modeOpt[1] = (int)x; })),
        A(SET(pick("cdr.tm", "Transmission mode", "How the carriers are spaced. Mode 1 is the usual one.", 0, {"1", "2", "3"}, 1), [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; }), TxPGroup::Modulation),
        A(SET(pick("cdr.msd", "Modulation", "The carriers of the programmes: 64QAM carries three times as much as QPSK and needs a stronger signal.", 0, {"QPSK", "16QAM", "64QAM"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation),
        A(SET(pick("cdr.rate", "Code rate", "How much of the signal carries the programmes; the rest is error correction. 1/4 is the most robust, 3/4 carries the most.", 3, {"1/4", "1/3", "1/2", "3/4"}, 1),
              [](TxRequest& r, double x) { r.synth.modeOpt[3] = (int)x; }), TxPGroup::Modulation),
        A(SET(pick("cdr.sdi", "Modulation of the service data", "The carriers of the station's name and service list.", 0, {"QPSK", "16QAM", "64QAM"}), [](TxRequest& r, double x) { r.synth.modeOpt[4] = (int)x; }), TxPGroup::Modulation),
        A(SET(pick("cdr.alloc", "Time interleaving", "Longer interleaving rides through longer fades; the receiver starts later.", 0, {"1 frame (640 ms)", "2 frames", "4 frames"}, 1),
              [](TxRequest& r, double x) { r.synth.modeOpt[5] = (int)x; }), TxPGroup::Modulation),
        A(W(SET(flag("cdr.fm", "FM programme", "The normal FM signal between the digital blocks. Off: only the digital blocks are sent.", true), [](TxRequest& r, double x) { r.synth.modeOpt[6] = x > 0.5 ? 0 : 1; }), "cdr.sm>1"), TxPGroup::Modulation),
        META(A(FLD(num("audio.tone", "Test tone", "The pitch of the test tone.", "Hz", 1000, 50, 10000, "%.0f"), TxPField::ToneHz), TxPGroup::Audio), "only heard in the spectrum modes with FM or with a DRA+ encoder (tests/tx/test_tx_cdr.cpp)"),
        META(A(pick("cdr.kbps", "Digital sound: bit rate", "Automatic: as much as the signal has room for, up to 128 kbit/s.", 0,
                    {"automatic", "16 kbit/s", "24 kbit/s", "32 kbit/s", "48 kbit/s", "64 kbit/s", "96 kbit/s", "128 kbit/s", "192 kbit/s", "256 kbit/s"}, 0, {0, 16, 24, 32, 48, 64, 96, 128, 192, 256}), TxPGroup::Audio),
             "only with the user-installed DRA+ encoder (tests/tx/test_tx_cdr.cpp)"),
        META(A(pick("cdr.arate", "Digital sound: sampling rate", "Automatic: follows the bit rate.", 0, {"automatic", "24 kHz", "32 kHz", "48 kHz"}, 0, {0, 24000, 32000, 48000}), TxPGroup::Audio),
             "only with the user-installed DRA+ encoder (tests/tx/test_tx_cdr.cpp)"),
        META(A(pick("cdr.ach", "Digital sound: channels", "Automatic: stereo from 32 kbit/s on.", 0, {"automatic", "mono", "stereo"}), TxPGroup::Audio),
             "only with the user-installed DRA+ encoder (tests/tx/test_tx_cdr.cpp)"),
        TT(A(text("cdr.country", "Country", "Three letters, for example CHN. Empty: CHN.", TxPField::KeyedText), TxPGroup::Payload), "LTU"),
        A(hexr("cdr.nid", "Network ID", "The number of the station's network.", 0x100, 0x20, 0xFFFFFF, "%06X"), TxPGroup::Payload),
        A(hexr("cdr.sid", "Service ID", "The number of the sound service. The text service has this number plus 2.", 0x1001, 1, 0xFFFD, "%04X"), TxPGroup::Payload),
    });
}

void broadcastAudioRows(std::vector<D>& v, const TxModeSpec& m, const std::string& id) {
    if (id == "dab") dabRows(v);
    else if (id == "drm") drmRows(v, m);
    else if (id == "cquam") cquamRows(v);
    else if (id == "cdr") cdrRows(v);
    else if (id == "hdr") add(v, {
        S(SET(pick("hdr.waveform", "Waveform", "MP1, MP3 and MP11 are the hybrid FM forms (MP3 adds a third programme, MP11 a fourth); MA1 is hybrid AM, MA3 all-digital AM.", 0, {"MP1 (FM)", "MP3 (FM)", "MA1 (AM)", "MA3 (AM)", "MP11 (FM)"}, 0, {0, 2, 1, 3, 4}),
              [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; })),
        TT(text("hdr.name", "Station name", "The station name the receiver shows (up to 12 characters).", TxPField::Name), "MY STATION"),
        text("hdr.title", "Song title", "The title in the first programme's song data.", TxPField::Text),
        text("hdr.artist", "Artist", "The artist in the first programme's song data.", TxPField::Dest),
        META(text("hdr.slogan", "Slogan", "Sent as the station's slogan and its message (up to 95 characters).", TxPField::Network), "one of many station messages, not in every probe; tests/tx/test_tx.cpp reads it back"),
        TT(text("hdr.call", "Call sign", "The four letters of the station.", TxPField::Callsign), "KQED"),
        META(logoFile("hdr.logo", "Logo image", "A PNG or JPEG of at most 64 KB, sent as the first programme's picture. Empty: the built-in logo."), "a file of the test machine; tests/tx/test_tx.cpp sends one"),
    });
    if (id == "hdr") {
        add(v, {
            A(META(FLD(file("hdr.stationLogo", "Station logo", "A PNG or JPEG of at most 64 KB that stands for the station itself: receivers show it when a song has no picture. All pictures share about 1 KB/s. Empty: no logo."), TxPField::KeyedText),
                   "read back in tests/tx/test_tx.cpp"), TxPGroup::Payload),
            A(META(text("hdr.hd2name", "HD2 name", "The name of programme 2 in the station guide (up to 12 characters).", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), TxPGroup::Payload),
            A(META(text("hdr.hd2title", "HD2 song title", "The title in the song data of programme 2.", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), TxPGroup::Payload),
            A(META(text("hdr.hd2artist", "HD2 artist", "The artist in the song data of programme 2.", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), TxPGroup::Payload),
            A(META(FLD(file("hdr.hd2pic", "HD2 picture", "A PNG or JPEG of at most 64 KB, shown with programme 2. Empty: no picture."), TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), TxPGroup::Payload),
            A(W(META(text("hdr.hd3name", "HD3 name", "The name of programme 3 in the station guide (up to 12 characters).", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=1|4"), TxPGroup::Payload),
            A(W(META(text("hdr.hd3title", "HD3 song title", "The title in the song data of programme 3.", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=1|4"), TxPGroup::Payload),
            A(W(META(text("hdr.hd3artist", "HD3 artist", "The artist in the song data of programme 3.", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=1|4"), TxPGroup::Payload),
            A(W(META(FLD(file("hdr.hd3pic", "HD3 picture", "A PNG or JPEG of at most 64 KB, shown with programme 3. Empty: no picture."), TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=1|4"), TxPGroup::Payload),
            A(W(META(text("hdr.hd4name", "HD4 name", "The name of programme 4 in the station guide (up to 12 characters).", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=4"), TxPGroup::Payload),
            A(W(META(text("hdr.hd4title", "HD4 song title", "The title in the song data of programme 4.", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=4"), TxPGroup::Payload),
            A(W(META(text("hdr.hd4artist", "HD4 artist", "The artist in the song data of programme 4.", TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=4"), TxPGroup::Payload),
            A(W(META(FLD(file("hdr.hd4pic", "HD4 picture", "A PNG or JPEG of at most 64 KB, shown with programme 4. Empty: no picture."), TxPField::KeyedText), "read back in tests/tx/test_tx.cpp"), "hdr.waveform=4"), TxPGroup::Payload),
        });
        audioSource(v);
        add(v, {
            custom("hdr.enc", "HDC encoder", "Whether the encoder for the digital sound was found, and how to add it."),
            META(A(W(pick("hdr.split", "Sound bit rates", "How the two FM programmes share the main channel.", 0, {"HD1 48, HD2 32 kbit/s", "HD1 64, HD2 16 kbit/s"}), "hdr.waveform=0|1|4"), TxPGroup::Audio),
                 "only with the user-installed HDC encoder (tests/hdr/test_hdr_hdc_enc.cpp)"),
            A(W(SET(TV(num("hdr.amHost", "Analog AM level", "MA1: the analog AM against its nominal level; the digital sidebands stay where they are.", "dB", 0, -10, 6, "%.0f"), -6),
                    [](TxRequest& r, double x) { r.synth.modeVal[0] = x; }), "hdr.waveform=2"), TxPGroup::Modulation),
            A(W(SET(TV(flag("hdr.amReduced", "Reduced digital bandwidth", "AM: only the primary sidebands, for a narrow channel or a neighbour close by (no secondary, tertiary or PIDS1).", false), 1),
                    [](TxRequest& r, double x) { r.synth.modeOpt[1] = x > 0.5 ? 1 : 0; }), "hdr.waveform=2|3"), TxPGroup::Modulation),
            A(W(SET(num("hdr.digital", "Digital level", "The digital sidebands against the analog FM. -20 dB is the original level; US stations may use up to -10 dB.", "dB", -20, -20, -10, "%.0f"),
                    [](TxRequest& r, double x) { r.synth.modeVal[0] = -(x + 20); }), "hdr.waveform=0|1|4"), TxPGroup::Modulation),
        });
    }
    for (auto& d : v) d.probeSec = 3.0;   // the SDC and the text come once a superframe (1.2 s)
}

void ftxRows(std::vector<D>& v, const std::string& id) {
    add(v, {
        text("ftx.call", "Callsign", "Your callsign (a standard callsign: prefix, one digit, up to three letters).", TxPField::Callsign),
        TT(text("ftx.grid", "Grid", "Your four-character Maidenhead locator.", TxPField::Grid), "KO25"),
    });
    if (id == "wspr") v.push_back(S(FLD(TV(intr("wspr.dbm", "Power", "The power written in the message, in dBm (WSPR rounds to 0, 3, 7 ...).", "dBm", 37, 0, 60), 30), TxPField::Dbm)));
    else add(v, {
        S(FLD(pick("ftx.kind", "Message", "CQ with your grid, a signal report to another station, or free text.", 0, {"CQ", "Report", "Free text"}), TxPField::Kind)),
        W(TT(text("ftx.to", "To", "The station the report is for.", TxPField::Dest), "SV1ABC"), "ftx.kind=1"),
        W(TT(text("ftx.text", "Text", "Free text (up to 13 characters).", TxPField::Text), "TNX 73"), "ftx.kind=2"),
    });
    hfAudioPos(v, 1500, "Audio frequency", nullptr);
    v.push_back(A(FLD(pick("hf.sideband", "Sideband", "Upper sideband puts the signal above the dial frequency, lower sideband below it.", 0, {kSideband[0], kSideband[1]}), TxPField::Variant), TxPGroup::Modulation));
    for (auto& d : v) d.probeSec = 1.0;
}

void rttyRows(std::vector<D>& v) {
    add(v, {
        text("rtty.text", "Text", "What is sent (Baudot: letters, figures and a few signs).", TxPField::Text),
        A(FLD(pick("rtty.baud", "Speed", "45.45 baud is the amateur standard.", 0, {"45.45 baud", "50 baud", "75 baud", "100 baud"}), TxPField::BaudIdx), TxPGroup::Modulation),
        A(FLD(pick("rtty.shift", "Shift", "The distance between mark and space; 170 Hz is the amateur standard.", 0, {"170 Hz", "200 Hz", "425 Hz", "450 Hz", "850 Hz"}), TxPField::ShiftIdx), TxPGroup::Modulation),
        A(num("rtty.markHz", "Mark tone", "The audio frequency of the mark tone (2125 Hz is the usual one).", "Hz", 2125, 300, 3000, "%.0f"), TxPGroup::Modulation),
        A(FLD(flag("rtty.reverse", "Reverse", "Mark is the upper tone.", false), TxPField::Reverse), TxPGroup::Modulation),
        A(FLD(pick("hf.sideband", "Sideband", "Upper sideband puts the tones above the dial frequency, lower sideband below it.", 0, {kSideband[0], kSideband[1]}), TxPField::Variant), TxPGroup::Modulation),
    });
    for (auto& d : v) d.probeSec = 1.5;
}

// makeCp16TxGenerator (cp16_gen.h)
void cp16Rows(std::vector<D>& v) {
    add(v, {
        text("cp16.text", "Text", "The characters drawn on the waterfall (the font of the mode's screen).", TxPField::Text),
        A(num("cp16.char", "Seconds a character", "How long one 16-row character and its blank row take; slower is stronger.", "s", 2, 0.5, 8, "%.1f"), TxPGroup::Modulation),
        A(num("cp16.spacing", "Carrier spacing", "The distance between the 16 carriers (CRAC uses 10 to 20 Hz).", "Hz", 15, 5, 30, "%.1f"), TxPGroup::Modulation),
        A(num("cp16.base", "Lowest carrier", "The audio frequency of the left column of the character.", "Hz", 1000, 200, 3000, "%.0f"), TxPGroup::Modulation),
        A(flag("cp16.lsb", "Lower sideband", "Send below the dial frequency instead of above it.", false), TxPGroup::Modulation),
    });
    for (auto& d : v) d.probeSec = 1.5;
}

void keyboardRows(std::vector<D>& v, const TxModeSpec& m, const std::string& id) {
    if (id == "cp16") return cp16Rows(v);
    if (id == "esubghz") {   // makeEsubghzTxGenerator
        add(v, {
            text("esubghz.text", "Message", "One plain chat line (encrypted lines are sent from the mode's Chat screen).", TxPField::Text),
            A(num("esubghz.ifHz", "Offset from the centre", "Where the signal sits in the samples, from the radio's centre frequency.", "Hz", 0, -500000, 500000, "%.0f"), TxPGroup::Modulation),
        });
        return;
    }
    if (id == "meshcore") {   // makeMeshCoreTxGenerator
        add(v, {
            text("meshcore.text", "Message", "One line to the Public channel; the MeshCore screen sends adverts and direct messages.", TxPField::Text),
            A(intr("meshcore.sf", "Spreading factor", "SF5 to SF12 (the EU narrow preset uses SF8).", "", 8, 5, 12), TxPGroup::Modulation),
            A(pick("meshcore.bwHz", "Bandwidth", "The LoRa bandwidth (the EU narrow preset uses 62.5 kHz).", 1, {"31.25 kHz", "62.5 kHz", "125 kHz", "250 kHz", "500 kHz"}, 0, {31250, 62500, 125000, 250000, 500000}), TxPGroup::Modulation),
            A(pick("meshcore.cr", "Coding rate", "The forward error correction: 4/5 is the least, 4/8 the most.", 3, {"4/5", "4/6", "4/7", "4/8"}, 5), TxPGroup::Modulation),
            TV(A(intr("meshcore.preamble", "Preamble", "The up-chirps before the sync word (32 at SF8 and below, else 16).", "", 32, 6, 64), TxPGroup::Framing), 16),
            META(A(num("meshcore.gapSec", "Pause between frames", "Silence between two frames of the same burst.", "s", 0.05, 0, 10, "%.2f"), TxPGroup::Timing), "only between the frames of a burst; one text line is one frame"),
            HID(custom("meshcore.name", "Sender name", "The node name the MeshCore screen sets.", TxPField::Name)),
            A(num("meshcore.ifHz", "Offset from the centre", "Where the signal sits in the samples (default: where the Transmit window expects a LoRa signal).", "Hz", -meshTuning().tuneOffsetHz, -500000, 500000, "%.0f"), TxPGroup::Modulation),
        });
        for (auto& d : v) d.probeSec = 0.6;
        return;
    }
    {   // Olivia, Contestia, MFSK, THOR, DominoEX, Feld Hell (makeKbdTx)
        const int fam = m.variant - 26;
        v.push_back(text("kbd.text", "Text", "What is sent, repeated until Stop.", TxPField::Text));
        if (fam == KbdOlivia || fam == KbdContestia) {
            v.push_back(A(pick("kbd.tones", "Tones", "More tones are more robust and slower.", 4, {"2", "4", "8", "16", "32", "64", "128", "256"}, 0, {2, 4, 8, 16, 32, 64, 128, 256}), TxPGroup::Modulation));
            v.push_back(A(pick("kbd.bw", "Bandwidth", "The width of the signal.", 3, {"125 Hz", "250 Hz", "500 Hz", "1000 Hz", "2000 Hz"}, 0, {125, 250, 500, 1000, 2000}), TxPGroup::Modulation));
        } else if (kbdVariantCount(fam) > 1) {
            static std::vector<std::vector<const char*>> names(kKbdFamilies);
            static std::once_flag once;
            std::call_once(once, [] { for (int f = 0; f < kKbdFamilies; f++) for (int i = 0; i < kbdVariantCount(f); i++) names[(size_t)f].push_back(kbdVariantName(f, i)); });
            v.push_back(A(pick("kbd.variant", "Variant", "The speed and tone set of the family.", kbdDefaultVariant(fam), names[(size_t)fam]), TxPGroup::Modulation));
        }
        hfAudioPos(v, 1500, "Centre frequency", "kbd.lsb");
        for (auto& d : v) d.probeSec = 4.0;   // MFSK, THOR and DominoEX send a preamble first
    }
}

void cwRows(std::vector<D>& v) {
    add(v, {
        text("cw.text", "Text", "What is keyed, repeated until Stop.", TxPField::Text),
        S(FLD(TV(intr("cw.wpm", "Speed", "Words a minute.", "wpm", 20, 5, 60), 30), TxPField::Wpm)),
    });
    hfAudioPos(v, 700, "Pitch", nullptr);
    for (auto& d : v) d.probeSec = 0.6;
}

void pskRows(std::vector<D>& v) {
    static std::vector<const char*> names;
    static std::once_flag once;
    std::call_once(once, [] { for (int i = 0; i < kPskModes; i++) names.push_back(pskModeName(i)); });
    add(v, {
        text("psk.text", "Text", "What is sent, repeated until Stop.", TxPField::Text),
        S(FLD(pick("psk.mode", "Mode", "BPSK31 is the usual one; the faster and QPSK / 8PSK modes carry more.", 0, names), TxPField::Variant)),
    });
    hfAudioPos(v, 1000, "Audio frequency", nullptr);
    for (auto& d : v) d.probeSec = 2.0;
}

void js8Rows(std::vector<D>& v) {
    add(v, {
        text("js8.call", "Callsign", "Your callsign.", TxPField::Callsign),
        TT(text("js8.grid", "Grid", "Your four-character Maidenhead locator.", TxPField::Grid), "KO25"),
        TT(text("js8.to", "To", "The station or group the text is for (empty with a text: @ALLCALL).", TxPField::Dest), "@HB"),
        text("js8.text", "Text", "A directed message; empty: a heartbeat with your grid.", TxPField::Text),
        META(A(FLD(num("audio.tone", "Audio frequency", "Where the signal sits in the audio passband, as an offset above the dial frequency.", "Hz", 1000, 200, 3000, "%.0f"), TxPField::ToneHz), TxPGroup::Modulation),
             "JS8 frames wait for the next 15 s UTC slot; tests/js8 checks the frequency"),
    });
    for (auto& d : v) if (!d.meta) d.meta = "JS8 frames wait for the next 15 s UTC slot; the time-dependent start makes a sample compare meaningless";
}

void hamdrmRows(std::vector<D>& v) {
    add(v, {
        text("hamdrm.call", "Callsign", "Your callsign, sent with the file.", TxPField::Callsign),
        META(file("hamdrm.file", "File to send", "Any file, sent as a HamDRM object. Empty: the test picture."), "a file of the test machine; tests/hfdig sends files"),
    });
    for (auto& d : v) d.probeSec = 3.0;
}

void sstvRows(std::vector<D>& v) {
    static std::vector<const char*> names;
    static std::once_flag once;
    std::call_once(once, [] { for (int i = 0; i < sstvModeCount(); i++) names.push_back(sstvModeInfo(i).name); });
    add(v, {
        META(text("sstv.call", "Callsign", "Stamped on the picture.", TxPField::Callsign), "stamped into picture lines that are sent after many seconds"),
        META(file("sstv.file", "Picture", "A JPEG, PNG, BMP, GIF or PPM picture, made to fit the mode. Empty: the test picture."), "a file of the test machine"),
        S(FLD(TV(pick("sstv.mode", "SSTV mode", "The picture format and speed (Martin M1 and Scottie S1 are common).", 0, names), 2), TxPField::Variant)),
    });
    for (auto& d : v) if (!d.probeSec) d.probeSec = 1.5;
}

// the speech goes to Codec 2 at 8 kHz (txPullPcm8k): the analog audio chain does not apply
void freedvRows(std::vector<D>& v) {
    audioSource(v);
    v.push_back(META(A(FLD(num("audio.tone", "Test tone", "The pitch of the test tone, used when the audio input is the test tone.", "Hz", 1000, 100, 3500, "%.0f"), TxPField::ToneHz), TxPGroup::Audio),
                     "the FreeDV encoder needs libcodec2 (user-installed), not on the test machine"));
}

void pagerRows(std::vector<D>& v) {
    add(v, {
        FLD(TV(intr("pager.capcode", "Capcode", "The pager's address (POCSAG: up to 2097151; 0 sends to 1234567).", "", 0, 0, 2097151), 1000001), TxPField::Address),
        text("pager.text", "Text", "An alphanumeric page; empty: a tone-only page.", TxPField::Text),
        S(FLD(TV(pick("pager.speed", "Speed", "POCSAG at 512, 1200 or 2400 baud, or FLEX.", 1, {"POCSAG 512", "POCSAG 1200", "POCSAG 2400", "FLEX 1600/2", "FLEX 3200/2", "FLEX 3200/4", "FLEX 6400/4"}), 0), TxPField::BaudIdx)),
        W(A(FLD(intr("pager.function", "Function bits", "The POCSAG function (0 to 3): which beep or display the pager uses (3 is alphanumeric).", "", 3, 0, 3), TxPField::Function), TxPGroup::Framing), "pager.speed<3"),
    });
    v[0].group = TxPGroup::Payload; v[0].level = TxPLevel::Simple;
    for (auto& d : v) d.probeSec = 1.5;
}

void packetRows(std::vector<D>& v) {
    add(v, {
        text("aprs.call", "Callsign", "Your callsign with SSID (A61AB-9).", TxPField::Callsign),
        TT(text("aprs.dest", "Destination", "The AX.25 destination (APRS).", TxPField::Dest), "APZ001"),
        TT(text("aprs.path", "Path", "The digipeater path (WIDE1-1,WIDE2-1).", TxPField::Path), "WIDE2-2"),
        text("aprs.text", "Comment", "The status or position comment.", TxPField::Text),
        S(FLD(TV(num("aprs.lat", "Latitude", "Your position (0 and 0: a status instead of a position).", "°", 0, -90, 90, "%.5f"), 25.2), TxPField::Lat)),
        S(FLD(TV(num("aprs.lon", "Longitude", "Your position.", "°", 0, -180, 180, "%.5f"), 55.3), TxPField::Lon)),
        A(FLD(pick("aprs.baud", "Speed", "1200 baud AFSK (VHF APRS) or 9600 baud G3RUH.", 0, {"1200 baud", "9600 baud"}), TxPField::BaudIdx), TxPGroup::Modulation),
    });
    for (auto& d : v) d.probeSec = 1.0;
}

void aisRows(std::vector<D>& v) {
    add(v, {
        S(FLD(TV(intr("ais.mmsi", "MMSI", "The vessel's nine-digit identity.", "", 0, 0, 999999999), 247123456), TxPField::Address)),
        text("ais.call", "Callsign", "The vessel's callsign (static data).", TxPField::Callsign),
        TT(text("ais.name", "Vessel name", "The vessel's name (static data).", TxPField::Name), "ONAIR TEST"),
        S(FLD(TV(num("ais.lat", "Latitude", "The vessel's position.", "°", 0, -90, 90, "%.5f"), 25.2), TxPField::Lat)),
        S(FLD(TV(num("ais.lon", "Longitude", "The vessel's position.", "°", 0, -180, 180, "%.5f"), 55.3), TxPField::Lon)),
    });
    for (auto& d : v) d.probeSec = 2.5;
}

void adsbRows(std::vector<D>& v) {
    add(v, {
        text("adsb.call", "Flight ID", "The identification sent (up to eight characters); empty: the demo aircraft.", TxPField::Callsign),
        W(S(FLD(TV(hexr("adsb.icao", "ICAO address", "The 24-bit aircraft address (used with a flight ID).", 0, 0, 0xFFFFFF, "%06X"), 0x4B1234), TxPField::Address)), nullptr),
    });
    for (auto& d : v) d.probeSec = 0.1;
}

void fmVoiceRows(std::vector<D>& v) {
    add(v, {
        TT(text("bfm.ps", "Station name (PS)", "Eight characters the radio shows.", TxPField::Name), "ONAIRFM"),
        PROBE(text("bfm.rt", "Radio text (RT)", "Up to 64 characters of scrolling text.", TxPField::Text), 1.0),
        S(FLD(TV(hexr("bfm.pi", "RDS PI", "The programme identification code (four hex digits).", 0x4A21, 0, 0xFFFF, "%04X"), 0x1234), TxPField::RdsPi)),
        custom("bfm.live", "Live RDS control", "Programme type, flags, the clock and the command port while on the air."),
    });
    audioSource(v);
    add(v, {
        A(FLD(num("fm.deviation", "Deviation", "How far the audio swings the frequency. Broadcast FM uses 75 kHz.", "Hz", 75000, 5000, 100000, "%.0f"), TxPField::Deviation), TxPGroup::Modulation),
        AUD(A(FLD(num("fm.preemph", "Pre-emphasis", "Boosts the high notes before sending: 50 µs in Europe and most of the world, 75 µs in the Americas.", "µs", 50, 25, 100, "%.0f"), TxPField::Preemph), TxPGroup::Modulation)),
        A(flag("bfm.stereo", "Stereo", "Sends the 19 kHz pilot and the stereo difference signal.", true), TxPGroup::Modulation),
        W(A(num("bfm.pilotPct", "Pilot level", "The 19 kHz stereo pilot, as a share of the full deviation.", "%", 9, 0, 20, "%.1f"), TxPGroup::Modulation), "bfm.stereo=1"),
        A(flag("bfm.rds", "RDS", "Sends the station name, radio text and programme type on a 57 kHz subcarrier.", true), TxPGroup::Framing),
        W(A(num("bfm.rdsDevKhz", "RDS level", "How far the RDS subcarrier deviates the carrier.", "kHz", 2, 0.2, 7.5, "%.1f"), TxPGroup::Framing), "bfm.rds=1"),
        W(A(intr("bfm.pty", "Programme type", "The RDS programme type code (0 to 31; 10 is pop music).", "", 10, 0, 31), TxPGroup::Framing), "bfm.rds=1"),
        W(A(flag("bfm.tp", "Traffic programme", "The RDS flag for a station that carries traffic announcements.", true), TxPGroup::Framing), "bfm.rds=1"),
        W(A(flag("bfm.ta", "Traffic announcement now", "The RDS flag that a traffic announcement is on the air.", false), TxPGroup::Framing), "bfm.rds=1"),
        W(META(A(flag("bfm.ct", "Send the clock time", "Sends the computer's UTC time in the RDS clock group so radios set their clock.", false), TxPGroup::Framing),
               "the clock group goes out at the start of each minute; tests/fm checks it"), "bfm.rds=1"),
        W(A(flag("bfm.music", "Music (not speech)", "The RDS flag for music instead of speech.", true), TxPGroup::Framing), "bfm.rds=1"),
        A(flag("bfm.rds2", "RDS2", "Sends three more data subcarriers (66.5, 71.25 and 76 kHz) with the station name, the text and a logo. An ordinary radio ignores them.", false), TxPGroup::Framing),
        W(A(num("bfm.rds2DevKhz", "RDS2 level", "How far each of the three RDS2 subcarriers deviates the carrier.", "kHz", 2, 0.2, 5, "%.1f"), TxPGroup::Framing), "bfm.rds2=1"),
        W(A(logoFile("bfm.logo", "Station logo", "A small PNG or JPEG picture. 5 kB takes about 40 seconds to arrive, the limit is 160 kB."), TxPGroup::Framing), "bfm.rds2=1"),
        A(FLD(num("audio.tone", "Left test tone", "The pitch on the left channel, used when the audio input is the test tone.", "Hz", 1000, 100, 15000, "%.0f"), TxPField::ToneHz), TxPGroup::Audio),
        A(num("bfm.rightHz", "Right test tone", "The pitch on the right channel (0 = three times the left).", "Hz", 0, 0, 15000, "%.0f"), TxPGroup::Audio),
        A(num("bfm.leftAmp", "Left level", "The left test tone, as a share of full audio.", "", 0.5, 0, 1, "%.2f"), TxPGroup::Audio),
        A(num("bfm.rightAmp", "Right level", "The right test tone, as a share of full audio.", "", 0.5, 0, 1, "%.2f"), TxPGroup::Audio),
        A(num("bfm.level", "RF level", "The size of the signal as a share of full scale.", "", 0.3, 0.05, 1.0, "%.2f"), TxPGroup::Output),
    });
    for (auto& d : v) if (!d.probeSec) d.probeSec = 0.15;
}

void airVoiceRows(std::vector<D>& v) {
    audioSource(v);
    add(v, {
        A(pick("am.type", "Type", "AM sends the carrier and both sidebands; DSB only the sidebands.", 0, {"AM (carrier and sidebands)", "DSB (suppressed carrier)"}), TxPGroup::Modulation),
        A(num("am.depthPct", "Modulation depth", "How far the audio swings the signal; more than 100 % over-modulates.", "%", 85, 0, 120, "%.0f"), TxPGroup::Modulation),
        A(num("am.carrierLevel", "Carrier level", "The carrier as a share of full scale (at 85 % depth the peaks reach about full scale).", "", 0.55, 0.05, 1.0, "%.2f"), TxPGroup::Output),
    });
    voiceAudio(v, 0, 4500, kAmAudioMax);
}

void qo100Rows(std::vector<D>& v, const TxParamCtx& c) {
    v.push_back(custom("qo100.path", "QO-100 path", "SSB of the microphone, or DATV (DVB-S/S2) of a file."));
    if (c.variant == 1) {
        tvPayload(v, "dvbs");
        dvbsRows(v, 1e6);   // QO-100 DATV: 1 Msym/s in the wide transponder
        return;
    }
    audioSource(v);
    add(v, {
        A(FLD(pick("ssb.sideband", "Sideband", "Which sideband is sent (QO-100 SSB uses USB).", 0, {kSideband[0], kSideband[1]}, 2), TxPField::Kind), TxPGroup::Modulation),
        A(num("ssb.carrierPct", "Carrier injection", "0 is the normal suppressed carrier; a little carrier helps a receiver lock.", "%", 0, 0, 100, "%.0f"), TxPGroup::Modulation),
        A(num("ssb.level", "Peak level", "The largest signal as a share of full scale.", "", 0.4, 0.05, 1.0, "%.2f"), TxPGroup::Output),
    });
    voiceAudio(v, 300, 2700);
}

void digitalVoiceRows(std::vector<D>& v, const TxModeSpec& m, const std::string& id, const TxParamCtx& c) {
    v.push_back(custom("voice.note", "Vocoder", "What the vocoder can encode here, and the analog fall-back."));
    if (c.analogVoice) { analogSwitch(v, c); for (auto& d : v) if (!d.probeSec) d.probeSec = 0.6; return; }   // analog voice replaces the digital signal: its rows do not apply
    if (id == "dmr") {
        add(v, {
            text("dmr.call", "Callsign", "Your callsign (sent in the talker alias).", TxPField::Callsign),
            S(FLD(TV(intr("dmr.id", "DMR ID", "Your radio ID (up to 16776415).", "", 0, 0, 16776415), 2345678), TxPField::Address)),
            S(FLD(pick("dmr.call.kind", "What to send", "A group or private voice call, an SMS, a GPS position, a kerchunk, or Tier III registration.", 0,
                       {"Group voice call", "Private voice call", "All call", "SMS text message", "LRRP / GPS position", "Kerchunk (open repeater)", "Tier III registration", "Tier III voice request"}), TxPField::Kind)),
            S(FLD(TV(intr("dmr.tg", "Talkgroup", "The talkgroup of a group call, SMS or position.", "", 0, 0, 16776415), 91), TxPField::Talkgroup)),
            W(TT(text("dmr.dest", "Radio ID called", "The radio ID of a private call or the Tier III system.", TxPField::Dest), "3100001"), "dmr.call.kind=1|6|7"),
            W(TT(text("dmr.sms", "Message text", "The SMS text.", TxPField::Text), "HELLO DMR"), "dmr.call.kind=3"),
            W(FLD(TV(num("dmr.lat", "Latitude", "The position sent.", "°", 0, -90, 90, "%.6f"), 25.2), TxPField::Lat), "dmr.call.kind=4"),
            W(FLD(TV(num("dmr.lon", "Longitude", "The position sent.", "°", 0, -180, 180, "%.6f"), 55.3), TxPField::Lon), "dmr.call.kind=4"),
            A(FLD(TV(intr("dmr.cc", "Colour code", "The repeater's colour code (0 to 15).", "", 1, 0, 15), 7), TxPField::ColorCode), TxPGroup::Framing),
            A(FLD(pick("dmr.slot", "Timeslot", "The repeater timeslot.", 0, {"1", "2"}, 1), TxPField::Slot), TxPGroup::Framing),
            META(custom("dmr.slotSync", "Slot sync", "Waits for the repeater's inbound slot when the DMR receiver heard it in the last 10 s."), "only when the DMR receiver heard a repeater (tests/dmr slot sync)"),
            HID(META(A(flag("dmr.aligned", "Aligned channel timing", "The repeater pairs inbound slot 2 with outbound slot 1.", false), TxPGroup::Timing), "with slot sync only")),
            HID(META(A(num("dmr.latencyMs", "Radio latency", "The radio's delay to the air.", "ms", 0, -100, 200, "%.2f"), TxPGroup::Timing), "with slot sync only")),
        });
    } else if (id == "p25" || id == "nxdn" || id == "dpmr") {
        add(v, {
            S(FLD(TV(intr("dv.id", "Radio ID", id == "p25" ? "Your unit ID (24 bits)." : "Your radio ID.", "", 0, 0, 16777215), 123), TxPField::Address)),
            W(TT(text("dv.dest", "Talkgroup / called ID", "The talkgroup or radio called, as a number (empty: the mode's test group). Used with your radio ID.", TxPField::Dest), "777"), "dv.id>0"),
        });
        if (id != "p25") v.push_back(W(TT(text("dv.text", "Short data text", "A short text sent with the call. Used with your radio ID.", TxPField::Text), "HELLO"), "dv.id>0"));
    } else if (id == "dstar") {
        add(v, {
            text("dstar.my", "My callsign", "MYCALL in the header.", TxPField::Callsign),
            TT(text("dstar.ur", "Your callsign", "URCALL (CQCQCQ, or a callsign / reflector command).", TxPField::Dest), "CQCQCQ"),
            text("dstar.text", "Slow-data text", "The 20-character message in the slow data.", TxPField::Text),
        });
    } else if (id == "m17") {
        add(v, {
            text("m17.src", "Callsign", "The source callsign.", TxPField::Callsign),
            TT(text("m17.dst", "Destination", "The destination (@ALL, a callsign or a reflector module).", TxPField::Dest), "N0ABC"),
            text("m17.text", "Packet text", "Sent as a packet when there is no live voice.", TxPField::Text),
        });
    }
    else if (id == "tetra") { if (const txown::Mode* own = txown::find(id)) own->rows(v); }   // a text message in the built-in downlink
    if (!txCanEncodeVoice(m)) analogSwitch(v, c);
    else { audioSource(v); }
    for (auto& d : v) if (!d.probeSec) d.probeSec = 0.6;
}

void marineRows(std::vector<D>& v, const TxParamCtx& c) {
    if (c.subId == "wefax") { analogSwitch(v, c); return; }
    add(v, {
        S(SET(TV(pick("marine.service", "Service", "NAVTEX text, DSC on MF/HF or VHF channel 70, or the weather fax test chart.", 0, {"NAVTEX", "DSC MF/HF", "Weather fax (test chart)", "DSC VHF ch 70"}, 1), 3),
              [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; })),
        W(text("navtex.text", "Message", "The NAVTEX message (ZCZC and NNNN are added when missing).", TxPField::Text), "marine.service=0"),
        W(S(FLD(TV(intr("dsc.mmsi", "MMSI", "The calling station's nine-digit identity.", "", 0, 0, 999999999), 247123456), TxPField::Address)), "marine.service=1|3"),
    });
    for (auto& d : v) d.probeSec = 20.0;   // the demo's 6 s idle, NAVTEX phasing and the DSC dot pattern come first
}

void acarsRows(std::vector<D>& v, const std::string& id) {
    add(v, {
        TT(text("acars.reg", "Aircraft registration", "The registration sent in the downlink.", TxPField::Callsign), "A6-ONA"),
        text("acars.text", "Text", "The free text of the downlink.", TxPField::Text),
    });
    for (auto& d : v) d.probeSec = 1.5;
    if (id == "hfdl") for (auto& d : v) if (!d.meta) d.meta = "the aircraft sends in its slot of the 32 s HFDL frame";
}

void sondeRows(std::vector<D>& v) {
    add(v, {
        TT(text("sonde.serial", "Serial", "The RS41 serial number (S1234567).", TxPField::Callsign), "S7654321"),
        S(FLD(TV(num("sonde.lat", "Latitude", "The sonde's position.", "°", 0, -90, 90, "%.5f"), 25.2), TxPField::Lat)),
        S(FLD(TV(num("sonde.lon", "Longitude", "The sonde's position.", "°", 0, -180, 180, "%.5f"), 55.3), TxPField::Lon)),
    });
    for (auto& d : v) d.probeSec = 1.2;
}

void sameRows(std::vector<D>& v) {
    v.push_back(TT(text("same.text", "Header", "The SAME header after ZCZC- (ZCZC-WXR-RWT-000000+ is added when it does not start with ZCZC).", TxPField::Text), "0030-3101200-ONAIR"));
    v.back().probeSec = 4.0;
}

void aleRows(std::vector<D>& v) {
    add(v, {
        text("ale.from", "Callsign", "Your ALE address.", TxPField::Callsign),
        TT(text("ale.to", "Called station", "The address called (empty: CQ).", TxPField::Dest), "N0ABC"),
        text("ale.text", "AMD message", "The automatic message display text.", TxPField::Text),
    });
    for (auto& d : v) d.probeSec = 15.0;   // the scanning call comes before the addresses and the message
}

void vorRows(std::vector<D>& v) {
    add(v, {
        TT(text("vor.ident", "Ident", "The Morse identification, up to four letters.", TxPField::Callsign), "DXB"),
        S(SET(TV(pick("vor.kind", "Navaid", "A VOR, a localizer, a glide slope or a marker beacon.", 0, {"conventional VOR", "Doppler VOR", "localizer", "glide slope", "outer marker", "middle marker", "inner marker"}), 2),
              [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; })),
        W(S(SET(TV(num("vor.radial", "Radial", "The bearing a receiver reads from the VOR.", "°", 0, 0, 359.9, "%.1f"), 90), [](TxRequest& r, double x) { r.synth.modeVal[0] = x; })), "vor.kind<2"),
        W(S(SET(TV(num("ils.ddm", "DDM", "The difference in depth of modulation (90 Hz minus 150 Hz): 0 is on the course.", "", 0, -0.4, 0.4, "%.3f"), 0.1), [](TxRequest& r, double x) { r.synth.modeVal[0] = x; })), "vor.kind=2|3"),
    });
    for (auto& d : v) d.probeSec = 2.0;
}

void loraRawRows(std::vector<D>& v) {
    std::vector<const char*> bandwidths;
    for (const auto& bw : kLoraRawBandwidths) bandwidths.push_back(bw.label);
    add(v, {
        META(S(G(pick("lora.payloadFormat", "Payload format", "Enter the frame payload as text or hexadecimal bytes.", 0,
                      {"Text", "HEX"}), TxPGroup::Payload)), "both formats can represent the same payload bytes"),
        W(text("loraraw.text", "Payload", "The bytes of one LoRa frame as text.", TxPField::Text), "lora.payloadFormat=0"),
        W(ML(text("loraraw.hex", "HEX Payload", "Up to 255 bytes as pairs of hex digits, for example 00 41 FF. Spaces and colons are optional.",
               TxPField::LoraHex)), "lora.payloadFormat=1"),
        A(intr("lora.sf", "Spreading factor", "SF5 to SF12. Each step doubles the symbol duration.", "", 7, 5, 12), TxPGroup::Modulation),
        A(pick("lora.bwIdx", "Bandwidth", "The LoRa bandwidth.", 1, std::move(bandwidths)), TxPGroup::Modulation),
        A(pick("lora.cr", "Coding rate", "The forward error correction: 4/5 is the least, 4/8 the most.", 0, {"4/5", "4/6", "4/7", "4/8"}, 5), TxPGroup::Modulation),
        A(intr("lora.preamble", "Preamble", "The up-chirps before the sync word.", "", 8, 6, 64), TxPGroup::Framing),
        A(pick("lora.header", "Header", "Implicit uses the payload length and the selected coding rate and CRC. Set the same values in the receiver.",
               0, {"Explicit", "Implicit"}), TxPGroup::Framing),
        META(A(pick("lora.syncMode", "Sync", "Use a sync word or enter the two sync chirp bins directly.", 0, {"Sync word", "FFT bins"}), TxPGroup::Framing),
             "the two input forms can specify the same sync bins; the bin rows test direct input"),
        W(A(hexr("lora.sync", "Sync word", "The sync word (0x12 private, 0x34 LoRaWAN, 0x2B Meshtastic).", 0x12, 0, 255, "0x%02X"), TxPGroup::Framing), "lora.syncMode=0"),
        TV(W(A(intr("lora.syncBin1", "Sync bin 1", "First sync chirp bin, from 0 to 2^SF - 1.", "", 8, 0, 4095), TxPGroup::Framing), "lora.syncMode=1"), 9),
        TV(W(A(intr("lora.syncBin2", "Sync bin 2", "Second sync chirp bin, from 0 to 2^SF - 1.", "", 16, 0, 4095), TxPGroup::Framing), "lora.syncMode=1"), 17),
        A(pick("lora.ldro", "LDRO", "Low data rate optimisation. Auto enables it for symbols at least 16 ms long.", 0,
               {"Auto", "On", "Off"}, 0, {-1, 1, 0}), TxPGroup::Framing),
        A(flag("lora.crc", "CRC", "A checksum after the payload.", true), TxPGroup::Framing),
        TV(A(num("lora.gapSec", "Pause between frames", "The frame is sent again after this pause.", "s", 2, 0.1, 600, "%.1f"), TxPGroup::Timing), 0.1),
    });
    for (auto& d : v) d.probeSec = 0.4;
}

void dectRows(std::vector<D>& v) {
    v.push_back(S(FLD(TV(hexr("dect.rfpi", "RFPI", "The base station's identity (40 bits, here up to 32).", 0, 0, 0xFFFFFFFF, "%08X"), 0x12345678), TxPField::Address)));
    v.back().group = TxPGroup::Payload;
    v.back().probeSec = 0.1;
}

void cubesatRows(std::vector<D>& v) {
    add(v, {
        text("cubesat.call", "Callsign", "The source of the AX.25 frame.", TxPField::Callsign),
        TT(text("cubesat.dest", "Destination", "The AX.25 destination (empty: CQ).", TxPField::Dest), "N0ABC"),
        text("cubesat.text", "Payload text", "The information field of the frame.", TxPField::Text),
        A(FLD(pick("cubesat.baud", "Speed", "1200 baud AFSK or 9600 baud G3RUH.", 0, {"1200 baud AFSK", "9600 baud G3RUH"}), TxPField::BaudIdx), TxPGroup::Modulation),
    });
    for (auto& d : v) d.probeSec = 1.0;
}

void meshRows(std::vector<D>& v, const TxParamCtx& c) {
    if (c.analogVoice) { analogSwitch(v, c); return; }   // analog voice replaces the mesh packets
    add(v, {
        text("mesh.text", "Text", "Empty: the demo LoRa / mesh scene. With a text: your own Meshtastic node sends it.", TxPField::Text),
        custom("mesh.node", "Your node", "Long and short name, node ID, callsign, channel, PSK and hop limit.", TxPField::Callsign),
    });
    for (auto& d : v) d.probeSec = 0.5;
    analogSwitch(v, c);
}

// txLoraAprsRadio (tx.h)
void loraAprsRows(std::vector<D>& v) {
    add(v, {
        text("laprs.call", "Callsign", "Your callsign with SSID.", TxPField::Callsign),
        TT(text("laprs.dest", "Destination", "The TNC2 destination (empty: APRS).", TxPField::Dest), "APLRT1"),
        TT(text("laprs.path", "Path", "The digipeater path (empty: WIDE1-1; - for none).", TxPField::Path), "WIDE2-1"),
        text("laprs.text", "Comment", "The status or position comment.", TxPField::Text),
        S(FLD(TV(num("laprs.lat", "Latitude", "Your position (0 and 0: a status instead).", "°", 0, -90, 90, "%.5f"), 25.2), TxPField::Lat)),
        S(FLD(TV(num("laprs.lon", "Longitude", "Your position.", "°", 0, -180, 180, "%.5f"), 55.3), TxPField::Lon)),
        S(pick("lora.preset", "LoRa settings", "The LoRa APRS networks: 125 kHz, preamble 8, sync word 0x12, CRC on. Own settings: every value below can be changed.", 0,
               {"EU: 433.775 MHz, SF12, 4/5", "PL: 434.855 MHz, SF9, 4/7", "UK: 439.9125 MHz, SF12, 4/5", "915 MHz, SF12, 4/5", "Own settings"})),
        W(A(intr("lora.sf", "Spreading factor", "SF7 to SF12: each step up doubles the time on air and reaches further.", "", 12, 7, 12), TxPGroup::Modulation), "lora.preset=4"),
        W(A(pick("lora.bwIdx", "Bandwidth", "The LoRa bandwidth; LoRa APRS uses 125 kHz.", 1, {"62.5 kHz", "125 kHz", "250 kHz", "500 kHz"}), TxPGroup::Modulation), "lora.preset=4"),
        W(A(pick("lora.cr", "Coding rate", "The forward error correction: 4/5 is the least, 4/8 the most.", 0, {"4/5", "4/6", "4/7", "4/8"}, 5), TxPGroup::Modulation), "lora.preset=4"),
        W(A(intr("lora.preamble", "Preamble", "The up-chirps before the sync word; LoRa APRS uses 8.", "", 8, 6, 64), TxPGroup::Framing), "lora.preset=4"),
        W(A(hexr("lora.sync", "Sync word", "LoRa APRS uses 0x12; LoRaWAN 0x34, Meshtastic and MeshCom 0x2B.", 0x12, 0, 255, "0x%02X"), TxPGroup::Framing), "lora.preset=4"),
        W(A(flag("lora.crc", "CRC", "A checksum after the packet. LoRa APRS receivers expect it.", true), TxPGroup::Framing), "lora.preset=4"),
        META(A(num("lora.gapSec", "Pause between packets", "The packet is sent again after this pause, until Stop.", "s", 10, 1, 600, "%.0f"), TxPGroup::Timing), "the second packet starts after several seconds; tests/tx/test_tx_loraaprs.cpp"),
    });
    for (auto& d : v) d.probeSec = 3.0;   // an SF12 frame takes over a second
}

// #869: real FM video (PAL or NTSC composite, sound subcarrier), not NFM: its own rows, no analog voice switch
void fpvRows(std::vector<D>& v) {
    add(v, {
        A(SET(pick("fpv.system", "System", "The video standard: PAL 625 lines or NTSC 525 lines.", 0, {"PAL", "NTSC"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; }), TxPGroup::Modulation),
        custom("atv.picture", "Picture source", "The test card, a video file or a camera / capture card.", TxPField::File),
        text("atv.ident", "Name on the card", "Your callsign or name, drawn on the test card (empty: ONAIR TEST).", TxPField::Name),
    });
    audioSource(v);
    add(v, {
        A(TV(pick("fpv.aspect", "Picture format", "How a camera or file of another shape is put into the frame. Auto: 16:9 for a wide picture, else 4:3. The last two fill a 4:3 picture without bars.", 0,
               {"Auto", "4:3", "16:9", "4:3, sides cut off", "4:3, squeezed"}), 2), TxPGroup::Modulation),
        A(SET(pick("fpv.picture", "Test picture", "What the test card source draws: a test card with a clock, or colour bars.", 0, {"Test card", "Colour bars"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[1] = (int)x; }), TxPGroup::Modulation),
        A(SET(pick("fpv.sound", "Sound subcarrier", "The sound carrier added to the video, as FPV and 1.2 / 5.8 GHz links carry it (FM). It carries the audio input.", 0, {"6.5 MHz", "6.0 MHz", "None"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[2] = (int)x; }), TxPGroup::Modulation),
        A(SET(num("fpv.devMhz", "Deviation", "How far the video swings the frequency, sync tip to white is plus and minus this. Analog FPV transmitters use about 8 MHz.", "MHz", 8, 1, 20, "%.1f"),
              [](TxRequest& r, double x) { r.synth.modeVal[1] = x; }), TxPGroup::Modulation),
    });
    v.push_back(A(custom("video.rate", "Sample rate", "FM video is about 17 MHz wide: the radio must run at 16 Msps or more (a HackRF at 20 Msps)."), TxPGroup::Output));
}

// #869: D2-MAC / D-MAC packet over FM as a satellite sends it: its own rows, no analog voice switch
void macRows(std::vector<D>& v) {
    add(v, {
        A(SET(pick("mac.variant", "System", "D2-MAC (the duobinary sound and data burst at 10.125 Mbit/s) or D-MAC (20.25 Mbit/s).", 0, {"D2-MAC", "D-MAC"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[0] = (int)x; r.synth.modeOpt[1] = 0; }), TxPGroup::Modulation),
        custom("atv.picture", "Picture source", "The test card, a video file or a camera / capture card.", TxPField::File),
        TT(text("mac.name", "Channel name", "The name receivers show (up to 32 characters).", TxPField::Name), "MY CHANNEL"),
        TT(text("mac.network", "Network name", "The name of the network or satellite in the service identification.", TxPField::Network), "MY NETWORK"),
    });
    audioSource(v);
    add(v, {
        S(G(pick("mac.stereo", "Sound", "One channel or two. A receiver plays either by itself.", 0, {"Mono", "Stereo"}), TxPGroup::Payload)),
        S(G(flag("mac.textOn", "Teletext", "Sends the text below as teletext from page 100 on, or a test page when it is empty.", false), TxPGroup::Payload)),
        W(TT(text("mac.text", "Teletext pages", "The text of the pages, 22 lines of 39 characters each.", TxPField::Text), "Hello from OnAir"), "mac.textOn=1"),
        S(G(flag("mac.clock", "Clock", "Sends this computer's date and time in line 625, as stations do.", false), TxPGroup::Payload)),
        A(SET(TV(pick("mac.aspect", "Picture format", "The picture shape signalled in line 625. Auto: 16:9 for a wide camera or file, else 4:3. A picture of another shape gets bars.", 0, {"Auto", "4:3", "16:9"}), 2),
              [](TxRequest& r, double x) { r.synth.modeOpt[2] = x > 1.5; r.opt["mac.aspect"] = x; }), TxPGroup::Modulation),
        A(SET(pick("mac.picture", "Test picture", "What the test card source draws.", 0, {"Test card", "Colour bars", "Grey ramp"}),
              [](TxRequest& r, double x) { r.synth.modeOpt[3] = (int)x; }), TxPGroup::Modulation),
        A(SET(num("mac.toneHz", "Sound tone", "The test tone, when it is the audio input.", "Hz", 1000, 100, 10000, "%.0f"),
              [](TxRequest& r, double x) { r.synth.modeVal[0] = x; }), TxPGroup::Modulation),
        A(pick("mac.quality", "Sound bandwidth", "High: 32 kHz sampling, sound up to 15 kHz. Medium: 16 kHz, up to 7 kHz, for speech.", 0, {"High (15 kHz)", "Medium (7 kHz)"}), TxPGroup::Modulation),
        A(pick("mac.coding", "Sound coding", "Companded: 14 bits pressed into 10, what most channels used. Linear: all 14 bits.", 0, {"Companded", "Linear"}), TxPGroup::Modulation),
        A(pick("mac.protection", "Sound protection", "First level: a parity bit finds errors, which are covered up. Second level: a code corrects them, for weak signals. Stereo with linear coding and the high bandwidth always has the first level: more does not fit.",
               0, {"First level", "Second level"}), TxPGroup::Modulation),
        A(pick("mac.language", "Sound language", "The language signalled for the sound.", 0,
               {"English", "German", "French", "Spanish", "Italian", "Dutch", "Danish", "Norwegian", "Swedish", "Finnish", "Lithuanian", "Latvian", "Estonian", "Polish", "Czech", "Hungarian", "Portuguese", "Turkish", "Not given"}, 0,
               {9, 8, 15, 10, 21, 29, 7, 30, 40, 39, 26, 24, 12, 32, 6, 27, 33, 41, 0}), TxPGroup::Modulation),
    });
    v.push_back(A(custom("video.rate", "Sample rate", "MAC over FM is about 27 MHz wide: run the radio at 20 Msps or more (8 Msps is the least the generator accepts, and the picture is then cut)."), TxPGroup::Output));
}

// RF painting: its own rows, no test scene and no analog voice switch
void paintRows(std::vector<D>& v) {
    const TxPGroup P = TxPGroup::Payload, M = TxPGroup::Modulation;
    add(v, {
        META(file("paint.file", "Picture", "A JPEG, PNG, GIF, BMP or PPM file: its brightness is what is sent. With none, a test card. The editor below writes this file."), "a file of the test machine"),
        S(G(TV(num("paint.lowKhz", "Left edge", "Where the picture starts, above the tuned frequency. Through an SSB transmitter this is the audio frequency: 0.5 kHz is a good start. With a radio that takes samples, keep it off zero: a radio leaks its own carrier there, which would draw a line through the picture.", "kHz", 0.5, 0, 100000, "%.3f"), 0.8), M)),
        S(G(TV(num("paint.highKhz", "Right edge", "Where the picture ends, above the tuned frequency. An SSB transmitter passes up to about 2.7 kHz; a radio that takes samples as much as its sample rate carries.", "kHz", 2.7, 0.05, 100000, "%.3f"), 2.2), M)),
        S(G(TV(num("paint.rowMs", "Row time", "How long each row of the picture is sent. The width times this time is how many columns a receiver can tell apart: 2.2 kHz and 100 ms are 220.", "ms", 100, 1, 10000, "%.0f"), 60), M)),
        S(G(PROBE(pick("paint.order", "First row", "A waterfall with its newest line at the top shows the picture upright when the bottom row is sent first.", 0, {"Bottom row first", "Top row first"}), 1.5), M)),
        S(G(PROBE(pick("paint.tone", "Tones", "Grey keeps the picture's shades. Black and white sends every point at full strength or not at all, which reads on a waterfall of any scale.", 0, {"Grey", "Black and white"}), 1.5), M)),
        S(G(TV(num("paint.levelDb", "Level", "The signal's strength below full scale. Through an SSB transmitter: lower it until the ALC meter does not move at all, or the picture gets a haze three times its width; when that takes less than -30 dB, turn down the transmitter's own audio input level instead.", "dB", -50, -60, 0, "%.0f"), -10), M)),
        A(PROBE(pick("paint.phases", "Carrier phases", "Random: the carriers of a row add up like noise. Sweep: they follow one another in time, so the signal is no taller than its brightest point and the transmitter sees nearly one frequency at a time; a receiver with a fast, coarse waterfall then shows slanted stripes instead of the picture.", 0, {"Random", "Sweep"}), 1.5), M),
        A(PROBE(flag("paint.mirror", "Mirrored", "Left and right swapped: for a receiver on the lower sideband.", false), 1.5), M),
        A(PROBE(TV(num("paint.gamma", "Gamma", "The strength of a point is its brightness to this power: above 1 the dark shades get darker.", "", 1, 0.2, 5, "%.2f"), 2.5), 1.5), M),
        META(S(G(intr("paint.repeats", "Repeats", "How many times the picture is sent. 0: until stopped.", "", 1, 0, 1000), P)), "changes what follows the first picture; tests/tx/test_tx_paint.cpp checks it"),
        META(S(G(num("paint.pauseSec", "Pause", "Silence between two pictures.", "s", 1, 0, 600, "%.1f"), P)), "changes what follows the first picture; tests/tx/test_tx_paint.cpp checks it"),
    });
}

void sceneRows(std::vector<D>& v, const std::string& id, const TxParamCtx& c) {
    if (id == "winlinkpkt" || id == "winlinkardop") {   // the Winlink screen fills the frames
        v.push_back(custom("winlink.session", "Winlink session", "The frames of the Winlink screen's session (empty: one test frame).", TxPField::Text));
        return;
    }
    if (id == "nfc") return;   // the reader frames are fixed
    if (id == "fpv") return fpvRows(v);
    if (id == "mac") return macRows(v);
    if (id == "paint") return paintRows(v);
    if (id == "general")   // issue #660: the modulation is a row of its own (it was only in the test scene settings, and an NFM default)
        v.push_back(META(A(SET(pick("general.mod", "Modulation", "How the signal is modulated. The first choice follows the receiver's demodulator (AM broadcast sends AM, the General receiver the one set there); the others fix it.", 0,
                                    {"Same as the receiver", "NFM", "WFM", "AM", "USB", "LSB", "CW", "DSB", "RAW", "CW-L"}),
                                [](TxRequest& r, double x) { r.opt["general.mod"] = x; if (x >= 1) r.synth.modeOpt[0] = (int)x - 1; }), TxPGroup::Modulation),
                         "sets the generator's modulation (synth.modeOpt[0]); tests/tx/test_tx_660_analog_modes.cpp checks every choice"));
    if (!c.analogVoice) if (const txown::Mode* own = txown::find(id)) own->rows(v);   // analog voice replaces the mode's own signal
    v.push_back(A(custom("scene.options", "Test scene", "This generator sends its built-in test scene; its settings are shared with the receiver's test signal (noise and offsets do not apply here)."), TxPGroup::Modulation));
    analogSwitch(v, c);
    if (id == "general") {
        const char* am = c.subId == "am" ? "general.mod=3|0" : "general.mod=3";
        if (c.analogVoice && c.subId != "am") {
            v.push_back(HID(pick("am.type", "Type", "AM or DSB.", 0, {"AM", "DSB"})));
            amRows(v, am);
            for (auto& d : v) if (std::string(d.key) == "audio.lpHz") d.hi = kAmAudioMax;
        }
        amssRows(v, am);
    }
}

std::vector<D> build(const TxModeSpec& m, const TxParamCtx& c) {
    std::vector<D> v;
    const std::string id = m.id ? m.id : "";
    const TxPayloadKind k = txPayloadKind(id);
    switch (k) {
    case TxPayloadKind::TvFile: digitalTvRows(v, id); break;
    case TxPayloadKind::AnalogTv:
        if (id == "hamtv") hamTvRows(v);
        else analogTvRows(v);
        break;
    case TxPayloadKind::BroadcastAudio: broadcastAudioRows(v, m, id); break;
    case TxPayloadKind::Ftx: ftxRows(v, id); break;
    case TxPayloadKind::Rtty: rttyRows(v); break;
    case TxPayloadKind::Keyboard: keyboardRows(v, m, id); break;
    case TxPayloadKind::Cw: cwRows(v); break;
    case TxPayloadKind::Psk: pskRows(v); break;
    case TxPayloadKind::Js8: js8Rows(v); break;
    case TxPayloadKind::Hamdrm: hamdrmRows(v); break;
    case TxPayloadKind::Sstv: sstvRows(v); break;
    case TxPayloadKind::Freedv: freedvRows(v); break;
    case TxPayloadKind::Pager: pagerRows(v); break;
    case TxPayloadKind::Packet: packetRows(v); break;
    case TxPayloadKind::Ais: aisRows(v); break;
    case TxPayloadKind::AdsB: adsbRows(v); break;
    case TxPayloadKind::VoiceFm: fmVoiceRows(v); break;
    case TxPayloadKind::VoiceAir: airVoiceRows(v); break;
    case TxPayloadKind::Qo100: qo100Rows(v, c); break;
    case TxPayloadKind::VoiceDigital: digitalVoiceRows(v, m, id, c); break;
    case TxPayloadKind::Marine: marineRows(v, c); break;
    case TxPayloadKind::AcarsFamily: acarsRows(v, id); break;
    case TxPayloadKind::Sonde: sondeRows(v); break;
    case TxPayloadKind::Same: sameRows(v); break;
    case TxPayloadKind::Ale: aleRows(v); break;
    case TxPayloadKind::VorIls: vorRows(v); break;
    case TxPayloadKind::LoraRaw: loraRawRows(v); break;
    case TxPayloadKind::Dect: dectRows(v); break;
    case TxPayloadKind::CubeSat: cubesatRows(v); break;
    case TxPayloadKind::Mesh: meshRows(v, c); break;
    case TxPayloadKind::LoraAprs: loraAprsRows(v); break;
    case TxPayloadKind::Kaal:
        add(v, {
            custom("kaal.panel", "KAAL", "Callsign, grid, position, power, bio text, beacon, voice codec and frame version (the KAAL panel).", TxPField::Callsign),
            HID(custom("kaal.grid", "Grid", "", TxPField::Grid)), HID(custom("kaal.lat", "Latitude", "", TxPField::Lat)), HID(custom("kaal.lon", "Longitude", "", TxPField::Lon)),
            HID(custom("kaal.text", "Bio text", "", TxPField::Text)),
            HID(custom("kaal.powerDbm", "Power", "")), HID(custom("kaal.beacon", "Beacon", "")), HID(custom("kaal.bitrate", "Bit rate", "")), HID(custom("kaal.frame", "Frame version", "")),
            HID(custom("kaal.v4profile", "v4 profile", "")), HID(custom("kaal.v4voice", "v4 voice slots", "")), HID(custom("kaal.v4robust", "v4 robust data", "")), HID(custom("kaal.linkQuality", "Link quality", "")),
        });
        audioSource(v);
        break;
    case TxPayloadKind::Kait:
        add(v, {
            custom("kait.panel", "KAIT", "Callsign, picture and profile (the KAIT panel).", TxPField::Callsign),
            HID(custom("kait.file", "Picture", "", TxPField::File)), HID(custom("kait.profile", "Profile", "", TxPField::Variant)), HID(custom("kait.gap", "Pause between bursts", "")),
        });
        break;
    case TxPayloadKind::Kavb:
        add(v, {
            custom("kavb.panel", "KAVB", "Callsign, file or test stream, profile and FEC (the KAVB panel).", TxPField::Callsign),
            HID(custom("kavb.file", "File", "", TxPField::File)), HID(custom("kavb.profile", "Profile", "")), HID(custom("kavb.fec", "FEC profile", "")), HID(custom("kavb.seconds", "Test stream", "")),
        });
        break;
    case TxPayloadKind::Kapp:
        add(v, {
            custom("kapp.panel", "KAPP", "Callsign, message or file, profile and passes (the KAPP panel).", TxPField::Callsign),
            HID(custom("kapp.text", "Message", "", TxPField::Text)), HID(custom("kapp.file", "File", "", TxPField::File)), HID(custom("kapp.profile", "Profile", "")), HID(custom("kapp.repeat", "Passes", "")),
        });
        break;
    case TxPayloadKind::Kaft:
        add(v, {
            custom("kaft.panel", "KAFT", "Callsign, file, width, profile and passes (the KAFT panel).", TxPField::Callsign),
            HID(custom("kaft.file", "File", "", TxPField::File)), HID(custom("kaft.profile", "Profile", "")), HID(custom("kaft.width", "Width", "")), HID(custom("kaft.repeat", "Passes", "")),
            HID(custom("kaft.session", "Session", "")),
        });
        break;
    case TxPayloadKind::Kaws:
        add(v, {
            custom("kaws.panel", "KAWS", "Callsign, grid, recipient, message, kind, profile, passes and slot timing (the KAWS panel).", TxPField::Callsign),
            HID(custom("kaws.grid", "Grid", "", TxPField::Grid)), HID(custom("kaws.dest", "Recipient", "", TxPField::Dest)), HID(custom("kaws.text", "Message", "", TxPField::Text)),
            HID(custom("kaws.kind", "Kind", "")), HID(custom("kaws.profile", "Profile", "")), HID(custom("kaws.repeat", "Passes", "")), HID(custom("kaws.eirp", "EIRP", "")),
            HID(custom("kaws.lat", "Latitude", "", TxPField::Lat)), HID(custom("kaws.lon", "Longitude", "", TxPField::Lon)),
            HID(custom("kaws.align", "Wait for the slot", "")), HID(custom("kaws.msgid", "Message ID", "")), HID(custom("kaws.utc", "Start time (test hook)", "")),
        });
        break;
    case TxPayloadKind::WeatherScene: case TxPayloadKind::SatScene: case TxPayloadKind::Flarm: case TxPayloadKind::Zigbee: case TxPayloadKind::Dji:
    case TxPayloadKind::HfBeacon: case TxPayloadKind::Vdes: case TxPayloadKind::Uplink: case TxPayloadKind::Mac: sceneRows(v, id, c); break;
    }
    outputCommon(v);
    if (id == "wspr" || id == "js8" || id == "kaws")   // the signal waits for its UTC slot (an even minute, 15 s, the KAWS slot): silent at the start
        for (auto& d : v) if (!d.meta) d.meta = "the transmission waits for its UTC slot; the start is silent";
    return v;
}

bool cond(const std::string& w, const std::vector<D>& rows, const std::map<std::string, double>& num) {
    size_t opPos = w.find_first_of("=<>!");
    if (opPos == std::string::npos) return true;
    const std::string key = w.substr(0, opPos);
    std::string op(1, w[opPos]);
    size_t valPos = opPos + 1;
    if (op == "!" && valPos < w.size() && w[valPos] == '=') { op = "!="; valPos++; }
    double have = 0;
    const auto it = num.find(key);
    if (it != num.end()) have = it->second;
    else if (const D* d = txParamFind(rows, key)) have = d->def;
    if (op == ">") return have > atof(w.c_str() + valPos);
    if (op == "<") return have < atof(w.c_str() + valPos);
    bool any = false;
    size_t p = valPos;
    while (p <= w.size()) {
        size_t e = w.find('|', p);
        if (e == std::string::npos) e = w.size();
        if (std::fabs(have - atof(w.substr(p, e - p).c_str())) < 1e-9) any = true;
        p = e + 1;
    }
    return op == "!=" ? !any : any;
}

} // namespace

const std::vector<TxParamDef>& txParams(const TxModeSpec& m, const TxParamCtx& ctx) {
    static std::mutex mu;
    static std::map<std::string, std::vector<TxParamDef>> cache;
    const std::string key = std::string(m.id ? m.id : "") + (ctx.analogVoice ? "+a" : "") + (ctx.variant == 1 ? "+v" : "") + "/" + ctx.subId;
    std::lock_guard<std::mutex> lk(mu);
    auto it = cache.find(key);
    if (it == cache.end()) it = cache.emplace(key, build(m, ctx)).first;
    return it->second;
}

std::string txCountryCode(int value) {
    if (value < 1 || value > 26 * 26) return std::string();
    return {(char)('a' + (value - 1) / 26), (char)('a' + (value - 1) % 26)};
}

const TxParamDef* txParamFind(const std::vector<TxParamDef>& rows, const std::string& key) {
    for (const auto& d : rows) if (key == d.key) return &d;
    return nullptr;
}

bool txParamShown(const TxParamDef& d, const std::vector<TxParamDef>& rows, const std::map<std::string, double>& num) {
    if (d.hidden) return false;
    if (!d.when) return true;
    return cond(d.when, rows, num);
}

double txParamValue(const TxParamDef& d, double v) {
    if (d.type != TxPType::Choice) return v;
    const int i = std::max(0, std::min((int)d.choices.size() - 1, (int)std::lround(v)));
    return d.values.empty() ? d.base + i : d.values[(size_t)i];
}

void txParamApply(const TxParamDef& d, double v, const std::string& txt, TxRequest& r) {
    if (d.type == TxPType::Text || d.type == TxPType::File) {
        switch (d.field) {
        case TxPField::Callsign: r.callsign = txt; break;
        case TxPField::Grid: r.grid = txt; break;
        case TxPField::Text: case TxPField::LoraHex: r.text = txt; break;
        case TxPField::Dest: r.dest = txt; break;
        case TxPField::Path: r.path = txt; break;
        case TxPField::File: r.file = txt; break;
        case TxPField::Name: r.name = txt; break;
        case TxPField::Logo: r.logo = txt; break;
        case TxPField::Network: r.network = txt; break;
        case TxPField::KeyedText: if (txt.empty()) r.texts.erase(d.key); else r.texts[d.key] = txt; break;
        default: break;
        }
        return;
    }
    if (d.custom) return;   // the mode's own widget writes its values
    const double x = txParamValue(d, v);
    if (d.set) { d.set(r, x); return; }
    switch (d.field) {
    case TxPField::None: r.opt[d.key] = x; break;
    case TxPField::Address: r.address = (uint32_t)std::max(0.0, std::min(4294967295.0, std::round(x))); break;
    case TxPField::Lat: r.lat = x; break;
    case TxPField::Lon: r.lon = x; break;
    case TxPField::ToneHz: r.toneHz = x; break;
    case TxPField::Variant: r.variant = (int)std::lround(x); break;
    case TxPField::Kind: r.kind = (int)std::lround(x); break;
    case TxPField::BaudIdx: r.baudIdx = (int)std::lround(x); break;
    case TxPField::ShiftIdx: r.shiftIdx = (int)std::lround(x); break;
    case TxPField::Wpm: r.wpm = (int)std::lround(x); break;
    case TxPField::Dbm: r.dbm = (int)std::lround(x); break;
    case TxPField::Function: r.function = (int)std::lround(x); break;
    case TxPField::Reverse: r.reverse = x > 0.5; break;
    case TxPField::RdsPi: r.rdsPi = (int)std::lround(x); break;
    case TxPField::Slot: r.slot = (int)std::lround(x); break;
    case TxPField::ColorCode: r.colorCode = (int)std::lround(x); break;
    case TxPField::Talkgroup: r.talkgroup = (int)std::lround(x); break;
    case TxPField::BandwidthMhz: r.bandwidthMhz = x; break;
    case TxPField::Deviation: r.deviationHz = x; break;
    case TxPField::Preemph: r.preemphUs = x; break;
    default: r.opt[d.key] = x; break;
    }
}

const char* txParamBlocked(const TxParamDef& d, const std::vector<TxParamDef>& rows, const std::map<std::string, double>& num, int idx) {
    if (!d.block) return nullptr;
    std::map<std::string, double> all = num;
    for (const auto& r : rows)
        if (!r.custom && r.type != TxPType::Text && r.type != TxPType::File) all.emplace(r.key, r.def);   // keeps what `num` has
    return d.block(all, idx);
}

bool txParamsFix(const std::vector<TxParamDef>& rows, std::map<std::string, double>& num) {
    bool any = false;
    for (int pass = 0; pass < 4; pass++) {
        bool changed = false;
        for (const auto& d : rows) {
            if (!d.block) continue;
            const auto it = num.find(d.key);
            if (!txParamBlocked(d, rows, num, (int)std::lround(it == num.end() ? d.def : it->second))) continue;
            const int n = d.type == TxPType::Bool ? 2 : (int)d.choices.size();
            int to = (int)std::lround(d.def);
            if (txParamBlocked(d, rows, num, to))
                for (to = 0; to < n && txParamBlocked(d, rows, num, to); to++) {}
            if (to >= n) continue;   // nothing is allowed: left as it is
            num[d.key] = to;
            changed = any = true;
        }
        if (!changed) break;
    }
    return any;
}

void txParamsApplyNumbers(const std::vector<TxParamDef>& rows, const std::map<std::string, double>& values, TxRequest& r) {
    std::map<std::string, double> num = values;
    txParamsFix(rows, num);
    for (const auto& d : rows) {
        if (d.type == TxPType::Text || d.type == TxPType::File || d.custom) continue;
        // a row that is not shown (its condition is false, or a hidden row whose own widget sets it) is not applied: two rows may share one
        // target (a VOR radial and an ILS DDM), and the shown one wins
        if (!txParamShown(d, rows, num)) continue;
        const auto it = num.find(d.key);
        txParamApply(d, it == num.end() ? d.def : it->second, "", r);
    }
}

void txParamsSanitize(const TxModeSpec& m, const TxParamCtx& ctx, TxRequest& r) {
    const auto& rows = txParams(m, ctx);
    auto has = [&](TxPField f) { for (const auto& d : rows) if (d.field == f) return true; return false; };
    const TxRequest def;
    if (!has(TxPField::Callsign)) r.callsign.clear();
    if (!has(TxPField::Grid)) r.grid.clear();
    if (!has(TxPField::Text)) r.text.clear();
    if (!has(TxPField::Dest)) r.dest.clear();
    if (!has(TxPField::Path)) r.path.clear();
    if (!has(TxPField::File)) r.file.clear();
    if (!has(TxPField::Name)) r.name.clear();
    if (!has(TxPField::Logo)) r.logo.clear();
    if (!has(TxPField::Network)) r.network.clear();
    for (auto it = r.texts.begin(); it != r.texts.end();) {
        const TxParamDef* d = txParamFind(rows, it->first);
        if (d && d->field == TxPField::KeyedText) ++it; else it = r.texts.erase(it);
    }
    if (!has(TxPField::Address)) r.address = 0;
    if (!has(TxPField::Lat)) r.lat = 0;
    if (!has(TxPField::Lon)) r.lon = 0;
    if (!has(TxPField::ToneHz)) r.toneHz = def.toneHz;
    if (!has(TxPField::Kind) && txPayloadKind(m.id ? m.id : "") != TxPayloadKind::VoiceAir) r.kind = 0;
    if (!has(TxPField::BaudIdx)) r.baudIdx = 0;
    if (!has(TxPField::ShiftIdx)) r.shiftIdx = 0;
    if (!has(TxPField::Reverse)) r.reverse = false;
    if (!has(TxPField::Talkgroup)) r.talkgroup = 0;
    if (!has(TxPField::Deviation)) r.deviationHz = 0;
    if (!has(TxPField::Variant) && !(m.id && std::string(m.id) == "qo100")) r.variant = 0;   // QO-100: the path (SSB / DATV) is the variant
}

const std::vector<std::string>& txParamRadioKeys() {
    static const std::vector<std::string> k = {"out.dcI", "out.dcQ", "out.iqGainDb", "out.iqPhaseDeg", "out.trimDb", "out.swapIq", "out.rampMs", "tx.totSec"};
    return k;
}

const char* txParamGroupName(TxPGroup g) {
    switch (g) {
    case TxPGroup::Payload: return "What to send";
    case TxPGroup::Audio: return "Audio";
    case TxPGroup::Modulation: return "Modulation";
    case TxPGroup::Filters: return "Filters";
    case TxPGroup::Framing: return "Framing";
    case TxPGroup::Timing: return "Timing";
    case TxPGroup::Output: return "Output";
    }
    return "";
}

namespace {

// t2TxPlan builds the frame, which is too much to do on every frame of the window: kept for unchanged settings
T2TxPlan cachedPlan(TxParams p, double bw) {
    p.payload = true;
    char key[160];
    snprintf(key, sizeof key, "%d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %.4f", p.s1, p.s2field1, (int)p.mixed, p.giIdx, (int)p.ext, p.pp,
             (int)p.tr, p.dataSymbols, p.l1Mod, p.t2Version, (int)p.plpShort, p.plpMod, p.plpCod, (int)p.plpRot, p.plpTi, p.plpBlocksMax, p.plpId, bw);
    static std::mutex mu;
    static std::string last;
    static T2TxPlan plan;
    std::lock_guard<std::mutex> lk(mu);
    if (last != key) {
        plan = t2TxPlan(p, bw);
        last = key;
    }
    return plan;
}

void dvbt2Warnings(const TxRequest& r, std::vector<std::string>& w) {
    const TxParams& p = r.synth.tx;
    const bool lite = p.s1 == 3 || p.s1 == 4, miso = p.s1 == 1 || p.s1 == 4;
    const FftMode* f = fftModeFromS2(p.s2field1);
    if (!f) return;
    char b[640];
    const int mask = t2PilotMask(f->n, p.giIdx, miso, lite);
    if (!mask) {
        snprintf(b, sizeof b, "this guard interval is not allowed with this FFT size (EN 302 755 %s); receivers may not lock", t2PilotTable(miso, lite));
        w.push_back(b);
    } else if (!(mask >> p.pp & 1)) {
        std::string allowed;
        for (int i = 0; i < 8; i++)
            if (mask >> i & 1) allowed += " PP" + std::to_string(i + 1);
        snprintf(b, sizeof b, "PP%d is not allowed with this FFT size and guard interval (EN 302 755 %s, allowed:%s); receivers may not lock",
                 p.pp + 1, t2PilotTable(miso, lite), allowed.c_str());
        w.push_back(b);
    }
    if (p.ext && f->n < 8192) w.push_back("extended carriers exist only in 8K, 16K and 32K: the setting is ignored");
    if (!lite) return;
    const T2TxPlan plan = cachedPlan(p, r.bandwidthMhz > 0 ? r.bandwidthMhz : 8);
    if (plan.capped) {
        snprintf(b, sizeof b,
                 "T2-Lite carries at most 4 Mbit/s for the programme (EN 302 755 annex I.10, I.8); this channel would carry %.2f Mbit/s. "
                 "%d of %d FEC blocks a frame are sent, the rest is filler: the transport stream runs at %.2f Mbit/s. "
                 "Set the video generator's TS mux rate to at most %.2f Mbit/s.",
                 plan.fitBps / 1e6, plan.blocks, plan.blocksFit, plan.tsBps / 1e6, plan.tsBps / 1e6);
        w.push_back(b);
    }
    if (p.plpMod > 0 && p.plpTi > 1)
        w.push_back("T2-Lite with 16-QAM or more and several time-interleaver blocks a frame is likely to overflow a T2-Lite receiver's "
                    "de-interleaver (EN 302 755 annex I.11, note 2): use 0 or 1 time-interleaver blocks");
}

} // namespace

std::vector<std::string> txParamWarnings(const TxModeSpec& m, const TxRequest& r) {
    std::vector<std::string> w;
    const std::string id = m.id ? m.id : "";
    if (id == "dvbt2") {
        dvbt2Warnings(r, w);
    }
    if (txPayloadKind(id) == TxPayloadKind::Ftx && r.kind == 2 && r.text.size() > 13) w.push_back("free text longer than 13 characters cannot be sent");
    if (id == "hamtv" && r.o("hamtv.signal", 0) < 1 && r.tune.sampleRate > 0 && r.tune.sampleRate < 16e6) w.push_back("FM-ATV is about 16 MHz wide: at this sample rate the picture and sound are cut. Use 20 Msps, or a lower deviation.");
    if (id == "fm" && r.name.size() > 8) w.push_back("the station name has 8 characters: the rest is cut");
    if ((id == "packet" || id == "loraaprs") && r.callsign.empty()) w.push_back("no callsign: the demo stations are sent");
    return w;
}

} // namespace dect2
