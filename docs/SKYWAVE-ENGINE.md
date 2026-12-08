# Skywave engine link (version 1)

OnAir's Skywave tab is an online HF sky simulator. The engine is a Rust helper program, `skywave-engine`, built from the
onair-skywave project. OnAir starts it and talks to it over one loopback TCP connection. C++ side: `core/include/dect2/skywave/skywave_client.h`.

## Start
OnAir listens on 127.0.0.1 (port chosen by the system) and runs `skywave-engine --connect 127.0.0.1:PORT` with the environment variable
`SKYWAVE_IPC_TOKEN` (random hex). The engine connects and sends `hello` with that token first; OnAir drops anything else.
The server address is the engine's business: the environment variable `SKYWAVE_SERVER`, else the one built into it
(`SKYWAVE_DEFAULT_SERVER` at compile time). It is never written into a repository. The engine exits when the connection closes.

## Frames
`u32 length (little endian, payload bytes) | u8 kind | payload`. Largest payload 1 MiB.

| kind | direction | payload |
|---|---|---|
| 0 | both | one UTF-8 JSON object with a `"type"` |
| 1 | engine to OnAir | received IQ: `f64 centre Hz`, `u32 rate Hz`, then int16 LE I,Q pairs |
| 3 | OnAir to engine | transmit IQ: int16 LE I,Q pairs at the `txStart` sample rate, in real time |

(Kind 2 is not used.) Unknown JSON types and unknown fields are ignored on both sides, so fields can be added.

## OnAir to engine
- `{"type":"configure","callsign","grid","lat","lon","rxSite","antenna","antennaHeightM","antennaAzimuthDeg","noise","powerW"}`
  lat/lon/antenna describe the user's own station (transmit). Reception is always at the preset site `rxSite`.
- `{"type":"tune","centerHz","rateHz"}` default rate 768000
- `{"type":"txStart","freqHz","bandwidthHz","sampleRate","powerW","modeId","wide","params":{},"text"}`, `{"type":"txKey","down"}`, `{"type":"txStop"}`
- `{"type":"chat","room","text"}`
- `{"type":"quit"}`

## Engine to OnAir
- `{"type":"hello","token","version":1}`
- `{"type":"status","link":"connecting"|"online"|"offline","reasonCode","reason","callsign","signedIn","canTransmit","onAir","externalTx","iqPort","playersOnline","smeterDbm","rxSite"}` about 4 times a second
  While a try to connect has failed, `link` is "offline", `reason` says why in English and `reasonCode` is
  "too-many-connections" (HTTP 429), "banned" (403), "full" (503: room full, budget used or switched off) or
  "server-unreachable" (anything else); the other codes are listed below. The engine keeps trying, at most 30 s apart.
  A link that has been silent for 65 s (a ping goes every 20 s), or a computer that slept, counts as lost.
- `{"type":"sites","list":[{"id","name","lat","lon","rtlPort"}]}` after hello
- `{"type":"stations","list":[{"id","name","kind","mode","freqHz","lat","lon","powerW","signalDbm","snrDb","distanceKm","bearingDeg","onAir"}]}` once a second, strongest first, as heard at the receive site; kind includes "satellite"
  Other players on the air are entries here with kind "player", id `player:<n>` and also `grid`; `onAir` false means nothing of
  theirs reaches the site.
- `{"type":"players","list":[]}` always empty now: players are listed in `stations` only. (OnAir shows both lists together, so
  a player in both appeared twice. Older apps need no change.)
- `{"type":"sky","sfi","kIndex","aIndex","mufHz","xray","bands":[{"name","lowHz","highHz","state":0|1|2}]}` HF, VHF and UHF bands
- `{"type":"chat","room","from","text","timeMs"}`
- `{"type":"wideBegin","id","from","modeId","params":{},"freqHz","bandwidthHz","signalDbm"}`, `{"type":"wideEnd","id"}`
- `{"type":"error","text"}` a one-off event

## Why transmitting is not possible

`reasonCode` and `reason` (short plain English, for display) are in every `status`. Both are empty strings when all is well,
and for the first moments of a connection (`link` "connecting", `canTransmit` false). There is no sign-in step for the user:
the engine gets a guest token for the callsign by itself.

| reasonCode | meaning | engine retries |
|---|---|---|
| `callsign-taken` | another device holds the callsign | on a new callsign |
| `callsign-invalid` | not 3 to 10 letters and digits with a letter, or empty (checked before asking) | on a new callsign |
| `rate-limited` | HTTP 429 | after Retry-After, else an hour |
| `server-unreachable` | no answer, timeout, link lost, or no server configured | 2 s doubling to 60 s, and when the link comes up |
| `server-error` | 5xx or an unreadable answer | as above |
| `guests-off` | the server takes no guests | when the link comes up |
| `token-rejected` | the server refused the token and its replacement; listening only | on a new callsign |
| `banned` | the callsign is banned; listening only | on a new callsign |

## Catalogue stations

Invented stations in OnAir's own modes (`engine-host/catalogue.json`), placed at a set distance and bearing from each receive site.
Their `stations` entries also carry `gen` (a transmit mode id), `params` (its settings, JSON in a string) and `bandwidthHz`; the level
follows the path model. The engine renders nothing for them and nothing goes to the server: OnAir makes the signals of the (at most 3)
entries at or near its dial. Selecting one in the app selects that mode's decoder.

## Computer-run stations

`txStart` may carry `text` (at most 255 bytes): what is being typed or keyed. The engine gives it to its computer-run stations only;
it is not sent to the server. Modes they follow: cw, am, usb, lsb, ft8, wspr, rtty, psk (or psk31). A station within 8 kHz answers
after 2 to 20 s. When a contact is complete the engine sends
`{"type":"log","call","mode","freqHz","rstSent","rstRcvd","grid","timeMs"}` once (`timeMs`: UTC, Unix milliseconds).
An app that does not know `log` ignores it.

## Scheduled nets

Four CW nets of computer-run stations, all invented (`NETS` in `app/src/engine/world.rs`), each hourly for 12 minutes by UTC:
3.560 MHz from :00, 7.030 MHz from :15, 14.050 MHz from :30, 10.120 MHz from :45. So one is running or starts within 3 minutes.
Turns last 30 s with one station sending: net control on every other turn and for the last minute, the three members in between.
They do not answer the user. In `stations` each net is one entry, never its members: kind "net", id `net:<band>`, `name`,
`freqHz`, `mode` "cw" and `nextUnix` (0 while it runs, else the Unix time of the next start). While it runs the level, place and
power are those of the station sending and `onAir` is true; otherwise `onAir` is false and the place is net control's. Nets are
always listed. An app that does not know `net` lists them under "All" only.

## Who can hear you

Once a second while joined: `{"type":"reach","hz":N,"list":[{"site":ID,"snrDb":N}]}`, one entry for every preset receive site,
for the user's place, antenna and power. `snrDb` is in 2.4 kHz against that site's noise, -100 where there is no path. `hz` is the
running transmission's frequency, else the last one sent since the last `tune`, else the tuned centre. An app that does not know
`reach` ignores it.

## Preset receive sites (ids)
`namerica`, `samerica`, `europe`, `africa`, `mideast`, `asia`, `seasia`, `australia`, `russia`. The engine serves each as rtl_tcp on
127.0.0.1 (ports 7370 to 7378 in that order, only rendering while a program is connected), so SDR++ and others can use them.
Where another program already has a port, that site's `rtlPort` in `sites` is 0.

## Transmit input for other programs
The engine listens on 127.0.0.1:7355 (this computer only) for raw interleaved float32 I,Q (little endian) at 48000 S/s, with no
setup (GNU Radio: a TCP sink in client mode). While a program sends, the engine transmits it on the user's transmit frequency: that
of the last `txStart` since the last `tune`, else the tuned centre. The signal counts as 48 kHz wide (so the low-orbit uplink
refuses it), uses the configured power and antenna, and falls under the same band limits, airtime and refusals as any transmission.
It ends when the program disconnects or sends nothing for 1 s. Only while joined and allowed to transmit, and never while the app
transmits (a `txStart` takes over). After a refusal, a `txStop` or the 10-minute limit the program must pause or reconnect first.
`status` has `externalTx` (true while it keys) and `iqPort` (7355, or 0 if another program has the port).

## Limits (enforced by OnAir, the engine and the server)
Below 30 MHz: 500 kHz, 1500 W. Below 300 MHz: 5 MHz, 1000 W. Below 3 GHz: 10 MHz, 500 W. Above: 10 MHz, 50 W.
A signal needing more than 625000 S/s is "wide": only its mode id and settings travel, and receiving OnAirs regenerate it.

## Satellites
One geostationary satellite at 25.9 deg E with a narrowband relay (uplink 2400.000-2400.500 MHz, heard on 10489.500-10490.000 MHz)
and a wideband TV transponder (uplink 2401.500-2409.500 MHz, heard on 10491.000-10499.000 MHz), and one low-orbit FM repeater
(uplink 145.990, downlink 437.800 MHz, only during passes). Either one relays only when the transmitting station and the receive site
both have it above the horizon. The sender hears its own signal on the downlink.
A wide signal sent up to the geostationary satellite also comes back to its sender as `wideBegin` / `wideEnd` (not with
`monitor` false). The narrowband uplink refuses more than 500 kHz, the low-orbit uplink (within 10 kHz of 145.990) more than 25 kHz.
Their `stations` entries (ids `sat:geo`, `sat:geotv`, `sat:leo`) also carry `uplinkHz` (lower edge), `elevationDeg` (from the receive site),
`upElevationDeg` (from the user's station) and, for the low orbit, `dopplerHz` (downlink shift at the receive site
now), `maxElevationDeg` (highest in that pass, from the receive site) and `passStartUnix` / `passEndUnix`: the current or next pass both ends
share. Without a pass within 48 hours those two and `maxElevationDeg` are absent.

## Ground repeaters
A 2 m (up 145.100, down 145.700 MHz, 80 km) and a 70 cm (up 431.200, down 438.800 MHz, 50 km) FM repeater near each receive site,
all invented (`engine-host/src/repeaters.rs`). A signal within 6 kHz of an uplink is heard on the downlink when both the
transmitting station and the receive site are within the repeater's range; otherwise it travels as any other signal. The engine
computes this at the receiver; the server is unchanged. The `stations` list has the repeaters that reach the receive site: kind
"repeater", ids `rpt:<site>-2m` / `rpt:<site>-70cm`, `freqHz` = downlink, plus `uplinkHz`, `rangeKm` and `upInRange` (the user's
own station reaches it). To work one, the app transmits on `uplinkHz` while receiving `freqHz`.

## Engine to server relay (WebSocket `/relay`)
- client: `{"type":"join","token"}` (empty token: listen only), `{"type":"listen","site"}`,
  `{"type":"txBegin","freqHz","bandwidthHz","sampleRate","powerW","modeId","wide","params":{},"lat","lon","antenna","antennaHeightM","antennaAzimuthDeg"}`,
  `{"type":"txEnd"}`; binary IQ chunk: `u32 seq | f32 scale | int8 I,Q pairs`, about 50 ms each, at most 64 KiB.
- server to the others: the same `txBegin`/`txEnd` with `"id"` (number) and `"from"`; binary: `u32 id | chunk as sent`.
- server enforces: join token, the limits above (power clamped, too wide refused with `{"type":"error","text"}`), sampleRate at most 625000,
  params at most 4 KiB, 1.4 MB/s per sender, 10 minutes per transmission, one transmission per account.
- The engine uploads samples only while the server's `audience` count is above 0, except that until the first `audience`
  message of a transmission it sends them anyway, for at most 2 s.
