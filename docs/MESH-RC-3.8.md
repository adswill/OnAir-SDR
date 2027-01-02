# RC and mesh link modes (3.8)

Family 360, engine standard 362, telemetry 361, poll slot 360 (block 360-379). One mode-list entry per protocol (sub-mode mask): Reticulum (RNode), ExpressLRS, MAVLink (SiK radio), FrSky RC (D8 / D16), FlySky RC (AFHDS / 2A). Code: core/src/rclink, app/rclink, tests/rclink.

Receive only. Nothing in the app can transmit these protocols. Encrypted or bound payload stays structure only.

## Done

| Mode | What is decoded | Validated |
|---|---|---|
| Reticulum / RNode | LoRa explicit header frames (BW 62.5 / 125 / 250 kHz, SF7-11, or a fixed plan under Advanced), RNode split header, packet header (type, destination, hops, transport), announce with Ed25519 signature and destination hash checked. Data stays encrypted. | simulated only |
| ExpressLRS 2.4 GHz LoRa | Select ISM2G4 at 2440 MHz, 8 Msps. Auto monitors up to four hops, a fixed packet rate up to eight. For 0.x/1.x select ISM2G4 0.x/1.x at 2402 MHz to include the 2400.4 MHz sync channel. Both IQ polarities, 812.5 kHz, ordinary 4/5 and long interleaving 4/6, 4/7 and 4/8. Enter your own binding phrase or UID in Advanced and open RC channels. | OTA v3.3.1 recordings at 50, 100, 150, 250, 333 and 500 Hz. Synthetic 0.x, 1.x/2.x, 3.0.0-RC1, 3.0–3.2, OTA v4 and dual-band 100/150 Hz SYNC vectors |
| ExpressLRS sub-GHz LoRa | Implicit header LoRa, BW 500, SF5-9 and the 8 channel rate, both IQ polarities, up to 16 hop channels around the tuned frequency. Use EU868 v3 for the 865.275 MHz start in 3.3.1 and 3.5.6, EU868 for the 863.275 MHz start in 2.5.2 and 4.1.0. SYNC frames: link id (UID4/UID5), hop index, nonce, rate. RC channels only with a user-supplied binding phrase or UID (Advanced; kept in memory only, never saved). | simulated only |
| ExpressLRS 2.4 GHz FLRC | ISM2G4 at 2440 MHz, 8 Msps. Auto monitors up to four hops for LoRa, GFSK and FLRC. Select FLRC to monitor up to eight hops. The SX1280 modes share 650 kbit/s MSK and rate 1/2 convolutional coding. Frames must pass CRC24 and OTA CRC14. A valid FLRC SYNC identifies F1000, F500, D500 or D250. | OTA v3 recordings of all four rates, including switches from LoRa 500 Hz. Synthetic OTA v3 and v4 for all four rates and 3.0.0-RC1 F1000. |
| ExpressLRS GFSK | Auto checks the captured hops at 300 kbit/s, 100 kHz deviation. Sub-GHz carries 13-byte frames. ISM2G4 carries 8 bytes with interleaved Hamming(7,4). | Synthetic OTA v3 at 500 Hz and v4 at 250, 500, 1000 Hz on ISM2G4, and v4 at 1000 Hz on EU868 |
| MAVLink on SiK | GFSK bursts on any hop channel in the capture, every air speed, SiK packets with and without Golay ECC, net id, trailer, MAVLink v1 / v2 frames (CRC_EXTRA table of 308 messages), position, battery, attitude, position on the Map view. | simulated only |
| FrSky D8 / D16 | CC2500 GFSK frames, D8 (31.0 kbaud) and D16 (70 / 100 kbaud), transmitter id, D8 channels. | simulated only |
| FlySky AFHDS / AFHDS 2A | A7105 frames, transmitter id, channels. There is no CRC on the air: acceptance is the ID code plus a strict format and value check. | simulated only |

The receiver identifies wire formats. Some 8-byte 3.0.0-RC1 frames share the unversioned CRC and header bits of 1.x/2.x. The legacy label covers these ambiguous frames. Early 25 Hz builds use SF10. Full-resolution 16-channel high banks carry CH9–16. The 4.2.0-RC1 layout also signals 12-channel mode.

Select the 0.x/1.x variants of FCC915 or AU915 to include the first hop in an 8 Msps capture. EU433 0.x-2.x uses a 433.925 MHz middle hop. BR915 skips indices 8–20. R9 and v0.21 show link structure only. The v0.21 prototype requires the original MY_PHRASE or its v0.21 UID even for SYNC and has a separate EU868 R9 plan.

ExpressLRS keeps up to 16 recent links per waveform for 30 seconds of stream time. A valid SYNC establishes the link. The displayed ID uses the last two UID bytes. For Model Match, the original UID is needed from the binding phrase or the GFSK or FLRC sync word. FLRC links are tracked by their full 32-bit sync word. The F/D label shows the last rate announced on FLRC. A LoRa announcement alone does not establish an FLRC link. Ambiguous frame matches are discarded. The announced rate may precede a change of modulation. A dual-band signal is processed one captured band at a time.

**ExpressLRS RC channels.** Each bar shows the last received raw code, its maximum and its age in stream time. Missing channels show `--`. Values older than three seconds are dimmed. In Advanced, enter your binding phrase or paste your device’s six decimal UID bytes with the prefix `UID:`, for example `UID:1,2,3,4,5,6`. An invalid UID clears the binding. Changing or clearing the binding removes the previous decoded details. The binding is held in memory only.

- Hybrid and Wide carry CH1-4, a one-bit CH5 and rotating CH6-12. Wide uses the verified OTA v4 nonce or, for earlier generations, the preamble timing relative to SYNC checked against the CRC slot. The Frames view keeps the raw switch code if its index or precision is uncertain, including ambiguous OTA v3 with telemetry off.
- Full 16 alternates CH1-8 and CH9-16. Other Full modes carry 8 or 12 analog channels. OTA v3 inserts one-bit AUX1 at CH5 and OTA v4 sends a separate arm flag. A shared Full 8/12 SYNC leaves the total unknown until the upper bank arrives.
- Frames show ACK, TX power index, link statistics and payload fragments when present. Contiguous fragments with a valid inner checksum can yield CRSF GPS, battery, vario, barometer, link statistics, attitude, flight mode or USB-wrapped MAVLink. Other CRSF types keep the frame type and bytes. Incomplete transfers remain fragments. A narrow capture hears only part of the hopping sequence.
- Channel values were checked with synthetic packets, including 12-channel Wide IQ at F1000, F500, D500 and D250 on OTA v3 and v4. Recording checks cover frame detection, rate and CRC. Legacy versions have partial field coverage.

Synthetic test results (tests/rclink): every air speed from 16 kbit/s up with a second link overlapping in time, carrier offsets up to 30 kHz, hop channels across the capture, 2.4 and 8 Msps, noise sweep (FrSky D8 decodes to sigma 0.2, none at 0.3, no false frames), noise only gives no frame, tampered announces and damaged CRCs are rejected. Reticulum: 3 settings x 2 offsets. ExpressLRS covers SF5-10, both IQ polarities, Model Match and concurrent GFSK links.

Layouts checked against upstream sources: Reticulum Packet.py and Identity.py, RNode firmware, ExpressLRS OTA.h / OTA.cpp / FHSS.cpp / build_flags.py, SiK radio_443x.c / golay.c / crc.c / tdm.c, MAVLink message XML, DIY-Multiprotocol-TX-Module. The test column identifies which links still need a real capture. Assumed and not confirmed on real signals: A7105 bit order (both are tried), CRC coverage of the SiK hardware CRC (over header + length + data), ExpressLRS SF6 on SX127x (the LoRa demodulator's SF5/6 timing was written for SX126x).

## Skipped, no public protocol

- TBS Crossfire: only the CRSF serial link to the flight controller is published. The air protocol is closed.
- Spektrum DSMX: the frame layout is public through reverse engineering, but the chip-level mapping of the CYRF6936 8DR mode (how data bytes become PN code symbols) is not documented, so a demodulator cannot be written or checked.
- Autel and other non-DJI drones: no published air protocol. Drone Remote ID (family 56) already covers the protocol those aircraft publish.

## Public but not built in this round

- OpenHD / wfb-ng: the frame format is public (802.11 frames with the "WB" MAC prefix, ChaCha20-Poly1305 encrypted payload), but the receiver needs an 802.11n HT PHY; the existing Wi-Fi receiver decodes non-HT OFDM only.
- New Packet Radio (NPR-70): firmware is public (F4HDK); the radio parameters are only in raw SI4463 property dumps and the framing would need a real NPR signal to verify.
- IP400 (adrcs/ip400): frame header is public, the radio settings of the STM32WL33 / OFDM variants were not extracted.
