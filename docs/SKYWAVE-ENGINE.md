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
| 2 | OnAir to engine | transmit audio: int16 LE mono, 8000 Hz, sent in real time |

Unknown JSON types and unknown fields are ignored on both sides, so fields can be added.

## OnAir to engine
- `{"type":"configure","callsign","grid","lat","lon","antenna","antennaHeightM","antennaAzimuthDeg","noise","powerW"}`
- `{"type":"tune","centerHz","rateHz"}` default rate 384000
- `{"type":"txStart","freqHz","mode":"usb"|"cw","powerW"}`, `{"type":"txKey","down":true|false}`, `{"type":"txStop"}`
- `{"type":"chat","room","text"}`
- `{"type":"quit"}`

## Engine to OnAir
- `{"type":"hello","token","version":1}`
- `{"type":"status","link":"connecting"|"online"|"offline","reason","callsign","signedIn","canTransmit","onAir","playersOnline","smeterDbm"}` about 4 times a second
- `{"type":"stations","list":[{"id","name","kind","mode","freqHz","lat","lon","powerW","signalDbm","snrDb","distanceKm","bearingDeg","onAir"}]}` once a second, strongest first
- `{"type":"players","list":[{"callsign","grid","mode","freqHz","snrDb","lat","lon","onAir"}]}`
- `{"type":"sky","sfi","kIndex","aIndex","mufHz","xray","bands":[{"name","lowHz","highHz","state":0|1|2}]}`
- `{"type":"chat","room","from","text","timeMs"}`
- `{"type":"error","text"}`
