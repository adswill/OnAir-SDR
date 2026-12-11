# SimTX mode (5.2)

[SimTX](https://simtx.net) is a radio simulation game. OnAir works as its companion receiver and signal maker. It is not a SimTX client: the game itself runs in the SimTX app.

## The switch

Next to **RX / TX / Ham / Scan** at the top left is a **Real / SimTX** switch.

- **SimTX** does three things:
  - The receiver gets its IQ from a SimTX game server instead of your radio. It hears what the game world hears at your station's place.
  - The spectrum marks every player who is transmitting, with their callsign and mode. The **on air** button lists them; click one to tune to it.
  - **Transmit** sends its signal into the SimTX app on this computer, through its GNU Radio IQ input (127.0.0.1, port 7355 by default). SimTX transmits it in the game. Nothing goes on the air.
- **Real** puts your radio and your transmit destination back as they were.

Picking another radio by hand also leaves SimTX mode. The switch is off while a transmission runs.

## Where you are in the game

The receiver joins as an anonymous ad-hoc station. It uses:

| Setting | Where it comes from |
|---|---|
| Callsign | Settings > Ham callsign |
| Position | Settings > Location |

You can change both under **Radio settings** for the *SimTX (game world)* radio. The same place has the antenna type and the antenna height. The game simulates the path from every transmitter to that spot.

## Limits

These come from the game server:

| What | Limit |
|---|---|
| Sample rate | 24 ksps to 2.4 Msps |
| Retune | about 120 ms; a new sample rate opens a new session |
| Connections | 32 per address |

The station list is fetched every 10 seconds.

## Settings

| Pref | Default | What it does |
|---|---|---|
| `simtx.host` | `argon.simtx.net` | the game server |
| `simtx.port` | `5556` | the game server's port |
| `simtx.txHost` | `127.0.0.1` | where the SimTX app listens for transmit IQ |

## How it works

OnAir speaks SimTX protocol v25, from the [published API](https://wiki.simtx.net/index.php/SimTX_API). The code is in `core/src/source/source_simtx.cpp`, `core/src/net/simtx.cpp` and `core/src/net/simtx_stations.cpp`.

- **Connection:** TLS through the system's own library (Secure Transport on macOS, Schannel on Windows, OpenSSL on Linux).
- **Receiving:** a receiver session (role 1) streams IqBlocks.
- **Station list:** a separate control session (role 4) asks for `ListStations`.
- **Identity:** OnAir names itself honestly in the hello, as `OnAir SDR` with its version.
