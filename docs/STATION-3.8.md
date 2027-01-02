# The radio for a mode, and everything heard (3.8, trimmed in 5.3)

Branch `feat38-station`. Everything here is new code; nothing existing was replaced.

## What was added

| Item | Where | Notes |
|---|---|---|
| Mode list | `modeFit` (`mode_info.cpp`), mode card | With two or more radios connected the list judges all of them and says what is missing. With one, the check of the selected radio applies. Never blocks. |
| Automatic radio | `radioAutoPick` (`app/panels/radio_pick.cpp`), `pickRadio` | By default a mode change keeps a capable radio. With a preferred radio, a mode change or a hardware retune can also return to it. Start moves only off a radio already in use. |
| Search everything heard | `core/station/heard.*`, `app/panels/heard_ui.cpp` | Call sign, ICAO, MMSI, frequency, MHz range or a word, over `msgdb`, grouped per station. A live position comes from the map screens' `TrackHub`s (`liveFix`). |
| Several modes at once (#384) | `core/engine/wide_placed.*`, `WideSession::setOnlyManual`, Everything in view window | Signals placed at fixed frequencies with their own mode; they stop when the capture leaves them and come back. One button fits them all in one capture. |
| CI hook | `tools/signal_library.py`, `tests/real/signal_library.txt`, test `signal_library` | Decodes listed recordings with `dect2cli`. `$ONAIR_SIGNAL_LIB` adds a folder with its own manifest. |
| Rare catch alerts | `RareWatcher`, `heard_ui.cpp` | Emergency squawks, AIS-SART / MOB / EPIRB, and the first message ever of a mode. Off switch under Advanced. |
| Dossier | `dossier()`, Dossier button in Search | Country (ICAO block, MMSI MID), registration where the address fixes it, modes, frequencies, last position, latest messages. |
| Plain-English messages | `plainEnglish()`, Dossier | Only what a fixed rule can say for certain: emergency squawks, AIS navigational status (ITU-R M.1371), MMSI kind and country, ICAO country. Says nothing otherwise. |

## Choosing a preferred receiver (#1050)

In the desktop source list, right-click a local receiver and choose **Set as preferred radio**. With automatic selection enabled, tuning from 433 MHz to 2.4 GHz can move from a 2 GHz receiver to a HackRF. Tuning back to 433 MHz returns to the preferred receiver if it is free and can receive the channel. **Keep the radio when changing mode** disables automatic switching. Use **Clear preferred radio** at the top of the source list to remove the preference, even if the radio is unplugged.

Radios without a unique serial, devices with common placeholder serials and RTL-SDR sticks offer **Prefer until rescan** for the current receiver tab. Rebuilding the device list clears that selection. Two RTL sticks can report the same serial even when connected one at a time.

## Validation

Unit tests, all passing locally against the prebuilt 3.7 libraries:

- `station`: verdicts, busy radios, the automatic choice, capture planning.
- `heard`: the query parser, grouping over an in-memory database, live positions.
- `wide_placed`: a POCSAG carrier and an air-band AM station placed on one 2.4 Msps capture decode together (16 pages, the 700 Hz tone in the sound), a DMR carrier not placed stays off, and the placed list follows a retune. **Simulated signals only.**
- `station_fun`: rare catch rules, dossier, plain English.
- `signal_library`: the ADS-B excerpt (dump1090 `modes1`, a real recording) decodes through `dect2cli`; a wrong result fails, a missing file is reported, an empty library is skipped.

The app files were checked with `clang++ -fsyntax-only` only: **no full app build and no GUI run was done on this branch** (overnight limits). The windows have not been seen on screen.

## Not done

- **#384, partly.** Separate audio outputs per placed signal and two modes on the same frequency are not done. The placed signals use the existing `WsKind` decoders, so a placed signal can be any of those, not any mode in the list.
- New interface strings are not translated yet.
