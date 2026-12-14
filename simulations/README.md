# Simulations: the SatNode network in orbit

`satsim` puts the SatNode firmware in orbit. It runs one ground station and N
satellites. Each one runs the real `sat::Node` and `sat::Parser`, compiled
straight from `examples/SatNode`, so the protocol logic is the same code that
goes on the 328PB. Around them it models:

- **Orbits**: circular, with J2 drift (sun-synchronous by default), 500 km. The
  Earth is spherical and rotates; the ground station is in Herzliya and uses a
  10° minimum elevation.
- **Line of sight**: ground to satellite above the minimum elevation. Satellite
  to satellite only if the straight line clears the Earth by 100 km.
- **Link budget**: E22-400T30D power steps, free-space loss, antenna gains and
  losses, the sensitivity from the manual. Packet success is Φ(margin / 2 dB).
- **Air**: LoRa airtime, propagation delay, half duplex, collisions with a 6 dB
  capture effect, and the module's 9600-baud UART output with the RSSI byte.
- **Doppler** and Doppler rate on every link (reported only; nothing is
  dropped because of them).

Nothing here has been checked against a satellite in orbit. Treat the numbers
as a comparison between designs, not as a prediction.

## Build and run

```
simulations/build.sh                 # builds bin/satsim and bin/check (plain C++17, no dependencies)
simulations/bin/check                # physics sanity checks against textbook / Semtech numbers
simulations/bin/satsim list          # the presets
simulations/bin/satsim all           # every preset, 24 h each, about 10 s in total
simulations/bin/satsim train --power-dbm 30 --hours 48
simulations/bin/satsim budget        # range per air rate and power, no simulation
simulations/bin/satsim --help
```

Each run writes to `simulations/out/<preset>/` (or `--out DIR`):

| file | contents |
|---|---|
| `summary.txt` | the report printed on screen |
| `contacts.csv` | every window in which a pair can talk: start, length, closest range, elevation, Doppler, margin, frames heard |
| `messages.csv` | every message: sent, delivered, ACKed, hops used, copies on air, whether a direct link existed when it was sent |
| `track.csv` | sub-satellite points every 30 s |
| `map.svg` | ground tracks of the first 3 orbits and the ground station's coverage circle |
| `timeline.svg` | contact windows per pair across the run (hover a bar for details) |

`bin/` and `out/` are git-ignored.

## Presets

| preset | what it is |
|---|---|
| `single` | 1 satellite and the ground station |
| `train` | 3 satellites in one orbit, 3° (about 360 km) apart, as right after a shared deployment |
| `drifted` | the same 3, 25° (about 3000 km) apart, as months later |
| `spread` | 3 evenly around one orbit; they never see each other |
| `planes` | 4 satellites in 2 planes, 15° of RAAN apart |
| `ops` | `planes`, but the ground sends once a minute and only while a satellite is in view |

Traffic by default: every 10 min the ground sends a 20-byte message to the
next satellite (round robin), and every satellite sends one to the ground.
Neither side checks first whether anyone is in view. Beacons go out every 30 s.
The Node settings are the firmware defaults: hops 3, 2 repeats 20 s apart,
50 to 600 ms backoff.

## What the first runs show (21 dBm, 2.4k, 24 h, seed 1)

- **Passes over Herzliya**: 3 a day per satellite, up to 7.3 min each, about
  18 min a day in total. Peak Doppler is ±10.1 kHz and the peak Doppler rate
  is about 157 Hz/s.
- **Link budget**: at 21 dBm the ground link closes at any elevation, with
  margin to spare. The limit is satellite to satellite, about 1950 km at 2.4k.
  So `train` (360 to 720 km) is connected all the time, while `drifted`
  (3000 km) and `spread` never are. See `satsim budget` for other rates and
  powers.
- **Messages sent without looking die**: 1 to 3% are delivered. A message
  lives only 40 s (1 send + 2 repeats 20 s apart), and the ground is in view
  about 1% of the day. Nothing stores a message until the next pass. In `ops`,
  where the ground sends only during passes, 100% of uplinks arrive and 91%
  are ACKed. Half of them reach satellites that are not in view, through a
  relay.
- **Flooding costs airtime**: in `train` and `planes` each downlink message
  goes on air 9 to 12 times. Collisions and half duplex lose about 10 to 20%
  of the packets between satellites. Each satellite is on air 1 to 1.4% of
  the time, mostly beacons.

The main design question this raises for part two is store-and-forward:
whether satellites should keep messages until the ground (or the destination)
is heard, instead of repeating twice and dropping them.

## Assumptions to replace with measurements

- **SF and bandwidth per air rate** (`src/radio.h`). Ebyte does not publish
  them. 2.4k is taken as SF11 / 500 kHz (the manual says "2.4kbps@SF11"), and
  the other rates are guesses. The airtime of a frame follows from that guess.
  It can be measured with the spectrum analyzer.
- **Sensitivity**: -134 dBm at 2.4k is the manual's figure. Theory for SF11 /
  500 kHz gives about -128.5 dBm. Try `--sat-noise-rise-db 6` to see the
  pessimistic case; that also stands in for man-made UHF noise seen from orbit.
- **Antennas and losses**: satellite 0 dBi, ground 12 dBi (a tracking yagi),
  4 dB total losses. Change them with `--sat-gain-dbi`, `--gnd-gain-dbi` and
  `--loss-db`.
- **Orbits**: circular, generic 500 km sun-synchronous. Use real TLEs and SGP4
  once the launch is known.
- **Doppler**: ±10 kHz is well inside what LoRa tolerates at 500 kHz bandwidth
  (about ±125 kHz). The module's own handling of Doppler drift during a long
  SF11 packet has not been tested.
- **Not modelled**: the main transceiver on 436.4 MHz sharing the satellite,
  power budget and eclipses, antenna patterns and attitude, and the E22's own
  header bytes on air.
