# Stand Arduino firmware

`test_stand/test_stand.ino` runs on both stand Arduinos. Which board it builds for is a
compile-time switch:

| Board | `USE_LOADCELL` | What it does |
|---|---|---|
| Relay (actuation) board | `0` (default) | Valves, igniter (`kaboom`), DAQ sync line |
| HX711 load-cell board | `1` | `engine`, `nitrous`, `rcs` load cells |

`STAND_DEBUG` (default `0`) turns on the "command received" / "Opening OMV" echo lines.

## Flashing

Arduino IDE: copy `libraries/HX711_Arduino_Library` into your sketchbook's `libraries/`, open
`test_stand/test_stand.ino`, set `#define USE_LOADCELL` at the top for the board you are about
to flash, select that board's port, upload. Put the line back to `0` afterwards so the
repository default stays the relay board.

arduino-cli (from `ground/stand/arduino/`, board type is an example):

```sh
arduino-cli compile --fqbn arduino:avr:uno --libraries libraries test_stand
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM0 test_stand
arduino-cli compile --fqbn arduino:avr:uno --libraries libraries \
  --build-property "build.extra_flags=-DUSE_LOADCELL=1" test_stand
arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyACM1 test_stand
```

## Protocol

Commands are `"<device> <action>\n"`. The sketch reads up to the newline and trims it; an
unterminated command (the legacy Python scripts) still ends after 10 ms of silence. gs-stand
always sends the newline, so **gs-stand needs this sketch**: the older sketch would read
`"open\n"` as the action and match nothing.

Replies: `connected` on reset, `<NAME> is <0|1>` (raw pin level) for `status`,
`VALVE <name> open|closed` for `state`, `<name> loadcell ready` after `<name> setup`, and
`engine:<v> nitrous:<v> rcs:<v>` while streaming.

## Pins and polarity (relay board)

| Output | Pin | Open level |
|---|---|---|
| OMV | 2 | HIGH |
| OVENT | 3 | LOW (normally open) |
| OISO open / close | 4 / 5 | motor: drive one HIGH |
| PUVENT | 6 | LOW (normally open) |
| IGV | 7 | HIGH |
| PUFILL | 8 | HIGH |
| PUISO | 9 | **LOW since 2026-11-05** (was HIGH) |
| OFILL | 10 | HIGH |
| LFVENT | 11 | HIGH |
| PUMV | 12 | HIGH |
| Igniter (KABOOM) | **A1** (was 13) | HIGH = on |
| DAQ sync | A0 | HIGH = T-0 |

With a pin LOW (board unpowered, resetting, or in the bootloader) OVENT, PUVENT **and PUISO**
are open and everything else is closed.

`reset all` is the full safe state: igniter and sync off, OMV, IGV, OFILL, PUFILL, PUMV, PUISO
closed, OISO driven closed, OVENT, PUVENT and LFVENT open. `reset default` is the boot state
(everything closed, vents closed too).

## Hardware changes in this version (bench check before the next test)

- **Igniter moved from D13 to A1.** The bootloader blinks D13 on every reset, and opening the
  serial port resets the board, so the igniter relay could pulse on a reconnect. The igniter wire
  must be moved to A1 on the relay board before flashing this sketch.
- `reset all` now also opens LFVENT.
- Boot levels are written before the pins become outputs (no glitch on PUISO at power-up).
- `puiso state` reports open when the pin is LOW, matching the 2026-11-05 polarity flip.
