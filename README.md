# MOON

Repurposing a 30-year-old TVRO satellite dish to receive GEO weather
satellite imagery (GOES-18 HRIT, 1694.1 MHz). Background and motivation:
[docs/dish-log.md](docs/dish-log.md).

The yaw axis is driven by a linear actuator; this repo is its firmware and
the host-side pointing tools, not the SDR/decode chain itself.

## Status

**`controller_final/` is the antenna controller firmware: the current,
hardware-proven sketch.** `controller_v1.ino`, written by Luis
([@lonulu](https://github.com/lonulu)), is the code most recently run on the
dish, holding yaw angle on the real actuator. It merged in #4. Flash this one.
It was built from `actuator_v2`, which is now in `archive/` (same pin map, same
EEPROM layout, same console letters). Full pin map, wiring notes and bring-up
cautions: [WIRING.md](WIRING.md).

### What `controller_final` does

- **Holds the dish at an angle.** A PID loop on yaw angle, read from the AS5600
  absolute encoder on the pivot, runs every 20 ms (50 Hz). `g <deg>` moves to an
  absolute angle, and `+`/`-` nudge relative to where it is. It slows down
  inside 1.5° of the target and stops within a 0.25° deadband. Gains are
  tunable live (`p`, `i`, `d`, `f` for feed-forward) and saved with `w`.
- **Calibrates itself from the actuator's own cam stops.** `c y` drives to the
  extend stop, then back to the retract stop, measuring the travel in raw
  encoder counts. It takes the midpoint as 0° and centres the dish there. A
  stop is recognised by the encoder ceasing to move, so no limit switches are
  needed. A sweep whose span doesn't look like the real travel (±59°, within
  12°) is thrown away instead of saved. `z` sets zero by hand instead.
- **Protects the hardware.** It faults and cuts the motor on a stall (driven,
  but the encoder hasn't moved in 5 s), on lost encoder readings, on the kill
  switch (D7), and on a failed calibration. The fault
  latches until `k` clears it. A watchdog resets the board if the sketch ever
  hangs, and the reset cause is reported at boot.
- **Works without a laptop.** The extend and retract panel buttons jog the dish
  (ramping up after a short hold), and a buzzer beeps on events. Pressing a
  button takes over from serial commands.
- **No limit switches.** Luis removed the ±15° limit switches from the
  design. The actuator's internal cams are the ends of travel (about ±59°),
  and the encoder stall check is what notices the dish has reached one.
  There is no soft limit in the firmware: targets are only refused past
  ±179°, a range check, not a travel limit. See
  [WIRING.md](WIRING.md#travel-limits).
- **Leaves out what this build doesn't fit.** The reed switch, the reference
  switch and the step test are compiled out by `USE_*` switches in
  `Config.h`. The limit-switch code is still there behind
  `USE_LIMIT_SWITCHES`, off, in case switches are ever refitted.

Serial console at 115200 baud: `?` lists every command, `s` prints status,
`L` streams the live angle, `m` checks the encoder magnet, and Enter or `x`
stops the motor.

**Motor driver: HW-039 (BTS7960)**, as of the L298N burning out — both
channels, on two different boards, the same way. See
[WIRING.md](WIRING.md#the-l298n-is-retired--both-channels-are-now-dead) for
why, and the voltage-margin caution right below it before trusting the
HW-039 at this rail either.

**`host/`** is the Python side: compute where a geostationary satellite is
from your coordinates, drive the actuator there over USB, and close the loop
using live SNR from an SDR instead of a human watching a signal meter
(`snr_peak.py`). `link.py` reads `controller_v1`'s status block as well as
the older sketches' one-line status, so `snr_peak.py` drives `controller_final`
directly. The SNR loop is complete in simulation and tested, but has not yet
run on the dish or the RTL-SDR. `moon_yaw.py` points `controller_final`
at the satellite's computed azimuth through a two-number yaw frame in the
config, then takes over for manual peaking. `--adopt-peak` saves the
difference from `snr_peak.py`'s measured peak as the permanent trim. Neither
has been run on hardware yet. See
[host/README.md](host/README.md), and
[docs/snr-bringup.md](docs/snr-bringup.md) for the order to bring it up on
hardware.

## `sim/`

A simulation of `controller_final`'s control loop against a model of the dish,
in plain Python, to see how the controller behaves and to try gains before
flashing them. The controller half is the sketch's own logic, translated line
for line and reading its numbers from `Config.h`. The dish half is placeholders
until `fit.py` has been run on a serial log from the real one. See
[sim/README.md](sim/README.md).

## Working on this

[CONTRIBUTING.md](CONTRIBUTING.md) covers branches, pull requests and what to
run before opening one. [docs/dev-setup.md](docs/dev-setup.md) sets up a
Windows machine from nothing: Python, the tests, the compiler for the
firmware check, VS Code and the RTL-SDR driver.

## `tools/`

`syntax_check.sh` compiles every sketch (including `archive/`) with a host
`g++` against stub Arduino headers — no `arduino-cli` needed. On Windows, run
it from Git Bash; [docs/dev-setup.md](docs/dev-setup.md) installs the `g++`. Catches typos,
missing declarations and `#ifdef` branches that have never been built;
it does not catch anything that needs real hardware. `--matrix` also builds
every `MOTOR_DRIVER`/feature-flag permutation for `actuator_v1` and
`archive/actuator_v2`, which is exactly the kind of thing a driver swap like the
HW-039 one should have been checked against before it went on the bench.

## `archive/`

Sketches whose bring-up job is done and whose working knowledge now lives
in `controller_final` and `WIRING.md`. Nothing here is deleted outright — this
project's policy is to archive, not delete, after `actuator_system/` was
deleted outright once and had to be recovered from git history, twice.

| sketch | was for |
|---|---|
| `as5600_simple/` | first AS5600 bring-up: bus scan, 9600 baud, no commands |
| `as5600_characterise/` | AGC, noise floor, averaging depth, drift — fed the constants in `actuator_v2/Config.h` (and so `controller_final`'s) |
| `as5600_bench/` | the AS5600 working copy during bring-up, reading the angle two ways side by side |
| `as5600_test/` | magnet check, count direction, wrap check |
| `switch_test/` | buttons, ±15° limit switches and the home switch, exercised in isolation before wiring into `actuator_v2` |
| `reed_switch_test/` | the reed-as-position-sensor bench, from before the AS5600 replaced that approach entirely |
| `actuator_v2/` | Rev B: AS5600 encoder, PID on angle, ±15° limit switches. Superseded by `controller_final`, which was built from it. |
| `actuator_v1/` | Rev A: reed-counted position, superseded by `actuator_v2`'s absolute encoder. Design rationale worth keeping lives in [docs/design-notes.md](docs/design-notes.md) |
| `actuator_test/`, `l298n_test/` | early L298N/motor bring-up, superseded by `actuator_v1` |
| `cam_switch_test/` | cam end-stop repeatability |

## `docs/`

| | |
|---|---|
| [dish-log.md](docs/dish-log.md) | the project pitch: what this is and why, and the `actuator_v1` bench history |
| [design-notes.md](docs/design-notes.md) | rationale from `actuator_v1` that exists nowhere else — anti-backlash policy, why zero sat at mid-stroke, why a saved position is checked rather than trusted |
| [snr-bringup.md](docs/snr-bringup.md) | bringing the SNR peaking loop up on hardware, step by step, with pass criteria and a results log |
| [dev-setup.md](docs/dev-setup.md) | setting up a Windows machine to work on this repo |

Dated bench-session logs (calibration runs, linkage-geometry derivations,
the reed-trust procedure) have been removed from the working tree as
superseded — `actuator_v2`'s absolute encoder does not need any of that
reed-counted calibration. They are still in git history if ever needed
again.
