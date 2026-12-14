#!/usr/bin/env python3
"""
moon_yaw.py
-----------
Yaw pointing for the MOON antenna: run the automatic cycle, then hand the
keyboard over for manual peaking.

    prepare  ->  compute where GOES-18 is  ->  drive there  ->  you nudge it in

The nudging is the point. Everything up to "drive there" is open loop as far
as the *signal* is concerned -- the controller knows where the dish is, but
nothing in the system knows where the beam actually is. Survey error, a
heading taken with a compass, mount flex and backlash all land on top of each
other. So the last step is a human watching a signal meter and pressing arrow
keys. (snr_peak.py does the same job with an SDR instead of a human.)

What the manual step produces is a TRIM, not a position:

    commanded = computed(satellite) + trim

so re-calibrating, power cycling, or recomputing does not throw your
correction away. For a geostationary bird from a fixed site the look angle
never changes, so once the trim is right it stays right -- it is a permanent
site correction, and it is the most valuable number this program produces.
Press 's' to save it.

Two sketches are understood, told apart by the unit in their status:

  controller_final   degrees from the AS5600 on the pivot. The pointing is
                     the 'yaw' section of the config (yaw.py): no homing, the
                     encoder is absolute. --calibrate runs 'c y' first.
  actuator_v1        reed counts through the jack linkage (geometry.py), the
                     'linkage' section of the config. Homes every run.

    python moon_yaw.py --port COM3
    python moon_yaw.py --port COM3 --calibrate   (controller_final: 'c y' first)
    python moon_yaw.py --dry-run                 (no hardware; just the math)
    python moon_yaw.py --adopt-peak              (snr_peak.py's peak -> trim)
    python moon_yaw.py --list-ports
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

from config import Config, ConfigError, DEFAULT_PATH
from geometry import LinkageError, degrees_per_count, look_angles
from keys import KeyReader
from link import ActuatorError, ActuatorFault, ActuatorLink
from yaw import DEADBAND_DEG

# Keep in step with SOFT_LIMIT_MARGIN in archive/actuator_v1/Config.h. The
# sketch enforces its own copy; this one only exists so the host can warn
# before sending a command it knows will be clamped.
SOFT_LIMIT_MARGIN = 5

# controller_final's 'c y' visits both cam stops and then centres the dish.
# Its own notes say 10+ minutes; this is the point at which the host gives up
# and stops the motor.
CALIBRATE_TIMEOUT_S = 25 * 60.0

# The sketch's MAX_RUN_MS is 30 s per move; leave room for the status polls.
MOVE_TIMEOUT_S = 60.0


# ===========================================================================
#  Pointing
# ===========================================================================

def satellite_azimuth(cfg: Config):
    """
    Returns (azimuth_in_mount_frame, info).

    Raises ConfigError if the satellite is below the horizon -- there is no
    sensible actuator position for that and it means the site coordinates are
    wrong, not that the mount needs to try harder.
    """
    lat, lon, alt = cfg.site
    az_true, el, rng = look_angles(lat, lon, alt, cfg.satellite_lon)

    if el <= 0.0:
        raise ConfigError(
            f"{cfg.satellite_name} computes to {el:.2f} deg elevation from "
            f"{lat:.4f}, {lon:.4f} -- that is below the horizon. Check the site "
            "coordinates, and remember longitude is East-positive.")

    az = cfg.to_linkage_frame(az_true)
    info = {
        "az_true": az_true,
        "az_linkage": az,
        "elevation": el,
        "range_km": rng / 1000.0,
    }
    return az, info


def compute_target(cfg: Config, linkage):
    """actuator_v1: (counts_before_trim, azimuth, elevation, info)."""
    az, info = satellite_azimuth(cfg)
    return linkage.counts_for_angle(az), az, info["elevation"], info


def clamp_to_travel(counts: float, travel):
    """Keep off the mechanical stops. Returns (clamped, was_clamped)."""
    low = SOFT_LIMIT_MARGIN
    if travel is None:
        return max(low, counts), counts < low
    high = travel - SOFT_LIMIT_MARGIN
    clamped = min(max(counts, low), high)
    return clamped, clamped != counts


# ===========================================================================
#  The two kinds of axis
# ===========================================================================

class DegreesAxis:
    """controller_final: absolute encoder degrees, mapped by a YawFrame."""

    unit = "deg"
    # A smaller nudge would land inside the PID's deadband and never move the
    # dish on its own. One of exactly this size may not either, but the next
    # one in the same direction will, and the trim counts both.
    step_min = DEADBAND_DEG
    step_max = 8.0

    def __init__(self, cfg: Config, frame):
        self.cfg = cfg
        self.frame = frame

    # --- configuration -----------------------------------------------------

    @property
    def trim(self) -> float:
        return self.cfg.trim_deg

    def initial_step(self) -> float:
        return min(max(self.cfg.nudge_deg, self.step_min), self.step_max)

    def step_up(self, step):
        return min(step * 2.0, self.step_max)

    def step_down(self, step):
        return max(step / 2.0, self.step_min)

    def save(self, trim, step):
        self.cfg.trim_deg = trim
        self.cfg.nudge_deg = step
        self.cfg.save()
        return f"saved trim {self.cfg.trim_deg:+.2f} deg to {self.cfg.path.name}"

    # --- pointing ----------------------------------------------------------

    def computed(self, az):
        return self.frame.encoder_for_azimuth(az)

    def clamp(self, target, st):
        return self.frame.clamp(target)

    def send(self, link, target):
        link.move_to_deg(target)

    def key(self, target):
        """What counts as 'the same destination' when coalescing nudges."""
        return round(target, 2)

    def arrived(self, st, target) -> bool:
        """Did a finished move land? The PID stops anywhere in its deadband;
        the extra 0.1 deg is about one encoder count of reading noise."""
        return abs(st["pos"] - target) <= DEADBAND_DEG + 0.1

    def needs_move(self, st, target) -> bool:
        """
        Worth sending a 'g' for? Deliberately much tighter than arrived():
        two 0.25 deg nudges from a dish sitting on its target must both be
        sent, and the first would otherwise look 'already there'. A target
        inside the deadband costs nothing -- the sketch accepts it and goes
        straight back to IDLE -- and `pending` stops it being re-sent.
        """
        return abs(st["pos"] - target) > 0.05

    # --- display -----------------------------------------------------------

    def fmt(self, value) -> str:
        return f"{value:+7.2f}"

    def fmt_trim(self, value) -> str:
        return f"{value:+6.2f} deg"

    def fmt_step(self, value) -> str:
        return f"{value:4.2f}"

    def heading(self, pos) -> str:
        return f"az {self.frame.azimuth_for_encoder(pos):7.2f} deg"

    # --- the automatic cycle's first half ----------------------------------

    def prepare(self, link, st, calibrate=False, **_):
        if st.get("kill"):
            raise ActuatorError(
                "the kill switch (D7) is thrown. Release it, then run again.")

        if st["fault"]:
            print(f"  controller is faulted ({st['fault']}) -- clearing")
            link.clear_fault()
            st = link.status()
            if st["fault"]:
                raise ActuatorFault(
                    f"fault {st['fault']} would not clear -- see the console")

        if not st["encoder_ok"]:
            raise ActuatorError(
                "the controller reports no encoder. Check the AS5600 with 'm' "
                "in the serial console; nothing can be pointed without it.")

        if calibrate:
            print("  calibrating ('c y'): both cam stops, then back to centre.")
            print("  Keep clear of the dish. This can take 10 minutes or more.")
            link.calibrate_travel()
            # A dropped 'c y' would leave the state IDLE and wait_idle would
            # return at once with nothing done. Wait to see CALIB first.
            deadline = time.time() + 5.0
            while link.status()["state"] != "CALIB":
                if time.time() > deadline:
                    raise ActuatorError(
                        "the controller did not start calibrating -- is it "
                        "busy, or did a panel button take over?")
                time.sleep(0.2)
            st = link.wait_idle(timeout=CALIBRATE_TIMEOUT_S, on_progress=lambda s:
                                _progress(f"  calibrating  pos={s['pos']:+.2f}"))
            print(f"\r  calibrated, now at {st['pos']:+.2f} deg" + " " * 20)
        else:
            # No homing: the AS5600 is absolute and the zero is in EEPROM.
            print(f"  encoder ok, at {st['pos']:+.2f} deg "
                  f"({self.heading(st['pos'])})")
        return st


class CountsAxis:
    """actuator_v1: reed counts, mapped through the jack linkage."""

    unit = "counts"
    step_min = 1
    step_max = 500

    def __init__(self, cfg: Config, linkage):
        self.cfg = cfg
        self.linkage = linkage

    @property
    def trim(self) -> float:
        return self.cfg.trim

    def initial_step(self):
        return self.cfg.nudge

    def step_up(self, step):
        return min(step * 2, self.step_max)

    def step_down(self, step):
        return max(step // 2, self.step_min)

    def save(self, trim, step):
        self.cfg.trim = int(round(trim))
        self.cfg.nudge = step
        self.cfg.save()
        return f"saved trim {self.cfg.trim:+d} to {self.cfg.path.name}"

    def computed(self, az):
        return self.linkage.counts_for_angle(az)

    def clamp(self, target, st):
        return clamp_to_travel(target, st["travel"])

    def send(self, link, target):
        link.move_to(target)

    def key(self, target):
        return round(target)

    def arrived(self, st, target) -> bool:
        return round(target) == round(st["pos"])

    def needs_move(self, st, target) -> bool:
        return not self.arrived(st, target)

    def fmt(self, value) -> str:
        return f"{value:5.0f}"

    def fmt_trim(self, value) -> str:
        return f"{value:+6.0f}"

    def fmt_step(self, value) -> str:
        return f"{value:3d}"

    def heading(self, pos) -> str:
        try:
            angle = self.linkage.angle_for_counts(pos)
            res = degrees_per_count(self.linkage, pos)
            return f"yaw {angle:7.3f} deg   {res:.4f} deg/ct"
        except LinkageError:
            return "yaw     --- deg   off-scale"

    def prepare(self, link, st, force_home=False, **_):
        if st["fault"]:
            print(f"  controller is faulted ({st['fault']}) -- clearing")
            link.clear_fault()
            st = link.status()

        if st["travel"] is None:
            print("  ! travel is not calibrated. Soft limits are unknown, so the only")
            print("    thing standing between a move and the hard stop is stall")
            print("    detection. Run 'c' in the Arduino console first.")

        if force_home or not st["homed"]:
            why = "forced" if force_home else "position unknown"
            print(f"  homing ({why}) -- retracting into the hard stop...")
            link.home()
            st = link.wait_idle(timeout=240.0, on_progress=lambda s:
                                _progress(f"  homing  pos={s['pos']:.0f}"))
            print(f"\r  homed at pos={st['pos']:.0f}" + " " * 20)
        else:
            # actuator_v1 persists position to EEPROM but deliberately does not
            # use it to skip homing: a saved position is silently wrong exactly
            # when something back-drove the dish while the power was off. So
            # this branch never fires against it.
            print(f"  already homed, pos={st['pos']:.0f}")
        return st


def make_axis(cfg: Config, unit: str):
    """Pick the axis for whatever the status says is attached."""
    if unit == "deg":
        return DegreesAxis(cfg, cfg.yaw_frame())
    try:
        return CountsAxis(cfg, cfg.linkage())
    except LinkageError as exc:
        raise ConfigError(str(exc)) from exc


# ===========================================================================
#  The automatic cycle
# ===========================================================================

def run_auto_cycle(link: ActuatorLink, cfg: Config, axis, force_home=False,
                   calibrate=False):
    print("--- automatic cycle ----------------------------------------")

    st = axis.prepare(link, link.status(), force_home=force_home,
                      calibrate=calibrate)

    az, info = satellite_azimuth(cfg)
    computed = axis.computed(az)
    target, clamped = axis.clamp(computed + axis.trim, st)

    print(f"  {cfg.satellite_name} at {cfg.satellite_lon:.1f} deg lon:")
    print(f"     true azimuth   {info['az_true']:8.3f} deg")
    if abs(info["az_linkage"] - info["az_true"]) > 1e-9:
        print(f"     magnetic       {info['az_linkage']:8.3f} deg  (mount frame)")
    print(f"     elevation      {info['elevation']:8.3f} deg   "
          f"(not actuated on this axis)")
    print(f"     slant range    {info['range_km']:8.0f} km")
    print(f"  yaw target  {axis.fmt(computed)} {axis.unit}"
          f"  {axis.fmt_trim(axis.trim)} trim  ->  {axis.fmt(target)}")

    if clamped:
        print("  ! target was clamped to stay clear of a mechanical stop. The")
        print("    dish cannot reach the computed heading -- check the yaw")
        print("    frame or linkage in the config, or the mount needs turning.")

    print(f"  seeking {axis.fmt(target).strip()}...")
    axis.send(link, target)
    st = link.wait_idle(timeout=MOVE_TIMEOUT_S, on_progress=lambda s: _progress(
        f"  moving  pos={axis.fmt(s['pos']).strip()}"))
    print(f"\r  arrived at {axis.fmt(st['pos']).strip()} {axis.unit}" + " " * 30)

    if not axis.arrived(st, target):
        print(f"  ! stopped {axis.fmt(st['pos'] - target).strip()} {axis.unit} "
              "from the target -- a panel button, a refused move, or a stop.")

    return computed


def _progress(text: str):
    sys.stdout.write("\r" + text + " " * 12)
    sys.stdout.flush()


# ===========================================================================
#  Manual tuning
# ===========================================================================

HELP = """
--- manual tuning ------------------------------------------
  left / right   nudge by the step size   (also: - and +)
  up / down      double / halve the step size
  space          STOP
  s              save this trim to the config
  0              discard trim, return to the computed target
  a              re-run the automatic cycle
  k              clear a fault
  ?              this help
  q  or  Esc     quit
------------------------------------------------------------
Nudges move the actuator and update the trim as you go. Nothing is written to
disk until you press 's'.
"""


def manual_tuning(link: ActuatorLink, cfg: Config, axis, computed: float):
    print(HELP)

    st = link.status()
    desired = float(st["pos"])
    step = axis.initial_step()
    dirty = False
    message = ""
    last_poll = 0.0
    pending = None            # what we last commanded, so we do not re-send it

    with KeyReader() as reader:
        while True:
            key = reader.get()

            if key is not None:
                if key in ("q", "esc"):
                    link.stop()
                    print()
                    if dirty:
                        print("  trim was NOT saved (press 's' next time to keep it)")
                    return

                elif key in ("right", "+", "="):
                    desired += step
                    message = ""

                elif key in ("left", "-", "_"):
                    desired -= step
                    message = ""

                elif key == "up":
                    step = axis.step_up(step)
                    message = f"step {axis.fmt_step(step).strip()}"

                elif key == "down":
                    step = axis.step_down(step)
                    message = f"step {axis.fmt_step(step).strip()}"

                elif key == "space":
                    link.stop()
                    pending = None
                    st = link.status()
                    desired = float(st["pos"])
                    message = "STOPPED"

                elif key == "s":
                    message = axis.save(desired - computed, step)
                    dirty = False

                elif key == "0":
                    desired = computed
                    message = "trim discarded"

                elif key == "a":
                    link.stop()
                    print("\n")
                    computed = run_auto_cycle(link, cfg, axis)
                    st = link.status()
                    desired = float(st["pos"])
                    pending = None
                    reader.drain()
                    print(HELP)
                    continue

                elif key == "k":
                    link.clear_fault()
                    pending = None
                    message = "fault cleared"

                elif key == "?":
                    print("\n" + HELP)
                    continue

                if key in ("right", "left", "+", "-", "=", "_"):
                    dirty = True

            # -----------------------------------------------------------
            now = time.time()
            if now - last_poll < 0.25:
                time.sleep(0.01)
                continue
            last_poll = now

            try:
                st = link.status()
            except ActuatorError as exc:
                print(f"\n  link error: {exc}")
                return

            if st["fault"]:
                message = f"FAULT {st['fault']} -- press k to clear"
                pending = None
                desired = float(st["pos"])

            # Coalesce held keys: only issue a move once the previous one has
            # finished, and only if the destination actually changed. Sending
            # a 'g' per keypress would queue up moves and overshoot badly.
            elif st["state"] == "IDLE" and pending != axis.key(desired):
                clamped, was_clamped = axis.clamp(desired, st)
                if was_clamped:
                    desired = clamped
                    message = "at the soft limit"
                if axis.needs_move(st, desired):
                    axis.send(link, desired)
                    pending = axis.key(desired)

            _draw(axis, st, desired, computed, step, message)


def _draw(axis, st, desired, computed, step, message):
    line = (f"  pos {axis.fmt(st['pos'])} -> {axis.fmt(desired)}   "
            f"{axis.heading(st['pos'])}   "
            f"trim {axis.fmt_trim(desired - computed)}   "
            f"step {axis.fmt_step(step)}   "
            f"{st['state']:<8}")

    if message:
        line += f"  {message}"

    sys.stdout.write("\r" + line[:158].ljust(158))
    sys.stdout.flush()


# ===========================================================================
#  Dry run
# ===========================================================================

def dry_run(cfg: Config) -> int:
    """The pointing for every axis the config describes. Touches nothing."""
    lat, lon, alt = cfg.site
    az_true, el, rng = look_angles(lat, lon, alt, cfg.satellite_lon)
    print()
    print(f"{cfg.satellite_name}: azimuth {az_true:.3f} deg true, "
          f"elevation {el:.3f} deg, range {rng / 1000.0:.0f} km")

    if el <= 0.0:
        print("\n! that is below the horizon -- check the site coordinates, "
              "and\n  remember longitude is East-positive.", file=sys.stderr)
        return 2

    az = cfg.to_linkage_frame(az_true)
    if abs(az - az_true) > 1e-9:
        print(f"{'':13}{az:.3f} deg magnetic (mount frame)")

    # The look angles depend only on the site, so they stay worth checking
    # against a map long before either axis is calibrated.
    status = 0
    print()
    try:
        frame = cfg.yaw_frame()
    except ConfigError as exc:
        print(f"controller_final: no target -- {exc}")
    else:
        enc = frame.encoder_for_azimuth(az)
        target = enc + cfg.trim_deg
        print(f"controller_final: {frame.describe()}")
        print(f"  target {enc:+.2f} deg {cfg.trim_deg:+.2f} trim "
              f"= {target:+.2f} deg")
        if not frame.reachable(target):
            print(f"  ! that is past the +/-{frame.limit_deg:.1f} deg limit: "
                  "the mount needs turning toward the satellite.",
                  file=sys.stderr)
            status = 2

    if "linkage" in cfg.data:
        try:
            linkage = cfg.linkage()
            counts = linkage.counts_for_angle(az)
        except (ConfigError, LinkageError) as exc:
            print(f"actuator_v1: no target -- {exc}")
        else:
            print(f"actuator_v1: {linkage.describe()}")
            print(f"  target {counts:.1f} counts {cfg.trim:+d} trim "
                  f"= {counts + cfg.trim:.0f}")
            print(f"  resolution there: "
                  f"{degrees_per_count(linkage, counts):.4f} deg per reed count")

    print("\n(dry run -- nothing was moved)")
    return status


# ===========================================================================
#  Adopting an SDR peak as the trim
# ===========================================================================

def adopt_peak(cfg: Config, path) -> int:
    """
    Turn snr_peak.py's measured best angle into the saved trim.

    snr_peak.py finds where the signal actually peaks, in encoder degrees;
    this program knows where the geometry says the satellite is. The
    difference between the two is exactly the trim manual tuning would have
    found by eye, measured instead. Touches no hardware.
    """
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        peak = float(data["reference"]["angle"])
    except FileNotFoundError:
        print(f"no peak at {path} -- run snr_peak.py --sweep first",
              file=sys.stderr)
        return 2
    except (ValueError, KeyError, TypeError) as exc:
        print(f"{path} is not a snr_peak.py reference: {exc}", file=sys.stderr)
        return 2

    try:
        frame = cfg.yaw_frame()
        az, _ = satellite_azimuth(cfg)
    except ConfigError as exc:
        print(f"config: {exc}", file=sys.stderr)
        return 2

    computed = frame.encoder_for_azimuth(az)
    trim = peak - computed
    print(f"computed  {computed:+.2f} deg   ({cfg.satellite_name} at "
          f"{az:.2f} deg, {frame.describe()})")
    print(f"peak      {peak:+.2f} deg   (measured, {Path(path).name})")
    print(f"trim      {cfg.trim_deg:+.2f} -> {trim:+.2f} deg")

    # A trim this large is not survey error: the yaw frame itself is wrong
    # (a heading off by tens of degrees, or direction backwards), or the
    # sweep peaked on something that is not the satellite. Saving it would
    # hide whichever one it is.
    if abs(trim) > 15.0:
        print("! that is far more than survey error. Check zero_azimuth_deg "
              "and direction in the config, and that the sweep found the "
              "satellite. Not saved.", file=sys.stderr)
        return 2

    cfg.trim_deg = trim
    cfg.save()
    print(f"saved to {cfg.path.name}")
    return 0


# ===========================================================================

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port, e.g. COM3 or /dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--config", default=DEFAULT_PATH, help="path to config.json")
    ap.add_argument("--dry-run", action="store_true",
                    help="compute the pointing and exit; touches no hardware")
    ap.add_argument("--home", action="store_true",
                    help="actuator_v1: home even if it thinks it knows where it is")
    ap.add_argument("--calibrate", action="store_true",
                    help="controller_final: run 'c y' (both cam stops) first")
    ap.add_argument("--adopt-peak", nargs="?", metavar="POINTING_JSON",
                    const=str(Path(__file__).with_name("pointing.json")),
                    help="controller_final: save the trim that snr_peak.py's "
                         "measured peak implies, then exit; touches no hardware")
    ap.add_argument("--no-auto", action="store_true",
                    help="skip the automatic cycle and go straight to manual tuning")
    ap.add_argument("--list-ports", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true",
                    help="echo every serial line")
    args = ap.parse_args(argv)

    if args.list_ports:
        ports = ActuatorLink.list_ports()
        if not ports:
            print("no serial ports found")
        for device, description in ports:
            print(f"  {device:<12} {description}")
        return 0

    try:
        cfg = Config.load(args.config)
        lat, lon, alt = cfg.site
    except ConfigError as exc:
        print(f"config: {exc}", file=sys.stderr)
        return 2

    print(f"site     {lat:.4f}, {lon:.4f} at {alt:.0f} m")

    if args.dry_run:
        return dry_run(cfg)

    if args.adopt_peak:
        return adopt_peak(cfg, args.adopt_peak)

    if not args.port:
        print("\n--port is required. Run --list-ports to see what is attached.",
              file=sys.stderr)
        return 2

    link = ActuatorLink(args.port, args.baud, verbose=args.verbose)
    try:
        link.open()
    except Exception as exc:
        print(f"\ncould not open {args.port}: {exc}", file=sys.stderr)
        return 2

    if not link.saw_banner:
        print(f"\n! no boot banner from {args.port}. Continuing, but if commands")
        print("  are ignored, check the baud rate and which sketch is loaded.")

    try:
        st = link.status()
        axis = make_axis(cfg, st["unit"])
        print(f"sketch   positions in {axis.unit}"
              f" ({'controller_final' if axis.unit == 'deg' else 'actuator_v1'})")
        print(f"trim     {axis.fmt_trim(axis.trim).strip()} (saved)")

        if args.calibrate and axis.unit != "deg":
            print("  --calibrate is for controller_final; actuator_v1 "
                  "calibrates with 'c' in its console", file=sys.stderr)
            return 2

        if args.no_auto:
            az, _ = satellite_azimuth(cfg)
            computed = axis.computed(az)
        else:
            computed = run_auto_cycle(link, cfg, axis, force_home=args.home,
                                      calibrate=args.calibrate)

        manual_tuning(link, cfg, axis, computed)

    except ActuatorFault as exc:
        print(f"\n\nFAULT: {exc}", file=sys.stderr)
        return 1
    except (ActuatorError, ConfigError, LinkageError) as exc:
        print(f"\n\nerror: {exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n\ninterrupted -- stopping the motor")
        return 130
    finally:
        link.close()

    return 0


if __name__ == "__main__":
    sys.exit(main())
