#!/usr/bin/env python3
"""
fit.py
------
Fit the dish model to a serial log from the real dish, so the simulation
stops running on placeholders.

    python fit.py dish_log.txt                 fit, print, save dish_params.json
    python fit.py dish_log.txt --check         ...then replay the logged moves
                                               in simulation and plot both

HOW TO RECORD THE LOG (Arduino IDE or any serial terminal, 115200 baud):

  1. Turn on timestamps if the terminal has them (Arduino IDE: the clock
     icon in the Serial Monitor). Without them every telemetry line is
     taken to be TELEMETRY_MS (250 ms) after the last, which is close but
     not exact.
  2. Make sure the live angle stream is OFF ('L' toggles it). While it is
     on, the sketch prints angles instead of the telemetry lines this reads,
     and those carry no duty.
  3. Drive some moves, both directions, some long and some short:
         g 10      g 0      g -10      g 0      g 3      g 0
     Long moves give the full-duty speed; the last 1.5 deg of every move is
     at duty 110, which gives a second point on the speed-vs-duty line. Jogs
     ('e 3000', 'r 3000') add more points at 110.
  4. Optionally, with the dish still, turn 'L' on for 20 s: that measures
     the encoder's noise.
  5. Copy everything out of the window into a text file.

What it fits:
  speed_extend_dps, speed_retract_dps, breakaway_duty
      from the telemetry lines (state, pos, duty), by fitting
      speed = slope * (duty - breakaway) to each direction
  noise_counts
      from 'Angle:' lines taken with the dish still

What it cannot fit from a 4 Hz log, and leaves as it was: tau_s (the motor
reaches speed in well under one 250 ms sample) and backlash_deg (it hides
inside the 0.25 deg deadband). Both matter less than the speeds do; --check
shows whether the model then follows the real dish.
"""

from __future__ import annotations

import argparse
import re
import statistics
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import config_h
from dish import DishParams

HERE = Path(__file__).resolve().parent
DEFAULT_OUT = HERE / "dish_params.json"

# "12:34:56.789 -> " from the Arduino IDE; also bare "12:34:56.789 ".
_STAMP = re.compile(r"^\s*(\d{1,2}):(\d{2}):(\d{2})\.(\d{1,3})\s*(?:->)?\s*")
_TELE = re.compile(
    r"^(MOVING|JOG|MANUAL|CALIB)(?:\s+(?:extend|retract))?\s+pos\s+(-?\d+\.\d+)"
    r"(?:\s+tgt\s+(-?\d+\.\d+))?\s+duty\s+(-?\d+)\s*$")
_ANGLE = re.compile(r"^Angle:\s*(-?\d+\.\d+)\s*deg\s*\|\s*Raw:\s*(\d+)")


@dataclass
class Sample:
    t: float            # seconds
    state: str
    pos: float
    target: float       # None outside MOVING
    duty: int


class FitError(RuntimeError):
    pass


def parse_log(text: str, telemetry_ms: int = 250, cal_telemetry_ms: int = 2000):
    """Returns (samples, raw_counts_when_streaming, had_timestamps)."""
    samples, raws = [], []
    stamped = False
    t_guess = 0.0
    for line in text.splitlines():
        t = None
        m = _STAMP.match(line)
        if m:
            h, mi, s, ms = m.groups()
            t = int(h) * 3600 + int(mi) * 60 + int(s) + int(ms.ljust(3, "0")) / 1000
            line = line[m.end():]
            stamped = True
        line = line.strip()

        a = _ANGLE.match(line)
        if a:
            raws.append(int(a.group(2)))
            continue
        m = _TELE.match(line)
        if not m:
            continue
        state, pos, tgt, duty = m.groups()
        if t is None:
            t_guess += (cal_telemetry_ms if state == "CALIB" else telemetry_ms) / 1000
            t = t_guess
        samples.append(Sample(t, state, float(pos),
                              float(tgt) if tgt else None, int(duty)))

    # A log that crosses midnight would run backwards; unwrap it.
    for i in range(1, len(samples)):
        while samples[i].t < samples[i - 1].t - 1.0:
            samples[i].t += 86400
    return samples, raws, stamped


def speed_points(samples, max_gap_s: float = 1.0):
    """
    (duty, speed) pairs from consecutive samples at one steady duty. The
    sample before must have had the same duty too, so the motor's spin-up and
    the 200 ms reversal coast are not mistaken for its speed.
    """
    pts = []
    for a, b, c in zip(samples, samples[1:], samples[2:]):
        if not (a.duty == b.duty == c.duty != 0):
            continue
        dt = c.t - b.t
        if not 0.0 < dt <= max_gap_s:
            continue
        pts.append((b.duty, (c.pos - b.pos) / dt))
    return pts


def _line_fit(xs, ys):
    """Least squares y = a*x + b."""
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    sxx = sum((x - mx) ** 2 for x in xs)
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return a, my - a * mx


def fit_direction(pts):
    """
    pts: [(|duty|, |speed|)] for one direction. Returns
    (speed_at_255, breakaway or None, note).
    """
    if not pts:
        return None, None, "no samples"
    duties = sorted({d for d, _ in pts})
    if len(duties) < 2:
        d = duties[0]
        v = statistics.median(s for _, s in pts)
        return None, None, (f"only one duty ({d}), {v:.3f} deg/s there; "
                            "need a second duty for the slope")
    a, b = _line_fit([d for d, _ in pts], [s for _, s in pts])
    if a <= 0:
        return None, None, "speed does not rise with duty -- log looks wrong"
    return a * 255 + b, -b / a, f"{len(pts)} samples over duties {duties}"


def noise_from_stream(raws):
    """Chance per read that the count is off the most common value."""
    if len(raws) < 20 or max(raws) - min(raws) > 3:
        return None     # too few, or the dish was moving
    mode = statistics.mode(raws)
    return sum(r != mode for r in raws) / len(raws)


def fit(samples, raws, base: DishParams):
    pts = speed_points(samples)
    ext = [(d, v) for d, v in pts if d > 0]
    ret = [(-d, -v) for d, v in pts if d < 0]
    v_ext, b_ext, n_ext = fit_direction(ext)
    v_ret, b_ret, n_ret = fit_direction(ret)

    if v_ext is None and v_ret is None:
        raise FitError(
            f"could not fit either direction (extend: {n_ext}; retract: {n_ret}). "
            "See the top of fit.py for how to record a usable log.")

    breaks = [b for b in (b_ext, b_ret) if b is not None]
    new = replace(
        base,
        speed_extend_dps=round(v_ext, 4) if v_ext else base.speed_extend_dps,
        speed_retract_dps=round(v_ret, 4) if v_ret else base.speed_retract_dps,
        breakaway_duty=round(max(0.0, statistics.fmean(breaks)), 1) if breaks
        else base.breakaway_duty,
    )
    noise = noise_from_stream(raws)
    if noise is not None:
        new = replace(new, noise_counts=round(noise, 3))
    notes = {"extend": n_ext, "retract": n_ret,
             "noise": f"{len(raws)} still readings" if noise is not None
             else "not measured (no still 'Angle:' stream in the log)"}
    return new, notes


# ===========================================================================
#  Replaying the log
# ===========================================================================

def logged_moves(samples):
    """[(start_pos, target, [samples])] for each run of MOVING lines."""
    moves, cur = [], []
    for s in samples:
        if s.state == "MOVING" and (not cur or s.target == cur[-1].target):
            cur.append(s)
            continue
        if len(cur) >= 3:
            moves.append(cur)
        cur = [s] if s.state == "MOVING" else []
    if len(cur) >= 3:
        moves.append(cur)
    return [(m[0].pos, m[0].target, m) for m in moves]


def check(samples, params: DishParams, path: Path):
    from simulate import Trace, simulate

    moves = logged_moves(samples)
    if not moves:
        print("  --check: no 'MOVING' lines to replay")
        return
    rows = []
    for start, target, real in moves:
        _, results, trace = simulate([target], start=start, params=params)
        r = results[0]
        real_time = real[-1].t - real[0].t
        rows.append((start, target, real, trace, r, real_time))
        print(f"  {start:+7.2f} -> {target:+7.2f}   real {real_time:6.1f}s   "
              f"sim {r.time_s:6.1f}s   "
              f"({'landed' if r.landed else r.fault or 'did not land'})")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  plotting needs matplotlib", file=sys.stderr)
        return
    n = len(rows)
    fig, axes = plt.subplots(n, 1, figsize=(9, 2.4 * n), squeeze=False)
    for ax, (start, target, real, trace, r, _) in zip(axes[:, 0], rows):
        t0 = real[0].t
        ax.plot([s.t - t0 for s in real], [s.pos for s in real], "o",
                ms=3, color="#e07b39", label="real dish (log)")
        ax.plot(trace.t, trace.angle, color="#1f5fa8", lw=1.4, label="simulation")
        ax.axhline(target, color="0.4", ls="--", lw=0.8)
        ax.set_ylabel("deg")
        ax.set_title(f"g {target:g} from {start:+.2f}", fontsize=9, loc="left")
        ax.grid(alpha=0.3)
    axes[0, 0].legend(fontsize=8, frameon=False)
    axes[-1, 0].set_xlabel("time since the move started (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(f"  wrote {path}")


# ===========================================================================

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path, help="serial log, copied from the terminal")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT,
                    help=f"where to save the fit (default {DEFAULT_OUT.name})")
    ap.add_argument("--no-save", action="store_true")
    ap.add_argument("--check", nargs="?", const=HERE / "fit_check.png", type=Path,
                    help="replay the logged moves in simulation and plot both")
    args = ap.parse_args(argv)

    cfg = config_h.load()
    text = args.log.read_text(encoding="utf-8", errors="replace")
    samples, raws, stamped = parse_log(text)
    print(f"read {len(samples)} telemetry lines, {len(raws)} angle-stream lines, "
          f"{'with' if stamped else 'WITHOUT'} timestamps")
    if not stamped:
        print("  (no timestamps: assuming 250 ms between telemetry lines)")

    base = (DishParams.load(args.out) if args.out.exists()
            else DishParams(travel_half_deg=cfg["TRAVEL_HALF_DEG"]))
    try:
        params, notes = fit(samples, raws, base)
    except FitError as exc:
        print(f"fit: {exc}", file=sys.stderr)
        return 2

    print(f"  extend   {params.speed_extend_dps:.3f} deg/s at full duty   ({notes['extend']})")
    print(f"  retract  {params.speed_retract_dps:.3f} deg/s at full duty   ({notes['retract']})")
    print(f"  breakaway duty  {params.breakaway_duty:.0f}")
    print(f"  encoder noise   {params.noise_counts:.2f}   ({notes['noise']})")

    slow = params.steady_speed(cfg["SPEED_SLOW"]), params.steady_speed(-cfg["SPEED_SLOW"])
    need = cfg["STALL_MIN_COUNTS"] * cfg["DEG_PER_COUNT"] / (cfg["STALL_WINDOW_MS"] / 1000)
    if min(abs(v) for v in slow) <= need:
        print(f"  ! at the slow-zone duty ({cfg['SPEED_SLOW']}) this dish moves "
              f"{min(abs(v) for v in slow):.3f} deg/s, under the {need:.3f} deg/s the "
              "stall check needs: the simulation will stall-fault short moves.")

    if not args.no_save:
        params.save(args.out, comment=f"fitted by fit.py from {args.log.name}",
                    fit=notes)
        print(f"  saved {args.out}  (simulate.py now uses it)")

    if args.check:
        check(samples, params, args.check)
    return 0


if __name__ == "__main__":
    sys.exit(main())
