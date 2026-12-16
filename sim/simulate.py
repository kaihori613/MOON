#!/usr/bin/env python3
"""
simulate.py
-----------
Run controller_v1's move logic against a simulated dish and show what it did.

    python simulate.py                              0 -> 10 deg with Config.h as it is
    python simulate.py --moves 10 10.4 -5           a sequence of 'g' targets
    python simulate.py --kp 20 --kff 150            try gains before flashing them
    python simulate.py --compare kff=120,180,240    the same moves, once per value
    python simulate.py --plot                       ...and draw it (needs matplotlib)
    python simulate.py --params dish_params.json    a dish fitted by fit.py

The controller is the sketch's own logic (firmware.py) with Config.h's
numbers. The dish is a model (dish.py) whose numbers are placeholders until
fit.py has been run on a log from the real one. Until then, trust what this
shows about the CONTROLLER -- how the slow zone, the feedforward and the
deadband shape a move -- more than the exact seconds and degrees.
"""

from __future__ import annotations

import argparse
import csv
import sys
from dataclasses import dataclass, field, fields, replace
from pathlib import Path

import config_h
from dish import Dish, DishParams
from firmware import Firmware, Gains

HERE = Path(__file__).resolve().parent
DEFAULT_PARAMS = HERE / "dish_params.json"
PLANT_DT_S = 0.001          # the dish is integrated at 1 kHz between 50 Hz ticks
HOLD_AFTER_S = 2.0          # keep watching after a landing, for coast and drift


@dataclass
class Trace:
    t: list = field(default_factory=list)
    target: list = field(default_factory=list)
    angle: list = field(default_factory=list)      # the dish, true
    measured: list = field(default_factory=list)   # what the encoder said
    duty: list = field(default_factory=list)
    state: list = field(default_factory=list)


@dataclass
class MoveResult:
    start: float
    target: float
    landed: bool
    fault: str
    time_s: float           # 'g' to landing (or to the fault)
    error_deg: float        # target - true angle, HOLD_AFTER_S after landing
    reported_deg: float     # target - encoder angle at the landing
    overshoot_deg: float    # furthest the true angle went past the target
    reversals: int          # times the motor changed direction


def run_moves(fw: Firmware, dish: Dish, moves, trace: Trace = None,
              timeout_s: float = None):
    """Send each target as a 'g', wait for it to finish, then hold a while."""
    trace = trace if trace is not None else Trace()
    loop_ms = fw.loop_ms
    timeout_s = timeout_s or fw.cfg["MAX_RUN_MS"] / 1000.0 + 5.0
    substeps = int(round(loop_ms / 1000.0 / PLANT_DT_S))
    now = int(round(trace.t[-1] * 1000)) + loop_ms if trace.t else 0
    results = []

    for target in moves:
        start = dish.angle
        fw.begin_move(target, now, dish.read_count())
        t0 = now
        end_ms = None
        last_sign = 0
        reversals = 0
        direction = 1 if target >= start else -1
        overshoot = 0.0
        reported = None

        while True:
            count = dish.read_count()
            duty = fw.tick(now, count)

            sign = (duty > 0) - (duty < 0)
            if sign and last_sign and sign != last_sign:
                reversals += 1
            if sign:
                last_sign = sign

            for _ in range(substeps):
                dish.step(duty, PLANT_DT_S)

            overshoot = max(overshoot, direction * (dish.angle - target))
            trace.t.append(now / 1000.0)
            trace.target.append(target)
            trace.angle.append(dish.angle)
            trace.measured.append(fw.position(count))
            trace.duty.append(duty)
            trace.state.append(fw.state)

            now += loop_ms
            if end_ms is None and fw.state != "MOVING":
                end_ms = now
                reported = target - fw.position(count)
            if end_ms is not None and now - end_ms >= HOLD_AFTER_S * 1000:
                break
            if (now - t0) / 1000.0 > timeout_s:
                break

        results.append(MoveResult(
            start=start, target=target,
            landed=fw.state == "IDLE" and fw.landed_ms is not None,
            fault=fw.fault,
            time_s=((fw.landed_ms or end_ms or now) - t0) / 1000.0,
            error_deg=target - dish.angle,
            reported_deg=reported if reported is not None else float("nan"),
            overshoot_deg=max(0.0, overshoot),
            reversals=reversals,
        ))
        if fw.state == "FAULT":
            break
    return results, trace


def simulate(moves, start=0.0, gains=None, params=None, seed=1, **fw_overrides):
    cfg = config_h.load()
    fw = Firmware(cfg=cfg, gains=gains, **fw_overrides)
    dish = Dish(params or DishParams(travel_half_deg=cfg["TRAVEL_HALF_DEG"]),
                angle_deg=start, deg_per_count=cfg["DEG_PER_COUNT"], seed=seed)
    results, trace = run_moves(fw, dish, moves)
    return fw, results, trace


# ===========================================================================
#  Output
# ===========================================================================

def report(results, label=""):
    if label:
        print(f"\n--- {label}")
    print(f"  {'move':>17}  {'result':<12} {'time':>7} {'error':>7} "
          f"{'reported':>8} {'overshoot':>9} {'reversals':>9}")
    for r in results:
        result = "landed" if r.landed else f"FAULT {r.fault}" if r.fault else "timed out"
        print(f"  {r.start:+7.2f} -> {r.target:+7.2f}  {result:<12} "
              f"{r.time_s:6.1f}s {r.error_deg:+7.3f} {r.reported_deg:+8.3f} "
              f"{r.overshoot_deg:9.3f} {r.reversals:9d}")


def save_csv(path, trace: Trace):
    with open(path, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_s", "target_deg", "angle_deg", "encoder_deg", "duty", "state"])
        for row in zip(trace.t, trace.target, trace.angle, trace.measured,
                       trace.duty, trace.state):
            w.writerow([f"{row[0]:.3f}", f"{row[1]:.3f}", f"{row[2]:.4f}",
                        f"{row[3]:.4f}", row[4], row[5]])
    print(f"  wrote {path}")


def plot(path, runs, deadband):
    """runs: [(label, trace)]. One run draws everything; several overlay."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  --plot needs matplotlib: pip install matplotlib", file=sys.stderr)
        return

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(10, 6.5),
                                   gridspec_kw={"height_ratios": [3, 2]})
    single = len(runs) == 1
    for label, tr in runs:
        if single:
            lo = [x - deadband for x in tr.target]
            hi = [x + deadband for x in tr.target]
            ax1.fill_between(tr.t, lo, hi, step="post", color="0.85",
                             label=f"deadband ±{deadband:g}°")
            ax1.step(tr.t, tr.target, where="post", color="0.3", lw=1,
                     ls="--", label="target")
            ax1.plot(tr.t, tr.measured, color="#e07b39", lw=0.8, alpha=0.8,
                     label="encoder")
            ax1.plot(tr.t, tr.angle, color="#1f5fa8", lw=1.6, label="dish (true)")
            ax2.step(tr.t, tr.duty, where="post", color="#1f5fa8", lw=1.2)
        else:
            line, = ax1.plot(tr.t, tr.angle, lw=1.5, label=label)
            ax2.step(tr.t, tr.duty, where="post", lw=1.1, color=line.get_color())
    if not single:
        ax1.step(runs[0][1].t, runs[0][1].target, where="post", color="0.3",
                 lw=1, ls="--", label="target")

    ax1.set_ylabel("yaw angle (deg)")
    ax1.legend(loc="best", fontsize=8, frameon=False)
    ax1.grid(alpha=0.3)
    ax2.set_ylabel("motor duty (PWM)")
    ax2.set_xlabel("time (s)")
    ax2.axhline(0, color="0.6", lw=0.6)
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    print(f"  wrote {path}")


# ===========================================================================
#  Command line
# ===========================================================================

GAIN_NAMES = ("kp", "ki", "kd", "kff")
FIRMWARE_NAMES = ("deadband_deg", "slow_zone_deg", "speed_slow", "speed_floor")
DISH_NAMES = tuple(f.name for f in fields(DishParams))


def _compare_spec(text):
    name, _, values = text.partition("=")
    if name not in GAIN_NAMES + FIRMWARE_NAMES + DISH_NAMES or not values:
        raise argparse.ArgumentTypeError(
            f"--compare takes NAME=v1,v2,... where NAME is one of "
            f"{', '.join(GAIN_NAMES + FIRMWARE_NAMES + DISH_NAMES)}")
    try:
        return name, [float(v) for v in values.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(str(exc)) from exc


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--start", type=float, default=0.0, help="where the dish starts, deg")
    ap.add_argument("--moves", type=float, nargs="+", default=[10.0],
                    help="'g' targets in order, deg (default: 10)")
    g = ap.add_argument_group("controller (defaults come from Config.h)")
    for name in GAIN_NAMES:
        g.add_argument(f"--{name}", type=float)
    g.add_argument("--deadband", dest="deadband_deg", type=float)
    g.add_argument("--slow-zone", dest="slow_zone_deg", type=float)
    g.add_argument("--speed-slow", type=int)
    g.add_argument("--speed-floor", type=int)
    d = ap.add_argument_group("dish (defaults are placeholders; see dish.py)")
    d.add_argument("--params", type=Path,
                   help=f"dish parameters from fit.py (default: {DEFAULT_PARAMS.name} "
                        "if it exists)")
    for name in DISH_NAMES:
        d.add_argument(f"--{name.replace('_', '-')}", dest=name, type=float)
    ap.add_argument("--compare", type=_compare_spec,
                    help="run once per value, e.g. kff=120,180,240")
    ap.add_argument("--seed", type=int, default=1, help="encoder noise seed")
    ap.add_argument("--plot", nargs="?", const=HERE / "sim.png", type=Path,
                    help="draw it to a PNG (default sim/sim.png)")
    ap.add_argument("--csv", type=Path, help="write every tick to a CSV")
    args = ap.parse_args(argv)

    cfg = config_h.load()
    gains = Gains.from_config(cfg)
    for name in GAIN_NAMES:
        if getattr(args, name) is not None:
            setattr(gains, name, getattr(args, name))
    fw_over = {k: getattr(args, k) for k in FIRMWARE_NAMES if getattr(args, k) is not None}

    params_path = args.params or (DEFAULT_PARAMS if DEFAULT_PARAMS.exists() else None)
    params = (DishParams.load(params_path) if params_path
              else DishParams(travel_half_deg=cfg["TRAVEL_HALF_DEG"]))
    over = {k: getattr(args, k) for k in DISH_NAMES if getattr(args, k) is not None}
    params = replace(params, **over)

    print(f"controller  kp {gains.kp:g}  ki {gains.ki:g}  kd {gains.kd:g}  "
          f"kff {gains.kff:g}   (Config.h, overridden by flags)")
    print(f"dish        {'from ' + str(params_path) if params_path else 'PLACEHOLDER values'}: "
          f"{params.speed_extend_dps:g}/{params.speed_retract_dps:g} deg/s, "
          f"breakaway {params.breakaway_duty:g}, backlash {params.backlash_deg:g} deg")

    variants = [("", gains, fw_over, params)]
    if args.compare:
        name, values = args.compare
        variants = []
        for v in values:
            gv, fv, pv = replace(gains), dict(fw_over), params
            if name in GAIN_NAMES:
                setattr(gv, name, v)
            elif name in FIRMWARE_NAMES:
                fv[name] = int(v) if name.startswith("speed") else v
            else:
                pv = replace(params, **{name: v})
            variants.append((f"{name} = {v:g}", gv, fv, pv))

    runs = []
    worst = 0
    for label, gv, fv, pv in variants:
        fw, results, trace = simulate(args.moves, start=args.start, gains=gv,
                                      params=pv, seed=args.seed, **fv)
        report(results, label)
        runs.append((label or "run", trace))
        if not all(r.landed for r in results):
            worst = 1

    if args.csv:
        save_csv(args.csv, runs[0][1])
    if args.plot:
        plot(args.plot, runs, fw_over.get("deadband_deg", cfg["DEADBAND_DEG"]))
    return worst


if __name__ == "__main__":
    sys.exit(main())
