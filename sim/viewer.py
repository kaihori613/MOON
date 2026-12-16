#!/usr/bin/env python3
"""
viewer.py
---------
The simulation in a window with sliders: move a gain or a dish parameter and
the moves are re-run and redrawn at once.

    python viewer.py                      g 10, then g 0
    python viewer.py --moves 10 10.4 -5   any sequence of 'g' targets
    python viewer.py --params dish_params.json

Needs matplotlib (pip install matplotlib). On a Mac it opens a normal window;
in VS Code, run it from the terminal, not the notebook view.

The sliders start at Config.h's values and the dish's current parameters.
Nothing here changes Config.h: when a setting looks better, copy the number
into Config.h (or set it live with 'p', 'f' ... and save with 'w') yourself.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import replace
from pathlib import Path

import config_h
import simulate
from dish import DishParams
from firmware import Gains

HERE = Path(__file__).resolve().parent

# (name, label, low, high, step, group). group decides where the value goes.
SLIDERS = [
    ("kp",            "Kp  (duty/deg)",      0.0, 60.0, 0.5,  "gain"),
    ("kff",           "Kff (feedforward)",   0.0, 255.0, 5.0, "gain"),
    ("ki",            "Ki",                  0.0, 20.0, 0.5,  "gain"),
    ("kd",            "Kd",                  0.0, 50.0, 1.0,  "gain"),
    ("deadband_deg",  "deadband (deg)",      0.05, 1.0, 0.05, "fw"),
    ("slow_zone_deg", "slow zone (deg)",     0.0, 5.0, 0.25,  "fw"),
    ("speed_slow",    "slow-zone duty",      40, 255, 5,      "fw"),
    ("speed_extend_dps",  "dish speed + (deg/s)", 0.05, 2.0, 0.05, "dish"),
    ("speed_retract_dps", "dish speed - (deg/s)", 0.05, 2.0, 0.05, "dish"),
    ("breakaway_duty",    "breakaway duty",       0, 200, 5,       "dish"),
    ("backlash_deg",      "backlash (deg)",       0.0, 1.0, 0.02,  "dish"),
    ("noise_counts",      "encoder noise",        0.0, 1.0, 0.05,  "dish"),
]


def initial_values(cfg, params: DishParams) -> dict:
    gains = Gains.from_config(cfg)
    return {
        "kp": gains.kp, "kff": gains.kff, "ki": gains.ki, "kd": gains.kd,
        "deadband_deg": cfg["DEADBAND_DEG"],
        "slow_zone_deg": cfg["SLOW_ZONE_DEG"],
        "speed_slow": cfg["SPEED_SLOW"],
        **{name: getattr(params, name) for name, *_ , group in SLIDERS
           if group == "dish"},
    }


def run(values: dict, moves, start, params: DishParams, seed=1):
    """One simulation from slider values. Returns (results, trace)."""
    gains = Gains(values["kp"], values["ki"], values["kd"], values["kff"])
    fw = {"deadband_deg": values["deadband_deg"],
          "slow_zone_deg": values["slow_zone_deg"],
          "speed_slow": int(values["speed_slow"])}
    dish = replace(params, **{n: values[n] for n, *_, g in SLIDERS if g == "dish"})
    _, results, trace = simulate.simulate(moves, start=start, gains=gains,
                                          params=dish, seed=seed, **fw)
    return results, trace


def summary(results) -> str:
    lines = [f"{'move':>15}   {'result':<11} {'time':>6} {'error':>7} {'overshoot':>9}"]
    for r in results:
        res = "landed" if r.landed else f"FAULT {r.fault}" if r.fault else "timed out"
        lines.append(f"{r.start:+6.2f} > {r.target:+6.2f}   {res:<11} "
                     f"{r.time_s:5.1f}s {r.error_deg:+7.3f} {r.overshoot_deg:9.3f}")
    return "\n".join(lines)


def build(moves, start, params, cfg):
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, Slider

    init = initial_values(cfg, params)
    values = dict(init)

    fig = plt.figure(figsize=(13, 8))
    fig.canvas.manager.set_window_title("MOON controller simulation")
    ax_angle = fig.add_axes([0.06, 0.56, 0.56, 0.38])
    ax_duty = fig.add_axes([0.06, 0.30, 0.56, 0.22], sharex=ax_angle)
    ax_text = fig.add_axes([0.06, 0.02, 0.56, 0.20])
    ax_text.axis("off")

    target_line, = ax_angle.step([], [], where="post", color="0.3", lw=1,
                                 ls="--", label="target")
    enc_line, = ax_angle.plot([], [], color="#e07b39", lw=0.8, alpha=0.8,
                              label="encoder")
    dish_line, = ax_angle.plot([], [], color="#1f5fa8", lw=1.6, label="dish (true)")
    duty_line, = ax_duty.step([], [], where="post", color="#1f5fa8", lw=1.2)
    band = [None]
    ax_angle.set_ylabel("yaw angle (deg)")
    ax_angle.grid(alpha=0.3)
    ax_angle.legend(loc="upper right", fontsize=8, frameon=False)
    ax_duty.set_ylabel("motor duty")
    ax_duty.set_xlabel("time (s)")
    ax_duty.set_ylim(-270, 270)
    ax_duty.axhline(0, color="0.6", lw=0.6)
    ax_duty.grid(alpha=0.3)
    text = ax_text.text(0, 1, "", va="top", family="monospace", fontsize=9)

    sliders = {}
    top, gap = 0.94, 0.055
    for i, (name, label, lo, hi, step, group) in enumerate(SLIDERS):
        y = top - i * gap - (0.03 if group != "gain" else 0) \
            - (0.03 if group == "dish" else 0)
        ax = fig.add_axes([0.80, y, 0.15, 0.025])
        s = Slider(ax, label, lo, hi, valinit=init[name], valstep=step)
        s.label.set_fontsize(8)
        s.valtext.set_fontsize(8)
        sliders[name] = s
    fig.text(0.68, 0.965, "controller (Config.h)", fontsize=9, weight="bold")
    fig.text(0.68, 0.965 - 7 * gap - 0.03, "dish model", fontsize=9, weight="bold")

    def redraw(_=None):
        for name, s in sliders.items():
            values[name] = s.val
        results, tr = run(values, moves, start, params)

        target_line.set_data(tr.t, tr.target)
        enc_line.set_data(tr.t, tr.measured)
        dish_line.set_data(tr.t, tr.angle)
        duty_line.set_data(tr.t, tr.duty)
        if band[0] is not None:
            band[0].remove()
        db = values["deadband_deg"]
        band[0] = ax_angle.fill_between(
            tr.t, [x - db for x in tr.target], [x + db for x in tr.target],
            step="post", color="0.85", zorder=0)
        ax_angle.relim()
        ax_angle.autoscale_view()
        ax_duty.set_xlim(0, tr.t[-1] if tr.t else 1)

        changed = [f"{n} {values[n]:g}" for n in values
                   if abs(values[n] - init[n]) > 1e-9]
        head = ("Config.h and dish as loaded" if not changed
                else "changed: " + ", ".join(changed))
        text.set_text(head + "\n\n" + summary(results))
        fig.canvas.draw_idle()

    for s in sliders.values():
        s.on_changed(redraw)

    def reset(_):
        for s in sliders.values():
            s.eventson = False
            s.reset()
            s.eventson = True
        redraw()

    def save(_):
        path = HERE / "viewer.png"
        fig.savefig(path, dpi=130)
        text.set_text(text.get_text().split("\n")[0] + f"   [saved {path.name}]\n"
                      + "\n".join(text.get_text().split("\n")[1:]))
        fig.canvas.draw_idle()

    b_reset = Button(fig.add_axes([0.70, 0.03, 0.10, 0.045]), "reset")
    b_save = Button(fig.add_axes([0.83, 0.03, 0.12, 0.045]), "save PNG")
    b_reset.on_clicked(reset)
    b_save.on_clicked(save)
    fig._moon_widgets = (sliders, b_reset, b_save)   # keep them alive

    redraw()
    return fig, sliders


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--moves", type=float, nargs="+", default=[10.0, 0.0])
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--params", type=Path)
    ap.add_argument("--snapshot", type=Path,
                    help="draw once to this PNG and exit, without a window")
    args = ap.parse_args(argv)

    try:
        import matplotlib
        if args.snapshot:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("viewer.py needs matplotlib: pip install matplotlib", file=sys.stderr)
        return 2

    cfg = config_h.load()
    path = args.params or (simulate.DEFAULT_PARAMS
                           if simulate.DEFAULT_PARAMS.exists() else None)
    params = (DishParams.load(path) if path
              else DishParams(travel_half_deg=cfg["TRAVEL_HALF_DEG"]))

    fig, _ = build(args.moves, args.start, params, cfg)
    if args.snapshot:
        fig.savefig(args.snapshot, dpi=110)
        print(f"wrote {args.snapshot}")
        return 0
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
