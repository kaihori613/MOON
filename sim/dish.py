"""
dish.py
-------
A model of the yaw axis as the firmware sees it: PWM duty in, encoder counts
out. This is the half of the simulation that has to be MEASURED. The
controller half (firmware.py) is copied from the sketch; this half is
physics with numbers in it, and the numbers below are placeholders until
fit.py has been run on a log from the real dish.

    duty --> [ breakaway ] --> [ motor lag ] --> rod --> [ backlash ] --> dish --> [ AS5600 ] --> counts
               dead below       first order      speed      leadscrew       angle      0.088 deg
               this duty        tau              per        slop                       steps, +/-1
                                                 direction                             count noise

What each piece stands for, and where its number came from:

  speed      deg/s of dish at full duty, separately for each direction,
             because the dish's weight helps one way and fights the other
             (docs/dish-log.md). Config.h says one leg of the 118 deg sweep
             takes "about 5 minutes" at full duty, so roughly 0.4 deg/s.
  breakaway  the duty below which the motor hums and nothing moves. Config.h
             still marks SPEED_FLOOR (60) a placeholder, so this starts there.
             One hard constraint is known: inside the slow zone the sketch
             drives at exactly 110, and the stall check faults unless the dish
             covers 4 counts (0.35 deg) in 5 s. The real dish lands, so at
             duty 110 it must move faster than 0.07 deg/s. With 0.4 deg/s at
             full duty that rules out a breakaway above about 80.
  tau        how fast the motor reaches speed and how far it coasts after the
             power is cut. A screw jack is close to self-locking, so short.
  backlash   leadscrew slop between the rod and the dish. The encoder is on
             the pivot, so this sits inside the loop (WIRING.md).
  noise      the AS5600 flickers by a count; Config.h allows +/-1.

Nothing here models wind, the linkage geometry changing the speed along the
stroke, or current limiting at the supply. Add them only once a log shows
the simple model cannot explain what the dish did.
"""

from __future__ import annotations

import json
import random
from dataclasses import asdict, dataclass, fields
from pathlib import Path


@dataclass
class DishParams:
    speed_extend_dps: float = 0.40     # PLACEHOLDER: deg/s at duty 255, extending (+)
    speed_retract_dps: float = 0.40    # PLACEHOLDER: deg/s at duty 255, retracting (-)
    breakaway_duty: float = 60.0       # PLACEHOLDER: below this, nothing moves
    tau_s: float = 0.08                # PLACEHOLDER: motor time constant
    backlash_deg: float = 0.10         # PLACEHOLDER: total slop, rod to dish
    noise_counts: float = 0.3          # PLACEHOLDER: chance per read of +/-1 count
    travel_half_deg: float = 59.0      # cam stops, from Config.h TRAVEL_HALF_DEG

    @classmethod
    def load(cls, path) -> "DishParams":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        known = {f.name for f in fields(cls)}
        unknown = set(data) - known - {"_comment", "_fit"}
        if unknown:
            raise ValueError(f"{path}: unknown dish parameters {sorted(unknown)}")
        return cls(**{k: v for k, v in data.items() if k in known})

    def save(self, path, comment: str = "", fit: dict = None):
        data = {"_comment": comment} if comment else {}
        data.update(asdict(self))
        if fit:
            data["_fit"] = fit
        Path(path).write_text(json.dumps(data, indent=2), encoding="utf-8")

    def steady_speed(self, duty: float) -> float:
        """Speed the rod settles at for a constant duty, deg/s, signed."""
        mag = abs(duty)
        if mag <= self.breakaway_duty:
            return 0.0
        top = self.speed_extend_dps if duty > 0 else self.speed_retract_dps
        return (1.0 if duty > 0 else -1.0) * top * (
            (mag - self.breakaway_duty) / (255.0 - self.breakaway_duty))


class Dish:
    """Integrates DishParams forward in time. Angles in degrees."""

    def __init__(self, params: DishParams, angle_deg: float = 0.0,
                 deg_per_count: float = 360.0 / 4096, seed: int = 1):
        self.p = params
        self.angle = angle_deg          # the dish: what the beam points at
        self.rod = angle_deg            # the actuator side of the backlash
        self.speed = 0.0                # rod speed, deg/s
        self.deg_per_count = deg_per_count
        self._rng = random.Random(seed)

    def step(self, duty: float, dt: float):
        p = self.p
        want = p.steady_speed(duty)
        # First-order lag toward the steady speed. Exact for a constant input
        # over the step, so the result does not depend on dt.
        if p.tau_s > 0:
            k = 1.0 - pow(2.718281828459045, -dt / p.tau_s)
            self.speed += (want - self.speed) * k
        else:
            self.speed = want
        # Below breakaway a stopped motor stays stopped; a moving one is
        # brought to rest by the lag above, which is the coast.
        if want == 0.0 and abs(self.speed) < 1e-4:
            self.speed = 0.0

        self.rod += self.speed * dt

        # The cams: the rod goes no further, and the cam cuts the current.
        lim = p.travel_half_deg
        if self.rod > lim or self.rod < -lim:
            self.rod = max(-lim, min(lim, self.rod))
            self.speed = 0.0

        # Backlash: the dish only moves once the rod has taken up the slop,
        # and otherwise stays where friction left it.
        half = p.backlash_deg / 2.0
        if self.rod - self.angle > half:
            self.angle = self.rod - half
        elif self.rod - self.angle < -half:
            self.angle = self.rod + half

    def read_count(self) -> int:
        """What the AS5600 reports, in counts from zero."""
        c = self.angle / self.deg_per_count
        count = int(c + (0.5 if c >= 0 else -0.5))
        if self.p.noise_counts > 0 and self._rng.random() < self.p.noise_counts:
            count += self._rng.choice((-1, 1))
        return count
