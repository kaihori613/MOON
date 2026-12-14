"""
yaw.py
------
Azimuth <-> encoder angle for controller_final.

controller_final positions the dish in degrees read from the AS5600 on the
pivot, measured from wherever its zero is: the midpoint of the cam-stop travel
after 'c y', or wherever 'z' was pressed. Those degrees mean nothing about the
sky until two facts about the mount are written down:

    zero_azimuth_deg   the heading the dish faces with the encoder at 0 deg
    direction          +1 if a larger encoder angle turns the dish clockwise
                       seen from above (north -> east), -1 if anticlockwise

and then

    encoder = direction * wrap180(azimuth - zero_azimuth) + trim

That is the whole model. It is exact rather than approximate because the
encoder sits on the pivot itself, not on the jack: the linkage geometry that
geometry.py has to model for actuator_v1's reed counts does not exist here.
Whatever small error is left (a heading measured with a compass, a magnet
glued slightly off-axis) is a constant, and a constant is exactly what the
trim absorbs.

Pure functions only, like geometry.py; test_yaw.py checks them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# controller_final/Config.h: TRAVEL_HALF_DEG. The cam stops sit about this far
# either side of the calibrated zero.
TRAVEL_HALF_DEG = 59.0

# Default host-side limit: inside the cam stops by a margin. Driving into a cam
# stop is not dangerous -- the stall check faults and cuts the motor -- but it
# turns a pointing run into a fault to clear, and the PID can never settle on a
# target the actuator cannot physically reach.
DEFAULT_LIMIT_DEG = TRAVEL_HALF_DEG - 4.0

# controller_final/Config.h: DEADBAND_DEG. The PID stops anywhere inside this
# of its target, so a nudge smaller than it may not move the dish at all.
DEADBAND_DEG = 0.25


class YawFrameError(ValueError):
    pass


def wrap180(angle_deg: float) -> float:
    """Fold any angle into [-180, 180)."""
    return (angle_deg + 180.0) % 360.0 - 180.0


@dataclass(frozen=True)
class YawFrame:
    zero_azimuth_deg: float
    direction: int
    limit_deg: float = DEFAULT_LIMIT_DEG

    def __post_init__(self):
        if self.direction not in (1, -1):
            raise YawFrameError(
                f"direction must be +1 or -1, not {self.direction!r}")
        if not math.isfinite(self.zero_azimuth_deg):
            raise YawFrameError("zero_azimuth_deg must be a finite number")
        if not 0.0 < self.limit_deg <= TRAVEL_HALF_DEG:
            raise YawFrameError(
                f"limit_deg {self.limit_deg} is outside (0, {TRAVEL_HALF_DEG}]: "
                "past the cam stops there is no travel to command")

    # --- mapping -----------------------------------------------------------

    def encoder_for_azimuth(self, azimuth_deg: float) -> float:
        """Encoder angle that faces `azimuth_deg`, before trim."""
        return self.direction * wrap180(azimuth_deg - self.zero_azimuth_deg)

    def azimuth_for_encoder(self, encoder_deg: float) -> float:
        """Heading the dish faces at `encoder_deg`, in [0, 360)."""
        return (self.zero_azimuth_deg + self.direction * encoder_deg) % 360.0

    # --- travel ------------------------------------------------------------

    def reachable(self, encoder_deg: float) -> bool:
        return abs(encoder_deg) <= self.limit_deg

    def clamp(self, encoder_deg: float):
        """Returns (clamped, was_clamped)."""
        clamped = min(max(encoder_deg, -self.limit_deg), self.limit_deg)
        return clamped, clamped != encoder_deg

    def describe(self) -> str:
        turn = "clockwise" if self.direction > 0 else "anticlockwise"
        return (f"encoder 0 deg faces {self.zero_azimuth_deg:.2f} deg, "
                f"+ turns {turn}, limit +/-{self.limit_deg:.1f} deg")


def make_frame(spec: dict) -> YawFrame:
    """Build a YawFrame from the config's 'yaw' section."""
    missing = [k for k in ("zero_azimuth_deg", "direction")
               if spec.get(k) is None]
    if missing:
        raise YawFrameError(f"yaw frame incomplete: {', '.join(missing)}")
    try:
        direction = int(spec["direction"])
        zero = float(spec["zero_azimuth_deg"])
        limit = float(spec.get("limit_deg", DEFAULT_LIMIT_DEG))
    except (TypeError, ValueError) as exc:
        raise YawFrameError(f"yaw frame: {exc}") from exc
    if direction != spec["direction"]:
        raise YawFrameError(
            f"direction must be +1 or -1, not {spec['direction']!r}")
    return YawFrame(zero, direction, limit)
