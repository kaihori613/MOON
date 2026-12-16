"""
firmware.py
-----------
controller_v1's move logic, translated line for line from
controller_final/controller_v1.ino so it can run against a simulated dish.

What is here, with the C function each part comes from:

    pid_step()      pidStep()           P + feedforward + conditional I + D on measurement
    tick()          loop(), ST_MOVING   slow-zone ceiling, breakaway floor, landing
    _drive()        driveSigned()       never reverse under power: 200 ms coast
    _health_ok()    healthOk(true)      stall check on encoder counts, run timeout

What is not: buttons, jogs, calibration, the kill switch, I2C failures. Those
are state handling, not control, and the point of this module is to show how
the loop moves the dish.

Two C details are kept on purpose because they change behaviour:
  * `(int)u` truncates toward zero, as int() does here.
  * The landing test uses the duty from BEFORE driveSigned(), so a tick spent
    coasting through a reversal can never count as landed.

Times are integer milliseconds, like millis(). Positions are encoder counts
in, degrees out, like positionDeg().
"""

from __future__ import annotations

from dataclasses import dataclass, field

import config_h


@dataclass
class Gains:
    kp: float
    ki: float
    kd: float
    kff: float

    @classmethod
    def from_config(cls, cfg: dict) -> "Gains":
        return cls(cfg["KP_DEFAULT"], cfg["KI_DEFAULT"], cfg["KD_DEFAULT"],
                   cfg["KFF_DEFAULT"])


@dataclass
class Firmware:
    cfg: dict = field(default_factory=config_h.load)
    gains: Gains = None

    # Optional overrides of Config.h, for trying a change before flashing it.
    deadband_deg: float = None
    slow_zone_deg: float = None
    speed_slow: int = None
    speed_floor: int = None

    def __post_init__(self):
        c = self.cfg
        if self.gains is None:
            self.gains = Gains.from_config(c)
        if self.deadband_deg is None:
            self.deadband_deg = c["DEADBAND_DEG"]
        if self.slow_zone_deg is None:
            self.slow_zone_deg = c["SLOW_ZONE_DEG"]
        if self.speed_slow is None:
            self.speed_slow = int(c["SPEED_SLOW"])
        if self.speed_floor is None:
            self.speed_floor = int(c["SPEED_FLOOR"])
        self.speed_max = int(c["SPEED_MAX"])
        self.loop_ms = int(c["LOOP_MS"])
        self.deg_per_count = c["DEG_PER_COUNT"]

        self.state = "IDLE"
        self.fault = None
        self.target = 0.0
        self.duty = 0
        self.last_sign = 0
        self.coast_until = 0
        self.move_started = 0
        self.prog_count = 0
        self.prog_ms = 0
        self.landed_ms = None
        self.prev_meas = 0.0
        self._pid_reset()

    # --- PID ---------------------------------------------------------------

    def _pid_reset(self):
        self.integral = 0.0
        self.primed = False
        self.hold_integral = False

    def pid_step(self, target: float, meas: float, dt: float) -> float:
        g = self.gains
        e = target - meas

        if abs(e) <= self.deadband_deg:
            self.integral = 0.0
            self.prev_meas = meas
            self.primed = True
            return 0.0

        u = g.kp * e
        u += g.kff if e > 0.0 else -g.kff

        if not self.hold_integral:
            i_max = self.cfg["I_MAX"]
            self.integral = min(max(self.integral + e * dt, -i_max), i_max)
        u += g.ki * self.integral

        if g.kd != 0.0 and self.primed and dt > 0.0:
            u -= g.kd * (meas - self.prev_meas) / dt
        self.prev_meas = meas
        self.primed = True
        return u

    # --- motor -------------------------------------------------------------

    def _motor_off(self):
        self.duty = 0
        self.last_sign = 0

    def _drive(self, duty: int, now: int):
        duty = max(-self.speed_max, min(self.speed_max, duty))
        sign = (duty > 0) - (duty < 0)

        if sign != 0 and self.last_sign != 0 and sign != self.last_sign:
            self._motor_off()
            self.coast_until = now + int(self.cfg["REVERSE_DEAD_MS"])
            return
        if now < self.coast_until:
            self._motor_off()
            return
        if sign == 0:
            self._motor_off()
            return
        self.duty = duty
        self.last_sign = sign

    # --- health ------------------------------------------------------------

    def _raise(self, fault: str):
        self._motor_off()
        self.state = "FAULT"
        self.fault = fault

    def _health_ok(self, now: int, count: int) -> bool:
        if now - self.move_started > self.cfg["MAX_RUN_MS"]:
            self._raise("timeout")
            return False
        if self.duty == 0:
            self.prog_count, self.prog_ms = count, now
            return True
        if abs(count - self.prog_count) >= self.cfg["STALL_MIN_COUNTS"]:
            self.prog_count, self.prog_ms = count, now
        elif now - self.prog_ms > self.cfg["STALL_WINDOW_MS"]:
            self._raise("stall")
            return False
        return True

    # --- entry points ------------------------------------------------------

    def position(self, count: int) -> float:
        return count * self.deg_per_count

    def begin_move(self, target: float, now: int, count: int) -> bool:
        """'g <deg>'. Returns False where the sketch would refuse it."""
        if self.state == "FAULT":
            return False
        if abs(target) > self.cfg["TARGET_LIMIT_DEG"]:
            return False
        self.target = target
        self.move_started = now
        self.prog_count, self.prog_ms = count, now
        self.landed_ms = None
        self._pid_reset()
        self.state = "MOVING"
        return True

    def tick(self, now: int, count: int) -> int:
        """One LOOP_MS control tick. Returns the duty now on the motor."""
        if self.state != "MOVING":
            self._motor_off()
            return self.duty

        if not self._health_ok(now, count):
            return self.duty

        pos = self.position(count)
        u = self.pid_step(self.target, pos, self.loop_ms / 1000.0)

        ceiling = (self.speed_slow if abs(self.target - pos) < self.slow_zone_deg
                   else self.speed_max)
        out = int(u)                        # (int)u: truncates toward zero
        out = max(-ceiling, min(ceiling, out))
        self.hold_integral = int(u) != out

        if out != 0 and abs(out) < self.speed_floor:
            out = self.speed_floor if out > 0 else -self.speed_floor

        self._drive(out, now)

        if out == 0 and abs(self.target - pos) <= self.deadband_deg:
            self._motor_off()
            self.state = "IDLE"
            self.landed_ms = now
        return self.duty


def deg_to_count(deg: float, deg_per_count: float) -> int:
    """Nearest encoder count, rounding half away from zero like degToCounts()."""
    c = deg / deg_per_count
    return int(c + (0.5 if c >= 0 else -0.5))

