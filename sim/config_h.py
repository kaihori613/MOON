"""
config_h.py
-----------
Reads the numeric constants out of controller_final/Config.h, so the
simulation runs on the same numbers the firmware was built with. Change a
gain or a deadband in Config.h and the next simulation picks it up; there is
no second copy here to forget.

Only `const <type> NAME = <expr>;` lines are read. Constants inside an #if for
a driver or feature that is switched off are read too, which is harmless:
nothing in the simulation asks for them.
"""

from __future__ import annotations

import re
from pathlib import Path

CONFIG_H = Path(__file__).resolve().parent.parent / "controller_final" / "Config.h"

_CONST = re.compile(
    r"^\s*const\s+(?:unsigned\s+long|float|double|int|u?int\d+_t)\s+"
    r"(\w+)\s*=\s*([^;]+);", re.M)
_COMMENT = re.compile(r"//[^\n]*")
_FLOAT_SUFFIX = re.compile(r"(\d+\.\d*|\.\d+)f\b")
_INT_SUFFIX = re.compile(r"\b(0x[0-9A-Fa-f]+|\d+)(?:UL|ul|U|u|L|l)\b")
_CAST = re.compile(r"\(\s*(?:float|double|int|long|u?int\d+_t)\s*\)")

# What the simulation reads. Listed so a rename in Config.h fails loudly here
# instead of the simulation quietly running on something else.
REQUIRED = (
    "LOOP_MS", "KP_DEFAULT", "KI_DEFAULT", "KD_DEFAULT", "KFF_DEFAULT",
    "I_MAX", "DEADBAND_DEG", "SLOW_ZONE_DEG", "SPEED_MAX", "SPEED_SLOW",
    "SPEED_FLOOR", "REVERSE_DEAD_MS", "STALL_WINDOW_MS", "STALL_MIN_COUNTS",
    "MAX_RUN_MS", "DEG_PER_COUNT", "TRAVEL_HALF_DEG", "TARGET_LIMIT_DEG",
)


class ConfigHError(RuntimeError):
    pass


def _to_python(expr: str) -> str:
    expr = _CAST.sub("", expr)
    expr = _FLOAT_SUFFIX.sub(r"\1", expr)
    expr = _INT_SUFFIX.sub(r"\1", expr)
    return expr.strip()


def parse(text: str) -> dict:
    """Every constant whose value can be worked out, by name."""
    text = _COMMENT.sub("", text)
    values = {}
    for name, expr in _CONST.findall(text):
        try:
            # Expressions only ever refer to constants defined above them.
            value = eval(_to_python(expr), {"__builtins__": {}}, dict(values))
        except Exception:
            continue
        if isinstance(value, (int, float)):
            values[name] = value
    return values


def load(path: Path = CONFIG_H) -> dict:
    values = parse(Path(path).read_text(encoding="utf-8"))
    missing = [k for k in REQUIRED if k not in values]
    if missing:
        raise ConfigHError(f"{path} does not define {', '.join(missing)}")
    return values
