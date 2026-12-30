"""Runtime loader for the shared repo-root safety_contract.json."""
from __future__ import annotations

import json
import math
from pathlib import Path

_CONTRACT_PATH = Path(__file__).resolve().parent.parent / "safety_contract.json"


def _load(path: Path = _CONTRACT_PATH) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1:
        raise ValueError(f"Unsupported safety_contract schema_version: {data.get('schema_version')!r}")
    return data


_DATA = _load()
_ACTUATOR = _DATA["actuator"]
_CURRENT = _ACTUATOR["current_limit"]
_POWER = _ACTUATOR["manual_power"]

ACTUATOR_CURRENT_TARGET_RAW: int = int(_CURRENT["target_raw"])
ACTUATOR_CURRENT_MIN_ACCEPTED_RAW: int = int(_CURRENT["min_accepted_raw"])
ACTUATOR_CURRENT_RAW_SCALE: int = int(_CURRENT["raw_scale"])
ACTUATOR_CURRENT_MIN_A_STR: str = f"{ACTUATOR_CURRENT_MIN_ACCEPTED_RAW / ACTUATOR_CURRENT_RAW_SCALE:.2f}"
ACTUATOR_CURRENT_TARGET_A_STR: str = f"{ACTUATOR_CURRENT_TARGET_RAW / ACTUATOR_CURRENT_RAW_SCALE:.2f}"
ACTUATOR_CURRENT_RANGE_STR: str = f"{ACTUATOR_CURRENT_MIN_A_STR}–{ACTUATOR_CURRENT_TARGET_A_STR} A"

ACTUATOR_MANUAL_POWER_DEFAULT: int = int(_POWER["default"])
ACTUATOR_MANUAL_POWER_MAX: int = int(_POWER["max"])
ACTUATOR_MANUAL_POWER_SCALE: int = int(_POWER["raw_scale"])
ACTUATOR_MANUAL_POWER_DEFAULT_PCT_STR: str = f"{ACTUATOR_MANUAL_POWER_DEFAULT * 100.0 / ACTUATOR_MANUAL_POWER_SCALE:.1f}%"
ACTUATOR_MANUAL_POWER_MAX_PCT_STR: str = f"{ACTUATOR_MANUAL_POWER_MAX * 100.0 / ACTUATOR_MANUAL_POWER_SCALE:.1f}%"

ROBOCLAW_WARNING_MASK: int = int(_ACTUATOR["roboclaw_warning_mask"], 0)

WHEEL_TUNING_PARAMS: dict[str, tuple[float, float]] = {
    entry["name"]: (float(entry["min"]), float(entry["max"]))
    for entry in _DATA["wheel_tuning"]["params"]
}


def _validate() -> None:
    """Mirror the invariants enforced by generate_safety_contract.py."""
    if not (0 < ACTUATOR_CURRENT_MIN_ACCEPTED_RAW <= ACTUATOR_CURRENT_TARGET_RAW
            and ACTUATOR_CURRENT_RAW_SCALE > 0):
        raise ValueError("Invalid actuator current_limit values in safety_contract.json")
    if not (1 <= ACTUATOR_MANUAL_POWER_DEFAULT <= ACTUATOR_MANUAL_POWER_MAX <= ACTUATOR_MANUAL_POWER_SCALE):
        raise ValueError("Invalid actuator manual_power values in safety_contract.json")
    if not 0 <= ROBOCLAW_WARNING_MASK <= 0xFFFFFFFF:
        raise ValueError("roboclaw_warning_mask out of uint32 range in safety_contract.json")
    entries = _DATA["wheel_tuning"]["params"]
    if not entries:
        raise ValueError("wheel_tuning.params must not be empty")
    seen: set[str] = set()
    for entry in entries:
        name = entry["name"]
        if not isinstance(name, str) or not name or name in seen:
            raise ValueError(f"Invalid or duplicate wheel_tuning param name: {name!r}")
        seen.add(name)
        lo, hi = float(entry["min"]), float(entry["max"])
        if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
            raise ValueError(f"wheel_tuning param {name!r} has invalid bounds: {lo}, {hi}")


_validate()
