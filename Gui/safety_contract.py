"""Runtime loader for the shared repo-root safety_contract.json."""
from __future__ import annotations

import json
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
ACTUATOR_MANUAL_POWER_MAX_PCT_STR: str = f"{ACTUATOR_MANUAL_POWER_MAX * 100.0 / ACTUATOR_MANUAL_POWER_SCALE:.1f}%"

ROBOCLAW_WARNING_MASK: int = int(_ACTUATOR["roboclaw_warning_mask"], 0)

WHEEL_TUNING_PARAMS: dict[str, tuple[float, float]] = {
    entry["name"]: (float(entry["min"]), float(entry["max"]))
    for entry in _DATA["wheel_tuning"]["params"]
}
