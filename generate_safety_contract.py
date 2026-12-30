#!/usr/bin/env python3
"""Generate firmware/climber_mcu/src/safety_contract.h from safety_contract.json.

Usage:
    python3 generate_safety_contract.py          # write only if changed
    python3 generate_safety_contract.py --check  # exit nonzero if out of date
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CONTRACT_PATH = ROOT / "safety_contract.json"
HEADER_PATH = ROOT / "firmware" / "climber_mcu" / "src" / "safety_contract.h"


def _fmt_float_literal(value: float) -> str:
    text = repr(float(value))
    if "." not in text and "e" not in text and "E" not in text:
        text += ".0"
    return f"{text}f"


def _parse_u32(value: str | int, label: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{label} must be an integer or hex string, not bool")
    if isinstance(value, str):
        parsed = int(value, 0)
    elif isinstance(value, int):
        parsed = value
    else:
        raise ValueError(f"{label} must be an integer or hex string")
    if not 0 <= parsed <= 0xFFFFFFFF:
        raise ValueError(f"{label} out of uint32 range: {parsed}")
    return parsed


def load_contract(path: Path = CONTRACT_PATH) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema_version") != 1:
        raise ValueError(f"Unsupported schema_version: {data.get('schema_version')!r}")
    return data


def render_header(data: dict) -> str:
    act = data["actuator"]
    cur = act["current_limit"]
    pwr = act["manual_power"]
    target_raw = int(cur["target_raw"])
    min_raw = int(cur["min_accepted_raw"])
    raw_scale = int(cur["raw_scale"])
    if not (0 < min_raw <= target_raw and raw_scale > 0):
        raise ValueError("Invalid actuator current_limit values in safety_contract.json")

    default_pwr = int(pwr["default"])
    max_pwr = int(pwr["max"])
    pwr_scale = int(pwr["raw_scale"])
    if not (1 <= default_pwr <= max_pwr <= pwr_scale):
        raise ValueError("Invalid actuator manual_power values in safety_contract.json")

    warning_mask = _parse_u32(act["roboclaw_warning_mask"], "roboclaw_warning_mask")

    params = data["wheel_tuning"]["params"]
    if not params:
        raise ValueError("wheel_tuning.params must not be empty")
    seen_names: set[str] = set()
    param_lines: list[str] = []
    for entry in params:
        name = entry["name"]
        if not isinstance(name, str) or not name or name in seen_names:
            raise ValueError(f"Invalid or duplicate wheel_tuning param name: {name!r}")
        seen_names.add(name)
        min_v = float(entry["min"])
        max_v = float(entry["max"])
        if not (math.isfinite(min_v) and math.isfinite(max_v) and min_v < max_v):
            raise ValueError(f"wheel_tuning param {name!r} has invalid bounds: {min_v}, {max_v}")
        param_lines.append(
            f'    {{"{name}", {_fmt_float_literal(min_v)}, {_fmt_float_literal(max_v)}}},'
        )

    min_a = f"{min_raw / raw_scale:.2f}"
    target_a = f"{target_raw / raw_scale:.2f}"
    max_pct = f"{max_pwr * 100.0 / pwr_scale:.1f}%"

    lines = [
        "#pragma once",
        "// AUTO-GENERATED from safety_contract.json by generate_safety_contract.py.",
        "// Do not edit by hand; edit safety_contract.json and regenerate.",
        "#include <stdint.h>",
        "",
        "namespace safety_contract {",
        "",
        f"constexpr uint32_t ACTUATOR_CURRENT_TARGET_RAW = {target_raw}U;",
        f"constexpr uint32_t ACTUATOR_CURRENT_MIN_ACCEPTED_RAW = {min_raw}U;",
        f"constexpr uint32_t ACTUATOR_CURRENT_RAW_SCALE = {raw_scale}U;",
        f'#define SAFETY_ACTUATOR_CURRENT_MIN_A_STR "{min_a}"',
        f'#define SAFETY_ACTUATOR_CURRENT_TARGET_A_STR "{target_a}"',
        f'#define SAFETY_ACTUATOR_CURRENT_RANGE_STR "{min_a}-{target_a} A"',
        "",
        f"constexpr int ACTUATOR_MANUAL_POWER_DEFAULT = {default_pwr};",
        f"constexpr int ACTUATOR_MANUAL_POWER_MAX = {max_pwr};",
        f"constexpr int ACTUATOR_MANUAL_POWER_SCALE = {pwr_scale};",
        f'#define SAFETY_ACTUATOR_MANUAL_POWER_MAX_STR "{max_pwr}"',
        f'#define SAFETY_ACTUATOR_MANUAL_POWER_RANGE_STR "1..{max_pwr}"',
        f'#define SAFETY_ACTUATOR_MANUAL_POWER_MAX_PCT_STR "{max_pct}"',
        "",
        f"constexpr uint32_t ROBOCLAW_WARNING_MASK = 0x{warning_mask:08X}U;",
        "",
        "struct WheelTuningBound {",
        "    const char* name;",
        "    float min_val;",
        "    float max_val;",
        "};",
        "",
        "constexpr WheelTuningBound WHEEL_TUNING_BOUNDS[] = {",
        *param_lines,
        "};",
        f"constexpr uint32_t WHEEL_TUNING_BOUND_COUNT = {len(param_lines)}U;",
        "",
        "}  // namespace safety_contract",
        "",
    ]
    return "\n".join(lines)


def sync_header(check_only: bool = False) -> bool:
    """Return True if header is up to date (or was written cleanly)."""
    expected = render_header(load_contract(CONTRACT_PATH))
    current = HEADER_PATH.read_text(encoding="utf-8") if HEADER_PATH.exists() else None
    if current == expected:
        return True
    if check_only:
        return False
    HEADER_PATH.parent.mkdir(parents=True, exist_ok=True)
    HEADER_PATH.write_text(expected, encoding="utf-8")
    return True


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--check",
        action="store_true",
        help="Verify safety_contract.h matches safety_contract.json without writing.",
    )
    args = parser.parse_args(argv)
    if args.check:
        if sync_header(check_only=True):
            return 0
        print(
            f"ERROR: {HEADER_PATH} is out of date with {CONTRACT_PATH}. "
            "Run: python3 generate_safety_contract.py",
            file=sys.stderr,
        )
        return 1
    sync_header(check_only=False)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
