"""Strict, read-only Actuator Hold snapshot store. Never opens ports or sends commands."""
from __future__ import annotations

from dataclasses import dataclass, replace
import time

import safety_contract
from telemetry_store import FragmentedTelemetryStore, STALE_SECONDS

STATES = {0: "Off", 1: "ACTIVE", 2: "FAULT"}
MODES = {1: "Pos", 2: "Cur"}
REASONS = {
    0: "none",
    1: "operator_stop",
    2: "invalid_config",
    3: "not_ready",
    4: "sensor_fault",
    5: "stale_sample",
    6: "current_trip",
    7: "controller_warning",
    8: "current_limit",
    9: "voltage",
    10: "conflicting_limits",
    11: "direction_limit",
    12: "travel_limit",
    13: "duration_expired",
}

HOLD_THERMAL_WARN_CA = 350
HOLD_THERMAL_WARN_MS = 30000


@dataclass(frozen=True)
class Sample:
    unit: int
    sequence: int
    state: int
    mode: int
    reason: int
    origin_ticks: int
    target_ticks: int
    slip_ticks: int
    target_cA: int
    applied_pwm: int
    hold_ms: int
    peak_cA: int
    enc_sign: int
    received: float
    started: float = 0.0


def parse_sample(text: str, unit: int, now: float) -> Sample | None:
    marker = text.find("HOLD_LIVE,")
    if marker < 0:
        return None
    fields = text[marker:].strip().split(",")
    if len(fields) != 15 or fields[0] != "HOLD_LIVE" or fields[1] != "1":
        return None
    try:
        vals = [int(x) for x in fields[2:]]
    except ValueError:
        return None
    (
        board,
        seq,
        state,
        mode,
        reason,
        origin_ticks,
        target_ticks,
        slip_ticks,
        target_cA,
        applied_pwm,
        hold_ms,
        peak_cA,
        enc_sign,
    ) = vals
    if board != unit or not 0 <= board < 4 or not 0 <= seq <= 0xFFFFFFFF:
        return None
    if state not in STATES or mode not in MODES or reason not in REASONS:
        return None
    if any(not -0x80000000 <= x <= 0x7FFFFFFF for x in (origin_ticks, target_ticks, slip_ticks)):
        return None
    if not 25 <= target_cA <= safety_contract.ACTUATOR_CURRENT_MIN_ACCEPTED_RAW:
        return None
    if not 0 <= applied_pwm <= safety_contract.ACTUATOR_MANUAL_POWER_MAX:
        return None
    if not 0 <= hold_ms <= 0xFFFFFFFF or not 0 <= peak_cA <= 32767:
        return None
    if enc_sign not in (-1, 1):
        return None
    return Sample(
        unit=board,
        sequence=seq,
        state=state,
        mode=mode,
        reason=reason,
        origin_ticks=origin_ticks,
        target_ticks=target_ticks,
        slip_ticks=slip_ticks,
        target_cA=target_cA,
        applied_pwm=applied_pwm,
        hold_ms=hold_ms,
        peak_cA=peak_cA,
        enc_sign=enc_sign,
        received=now,
    )


def display_row(sample: Sample | None, connected: bool, now: float) -> tuple[str, str, str, str, str, bool]:
    if not connected:
        return ("Disconnected", "—", "—", "—", "—", False)
    if sample is None:
        return ("Off", "—", "—", "—", "—", False)
    age = max(0.0, now - sample.received)
    if age > STALE_SECONDS:
        return ("Stale", "—", "—", "—", "—", False)

    secs = sample.hold_ms // 1000
    dur_txt = f"{secs // 60}:{secs % 60:02d}"
    peak_txt = f"{sample.peak_cA / 100:.2f} A" if sample.peak_cA > 0 else "—"
    if sample.state == 0:
        return ("Off", "0.0%", "—", "—", "0:00", False)
    if sample.state == 1:
        mode_txt = "Hold (Pos)" if sample.mode == 1 else f"Hold ({sample.target_cA / 100:.2f} A)"
        pwm_txt = f"{sample.applied_pwm * 100 / safety_contract.ACTUATOR_MANUAL_POWER_SCALE:.1f}%"
        slip_txt = f"{sample.slip_ticks:+d}"
        thermal_warn = sample.peak_cA >= HOLD_THERMAL_WARN_CA and sample.hold_ms >= HOLD_THERMAL_WARN_MS
        return (mode_txt, pwm_txt, peak_txt, slip_txt, dur_txt, thermal_warn)

    reason_txt = REASONS.get(sample.reason, f"err_{sample.reason}")
    return (f"FAULT: {reason_txt}", "0.0%", peak_txt, f"{sample.slip_ticks:+d}", dur_txt, False)


class TelemetryStore(FragmentedTelemetryStore):
    def __init__(self):
        super().__init__(
            part_prefix="HOLD_PART",
            raw_prefix="HOLD_LIVE",
            parse_sample=parse_sample,
            display_row=display_row,
            on_publish=lambda sample, started: replace(sample, started=started),
            stale_seconds=STALE_SECONDS,
            clock=lambda: time.monotonic(),
        )

    def active_units(self, connected: set[int], now: float | None = None) -> list[int]:
        now = self._clock() if now is None else now
        active: list[int] = []
        with self._lock:
            for unit in sorted(connected):
                s = self._samples.get(unit)
                if s is not None and (now - s.received) <= self._stale_seconds and s.state == 1:
                    active.append(unit)
        return active
