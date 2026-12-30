"""Shared fragmented USB telemetry reassembly store. Never opens ports or sends commands."""
from __future__ import annotations

import threading
import time
from typing import Any, Callable

STALE_SECONDS = 0.6
UNIT_COUNT = 4
MAX_PARTS = 11
MAX_FRAGMENT_LEN = 24
MAX_AGE_MS = 200
MAX_UINT32 = 0xFFFFFFFF


class FragmentedTelemetryStore:
    """Thread-safe latest-sample store with fragmented ``<PREFIX>_PART,1`` reassembly."""

    def __init__(
        self,
        *,
        part_prefix: str,
        parse_sample: Callable[[str, int, float], Any],
        display_row: Callable[[Any, bool, float], tuple],
        raw_prefix: str | None = None,
        on_publish: Callable[[Any, float], Any] | None = None,
        stale_seconds: float = STALE_SECONDS,
        clock: Callable[[], float] = time.monotonic,
    ):
        self._part_prefix = part_prefix
        self._part_marker = f"{part_prefix},"
        self._raw_marker = f"{raw_prefix}," if raw_prefix is not None else None
        self._parse_sample = parse_sample
        self._display_row = display_row
        self._on_publish = on_publish
        self._stale_seconds = stale_seconds
        self._clock = clock
        self._lock = threading.Lock()
        self._samples: dict[int, Any] = {}
        self._parts: dict[int, dict[str, Any]] = {}

    def clear(self) -> None:
        with self._lock:
            self._samples.clear()
            self._parts.clear()

    def sample(self, unit: int) -> Any:
        with self._lock:
            return self._samples.get(unit)

    def feed(self, unit: int, text: str) -> bool:
        if self._part_marker in text:
            self._feed_part(unit, text, self._clock())
            return True  # Even malformed telemetry must not flood the command console.
        if self._raw_marker is not None and self._raw_marker in text:
            sample = self._parse_sample(text, unit, self._clock())
            if sample is not None:
                with self._lock:
                    self._parts.pop(unit, None)
                    self._samples[unit] = sample
            return True
        return False

    def _feed_part(self, unit: int, text: str, now: float) -> None:
        # Every USB piece is a complete short line. Console replies can occur
        # between pieces; publish only a complete, contiguous snapshot.
        marker_pos = text.find(self._part_marker)
        parts = text[marker_pos:].strip().split(",", 7)
        try:
            if len(parts) != 8 or parts[:2] != [self._part_prefix, "1"]:
                return
            board, seq, index, total, age_ms = map(int, parts[2:7])
            fragment = parts[7]
            if (
                board != unit
                or not 0 <= board < UNIT_COUNT
                or not 0 <= seq <= MAX_UINT32
                or not 1 <= total <= MAX_PARTS
                or not 0 <= index < total
                or not 0 <= age_ms < MAX_AGE_MS
                or not 1 <= len(fragment) <= MAX_FRAGMENT_LEN
                or (index < total - 1 and len(fragment) != MAX_FRAGMENT_LEN)
            ):
                return
        except (ValueError, OverflowError):
            return

        with self._lock:
            if index == 0:
                self._parts[unit] = {
                    "seq": seq,
                    "total": total,
                    "fragments": [],
                    "first_received": now,
                    "age_ms": 0,
                }
            pending = self._parts.get(unit)
            if pending is None:
                return
            if (
                pending["seq"] != seq
                or pending["total"] != total
                or len(pending["fragments"]) != index
                or now - pending["first_received"] > self._stale_seconds
                or age_ms < pending["age_ms"]
            ):
                self._parts.pop(unit, None)
                return
            pending["fragments"].append(fragment)
            pending["age_ms"] = age_ms
            if index != total - 1:
                return
            self._parts.pop(unit, None)
            # Include time spent waiting/transmitting on the ESP in data age.
            sample = self._parse_sample(
                "".join(pending["fragments"]), unit, now - age_ms / 1000
            )
            if sample is not None and sample.sequence == seq:
                if self._on_publish is not None:
                    sample = self._on_publish(sample, pending["first_received"])
                self._samples[unit] = sample

    def rows(self, connected: set[int], now: float | None = None) -> dict[int, tuple]:
        now = self._clock() if now is None else now
        with self._lock:
            samples = dict(self._samples)
        return {
            unit: self._display_row(samples.get(unit), unit in connected, now)
            for unit in range(UNIT_COUNT)
        }
