"""Read-only actuator observations. This module never opens ports or sends commands.

Speeds use firmware encoder sample times, not fragmented USB arrival times.
Contact candidates are hints, enabled only by explicit per-unit configuration.
"""
from dataclasses import dataclass
import math
import threading
import time
import safety_contract

_U32 = 0xFFFFFFFF
_HALF = 0x80000000
_WARNING_BITS = safety_contract.ROBOCLAW_WARNING_MASK


@dataclass(frozen=True)
class Config:
    current_threshold_A: float | None = None
    inward_direction: int | None = None
    contact_encoder_min: int | None = None
    contact_encoder_max: int | None = None
    still_ms: int = 500
    min_progress_ticks: int = 2
    max_speed_ticks_s: float = 10000.0
    max_gap_ms: int = 1200
    fresh_ms: int = 600

    def __post_init__(self):
        if self.current_threshold_A is not None and (
                not math.isfinite(self.current_threshold_A) or self.current_threshold_A <= 0):
            raise ValueError('Current threshold must be finite and positive')
        if self.inward_direction not in (None, -1, 1):
            raise ValueError('Inward direction must be -1 or 1')
        for value in (self.contact_encoder_min, self.contact_encoder_max):
            if value is not None and (isinstance(value, bool) or not isinstance(value, int)
                                      or not -0x80000000 <= value <= 0x7FFFFFFF):
                raise ValueError('Contact bounds must be signed 32-bit encoder counts')
        if self.contact_encoder_min is not None and self.contact_encoder_max is not None:
            if self.contact_encoder_min > self.contact_encoder_max:
                raise ValueError('Contact minimum exceeds maximum')
        if any(isinstance(v, bool) or not isinstance(v, int) or v <= 0
               for v in (self.still_ms, self.min_progress_ticks, self.max_gap_ms, self.fresh_ms)):
            raise ValueError('Timing and progress bounds must be positive integers')
        if not math.isfinite(self.max_speed_ticks_s) or self.max_speed_ticks_s <= 0:
            raise ValueError('Encoder discontinuity speed must be finite and positive')

    @property
    def contact_enabled(self):
        return all(v is not None for v in (self.current_threshold_A, self.inward_direction,
                                           self.contact_encoder_min, self.contact_encoder_max))


@dataclass
class _Track:
    sequence: int | None = None
    raw_source: int | None = None
    source_ms: int | None = None
    channel: int | None = None
    received: float = 0.0
    baseline: int | None = None
    encoder_ticks: int | None = None
    encoder_ms: int | None = None
    movement_sign: int = 0
    progress: int = 0
    last_motion_ms: int | None = None
    command_direction: int = 0
    high_current_since_ms: int | None = None
    last_current_ms: int | None = None
    inward_eligible: bool = False
    row: dict | None = None

    def clear_motion(self):
        self.movement_sign = self.progress = self.command_direction = 0
        self.last_motion_ms = None
        self.high_current_since_ms = self.last_current_ms = None
        self.inward_eligible = False

    def clear_encoder(self):
        self.baseline = self.encoder_ticks = self.encoder_ms = None
        self.clear_motion()


def _forward(new, old):
    return 0 < ((new - old) & _U32) < _HALF


class Monitor:
    def __init__(self, configs=None, clock=None):
        self._lock = threading.RLock()
        self._tracks = {}
        self._generations = {unit: 0 for unit in range(4)}
        self._contact_invalidated = {}
        self._configs = dict(configs or {})
        self._clock = clock or time.monotonic
        for unit, config in self._configs.items():
            self._check_unit(unit)
            if not isinstance(config, Config):
                raise TypeError('Expected Config')

    @staticmethod
    def _check_unit(unit):
        if isinstance(unit, bool) or unit not in range(4):
            raise ValueError('Unit must be 0..3')

    def reset(self, unit=None):
        """Clear observation/baseline history; does not reset a hardware encoder."""
        with self._lock:
            if unit is None:
                self._tracks.clear()
                for key in self._generations:
                    self._generations[key] += 1
            else:
                self._check_unit(unit)
                self._tracks.pop(unit, None)
                self._generations[unit] += 1

    def configure(self, unit, config):
        self._check_unit(unit)
        if not isinstance(config, Config):
            raise TypeError('Expected Config')
        with self._lock:
            self._configs[unit] = config
            self._contact_invalidated.pop(unit, None)
            self.reset(unit)

    def observe(self, sample):
        """Return one JSON-friendly row per accepted sequence, or None for a replay.

        Reconnects must call reset(unit). A backward firmware clock with a new
        startup sequence (0..5) is also recognized as a reboot. Other backwards
        frames are rejected. Plausible small encoder resets cannot be inferred
        from counts alone: explicitly reset after any known hardware zeroing.
        """
        self._check_unit(sample.unit)
        with self._lock:
            return self._observe(sample)

    def _observe(self, sample):
        cfg = self._configs.get(sample.unit, Config())
        track = self._tracks.setdefault(sample.unit, _Track())
        raw_source = getattr(sample, 'uptime_ms', None)
        reset_reason = None
        if track.sequence is not None:
            clock_back = (raw_source is not None and track.raw_source is not None
                          and ((raw_source - track.raw_source) & _U32) >= _HALF)
            reboot = (clock_back and sample.sequence <= 5 and sample.sequence < track.sequence)
            if reboot:
                track = self._tracks[sample.unit] = _Track()
                reset_reason = 'firmware_reboot'
            elif not _forward(sample.sequence, track.sequence):
                return None
            elif clock_back:
                return None
        if raw_source is None:
            source_ms = None
        elif track.raw_source is None:
            source_ms = raw_source
        else:
            step = (raw_source - track.raw_source) & _U32
            source_ms = track.source_ms + step
            if step > cfg.fresh_ms:
                track.clear_motion()
            if step > cfg.max_gap_ms:
                track.clear_encoder()
                reset_reason = 'source_gap'
        if track.channel is not None and sample.channel != track.channel:
            track.clear_encoder()
            reset_reason = 'channel_changed'
        if reset_reason:
            self._generations[sample.unit] += 1
            if reset_reason in ('firmware_reboot', 'channel_changed'):
                self._contact_invalidated[sample.unit] = reset_reason
        track.sequence, track.raw_source, track.source_ms = sample.sequence, raw_source, source_ms
        track.channel, track.received = sample.channel, sample.received
        elapsed_ms = max(0.0, (self._clock() - sample.received) * 1000)
        def fresh(age):
            return age is not None and age >= 0 and age + elapsed_ms <= cfg.fresh_ms
        current_raw = sample.values[1 if sample.channel == 1 else 2]
        current_fresh, status_fresh = fresh(sample.ages[1]), fresh(sample.ages[4])
        encoder_age = getattr(sample, 'encoder_age_ms', None)
        encoder_status = getattr(sample, 'encoder_status', None)
        encoder_fresh = fresh(encoder_age)
        encoder_valid = encoder_status in (0, 2) and encoder_fresh
        row = dict(unit=sample.unit, generation=self._generations[sample.unit], sequence=sample.sequence, version=getattr(sample, 'version', 1),
                   channel=sample.channel, source_ms=source_ms, source_uptime_ms=raw_source,
                   source_encoder_ms=(source_ms - encoder_age
                                      if source_ms is not None and encoder_age is not None and encoder_age >= 0
                                      else None), received=sample.received,
                   encoder_ticks=sample.encoder_ticks if encoder_valid else None,
                   encoder_status=encoder_status, encoder_age_ms=encoder_age,
                   delta_ticks=None, speed_ticks_s=None, from_start_ticks=None,
                   current_A=current_raw / 100.0 if current_fresh else None,
                   current_age_ms=sample.ages[1], current_fresh=current_fresh,
                   current_source_ms=(source_ms - sample.ages[1] if source_ms is not None and sample.ages[1] >= 0 else None),
                   encoder_fresh=encoder_valid, status=sample.values[6], status_fresh=status_fresh,
                   status_age_ms=sample.ages[4],
                   command=sample.values[7], limit_bits=getattr(sample, 'limit_bits', None),
                   firmware_state=sample.state,
                   contact_enabled=cfg.contact_enabled and sample.unit not in self._contact_invalidated,
                   contact_disabled_reason=self._contact_invalidated.get(sample.unit),
                   state='IDLE', reason='idle', reset_reason=reset_reason)
        problem = None
        if sample.state in (4, 5):
            problem = ('FAULT', 'telemetry_read_fault' if sample.state == 4 else 'stop_not_confirmed')
        elif status_fresh and sample.values[6] & ~_WARNING_BITS:
            problem = ('FAULT', 'controller_status_fault')
        elif elapsed_ms > cfg.fresh_ms or not current_fresh or not status_fresh:
            problem = ('STALE', 'telemetry_stale')
        elif sample.state not in (1, 2):
            problem = ('STALE', 'startup_or_paused')
        elif encoder_status not in (None, 0, 2, 255):
            problem = ('FAULT', 'encoder_status_invalid')
        elif source_ms is None or encoder_age is None or encoder_age < 0 or encoder_status == 255:
            problem = ('ENCODER_UNAVAILABLE', 'encoder_unavailable')
        elif not encoder_fresh:
            problem = ('STALE', 'encoder_stale')
        if problem:
            track.clear_motion()
            # Do not derive velocity across an unobservable or faulted interval.
            track.encoder_ticks = track.encoder_ms = None
            row['state'], row['reason'] = problem
            if problem[0] == 'STALE' or problem[1] in ('telemetry_read_fault', 'stop_not_confirmed'):
                self._hide_sensors(row)
            track.row = row
            return dict(row)
        ticks, encoder_ms = sample.encoder_ticks, row['source_encoder_ms']
        if track.encoder_ticks is not None:
            dt = encoder_ms - track.encoder_ms
            delta = ticks - track.encoder_ticks
            if dt < 0:
                # A newly received frame may contain an older encoder read.
                track.clear_motion()
                row.update(state='STALE', reason='encoder_sample_out_of_order')
                self._hide_sensors(row)
                track.row = row
                return dict(row)
            discontinuity = ((dt == 0 and delta != 0) or
                             (dt > 0 and abs(delta) * 1000 > cfg.max_speed_ticks_s * dt))
            if discontinuity or dt > cfg.max_gap_ms:
                track.clear_encoder()
                row['reset_reason'] = 'encoder_discontinuity' if discontinuity else 'encoder_gap'
                self._generations[sample.unit] += 1
                row['generation'] = self._generations[sample.unit]
                if discontinuity:
                    self._contact_invalidated[sample.unit] = 'encoder_discontinuity'
                    row.update(contact_enabled=False, contact_disabled_reason='encoder_discontinuity')
            elif dt > 0:
                row['delta_ticks'] = delta
                row['speed_ticks_s'] = delta * 1000.0 / dt
        if track.baseline is None:
            track.baseline = ticks
        row['from_start_ticks'] = ticks - track.baseline
        track.encoder_ticks, track.encoder_ms = ticks, encoder_ms
        command = row['command']
        direction = (command > 0) - (command < 0)
        delta = row['delta_ticks']
        if delta is not None and delta != 0:
            row.update(state='MOVING', reason='encoder_moving')
        elif command:
            row.update(state='COMMANDED_STILL', reason='awaiting_verified_movement' if delta is None else 'command_without_movement')
        if direction != track.command_direction:
            track.clear_motion()
            track.command_direction = direction
        eligible = (row['contact_enabled'] and sample.state == 2 and direction == cfg.inward_direction
                    and row['limit_bits'] == 0)
        if not eligible:
            track.clear_motion()
            track.command_direction = direction
        else:
            previous_inward = track.inward_eligible
            current_ms = row['current_source_ms']
            if track.last_current_ms is not None and current_ms < track.last_current_ms:
                track.clear_motion()
                row.update(state='STALE', reason='current_sample_out_of_order')
                self._hide_sensors(row)
                track.row = row
                return dict(row)
            high = abs(row['current_A']) >= cfg.current_threshold_A
            # Replayed cached current values never lengthen the high-current window.
            if track.last_current_ms != current_ms:
                if (track.last_current_ms is not None and
                        current_ms - track.last_current_ms > cfg.fresh_ms):
                    track.high_current_since_ms = None
                if not high:
                    track.high_current_since_ms = None
                elif track.high_current_since_ms is None:
                    track.high_current_since_ms = current_ms
                track.last_current_ms = current_ms
            elif not high:
                track.high_current_since_ms = None
            if previous_inward and delta is not None and delta != 0:
                sign = (delta > 0) - (delta < 0)
                if track.movement_sign and sign != track.movement_sign:
                    track.clear_motion()
                    track.command_direction = direction
                    # Reversal needs a new consistent movement segment before a hint.
                    row['reason'] = 'encoder_direction_changed'
                else:
                    track.movement_sign = sign
                    track.progress += abs(delta)
                    track.last_motion_ms = encoder_ms
            elif (delta == 0 and track.progress >= cfg.min_progress_ticks
                  and track.last_motion_ms is not None and track.high_current_since_ms is not None
                  and min(encoder_ms, current_ms) - max(track.last_motion_ms, track.high_current_since_ms) >= cfg.still_ms
                  and cfg.contact_encoder_min <= ticks <= cfg.contact_encoder_max):
                row.update(state='CONTACT_CANDIDATE', reason='inward_movement_then_still_with_sustained_current_in_window')
            track.inward_eligible = True
        if row['limit_bits']:
            row.update(state='AT_LIMIT', reason={1:'forward_limit', 2:'reverse_limit', 3:'both_limits'}[row['limit_bits']])
        track.row = row
        return dict(row)

    @staticmethod
    def _hide_sensors(row):
        row.update(current_A=None, encoder_ticks=None, delta_ticks=None, speed_ticks_s=None,
                   from_start_ticks=None, current_fresh=False, encoder_fresh=False, status_fresh=False)

    def snapshot(self, unit, connected=True, now=None):
        self._check_unit(unit)
        now = self._clock() if now is None else now
        with self._lock:
            track = self._tracks.get(unit)
            row = dict(track.row) if track and track.row else dict(
                unit=unit, generation=self._generations[unit], sequence=None, source_ms=None, source_encoder_ms=None,
                encoder_ticks=None, delta_ticks=None, speed_ticks_s=None, from_start_ticks=None,
                current_A=None, status=None, state='STALE', reason='waiting_for_telemetry')
            if not connected or (track and (now - track.received) * 1000 > self._configs.get(unit, Config()).fresh_ms):
                row.update(state='STALE', reason='disconnected' if not connected else 'telemetry_stale',
                           current_A=None, encoder_ticks=None, delta_ticks=None, speed_ticks_s=None,
                           from_start_ticks=None, current_fresh=False, encoder_fresh=False, status_fresh=False)
            elif track:
                cfg = self._configs.get(unit, Config())
                age = max(0, (now - track.received) * 1000)
                current_stale = row.get('current_age_ms', -1) < 0 or row.get('current_age_ms', 0) + age > cfg.fresh_ms
                encoder_age = row.get('encoder_age_ms')
                encoder_stale = encoder_age is not None and encoder_age >= 0 and encoder_age + age > cfg.fresh_ms
                status_stale = row.get('status_age_ms', -1) < 0 or row.get('status_age_ms', 0) + age > cfg.fresh_ms
                if current_stale or encoder_stale or status_stale:
                    row.update(state='STALE', reason='sensor_stale', delta_ticks=None, speed_ticks_s=None,
                               current_A=None, encoder_ticks=None, from_start_ticks=None,
                               current_fresh=False, encoder_fresh=False, status_fresh=False)
            row['connected'] = bool(connected)
            return row

    def rows(self, connected, now=None):
        return {unit: self.snapshot(unit, unit in connected, now) for unit in range(4)}
