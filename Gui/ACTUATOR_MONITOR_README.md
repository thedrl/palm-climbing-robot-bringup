# Actuator Monitor

Added 2026-12-14. This is observation and logging only. It does not start motors, change drive/current settings, reset hardware encoder counters, or enable Hold. Continue using the existing manual controls.

## Use

Open the **Actuator Monitor** tab after connecting the four units. Current, encoder count, displacement since the display reference, and encoder speed appear independently for u0–u3. The plots retain up to 60 seconds of current and displacement; their horizontal axis uses host observation time. Computed speed uses the encoder's firmware sample time, not USB arrival spacing.

**Record monitor samples** starts checked. Structured samples are saved automatically alongside existing raw diagnostics in the repository's `logs/` directory. The tab shows whether the logger is available. **Mark all positions / new trial** gives the next complete fresh sample from each arm a new display reference and tags subsequent records with a new trial number. It does not send a command to the robot.

The normal sample rate is approximately 5 Hz per arm, so these plots/logs do not capture every brief current spike. Diagnostics, homing, stopped telemetry, command traffic, and failed reads may create gaps. Missing readings are displayed as missing rather than zero.

Encoder travel remains in counts until the installed encoder/counting convention is checked against measured screw travel. The identified 8 mm/revolution screw does not by itself calibrate actual RoboClaw counts.

## Optional contact hints

Live monitoring and logging require no contact settings. Hints start disabled. To enable them for one arm, open **Contact hint settings** and supply a measured current threshold below 8 A, the inward command direction, and the absolute encoder-count window in which tree contact is plausible. These are display settings, not motor commands or controller limits.

A contact candidate requires fresh current, encoder and controller-status samples, clear limit switches, observed approach during the selected inward command, and overlapping periods of elevated current and no encoder movement lasting at least 0.5 seconds. Duplicate readings cannot build evidence. Movement in the interval when the command first changes is not credited as approach. A single current spike is insufficient.

The label means that the measurements are consistent with contact. A jam or encoder/mechanical problem can still produce similar observations. It does not certify clamping force, traction, or the ability to support the robot. There is no automatic transition to Hold.

Known encoder-reset/centering/channel-change commands invalidate display references and contact settings. Detected firmware restarts, encoder discontinuities and channel changes also invalidate contact windows. Small counter resets performed outside this GUI can be indistinguishable from real movement; mark/reconfigure after such changes.

## Data and compatibility

The updated ESP32 revision ends in `v20-actuator-monitor`. It sends `ACT_LIVE,2` inside the existing `ACT_PART,1` fragments. The original 20 fields keep their order; five fields are appended: firmware uptime in milliseconds, encoder age in milliseconds, selected-channel signed encoder count, encoder status byte, and limit bits (1 = forward, 2 = reverse).

Encoder commands 16/17 are read beside the motor-current query using bounded, CRC-checked packet reads. The existing current/PWM/voltage/status poll cycle is retained. Encoder status 0 or 2 is valid; invalid status or an unsuccessful read makes encoder age -1. Optional encoder failures do not explicitly command a stop or set the motor fault latch. They share a UART with existing control and safety traffic, so a broader communication failure can still trigger existing stop protections.

The new GUI also accepts old `ACT_LIVE,1` data and displays available amperage, with encoder monitoring unavailable. New encoder logging requires the updated firmware on each monitored board. A software build is not evidence of a completed flash or physical verification.

Structured JSONL events:

- `actuator_monitor`: one accepted snapshot with unit/channel, sample sequence, trial/generation, current, raw encoder count, delta, displacement, speed, source times/ages, controller status, command, limit bits and observation classification.
- `actuator_monitor_mark`, `actuator_monitor_config`, `actuator_monitor_recording`: display-reference, hint-setting and recording changes.
- `actuator_monitor_state`: transitions including stale/disconnected readings.
- `actuator_monitor_reference_invalidated`, `actuator_monitor_error`: reference changes and observation failures.

Every record also carries the session logger's UTC and monotonic timestamps. The logger's top-level `sequence` orders log entries; `sample_sequence` is the firmware snapshot sequence. The legacy `climber-v18-*.jsonl` filename prefix is retained for compatibility; each new session records revision `V20 Actuator Monitor`.

Recording uses the existing asynchronous bounded logger: up to 16 files of 8 MiB, with visible warnings for dropped records or disk errors. Copy a test's logs before long later sessions rotate them out. Pausing monitor sample recording leaves the existing raw diagnostic logging active.

## Verification

GUI tests use synthetic packets and fake units. The firmware telemetry test uses fake UART/GPIO and checks both encoder channels, CRC/status failures, current preservation, USB priority, limits, packet capacity and the absence of motor writes. A virtual-display GUI check opens no robot ports. Live encoder direction, counts-to-travel calibration and physical contact classification remain bench checks.
