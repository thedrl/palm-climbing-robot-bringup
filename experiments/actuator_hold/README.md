# Actuator Hold development

Status: bench control-policy prototype, 2026-12-14. **Not connected to motor output, compiled into the installed firmware, or exposed in the GUI.** No hardware trial has been performed. This work does not establish a safe operating current or prove that the actuator retains grip when unpowered.

## Intended behavior

After manual gripping, an explicitly started inward-effort Hold would adjust PWM using measured motor current. It would never automatically reverse. Motor current is a torque proxy, not a measured pipe-clamping force; screw friction and linkage geometry affect the relationship. Holding a fixed encoder position is a different mode and cannot compensate for all contact settling.

The prototype requires an explicit closing direction, current target, lower-than-or-equal-to-hardware current trip, bus-voltage window, PWM bound, travel bound, duration, and host lease. It assumes none of these mechanical or thermal settings. Its eight-second maximum trial duration is a software development bound based on the existing manual-motion window, **not a claim that any chosen current is safe for eight seconds**. Sustained Hold requires motor thermal/duty information and physical validation.

The existing 60/127 manual ceiling and 8 A hardware ceiling are not continuous Hold settings. Hold remains off at startup and after Stop, timeout, or fault; a late keepalive cannot start it again. The policy produces requested output only. Production integration must independently ensure that zero-output commands reach the controller and report whether they were acknowledged.

## Mechanical evidence needed

Follow [the mechanical verification protocol](mechanical-verification.md). The user identified 1:1 external gears, an 8 mm goBILDA screw and 1109 goRAIL. The screw family has four starts, 2 mm pitch and 8 mm lead, which supports the existing `ACTUATOR_M_PER_REV = 0.008`. Confirm the installed nut/bearing/hub arrangement, closing direction, counts per measured travel, axial play and permitted current/duration before a powered Hold trial. No passive holding-load rating has been established.

Use both shaft/encoder movement and independent physical displacement measurements. An output load rotating the screw demonstrates back-driving. Grip loss with a stationary screw instead points toward contact slip, compliance, creep, or a downstream mechanical connection. Normal zero-PWM Stop may apply electrical braking, so it is not equivalent to open-circuit motor terminals.

## Integration work still required

- Add a bounded, nonblocking firmware runtime with exclusive RoboClaw UART ownership and fresh, validated measurements. Keep current and voltage ceilings, warning stops, travel limits and explicit zero-output confirmation.
- Keep the host lease separate from telemetry or other controller traffic. RoboClaw serial reads may feed its watchdog; they must not prolong Hold after the host stops renewing ownership.
- Change command-scoped guards deliberately: the existing scope resets preparation for every wheel or actuator command and clears manual telemetry on return. Preserve preparation only for compatible commands; cancel Hold before reconfiguration, resets, other actuator movement, or channel changes.
- Define wheel-control behavior. Today releasing a gamepad wheel control sends global Stop, which also stops actuators. Explicit global Stop, disconnect, controller input failure and GUI close must continue to cancel Hold.
- Add explicit per-unit GUI start/stop, settings, active/fault state, measured current and applied output. Handle partial multi-unit starts by stopping every participating unit. No automatic resume after reconnect or errors.
- Verify the complete firmware/GUI path with fake time and hardware adapters, then perform a supported, bounded bench trial before permitting climbing use.

The policy tests exercise synthetic samples and timing. They cannot verify RoboClaw communication timing, actual current-loop stability, the encoder-to-grip relationship, mechanical retention, or motor heating.

## Run the host tests

From the repository root:

```sh
c++ -std=c++11 -Wall -Wextra -Werror -pedantic -fsanitize=undefined \
  experiments/actuator_hold/test_actuator_hold_policy.cpp \
  -o /tmp/test_actuator_hold_policy
/tmp/test_actuator_hold_policy
```

The numbers in test fixtures are deliberately synthetic and are not deployment presets. The policy also checks the unused channel for zero PWM and bounded current. Unit 3 has a previously observed unused-M2 current offset; this conservative prototype can refuse that unit until its baseline is understood. No offset compensation is silently applied.
