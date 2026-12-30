# Actuator Hold: mechanical verification protocol

Updated 2026-12-14. Planning document only; no hardware test has been performed under this protocol. The user has identified the motor-to-screw gearing, screw family, and rail. Inward-effort Hold is the working software design; actual back-driving, grip retention, closing direction, and permitted powered-hold settings remain unverified.

## What is known

The previously reported 5203 Series Yellow Jacket, 1,620 RPM at 12 V matches **goBILDA 5203-2402-0003**:

| Item | Manufacturer specification |
| --- | --- |
| Motor | RS-555 brushed DC; 12 V nominal |
| Gearbox | Steel planetary; nominal 3.7:1, exact ratio 1 + 46/17 |
| Gearbox output | 1,620 RPM no load at 12 V; 8 mm REX shaft |
| Current at 12 V | 0.25 A no load; 9.2 A stall |
| Stall torque at gearbox output | 5.4 kg·cm at 12 V |
| Encoder | Relative quadrature, magnetic Hall sensing; 3.3–5 V supply |
| Encoder resolution | 28 pulses/revolution at encoder shaft; 103.8 at gearbox output |

Sources: [goBILDA product](https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-3-7-1-ratio-1620-rpm-3-3-5v-encoder/) and [specification sheet](https://www.gobilda.com/content/spec_sheets/5203-2402-0003_spec_sheet.pdf).

The encoder measures motor rotation upstream of the gearbox and final mechanism. Verify the installed motor label and actual wiring/counting convention before converting RoboClaw counts to travel. The software's existing power ceiling 60 and current ceiling 8 A are limits, **not verified continuous holding ratings**. The manufacturer's stall figures do not authorize sustained stall operation.

## Identified mechanism and remaining checks

On 2026-12-14 the user described the motor driving a gear pair at **1:1**, turning an **8 mm goBILDA lead screw** attached to a **1109 goRAIL**. This describes the external gear ratio; it does not remove the motor's internal planetary reduction. The exact screw length and installed nut, bearing, and hub part numbers have not been checked.

The [goBILDA 8 mm screw family](https://www.gobilda.com/8mm-lead-screws) has **2 mm pitch, four starts, and 8 mm lead**. Thus one screw revolution gives 8 mm of ideal nut/rail travel; with the reported 1:1 gears, one geared-motor output revolution does the same, in the opposite rotational direction at the mating gear. The existing `ACTUATOR_M_PER_REV = 0.008` now agrees with the identified mechanism. Actual encoder counts per measured travel, direction, and backlash still require a bench check; do not silently treat nominal encoder pulses as verified RoboClaw counts.

The [goBILDA 3212-0001-0001 actuator kit](https://www.gobilda.com/linear-actuator-kit-1120-series-203mm-stroke-8mm-lead/) uses this architecture: a moving 1109 rail and equal 60-tooth gears. This is a matching reference design, not confirmation that every installed part or stroke matches that kit. Its advertised thrust uses a different 5.2:1 motor, so that thrust figure is not a measured or guaranteed rating for this robot's 3.7:1 motor.

**Treat back-driving as possible; passive locking has not been established.** The relatively high lead creates a substantially steeper thread helix than a single-start 2 mm lead screw. Whether an output load rotates the assembled screw depends on thread friction, lubrication, bearing drag, motor/gear resistance, and load. Neither the reviewed screw listing nor kit assembly instructions provide a passive holding-load rating. This is not proof that this particular assembly will back-drive at its operating load. [Roton: screw backdriving and lead angle](https://www.roton.com/screw-university/screw-actions/screw-backdriving-efficiency/).

The [manufacturer assembly instructions, steps 2–6](https://www.gobilda.com/content/user_manuals/3212-0001-0001_REV4_AI.min.pdf) show a nut secured to the rail, thrust bearings on either side of the pillow block, and a collar/hub retaining the screw axially. With the assembly unloaded and output disabled, check the following before attributing grip loss to back-driving:

- Screw axial play at the bearing/collar stack; observe whether the screw translates without rotating when load direction changes.
- Gear/hub movement relative to the screw or motor shaft, and loose nut-to-rail fasteners.
- Smooth rail guidance without lateral binding, and visible frame or contact-pad deflection.
- Correct thrust-bearing stack and secured retaining components compared with the actual installed assembly's instructions. Do not substitute extra clamp preload for a missing or incorrectly assembled bearing.

Turning the input gear by hand remains input-side driving, not evidence of back-driving. The wheel drive's reported worm gearbox is a separate mechanism.

## Set up one supported actuator

1. Independently support and restrain the robot/fixture so loss of actuator grip cannot drop or move it. Keep people clear of pinch points. Test one identified actuator away from either travel limit; wheels remain disabled.
2. Before applying a test load, enter a load limit justified by the weakest verified component/fixture rating. Define a displacement abort boundary inside the available clearance and an observation duration. If those bounds cannot be established, perform only unloaded identification; do not invent a load rating.
3. Use a controlled axial load with a load cell or force gauge. Record its direction and application point. Provide mechanical travel restraint that catches loss of position without relying on software or the test actuator.
4. Measure actuator extension relative to its own housing with a dial indicator or fixed scale/video. Measure pad-to-pipe or frame displacement separately. Add visible witness marks to accessible screw/gear/coupling members and their stationary references without removing guards or placing hands near moving parts.
5. Log timestamp, encoder counts, physical extension, pad/frame displacement, applied force, commanded output, reported PWM/current, limit states, bus voltage, and faults. Record ambient/motor temperature for later powered comparisons. Establish stationary measurement noise before loading.

## Motor-disabled baseline

- Document exactly how output is disabled. Configure any required isolation with power off and the fixture secured; never disconnect a motor lead while it is energized. Preserve encoder/logic power only through a verified supported arrangement.
- A normal Stop or zero PWM may leave electrical braking active. It is not proof of open-circuit motor terminals or mechanical self-locking. If practical, record **normal Stop** and **verified motor-output-disabled/open-circuit** as separate conditions. Do not reconfigure wiring under load.
- Apply the predefined axial load slowly; do not turn the input gear. Start simultaneous video/measurements and record immediate movement and movement over the predefined dwell. Stop and unload at the first abort boundary, unexpected coupling movement, fixture movement, or loss of reliable measurement.
- Remove the load and record recovery. Repeat only after identifying any permanent movement. A passing test covers the tested load, direction, duration, and condition; it is not a universal holding guarantee.

| Observation | Interpretation to investigate |
| --- | --- |
| Extension changes and screw/motor witness marks rotate consistently | Back-driving through the drive train |
| Extension changes but upstream encoder does not; coupling marks shift | Downstream slip, backlash, or a disconnected feedback relationship |
| Screw translates axially without rotating | Bearing/collar end play or movement of a retaining component |
| Initial deflection largely returns after unloading | Elastic compliance or backlash take-up |
| Pad/frame moves or force decays while extension and shaft remain steady | Pad creep, contact settling/slip, or structural relaxation |
| No measurable change | No detected drift within this test's resolution and bounds |

## Compare Hold modes only after their bounds are established

Use the same actuator, geometry, initial extension/preload, axial load, displacement limits, and measurement method. Record mode and all controller limits. Reset to the same baseline between trials. Compare displacement drift, force decay, corrective travel, current, temperature, and any oscillation/fault; do not compare only encoder stability.

| Mode | What it can demonstrate | Limitation |
| --- | --- | --- |
| Motor disabled | Passive retention and mechanical drift | Electrical braking state must be identified |
| Position Hold | Whether bounded corrections retain the captured encoder position | Cannot ensure contact force or detect all downstream deformation/slip |
| Effort Hold | Response to a defined bounded motor effort | Fixed PWM is not fixed torque; controlled current is only a torque proxy and not measured contact force |

Before any powered trial, explicitly establish the permitted voltage, current, duration, temperature cutoff, corrective travel, and loss-of-feedback behavior from motor/controller/mechanism ratings and validated tests. Do not reuse 8 A as a continuous Hold setpoint or guess a safe stall duration. Keep physical limits, Stop, communication timeout, and fault handling active. If a continuous holding rating is unavailable, defer sustained powered dwell until it is established; the motor-disabled mechanical baseline can still be completed within its defined load bounds.

A position trial captures the current encoder position without an initial tightening step. An effort trial requires an explicitly chosen effort direction and bound; maintaining a chosen contact force requires measured force feedback or a clearly identified approximate strategy. Stop either trial for growing oscillation, excessive corrective travel, unexpected force increase, temperature/current boundary, sensor loss, or operator Stop. Do not assume release of Hold is mechanically safe: retain independent support throughout.

## Record before deciding

Actuator/unit: ____  Actual part numbers: ____  Screw lead verified by: ____

Load/direction: ____  Initial preload: ____  Displacement abort boundary: ____

Dwell/temperature/current bounds and their sources: ____  Output-disable method: ____

Measurement resolution: ____  Mode/settings: ____  Observed drift/force decay: ____

Decision: passive retention sufficient / position correction needed / force retention needed / unresolved mechanism or sensing issue.
