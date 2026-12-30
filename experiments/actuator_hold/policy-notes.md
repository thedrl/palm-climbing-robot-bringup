# Isolated actuator Hold policy prototype

This C++11 policy has no hardware IO, firmware hooks, GUI hooks, or deployment steps. Test values are synthetic and are not operating recommendations. All configuration starts invalid; target current, trip current, direction, travel allowance, voltage range, timing, and PWM limits must be supplied explicitly.

`start` validates a fresh zero-PWM baseline and captures encoder position; its output is zero. Current magnitude is regulated approximately with bounded PWM steps on new samples. An increase also requires current sampled after the preceding output change. This is neither calibrated grip-force control nor a substitute for a fast hardware current limiter. Reaching the travel bound, current trip, lease deadline, or duration deadline faults at equality. A sample at the configured maximum age remains accepted; older/future samples fault.

All input readings have validity and capture timestamps in the policy's monotonic millisecond clock. Equal timestamps may be retained for asynchronous safety checks, but changed values with unchanged timestamps are rejected, and a current sample cannot drive a second regulation step. Time arithmetic supports uint32 rollover; the caller must not leave gaps of half the clock range or more. A fault stays latched until explicit `stop`; restarting then requires a separate `start`. Keepalives cannot start or revive a stopped/faulted/expired session. Tokens are unique only during one Policy object's lifetime: a future adapter must discard old connection traffic and supply a boot/connection identity across restarts.

The configured baseline-current acceptance bound cannot exceed 50 cA; it is not a continuous-current rating. The same explicit bound applies to the unused channel, which must also have zero PWM. Unit 3's known unused-M2 offset may cause intentional refusal until that offset is independently assessed. No automatic subtraction or compensation is performed.

Requested PWM is limited to 60/127 and the configured voltage/PWM combination cannot exceed the existing nominal 12 V average budget. The future adapter must still enforce the existing hardware supply limits, actual PWM/ACK checks, independent current/voltage protections, thermal/duration limits appropriate to the real mechanism, prompt Stop delivery, and a watchdog unaffected by telemetry traffic. It must apply outputs promptly and call `tick` independently of GUI rendering, including on invalid readings or link loss. The controller current-limit readback must remain 795..800 cA. No settings are written here.

Build and run:

```sh
g++ -std=c++11 -Wall -Wextra -Werror -pedantic -fsanitize=undefined,address -fno-omit-frame-pointer -g test_actuator_hold_policy.cpp -o test_actuator_hold_policy
ASAN_OPTIONS=detect_leaks=0 ./test_actuator_hold_policy
```

The final run passed 866 checked assertions. Leak detection is disabled because LeakSanitizer cannot run under this container's ptrace environment; AddressSanitizer and UndefinedBehaviorSanitizer remain enabled.
