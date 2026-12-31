#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <deque>
#include <iostream>
#include <string>
#include <vector>

#include "actuator_hold_controller.h"
#include "actuator_safety.h"
#include "actuator_live_telemetry.h"
#include "roboclaw_packet.h"

// Minimal Arduino/runtime stubs to verify ActuatorCommandScope and non-USB-cancelling
// RoboClaw packet IO under USB disconnect.
static uint32_t fake_us = 0;
uint32_t micros() { return fake_us; }
uint32_t millis() { return fake_us / 1000; }
void delayMicroseconds(unsigned us) { fake_us += us; }
static const int PIN_ACT_LIMIT_OUT = 10, PIN_ACT_LIMIT_IN = 11, LOW = 0;
int digitalRead(int) { return 1; }

struct FakeUsb {
    bool connected = true;
    int pending = 0;
    int available() const { return pending; }
    operator bool() const { return connected; }
} Serial;

struct FakeUsbOut {
    bool writeIfRoom(const char*, int) { return true; }
} live_telemetry_io;

struct FakeUart {
    std::deque<uint8_t> rx;
    std::vector<std::vector<uint8_t>> writes;
    int availableForWrite() { return 128; }
    int available() { return int(rx.size()); }
    int read() {
        if (rx.empty()) return -1;
        int b = rx.front();
        rx.pop_front();
        return b;
    }
    size_t write(const uint8_t* p, size_t n) {
        writes.emplace_back(p, p + n);
        rx.push_back(0xFF);
        return n;
    }
} RoboSerial;

uint8_t roboclaw_addr = 0x80;
struct String {
    std::string s;
    String(const char* p) : s(p) {}
    const char* c_str() const { return s.c_str(); }
};
struct TrackedGuard {
    int begin_calls = 0;
    int ack_calls = 0;
    void beginCommand() { ++begin_calls; }
    void acknowledgeStop() { ++ack_calls; }
} actuator_current_guard, actuator_voltage_guard;
actuator_live::Telemetry actuator_telemetry;

#include "actuator_live_runtime.h"

static unsigned checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::cerr << "FAIL line " << __LINE__ << ": " #x "\n"; exit(1); } } while (0)

using namespace actuator_hold_ctrl;

static Sample makeSample(uint32_t now, int32_t ticks = 500, int32_t current_cA = 180,
                         int32_t bus_dV = 240, uint32_t error_bits = 0x03000000U,
                         uint32_t limit_cA = 799, uint8_t limit_bits = 0) {
    Sample s;
    s.encoder_valid = true; s.encoder_at = now; s.encoder_ticks = ticks;
    s.current_valid = true; s.current_at = now; s.current_cA = current_cA;
    s.voltage_valid = true; s.voltage_at = now; s.bus_dV = bus_dV;
    s.error_valid = true; s.error_at = now; s.error_bits = error_bits;
    s.limit_valid = true; s.limit_at = now; s.current_limit_cA = limit_cA;
    s.limit_bits = limit_bits;
    return s;
}

static void testConfigValidation() {
    Config c;
    CHECK(Controller::validConfig(c));

    Config bad = c; bad.max_power = 61; CHECK(!Controller::validConfig(bad));
    bad = c; bad.max_power = 0; CHECK(!Controller::validConfig(bad));
    bad = c; bad.trip_cA = 796; CHECK(!Controller::validConfig(bad));
    bad = c; bad.trip_cA = 99; CHECK(!Controller::validConfig(bad));
    bad = c; bad.target_cA = 600; CHECK(!Controller::validConfig(bad));
    bad = c; bad.target_cA = 24; CHECK(!Controller::validConfig(bad));
    bad = c; bad.min_bus_dV = 240; bad.max_bus_dV = 240; CHECK(!Controller::validConfig(bad));
    bad = c; bad.max_bus_dV = 253; CHECK(!Controller::validConfig(bad));
    bad = c; bad.pos_kp = 0.05f; CHECK(!Controller::validConfig(bad));
    bad = c; bad.pos_ki = -1.0f; CHECK(!Controller::validConfig(bad));
    bad = c; bad.max_travel_ticks = 9; CHECK(!Controller::validConfig(bad));
    bad = c; bad.max_travel_ticks = 1001; CHECK(!Controller::validConfig(bad));
    bad = c; bad.enc_sign = 2; CHECK(!Controller::validConfig(bad));
}

static void testPositionHoldAndAntiBackdrive() {
    Controller ctrl;
    Config cfg;
    cfg.mode = Mode::POSITION;
    cfg.max_power = 60;
    cfg.trip_cA = 600;
    cfg.soft_current_cA = 500;
    cfg.max_travel_ticks = 250;
    cfg.pos_deadband_ticks = 2;

    uint32_t t = 1000;
    // Seamless handoff from act fwd at power 60 -> initial seed 30 (no 0-PWM drop).
    CHECK(ctrl.start(cfg, makeSample(t, 500, 320, 240), t, 60, 1));
    CHECK(ctrl.state() == State::ACTIVE);
    CHECK(ctrl.appliedPower() == 30);
    CHECK(ctrl.activeEncSign() == 1);

    // Inside deadband (+-2 ticks): holds PWM steady at 30 without chatter.
    t += 35; CHECK(ctrl.tick(makeSample(t, 498, 220, 240), t, true) == 30);
    t += 35; CHECK(ctrl.tick(makeSample(t, 502, 220, 240), t, true) == 30);

    // Outward back-drive slip (ticks dropped to 490 -> slip_outward = +10 > deadband 2).
    t += 35;
    int pwm_after_slip = ctrl.tick(makeSample(t, 490, 220, 240), t, true);
    CHECK(pwm_after_slip > 30);
    CHECK(ctrl.status(t).slip_outward_ticks == 10);

    // Return inside deadband: integrator stays elevated to counter spring load!
    t += 35;
    int pwm_settled = ctrl.tick(makeSample(t, 500, 240, 240), t, true);
    CHECK(pwm_settled >= 31);

    // Inward creep past -deadband gently trims integrator down.
    t += 35;
    int pwm_creep = ctrl.tick(makeSample(t, 505, 240, 240), t, true);
    CHECK(pwm_creep < pwm_settled);

    // Soft current cap (>500 cA) smoothly trims PWM before hitting hard trip (600 cA).
    t += 35;
    int pwm_before_soft = ctrl.appliedPower();
    int pwm_soft = ctrl.tick(makeSample(t, 490, 540, 240), t, true);
    CHECK(ctrl.state() == State::ACTIVE);
    CHECK(pwm_soft < pwm_before_soft);
}

static void testInvertedEncoderSign() {
    Controller ctrl;
    Config cfg;
    cfg.mode = Mode::POSITION;
    uint32_t t = 2000;
    // Observed FWD motion decreased encoder ticks (enc_sign = -1).
    CHECK(ctrl.start(cfg, makeSample(t, 500, 200, 240), t, 40, -1));
    CHECK(ctrl.activeEncSign() == -1);
    CHECK(ctrl.appliedPower() == 20);

    // Outward slip when enc_sign=-1 means encoder ticks INCREASE (500 -> 512).
    t += 35;
    int pwm = ctrl.tick(makeSample(t, 512, 200, 240), t, true);
    CHECK(pwm > 20);
    CHECK(ctrl.status(t).slip_outward_ticks == 12);
}

static void testCurrentHoldRegulation() {
    Controller ctrl;
    Config cfg;
    cfg.mode = Mode::CURRENT;
    cfg.target_cA = 200;
    cfg.deadband_cA = 15;
    cfg.step_up = 2;
    cfg.step_down = 3;
    cfg.cur_regulation_ms = 60;
    cfg.max_power = 60;

    uint32_t t = 1000;
    CHECK(ctrl.start(cfg, makeSample(t, 500, 195, 240), t, 50, 1));
    CHECK(ctrl.appliedPower() == 25);

    // Inside deadband (185..215 cA): steady.
    t += 35; CHECK(ctrl.tick(makeSample(t, 500, 210, 240), t, true) == 25);

    // Over current (>215 cA): immediate step_down by 3 -> 22.
    t += 35; CHECK(ctrl.tick(makeSample(t, 500, 260, 240), t, true) == 22);

    // Under current (<185 cA) at t+35 (only 35 ms since last reg, and current_at > last_output_change_ms):
    // must wait until cur_regulation_ms (60 ms) elapses before stepping up!
    t += 35; CHECK(ctrl.tick(makeSample(t, 500, 150, 240), t, true) == 22);

    // Sample with stale current timestamp predating last output change (1070) must not step up.
    t += 35;
    Sample old_cur = makeSample(t, 500, 150, 240);
    old_cur.current_at = 1065;  // predates last output change at 1070
    CHECK(ctrl.tick(old_cur, t, true) == 22);

    // Fresh current sample after cur_regulation_ms -> steps up by 2 -> 24.
    t += 35;
    CHECK(ctrl.tick(makeSample(t, 500, 150, 240), t, true) == 24);
}

static void testLiveModeSwitchWithoutZeroDrop() {
    Controller ctrl;
    Config cfg;
    cfg.mode = Mode::POSITION;
    uint32_t t = 5000;
    CHECK(ctrl.start(cfg, makeSample(t, 400, 200, 240), t, 60, 1));
    CHECK(ctrl.appliedPower() == 30);

    // Switch live from Position Hold to Current Hold: PWM stays 30 (no 0 drop!).
    cfg.mode = Mode::CURRENT;
    cfg.target_cA = 250;
    CHECK(ctrl.updateLiveConfig(cfg, 400, t + 20));
    CHECK(ctrl.state() == State::ACTIVE);
    CHECK(ctrl.appliedPower() == 30);

    // Switch live back to Position Hold at new ticks=405: target recaptured, PWM stays nonzero.
    cfg.mode = Mode::POSITION;
    CHECK(ctrl.updateLiveConfig(cfg, 405, t + 40));
    CHECK(ctrl.status(t + 40).target_ticks == 405);
    CHECK(ctrl.appliedPower() == 30);
}

static void testSafetyFaultsAndVoltageCap() {
    // 12 V average voltage cap at 25.2 V -> floor(120 * 127 / 252) = 60.
    CHECK(Controller::voltageCappedMaxPower(60, 252) == 60);
    // At 25.4 V (above nominal 25.2 V, checked on config, or at 24.0 V):
    CHECK(Controller::voltageCappedMaxPower(60, 240) == 60);
    // Verify cap scales down if max_bus_dV is 252 and bus reads 252 vs 255 in helper.
    CHECK(Controller::voltageCappedMaxPower(60, 255) == 59);

    auto runFaultCase = [](auto mutate, Reason expected) {
        Controller ctrl;
        Config cfg;
        cfg.max_duration_ms = 500;
        uint32_t t = 1000;
        CHECK(ctrl.start(cfg, makeSample(t, 500, 150, 240), t, 40, 1));
        t += 35;
        Sample s = makeSample(t, 500, 150, 240);
        mutate(s, t);
        int out = ctrl.tick(s, t, true);
        CHECK(out == 0);
        CHECK(ctrl.state() == State::FAULT);
        CHECK(ctrl.reason() == expected);
        // Fault stays latched until explicit stop().
        CHECK(!ctrl.start(cfg, makeSample(t + 35), t + 35, 0, 1));
        ctrl.stop();
        CHECK(ctrl.state() == State::OFF);
    };

    runFaultCase([](Sample& s, uint32_t) { s.current_cA = 600; }, Reason::CURRENT_TRIP);
    runFaultCase([](Sample& s, uint32_t) { s.current_cA = -600; }, Reason::CURRENT_TRIP);
    runFaultCase([](Sample& s, uint32_t) { s.error_bits = 0x03000001U; }, Reason::CONTROLLER_WARNING);
    runFaultCase([](Sample& s, uint32_t) { s.current_limit_cA = 794; }, Reason::CURRENT_LIMIT);
    runFaultCase([](Sample& s, uint32_t) { s.current_limit_cA = 801; }, Reason::CURRENT_LIMIT);
    runFaultCase([](Sample& s, uint32_t) { s.bus_dV = 179; }, Reason::VOLTAGE);
    runFaultCase([](Sample& s, uint32_t) { s.bus_dV = 253; }, Reason::VOLTAGE);
    runFaultCase([](Sample& s, uint32_t) { s.limit_bits = 1; }, Reason::DIRECTION_LIMIT);
    runFaultCase([](Sample& s, uint32_t) { s.limit_bits = 3; }, Reason::CONFLICTING_LIMITS);
    runFaultCase([](Sample& s, uint32_t) { s.encoder_ticks = 750; }, Reason::TRAVEL_LIMIT);
    runFaultCase([](Sample& s, uint32_t t) { s.encoder_at = t - 601; }, Reason::STALE_SAMPLE);

    // Duration expiration.
    Controller dur;
    Config dcfg;
    dcfg.max_duration_ms = 100;
    CHECK(dur.start(dcfg, makeSample(1000), 1000, 40, 1));
    CHECK(dur.tick(makeSample(1099), 1099, true) > 0);
    CHECK(dur.tick(makeSample(1100), 1100, true) == 0);
    CHECK(dur.state() == State::FAULT);
    CHECK(dur.reason() == Reason::DURATION_EXPIRED);
}

static void testTransientReadMissTolerance() {
    Controller ctrl;
    Config cfg;
    cfg.max_consecutive_read_misses = 3;
    uint32_t t = 1000;
    CHECK(ctrl.start(cfg, makeSample(t, 500, 180, 240), t, 40, 1));
    CHECK(ctrl.appliedPower() == 20);

    // 1..3 consecutive read misses keep holding steady at 20 without faulting.
    for (int miss = 1; miss <= 3; ++miss) {
        t += 35;
        CHECK(ctrl.tick(makeSample(t, 500, 180, 240), t, false) == 20);
        CHECK(ctrl.state() == State::ACTIVE);
    }
    // A healthy read resets the miss counter.
    t += 35;
    CHECK(ctrl.tick(makeSample(t, 500, 180, 240), t, true) == 20);
    CHECK(ctrl.status(t).consecutive_misses == 0);

    // 4 consecutive misses fault with SENSOR_FAULT.
    for (int miss = 1; miss <= 3; ++miss) {
        t += 35;
        CHECK(ctrl.tick(makeSample(t), t, false) == 20);
    }
    t += 35;
    CHECK(ctrl.tick(makeSample(t), t, false) == 0);
    CHECK(ctrl.state() == State::FAULT);
    CHECK(ctrl.reason() == Reason::SENSOR_FAULT);
}

static void testClassificationAndUsbDisconnectIsolation() {
    const auto h = actuator_safety::classifyCommand("act hold pos 60 600 250");
    CHECK(h.touches_actuator && h.is_hold_command && !h.normal_manual && !h.explicit_stop && !h.preserves_hold);

    const auto hcfg = actuator_safety::classifyCommand("act hold config mode=cur target=250");
    CHECK(!hcfg.touches_actuator && !hcfg.is_hold_command && hcfg.preserves_hold);

    const auto hstat = actuator_safety::classifyCommand("act hold status");
    CHECK(!hstat.touches_actuator && !hstat.is_hold_command && hstat.preserves_hold);

    const auto hstop = actuator_safety::classifyCommand("act hold stop");
    CHECK(hstop.touches_actuator && hstop.explicit_stop && !hstop.is_hold_command);

    const auto w = actuator_safety::classifyCommand("wheel 10");
    CHECK(!w.touches_actuator && !w.explicit_stop && w.preserves_hold);

    const auto wstop = actuator_safety::classifyCommand("wstop");
    CHECK(!wstop.touches_actuator && !wstop.explicit_stop && wstop.preserves_hold);

    // Simulate USB disconnected while Hold is active: wheel commands & hold status
    // must NOT reset guards or set foreground=true, and non-cancelling UART write succeeds.
    Serial.connected = false;
    Serial.pending = 0;
    actuator_current_guard = TrackedGuard{};
    actuator_voltage_guard = TrackedGuard{};
    actuator_telemetry = actuator_live::Telemetry{};
    actuator_telemetry.hold_active = true;
    actuator_telemetry.manual = true;

    for (const char* cmd : {"wheel 10", "all -5", "wstop", "act hold status", "act hold config mode=cur"}) {
        ActuatorCommandScope scope(cmd);
        CHECK(!actuator_telemetry.foreground);
        CHECK(actuator_current_guard.begin_calls == 0);
        CHECK(actuator_voltage_guard.begin_calls == 0);
    }
    CHECK(actuator_telemetry.manual);
    CHECK(actuator_telemetry.state(1000) == actuator_live::MOVING);

    // Non-cancelling RoboClaw write port works while !Serial.
    RoboSerial = FakeUart{};
    const uint8_t payload[1] = {30};
    roboclaw_packet::Error err;
    CHECK(roboclaw_packet::writeAck(makeRoboClawPort(nullptr), 0x80, 0, payload, 1, 12000, &err));
    CHECK(RoboSerial.writes.size() == 1);
}

int main() {
    testConfigValidation();
    testPositionHoldAndAntiBackdrive();
    testInvertedEncoderSign();
    testCurrentHoldRegulation();
    testLiveModeSwitchWithoutZeroDrop();
    testSafetyFaultsAndVoltageCap();
    testTransientReadMissTolerance();
    testClassificationAndUsbDisconnectIsolation();
    std::cout << "PASS " << checks << " actuator_hold checks\n";
    return 0;
}
