#pragma once
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "actuator_hold_controller.h"
#include "actuator_live_runtime.h"

// Local ESP32 Hold runtime. Owns the RoboClaw UART exclusively while Hold is
// active, keeps running across USB disconnects, and emits HOLD_LIVE,1 via
// fragmented HOLD_PART,1 lines on USB when connected.
struct ActuatorHoldRuntime {
    static constexpr uint32_t CONTROL_PERIOD_MS = 35;
    static constexpr uint32_t TELEMETRY_PERIOD_MS = 200;
    static constexpr uint32_t ROBOCLAW_IO_TIMEOUT_US = 12000;

    actuator_hold_ctrl::Config config{};
    actuator_hold_ctrl::Controller controller{};
    odrive_live::UsbSnapshot usb{"HOLD_PART"};
    int8_t last_observed_enc_sign = 0;

    uint32_t last_control_ms = 0;
    uint32_t last_emit_ms = 0;
    uint32_t sequence = 0;
    uint8_t housekeeping_slot = 0;
    uint8_t write_misses = 0;
    bool emit_requested = false;
    bool was_active_or_fault = false;

    actuator_hold_ctrl::Sample cached_sample{};

    bool active() const {
        return controller.state() == actuator_hold_ctrl::State::ACTIVE;
    }

    bool faulted() const {
        return controller.state() == actuator_hold_ctrl::State::FAULT;
    }

    int appliedPower() const {
        return controller.appliedPower();
    }

    void recordObservedEncSign(int8_t sign) {
        if (sign == 1 || sign == -1) {
            last_observed_enc_sign = sign;
        }
    }

    // Stops Hold controller state without sending RoboClaw stop (e.g. when
    // handing directly back into `act fwd` without a 0-PWM gap).
    void releaseForManual() {
        controller.stop();
        actuator_telemetry.hold_active = false;
        write_misses = 0;
        emit_requested = true;
    }

    // Synchronizes Hold state after an external stop (`act stop`, `stop`, etc.).
    void releaseOnly() {
        const bool needed_emit = active() || faulted();
        controller.stop();
        actuator_telemetry.hold_active = false;
        actuator_telemetry.manual = false;
        write_misses = 0;
        if (needed_emit) {
            emit_requested = true;
        }
    }

    void stopAndRelease() {
        releaseOnly();
        actuatorStop();
        emitNow(millis());
    }

    static bool readFixedNoCancel(uint8_t cmd, uint8_t count, uint8_t* out) {
        roboclaw_packet::Error err;
        return roboclaw_packet::readFixed(makeRoboClawPort(nullptr), roboclaw_addr, cmd, count, out, ROBOCLAW_IO_TIMEOUT_US, &err);
    }

    static bool writeForwardPower(uint8_t channel, int power) {
        const uint8_t cmd = channel == 2 ? 4 : 0;  // M2FORWARD=4, M1FORWARD=0
        const int clamped = power < 0 ? 0 : (power > 127 ? 127 : power);
        const uint8_t payload[1] = {uint8_t(clamped)};
        roboclaw_packet::Error err;
        return roboclaw_packet::writeAck(makeRoboClawPort(nullptr), roboclaw_addr, cmd, payload, sizeof(payload), ROBOCLAW_IO_TIMEOUT_US, &err);
    }

    static int16_t signed16(const uint8_t* p) {
        return int16_t(uint16_t(p[0]) << 8 | p[1]);
    }

    static uint32_t big32(const uint8_t* p) {
        return uint32_t(p[0]) << 24 | uint32_t(p[1]) << 16 | uint32_t(p[2]) << 8 | p[3];
    }

    static int32_t signed32(const uint8_t* p) {
        const uint32_t raw = big32(p);
        return raw <= 0x7fffffffU ? int32_t(raw) : int32_t(int64_t(raw) - 0x100000000LL);
    }

    bool readEncoderInto(uint8_t channel, actuator_hold_ctrl::Sample& s) {
        uint8_t enc[5] = {};
        if (!readFixedNoCancel(channel == 2 ? 17 : 16, 5, enc)) {
            return false;
        }
        const uint8_t enc_status = enc[4];
        actuator_telemetry.encoder_status = enc_status;
        if ((enc_status & uint8_t(~0x02U)) != 0) {
            actuator_telemetry.encoder.seen = false;
            return false;
        }
        const uint32_t ts = millis();
        const int32_t ticks = signed32(enc);
        s.encoder_valid = true;
        s.encoder_at = ts;
        s.encoder_ticks = ticks;
        actuator_telemetry.encoder.set(ts, ticks);
        return true;
    }

    bool readCurrentsInto(uint8_t channel, actuator_hold_ctrl::Sample& s) {
        uint8_t cur[4] = {};
        if (!readFixedNoCancel(49, 4, cur)) {
            return false;
        }
        const uint32_t ts = millis();
        const int16_t c1 = signed16(cur);
        const int16_t c2 = signed16(cur + 2);
        s.current_valid = true;
        s.current_at = ts;
        s.current_cA = (channel == 2) ? int32_t(c2) : int32_t(c1);
        actuator_telemetry.current.set(ts, c1, c2);
        return true;
    }

    bool readVoltageInto(actuator_hold_ctrl::Sample& s) {
        uint8_t v[2] = {};
        if (!readFixedNoCancel(24, 2, v)) {
            return false;
        }
        const uint32_t ts = millis();
        const uint16_t mv10 = uint16_t(v[0]) << 8 | v[1];
        s.voltage_valid = true;
        s.voltage_at = ts;
        s.bus_dV = int32_t(mv10);
        actuator_telemetry.voltage.set(ts, mv10);
        return true;
    }

    bool readErrorInto(actuator_hold_ctrl::Sample& s) {
        uint8_t st[4] = {};
        if (!readFixedNoCancel(90, 4, st)) {
            return false;
        }
        const uint32_t ts = millis();
        const uint32_t bits = big32(st);
        s.error_valid = true;
        s.error_at = ts;
        s.error_bits = bits;
        actuator_telemetry.error.set(ts, int32_t(bits));
        return true;
    }

    bool readPwmOnly() {
        uint8_t p[4] = {};
        if (!readFixedNoCancel(48, 4, p)) {
            return false;
        }
        actuator_telemetry.pwm.set(millis(), signed16(p), signed16(p + 2));
        return true;
    }

    bool readCurrentLimitInto(uint8_t channel, actuator_hold_ctrl::Sample& s) {
        uint8_t data[8] = {};
        if (!readFixedNoCancel(channel == 2 ? 136 : 135, 8, data)) {
            return false;
        }
        const uint32_t ts = millis();
        const uint32_t lim = big32(data);
        s.limit_valid = true;
        s.limit_at = ts;
        s.current_limit_cA = lim;
        actuator_telemetry.limit.set(ts, int32_t(lim));
        return true;
    }

    bool readFullSnapshot(uint8_t channel, actuator_hold_ctrl::Sample& s) {
        s = actuator_hold_ctrl::Sample{};
        s.limit_bits = actuator_live_io.limitBits();
        if (!readEncoderInto(channel, s)) return false;
        if (!readCurrentsInto(channel, s)) return false;
        if (!readVoltageInto(s)) return false;
        if (!readErrorInto(s)) return false;
        if (!readCurrentLimitInto(channel, s)) return false;
        return true;
    }

    bool readControlTick(uint8_t channel, actuator_hold_ctrl::Sample& s) {
        s.limit_bits = actuator_live_io.limitBits();
        bool ok = readEncoderInto(channel, s);
        if (ok) ok = readCurrentsInto(channel, s);
        if (ok) {
            const uint8_t slot = housekeeping_slot++ % 4;
            if (slot == 0) ok = readVoltageInto(s);
            else if (slot == 1) ok = readErrorInto(s);
            else if (slot == 2) (void)readPwmOnly();
            else ok = readCurrentLimitInto(channel, s);
        }
        return ok;
    }

    static bool parseLongStrict(const char* text, long& out) {
        if (!text || !*text) return false;
        char* end = nullptr;
        errno = 0;
        const long v = strtol(text, &end, 10);
        if (errno == ERANGE || end == text || *end != '\0') return false;
        out = v;
        return true;
    }

    static bool parseFloatStrict(const char* text, float& out) {
        if (!text || !*text) return false;
        char* end = nullptr;
        errno = 0;
        const float v = strtof(text, &end);
        if (errno == ERANGE || end == text || *end != '\0' || !isfinite(v)) return false;
        out = v;
        return true;
    }

    static bool applyKeyValueToken(const char* token, actuator_hold_ctrl::Config& cfg) {
        const char* eq = strchr(token, '=');
        if (!eq || eq == token) return false;
        const size_t key_len = size_t(eq - token);
        const char* val = eq + 1;
        long lv = 0;
        float fv = 0.0f;

        if (key_len == 4 && strncmp(token, "mode", 4) == 0) {
            if (strcmp(val, "pos") == 0) { cfg.mode = actuator_hold_ctrl::Mode::POSITION; return true; }
            if (strcmp(val, "cur") == 0) { cfg.mode = actuator_hold_ctrl::Mode::CURRENT; return true; }
            return false;
        }
        if (key_len == 6 && strncmp(token, "target", 6) == 0 && parseLongStrict(val, lv)) {
            cfg.target_cA = int(lv); return true;
        }
        if (key_len == 4 && strncmp(token, "trip", 4) == 0 && parseLongStrict(val, lv)) {
            cfg.trip_cA = int(lv); return true;
        }
        if (key_len == 4 && strncmp(token, "soft", 4) == 0 && parseLongStrict(val, lv)) {
            cfg.soft_current_cA = int(lv); return true;
        }
        if (key_len == 9 && strncmp(token, "max_power", 9) == 0 && parseLongStrict(val, lv)) {
            cfg.max_power = int(lv); return true;
        }
        if (key_len == 6 && strncmp(token, "travel", 6) == 0 && parseLongStrict(val, lv)) {
            cfg.max_travel_ticks = int32_t(lv); return true;
        }
        if (key_len == 8 && strncmp(token, "deadband", 8) == 0 && parseLongStrict(val, lv)) {
            if (cfg.mode == actuator_hold_ctrl::Mode::CURRENT) cfg.deadband_cA = int(lv);
            else cfg.pos_deadband_ticks = int32_t(lv);
            return true;
        }
        if (key_len == 2 && strncmp(token, "kp", 2) == 0 && parseFloatStrict(val, fv)) {
            cfg.pos_kp = fv; return true;
        }
        if (key_len == 2 && strncmp(token, "ki", 2) == 0 && parseFloatStrict(val, fv)) {
            cfg.pos_ki = fv; return true;
        }
        if (key_len == 8 && strncmp(token, "enc_sign", 8) == 0) {
            if (strcmp(val, "auto") == 0) { cfg.enc_sign = 0; return true; }
            if (parseLongStrict(val, lv) && (lv == -1 || lv == 0 || lv == 1)) {
                cfg.enc_sign = int8_t(lv); return true;
            }
            return false;
        }
        if (key_len == 8 && strncmp(token, "duration", 8) == 0 && parseLongStrict(val, lv) && lv >= 0) {
            cfg.max_duration_ms = uint32_t(lv); return true;
        }
        return false;
    }

    // Parses `act hold`, `act hold pos ...`, `act hold cur ...`, or `act hold config ...`.
    static bool parseCommandIntoConfig(const char* rest, actuator_hold_ctrl::Config& out) {
        if (!rest) return true;
        char buf[160];
        strncpy(buf, rest, sizeof(buf) - 1);
        buf[sizeof(buf) - 1] = '\0';

        char* tokens[12] = {};
        int count = 0;
        char* p = buf;
        while (*p && count < 12) {
            while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
            if (!*p) break;
            tokens[count++] = p;
            while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
            if (*p) *p++ = '\0';
        }
        if (count == 0) return true;

        int pos_idx = 0;
        bool positional_mode = false;
        bool cur_mode = false;
        for (int i = 0; i < count; ++i) {
            const char* tok = tokens[i];
            if (strchr(tok, '=') != nullptr) {
                if (!applyKeyValueToken(tok, out)) return false;
                continue;
            }
            if (i == 0 && (strcmp(tok, "pos") == 0 || strcmp(tok, "position") == 0)) {
                out.mode = actuator_hold_ctrl::Mode::POSITION;
                positional_mode = true;
                continue;
            }
            if (i == 0 && (strcmp(tok, "cur") == 0 || strcmp(tok, "current") == 0)) {
                out.mode = actuator_hold_ctrl::Mode::CURRENT;
                cur_mode = true;
                continue;
            }
            long val = 0;
            if (!parseLongStrict(tok, val)) return false;
            if (cur_mode) {
                if (pos_idx == 0) out.target_cA = int(val);
                else if (pos_idx == 1) out.max_power = int(val);
                else if (pos_idx == 2) out.trip_cA = int(val);
                else if (pos_idx == 3) out.max_travel_ticks = int32_t(val);
                else return false;
            } else {
                (void)positional_mode;
                if (pos_idx == 0) out.max_power = int(val);
                else if (pos_idx == 1) out.trip_cA = int(val);
                else if (pos_idx == 2) out.max_travel_ticks = int32_t(val);
                else return false;
            }
            ++pos_idx;
        }
        return actuator_hold_ctrl::Controller::validConfig(out);
    }

    bool configureFromCommand(const String& command) {
        const char* rest = command.c_str() + strlen("act hold config");
        actuator_hold_ctrl::Config next = config;
        if (!parseCommandIntoConfig(rest, next)) {
            Serial.println("Invalid act hold config. Example: act hold config mode=pos target=200 trip=600 max_power=60 travel=250");
            return false;
        }
        config = next;
        printStatus();
        return true;
    }

    bool latchFromCommand(const String& command, int seed_power) {
        const char* rest = command.length() > strlen("act hold")
            ? command.c_str() + strlen("act hold")
            : "";
        actuator_hold_ctrl::Config next = config;
        if (!parseCommandIntoConfig(rest, next)) {
            if (seed_power > 0) actuatorStop();
            Serial.println("Hold refused: invalid parameters.");
            return false;
        }

        if (active()) {
            const int32_t cur_ticks = cached_sample.encoder_valid
                ? cached_sample.encoder_ticks
                : (actuator_telemetry.encoder.seen ? actuator_telemetry.encoder.a : 0);
            if (!controller.updateLiveConfig(next, cur_ticks, millis())) {
                Serial.println("Hold live update refused: invalid config.");
                return false;
            }
            config = next;
            writeForwardPower(actuator_motor_channel, controller.appliedPower());
            emitNow(millis());
            Serial.printf("Actuator HOLD updated (%s): target=%.2f A max_power=%d trip=%.2f A travel=%ld ticks pwm=%d\n",
                config.mode == actuator_hold_ctrl::Mode::POSITION ? "pos" : "cur",
                config.target_cA / 100.0f, config.max_power, config.trip_cA / 100.0f,
                long(config.max_travel_ticks), controller.appliedPower());
            return true;
        }

        if (faulted()) {
            if (seed_power > 0) actuatorStop();
            Serial.println("Hold refused: previous Hold fault latched. Press Stop first.");
            return false;
        }

        if (!ensureRoboClawSafetyTimeout()) {
            if (seed_power > 0) actuatorStop();
            return false;
        }
        if (seed_power <= 0) {
            if (!ensureActuatorVoltageCeiling() || !ensureActuatorCurrentCeiling(actuator_motor_channel)) {
                return false;
            }
        }

        actuator_hold_ctrl::Sample snap;
        if (!readFullSnapshot(actuator_motor_channel, snap)) {
            if (seed_power > 0) actuatorStop();
            Serial.println("Hold refused: failed to read fresh encoder/current/voltage/limit snapshot.");
            return false;
        }

        const uint32_t now = millis();
        if (!controller.start(next, snap, now, seed_power, last_observed_enc_sign)) {
            if (seed_power > 0) actuatorStop();
            Serial.printf("Hold refused: %s\n", actuator_hold_ctrl::reasonName(controller.reason()));
            return false;
        }

        config = next;
        cached_sample = snap;
        write_misses = 0;
        last_control_ms = now;
        was_active_or_fault = true;
        actuator_telemetry.hold_active = true;
        actuator_telemetry.manual = true;
        actuator_telemetry.known_idle = false;
        actuator_telemetry.fault = false;
        actuator_telemetry.command_power = controller.appliedPower();
        actuator_telemetry.last_command = now;

        if (!writeForwardPower(actuator_motor_channel, controller.appliedPower())) {
            controller.stop();
            actuator_telemetry.hold_active = false;
            actuator_telemetry.manual = false;
            actuatorStop();
            Serial.println("Hold aborted: RoboClaw did not acknowledge initial hold command.");
            return false;
        }

        emitNow(now);
        const auto st = controller.status(now);
        Serial.printf("Actuator HOLD latched (%s): origin=%ld ticks seed_pwm=%d enc_sign=%+d trip=%.2f A travel=%ld\n",
            st.mode == actuator_hold_ctrl::Mode::POSITION ? "pos" : "cur",
            long(st.origin_ticks), st.applied_power, int(st.active_enc_sign),
            config.trip_cA / 100.0f, long(config.max_travel_ticks));
        return true;
    }

    void service(uint32_t now_ms) {
        if (active()) {
            was_active_or_fault = true;
            actuator_telemetry.hold_active = true;
            if (uint32_t(now_ms - last_control_ms) >= CONTROL_PERIOD_MS) {
                last_control_ms = now_ms;
                const bool read_ok = readControlTick(actuator_motor_channel, cached_sample);
                const int cmd = controller.tick(cached_sample, now_ms, read_ok);
                if (active()) {
                    const bool write_ok = writeForwardPower(actuator_motor_channel, cmd);
                    if (!write_ok) {
                        ++write_misses;
                        if (write_misses > config.max_consecutive_read_misses) {
                            controller.failSensor(now_ms);
                            actuator_telemetry.hold_active = false;
                            actuator_telemetry.manual = false;
                            actuator_telemetry.fault = true;
                            actuatorStop();
                            emitNow(now_ms);
                            if (Serial) {
                                Serial.println("Actuator HOLD FAULT: RoboClaw write ACK lost.");
                            }
                            return;
                        }
                    } else {
                        write_misses = 0;
                    }
                    actuator_telemetry.manual = true;
                    actuator_telemetry.command_power = cmd;
                    actuator_telemetry.last_command = now_ms;
                } else if (faulted()) {
                    actuator_telemetry.hold_active = false;
                    actuator_telemetry.manual = false;
                    actuator_telemetry.fault = true;
                    actuatorStop();
                    emitNow(now_ms);
                    if (Serial) {
                        Serial.printf("Actuator HOLD FAULT: %s\n",
                            actuator_hold_ctrl::reasonName(controller.reason()));
                    }
                }
            }
        } else {
            actuator_telemetry.hold_active = false;
        }

        const bool keep_emitting = active() || faulted() || was_active_or_fault || emit_requested;
        if (keep_emitting && (emit_requested || uint32_t(now_ms - last_emit_ms) >= TELEMETRY_PERIOD_MS)) {
            emitNow(now_ms);
        }
        usb.pump(now_ms, live_telemetry_io);
    }

    void emitNow(uint32_t now_ms) {
        last_emit_ms = now_ms;
        emit_requested = false;
        if (!active() && !faulted()) {
            was_active_or_fault = false;
        }
        const auto st = controller.status(now_ms);
        char line[odrive_live::UsbSnapshot::RECORD_BYTES];
        const int n = snprintf(
            line, sizeof(line),
            "HOLD_LIVE,1,%d,%lu,%u,%u,%u,%ld,%ld,%ld,%d,%d,%lu,%d,%d",
            UNIT_ID,
            (unsigned long)++sequence,
            unsigned(st.state),
            unsigned(st.mode),
            unsigned(st.reason),
            long(st.origin_ticks),
            long(st.target_ticks),
            long(st.slip_outward_ticks),
            st.target_cA,
            st.applied_power,
            (unsigned long)st.hold_elapsed_ms,
            st.peak_cA,
            int(st.active_enc_sign));
        if (n > 0 && n < int(sizeof(line))) {
            usb.offer(now_ms, UNIT_ID, sequence, line, n);
        }
    }

    void printStatus() const {
        const auto st = controller.status(millis());
        Serial.printf(
            "Hold state=%u (%s) mode=%s reason=%s origin=%ld target=%ld last=%ld slip=%ld pwm=%d peak=%.2f A enc_sign=%+d elapsed=%lu ms\n",
            unsigned(st.state),
            st.state == actuator_hold_ctrl::State::ACTIVE ? "ACTIVE"
                : (st.state == actuator_hold_ctrl::State::FAULT ? "FAULT" : "OFF"),
            st.mode == actuator_hold_ctrl::Mode::POSITION ? "pos" : "cur",
            actuator_hold_ctrl::reasonName(st.reason),
            long(st.origin_ticks),
            long(st.target_ticks),
            long(st.last_ticks),
            long(st.slip_outward_ticks),
            st.applied_power,
            st.peak_cA / 100.0f,
            int(st.active_enc_sign),
            (unsigned long)st.hold_elapsed_ms);
        Serial.printf(
            "Hold config: mode=%s target=%.2f A trip=%.2f A soft=%.2f A max_power=%d travel=%ld deadband=%ld kp=%.2f ki=%.2f enc_sign=%d duration=%lu ms\n",
            config.mode == actuator_hold_ctrl::Mode::POSITION ? "pos" : "cur",
            config.target_cA / 100.0f,
            config.trip_cA / 100.0f,
            config.soft_current_cA / 100.0f,
            config.max_power,
            long(config.max_travel_ticks),
            long(config.pos_deadband_ticks),
            config.pos_kp,
            config.pos_ki,
            int(config.enc_sign),
            (unsigned long)config.max_duration_ms);
    }
} actuator_hold_rt;
