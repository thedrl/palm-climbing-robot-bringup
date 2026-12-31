#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#include "../safety_contract.h"

namespace actuator_hold_ctrl {

enum class Mode : uint8_t { POSITION = 1, CURRENT = 2 };
enum class State : uint8_t { OFF = 0, ACTIVE = 1, FAULT = 2 };
enum class Reason : uint8_t {
    NONE = 0,
    OPERATOR_STOP = 1,
    INVALID_CONFIG = 2,
    NOT_READY = 3,
    SENSOR_FAULT = 4,
    STALE_SAMPLE = 5,
    CURRENT_TRIP = 6,
    CONTROLLER_WARNING = 7,
    CURRENT_LIMIT = 8,
    VOLTAGE = 9,
    CONFLICTING_LIMITS = 10,
    DIRECTION_LIMIT = 11,
    TRAVEL_LIMIT = 12,
    DURATION_EXPIRED = 13,
};

inline const char* reasonName(Reason r) {
    switch (r) {
        case Reason::NONE: return "none";
        case Reason::OPERATOR_STOP: return "operator_stop";
        case Reason::INVALID_CONFIG: return "invalid_config";
        case Reason::NOT_READY: return "not_ready";
        case Reason::SENSOR_FAULT: return "sensor_fault";
        case Reason::STALE_SAMPLE: return "stale_sample";
        case Reason::CURRENT_TRIP: return "current_trip";
        case Reason::CONTROLLER_WARNING: return "controller_warning";
        case Reason::CURRENT_LIMIT: return "current_limit";
        case Reason::VOLTAGE: return "voltage";
        case Reason::CONFLICTING_LIMITS: return "conflicting_limits";
        case Reason::DIRECTION_LIMIT: return "direction_limit";
        case Reason::TRAVEL_LIMIT: return "travel_limit";
        case Reason::DURATION_EXPIRED: return "duration_expired";
        default: return "unknown";
    }
}

struct Config {
    Mode mode = Mode::POSITION;
    int target_cA = 200;
    int deadband_cA = 15;
    int trip_cA = 600;
    int soft_current_cA = 500;
    int max_power = safety_contract::ACTUATOR_MANUAL_POWER_MAX;
    int step_up = 2;
    int step_down = 3;
    uint32_t cur_regulation_ms = 60;
    int32_t max_travel_ticks = 250;
    int32_t pos_deadband_ticks = 2;
    float pos_kp = 1.5f;
    float pos_ki = 6.0f;
    int8_t enc_sign = 0;  // 0 = auto from observed FWD / fallback +1, +1 or -1 explicit.
    uint16_t min_bus_dV = 180;
    uint16_t max_bus_dV = 252;
    uint32_t max_sample_age_ms = 600;
    uint32_t max_duration_ms = 0;  // 0 = unlimited until explicit stop or fault.
    uint8_t max_consecutive_read_misses = 3;
};

struct Sample {
    bool encoder_valid = false;
    uint32_t encoder_at = 0;
    int32_t encoder_ticks = 0;

    bool current_valid = false;
    uint32_t current_at = 0;
    int32_t current_cA = 0;

    bool voltage_valid = false;
    uint32_t voltage_at = 0;
    int32_t bus_dV = 0;

    bool error_valid = false;
    uint32_t error_at = 0;
    uint32_t error_bits = 0;

    bool limit_valid = false;
    uint32_t limit_at = 0;
    uint32_t current_limit_cA = 0;

    uint8_t limit_bits = 0;  // bit0 = FWD/OUT pressed, bit1 = REV/IN pressed.
};

struct Status {
    State state = State::OFF;
    Mode mode = Mode::POSITION;
    Reason reason = Reason::NONE;
    int32_t origin_ticks = 0;
    int32_t target_ticks = 0;
    int32_t last_ticks = 0;
    int32_t slip_outward_ticks = 0;
    int target_cA = 0;
    int applied_power = 0;
    int peak_cA = 0;
    int8_t active_enc_sign = 1;
    uint32_t hold_elapsed_ms = 0;
    uint8_t consecutive_misses = 0;
};

class Controller {
public:
    static constexpr uint32_t CURRENT_LIMIT_MAX_AGE_MS = 30000U;

    static bool validConfig(const Config& c) {
        if (c.mode != Mode::POSITION && c.mode != Mode::CURRENT) return false;
        if (c.trip_cA < 100 || c.trip_cA > int(safety_contract::ACTUATOR_CURRENT_MIN_ACCEPTED_RAW)) return false;
        if (c.target_cA < 25 || c.target_cA >= c.trip_cA) return false;
        if (c.deadband_cA < 0 || c.deadband_cA > 100) return false;
        if (c.soft_current_cA < 25 || c.soft_current_cA > int(safety_contract::ACTUATOR_CURRENT_MIN_ACCEPTED_RAW)) return false;
        if (c.max_power < 1 || c.max_power > safety_contract::ACTUATOR_MANUAL_POWER_MAX) return false;
        if (c.step_up < 1 || c.step_up > 8) return false;
        if (c.step_down < 1 || c.step_down > 16) return false;
        if (c.cur_regulation_ms == 0 || c.cur_regulation_ms > 5000) return false;
        if (c.max_travel_ticks < 10 || c.max_travel_ticks > 1000) return false;
        if (c.pos_deadband_ticks < 0 || c.pos_deadband_ticks > 20) return false;
        if (!isfinite(c.pos_kp) || c.pos_kp < 0.1f || c.pos_kp > 20.0f) return false;
        if (!isfinite(c.pos_ki) || c.pos_ki < 0.0f || c.pos_ki > 50.0f) return false;
        if (c.enc_sign != -1 && c.enc_sign != 0 && c.enc_sign != 1) return false;
        if (c.min_bus_dV == 0 || c.max_bus_dV <= c.min_bus_dV || c.max_bus_dV > 252U) return false;
        if (c.max_sample_age_ms == 0 || c.max_sample_age_ms > 5000) return false;
        return true;
    }

    static int voltageCappedMaxPower(int max_power, int32_t bus_dV) {
        if (max_power <= 0 || bus_dV <= 0) return 0;
        const int64_t cap = (120LL * int64_t(safety_contract::ACTUATOR_MANUAL_POWER_SCALE)) / int64_t(bus_dV);
        if (cap <= 0) return 0;
        return cap < int64_t(max_power) ? int(cap) : max_power;
    }

    State state() const { return state_; }
    Reason reason() const { return reason_; }
    int appliedPower() const { return applied_power_; }
    int8_t activeEncSign() const { return active_enc_sign_; }

    Status status(uint32_t now_ms) const {
        Status st;
        st.state = state_;
        st.mode = config_.mode;
        st.reason = reason_;
        st.origin_ticks = origin_ticks_;
        st.target_ticks = target_ticks_;
        st.last_ticks = last_ticks_;
        st.slip_outward_ticks = state_ == State::OFF
            ? 0
            : int32_t(int64_t(active_enc_sign_) * (int64_t(target_ticks_) - int64_t(last_ticks_)));
        st.target_cA = config_.target_cA;
        st.applied_power = applied_power_;
        st.peak_cA = peak_cA_;
        st.active_enc_sign = active_enc_sign_;
        st.hold_elapsed_ms = (state_ == State::ACTIVE) ? uint32_t(now_ms - started_ms_) : elapsed_at_end_ms_;
        st.consecutive_misses = consecutive_misses_;
        return st;
    }

    bool start(const Config& cfg, const Sample& s, uint32_t now_ms, int seed_power, int8_t observed_enc_sign) {
        if (state_ == State::FAULT) {
            return false;
        }
        if (!validConfig(cfg)) {
            reason_ = Reason::INVALID_CONFIG;
            return false;
        }
        const Reason bad = checkSampleSafety(cfg, s, now_ms, false);
        if (bad != Reason::NONE) {
            reason_ = (bad == Reason::STALE_SAMPLE || bad == Reason::SENSOR_FAULT) ? Reason::NOT_READY : bad;
            return false;
        }

        config_ = cfg;
        if (cfg.enc_sign != 0) {
            active_enc_sign_ = cfg.enc_sign;
        } else if (observed_enc_sign == 1 || observed_enc_sign == -1) {
            active_enc_sign_ = observed_enc_sign;
        } else {
            active_enc_sign_ = 1;
        }

        origin_ticks_ = s.encoder_ticks;
        target_ticks_ = s.encoder_ticks;
        last_ticks_ = s.encoder_ticks;

        const int eff_max = voltageCappedMaxPower(cfg.max_power, s.bus_dV);
        int initial = seed_power > 0 ? (seed_power / 2) : 0;
        if (initial < 0) initial = 0;
        if (initial > eff_max) initial = eff_max;

        applied_power_ = initial;
        integrator_ = float(initial);
        peak_cA_ = absInt(s.current_cA);
        started_ms_ = now_ms;
        last_tick_ms_ = now_ms;
        last_output_change_ms_ = now_ms;
        last_regulation_ms_ = now_ms;
        last_current_at_ = s.current_at;
        elapsed_at_end_ms_ = 0;
        consecutive_misses_ = 0;
        state_ = State::ACTIVE;
        reason_ = Reason::NONE;
        return true;
    }

    bool updateLiveConfig(const Config& cfg, int32_t current_ticks, uint32_t now_ms) {
        if (state_ != State::ACTIVE || !validConfig(cfg)) {
            return false;
        }
        const Mode prev_mode = config_.mode;
        config_ = cfg;
        if (cfg.enc_sign != 0) {
            active_enc_sign_ = cfg.enc_sign;
        }
        if (applied_power_ > cfg.max_power) {
            applied_power_ = cfg.max_power;
        }
        if (cfg.mode == Mode::POSITION) {
            if (prev_mode != Mode::POSITION) {
                target_ticks_ = current_ticks;
            }
            integrator_ = float(applied_power_);
        } else {
            last_output_change_ms_ = now_ms;
            last_regulation_ms_ = now_ms;
        }
        return true;
    }

    void stop() {
        applied_power_ = 0;
        integrator_ = 0.0f;
        consecutive_misses_ = 0;
        elapsed_at_end_ms_ = 0;
        state_ = State::OFF;
        reason_ = Reason::OPERATOR_STOP;
    }

    void failSensor(uint32_t now_ms) {
        if (state_ == State::ACTIVE) {
            (void)fault(Reason::SENSOR_FAULT, now_ms);
        }
    }

    int tick(const Sample& s, uint32_t now_ms, bool read_ok) {
        if (state_ != State::ACTIVE) {
            return 0;
        }

        if (config_.max_duration_ms > 0 && uint32_t(now_ms - started_ms_) >= config_.max_duration_ms) {
            return fault(Reason::DURATION_EXPIRED, now_ms);
        }

        // Always enforce hardware limit switches immediately, even on UART miss.
        if (s.limit_bits > 3 || s.limit_bits == 3) {
            return fault(Reason::CONFLICTING_LIMITS, now_ms);
        }
        if ((s.limit_bits & 1U) != 0) {
            return fault(Reason::DIRECTION_LIMIT, now_ms);
        }

        if (!read_ok) {
            ++consecutive_misses_;
            if (consecutive_misses_ > config_.max_consecutive_read_misses) {
                return fault(Reason::SENSOR_FAULT, now_ms);
            }
            // Hold existing power steady across bounded transient glitches.
            last_tick_ms_ = now_ms;
            return applied_power_;
        }
        consecutive_misses_ = 0;

        const Reason bad = checkSampleSafety(config_, s, now_ms, true);
        if (bad != Reason::NONE) {
            return fault(bad, now_ms);
        }

        const int cur_mag = absInt(s.current_cA);
        if (cur_mag > peak_cA_) {
            peak_cA_ = cur_mag;
        }
        last_ticks_ = s.encoder_ticks;

        const int eff_max = voltageCappedMaxPower(config_.max_power, s.bus_dV);
        const uint32_t dt_ms = uint32_t(now_ms - last_tick_ms_);
        const float dt_s = dt_ms >= 250U ? 0.25f : float(dt_ms) / 1000.0f;
        last_tick_ms_ = now_ms;

        if (config_.mode == Mode::POSITION) {
            const int32_t slip_outward = int32_t(int64_t(active_enc_sign_) * (int64_t(target_ticks_) - int64_t(s.encoder_ticks)));
            const int soft_cap = config_.soft_current_cA < (config_.trip_cA - 25)
                ? config_.soft_current_cA
                : (config_.trip_cA - 25);

            int cmd = applied_power_;
            if (cur_mag > soft_cap) {
                integrator_ -= 2.0f;
                if (integrator_ < 0.0f) integrator_ = 0.0f;
                cmd = int(lroundf(integrator_));
            } else if (slip_outward > config_.pos_deadband_ticks) {
                const float err = float(slip_outward - config_.pos_deadband_ticks);
                integrator_ += config_.pos_ki * err * dt_s;
                if (integrator_ < 0.0f) integrator_ = 0.0f;
                if (integrator_ > float(eff_max)) integrator_ = float(eff_max);
                cmd = int(lroundf(integrator_ + config_.pos_kp * err));
            } else if (slip_outward < -config_.pos_deadband_ticks) {
                const float bleed_extra = config_.pos_ki * dt_s * float(-slip_outward - config_.pos_deadband_ticks);
                const float bleed = bleed_extra > 1.0f ? bleed_extra : 1.0f;
                integrator_ -= bleed;
                if (integrator_ < 0.0f) integrator_ = 0.0f;
                cmd = int(lroundf(integrator_));
            } else {
                cmd = int(lroundf(integrator_));
            }

            if (cmd < 0) cmd = 0;
            if (cmd > eff_max) cmd = eff_max;
            if (cmd != applied_power_) {
                last_output_change_ms_ = now_ms;
            }
            applied_power_ = cmd;
        } else {
            const int prev_power = applied_power_;
            if (s.current_at != last_current_at_) {
                if (cur_mag > config_.target_cA + config_.deadband_cA) {
                    applied_power_ = applied_power_ > config_.step_down ? applied_power_ - config_.step_down : 0;
                    last_regulation_ms_ = now_ms;
                } else if (cur_mag < config_.target_cA - config_.deadband_cA &&
                           uint32_t(now_ms - last_regulation_ms_) >= config_.cur_regulation_ms &&
                           uint32_t(s.current_at - last_output_change_ms_) > 0U &&
                           uint32_t(s.current_at - last_output_change_ms_) < 0x80000000UL) {
                    const int next = applied_power_ + config_.step_up;
                    applied_power_ = next < eff_max ? next : eff_max;
                    last_regulation_ms_ = now_ms;
                }
            }
            if (applied_power_ < 0) applied_power_ = 0;
            if (applied_power_ > eff_max) applied_power_ = eff_max;
            last_current_at_ = s.current_at;
            if (applied_power_ != prev_power) {
                last_output_change_ms_ = now_ms;
            }
        }

        return applied_power_;
    }

private:
    Config config_{};
    State state_ = State::OFF;
    Reason reason_ = Reason::NONE;
    int32_t origin_ticks_ = 0;
    int32_t target_ticks_ = 0;
    int32_t last_ticks_ = 0;
    int applied_power_ = 0;
    int peak_cA_ = 0;
    int8_t active_enc_sign_ = 1;
    float integrator_ = 0.0f;
    uint32_t started_ms_ = 0;
    uint32_t elapsed_at_end_ms_ = 0;
    uint32_t last_tick_ms_ = 0;
    uint32_t last_output_change_ms_ = 0;
    uint32_t last_regulation_ms_ = 0;
    uint32_t last_current_at_ = 0;
    uint8_t consecutive_misses_ = 0;

    static int absInt(int32_t v) {
        return v < 0 ? int(-int64_t(v)) : int(v);
    }

    static bool freshAt(bool valid, uint32_t at, uint32_t now_ms, uint32_t max_age_ms) {
        return valid && uint32_t(now_ms - at) <= max_age_ms;
    }

    Reason checkSampleSafety(const Config& cfg, const Sample& s, uint32_t now_ms, bool check_travel) const {
        if (s.limit_bits > 3 || s.limit_bits == 3) return Reason::CONFLICTING_LIMITS;
        if ((s.limit_bits & 1U) != 0) return Reason::DIRECTION_LIMIT;

        if (!s.encoder_valid || !s.current_valid || !s.voltage_valid || !s.error_valid || !s.limit_valid) {
            return Reason::SENSOR_FAULT;
        }
        if (!freshAt(s.encoder_valid, s.encoder_at, now_ms, cfg.max_sample_age_ms) ||
            !freshAt(s.current_valid, s.current_at, now_ms, cfg.max_sample_age_ms) ||
            !freshAt(s.voltage_valid, s.voltage_at, now_ms, cfg.max_sample_age_ms) ||
            !freshAt(s.error_valid, s.error_at, now_ms, cfg.max_sample_age_ms) ||
            !freshAt(s.limit_valid, s.limit_at, now_ms, CURRENT_LIMIT_MAX_AGE_MS)) {
            return Reason::STALE_SAMPLE;
        }
        if (s.current_cA < -32768 || s.current_cA > 32767) return Reason::SENSOR_FAULT;
        if (absInt(s.current_cA) >= cfg.trip_cA) return Reason::CURRENT_TRIP;
        if ((s.error_bits & ~safety_contract::ROBOCLAW_WARNING_MASK) != 0) {
            return Reason::CONTROLLER_WARNING;
        }
        if (s.current_limit_cA < safety_contract::ACTUATOR_CURRENT_MIN_ACCEPTED_RAW ||
            s.current_limit_cA > safety_contract::ACTUATOR_CURRENT_TARGET_RAW) {
            return Reason::CURRENT_LIMIT;
        }
        if (s.bus_dV < int32_t(cfg.min_bus_dV) || s.bus_dV > int32_t(cfg.max_bus_dV)) {
            return Reason::VOLTAGE;
        }
        if (check_travel) {
            const int64_t delta = int64_t(s.encoder_ticks) - int64_t(origin_ticks_);
            const int64_t travel = delta < 0 ? -delta : delta;
            if (travel >= int64_t(cfg.max_travel_ticks)) {
                return Reason::TRAVEL_LIMIT;
            }
        }
        return Reason::NONE;
    }

    int fault(Reason r, uint32_t now_ms) {
        elapsed_at_end_ms_ = uint32_t(now_ms - started_ms_);
        applied_power_ = 0;
        integrator_ = 0.0f;
        state_ = State::FAULT;
        reason_ = r;
        return 0;
    }
};

}  // namespace actuator_hold_ctrl
