#pragma once
#include <stdint.h>

// Hardware-independent prototype. No UART, configuration writes, or motion IO.
namespace actuator_hold {

enum class State { OFF, ACTIVE, FAULT };
enum class Reason {
    NONE, OPERATOR_STOP, INVALID_CONFIG, START_WHILE_ACTIVE, SESSION_EXHAUSTED,
    DISCONNECTED, CLOCK_REWIND, LEASE_EXPIRED, DURATION_EXPIRED,
    INVALID_SAMPLE, STALE_SAMPLE, SAMPLE_REWIND, SAMPLE_CHANGED_WITHOUT_TIMESTAMP,
    CURRENT_TRIP, CONTROLLER_WARNING, CURRENT_LIMIT, VOLTAGE,
    UNUSED_CHANNEL_ACTIVE, BASELINE_NOT_ZERO, CONFLICTING_LIMITS,
    DIRECTION_LIMIT, TRAVEL_LIMIT, PWM_DIRECTION
};

struct Config {
    int direction = 0;                 // Explicit physical inward direction: +1/-1.
    int target_cA = 0, trip_cA = 0;     // Magnitude, not measured grip force.
    int max_power = 0, step_power = 0; // Command scale 0..127; ceiling <=60.
    int baseline_current_cA = 0;       // Selected idle and unused channel allowance.
    int32_t max_travel_ticks = 0;      // Absolute excursion from captured encoder.
    uint32_t min_bus_dV = 0, max_bus_dV = 0;
    uint32_t sample_age_ms = 0, regulation_ms = 0;
    uint32_t lease_ms = 0, duration_ms = 0;
};

template<class T> struct Reading {
    bool valid = false;
    uint32_t at = 0;
    T value = T();
};

struct Sample {
    Reading<int32_t> current_cA, other_current_cA;
    Reading<int32_t> pwm, other_pwm;    // Signed raw RoboClaw PWM, -32768..32767.
    Reading<int32_t> bus_dV, encoder;
    Reading<uint32_t> error, current_limit_cA;
    Reading<uint8_t> limits;           // bit0: positive limit; bit1: negative limit.
};

struct Output {
    State state = State::OFF;
    Reason reason = Reason::NONE;
    int requested_power = 0;
    uint32_t session = 0;
};

inline bool validConfig(const Config& c) {
    return (c.direction == 1 || c.direction == -1) &&
        c.target_cA > 0 && c.target_cA < c.trip_cA && c.trip_cA <= 795 &&
        c.max_power >= 1 && c.max_power <= 60 &&
        c.step_power >= 1 && c.step_power <= 8 && c.step_power <= c.max_power &&
        c.baseline_current_cA >= 0 && c.baseline_current_cA <= 50 && c.baseline_current_cA < c.target_cA &&
        c.max_travel_ticks > 0 && c.min_bus_dV > 0 &&
        c.max_bus_dV > c.min_bus_dV && c.max_bus_dV <= 65535 &&
        uint64_t(c.max_bus_dV) * uint64_t(c.max_power) <= uint64_t(120) * 127 &&
        c.sample_age_ms > 0 && c.regulation_ms > 0 &&
        c.regulation_ms <= c.sample_age_ms && c.sample_age_ms <= c.lease_ms &&
        c.lease_ms <= c.duration_ms && c.duration_ms <= 8000;
}

class Policy {
public:
    Output output() const { return out_; }
    int32_t capturedEncoder() const { return origin_; }

    // A successful explicit start allocates a new token. Never accepts a token
    // supplied by a host. Stop/fault invalidates it, and IDs never wrap/reuse.
    Output start(const Config& c, const Sample& s, uint32_t now, bool connected) {
        if (out_.state == State::FAULT) return out_;
        if (out_.state == State::ACTIVE) return fault(Reason::START_WHILE_ACTIVE);
        if (!validConfig(c)) return fault(Reason::INVALID_CONFIG);
        if (!connected) return fault(Reason::DISCONNECTED);
        config_ = c;
        const Reason bad = safety(s, now, true);
        if (bad != Reason::NONE) return fault(bad);
        if (next_session_ == UINT32_MAX) return fault(Reason::SESSION_EXHAUSTED);
        ++next_session_;
        origin_ = s.encoder.value;
        last_ = s;
        began_ = renewed_ = last_now_ = last_regulation_ = last_output_change_ = now;
        magnitude_ = 0;
        out_.state = State::ACTIVE;
        out_.reason = Reason::NONE;
        out_.session = next_session_;
        out_.requested_power = 0; // Never energize from the baseline sample.
        return out_;
    }

    // Explicit Stop acknowledges a fault but cannot start/restart anything.
    // Retain next_session_ so old keepalives remain invalid after a new start.
    Output stop() {
        magnitude_ = 0;
        out_.state = State::OFF;
        out_.reason = Reason::OPERATOR_STOP;
        out_.requested_power = 0;
        out_.session = 0;
        return out_;
    }

    Output disconnected() {
        return out_.state == State::ACTIVE ? fault(Reason::DISCONNECTED) : out_;
    }

    // Renewal never changes requested power. Check expiry BEFORE renewal,
    // including cached sample freshness, even if no control tick has occurred.
    Output keepalive(uint32_t session, uint32_t now, bool connected) {
        if (out_.state != State::ACTIVE) return out_;
        Reason bad = timing(now, connected);
        if (bad == Reason::NONE) bad = safety(last_, now, false);
        if (bad != Reason::NONE) return fault(bad);
        if (session == out_.session) renewed_ = now;
        return out_;
    }

    Output tick(const Sample& s, uint32_t now, bool connected) {
        if (out_.state != State::ACTIVE) return out_;
        Reason bad = timing(now, connected);
        // Safety is evaluated even for duplicate/replayed current samples.
        if (bad == Reason::NONE) bad = safety(s, now, false);
        if (bad == Reason::NONE) bad = chronology(s);
        if (bad != Reason::NONE) return fault(bad);

        const bool new_current = s.current_cA.at != last_.current_cA.at;
        last_ = s;
        const int previous_magnitude = magnitude_;
        if (new_current) {
            const int64_t current = magnitude(s.current_cA.value);
            if (current > config_.target_cA) {
                // Reductions do not wait for the normal increase interval.
                magnitude_ = magnitude_ > config_.step_power ? magnitude_ - config_.step_power : 0;
                last_regulation_ = now;
            } else if (current < config_.target_cA &&
                       elapsed(now, last_regulation_) >= config_.regulation_ms &&
                       elapsed(s.current_cA.at, last_output_change_) > 0 &&
                       elapsed(s.current_cA.at, last_output_change_) < 0x80000000UL) {
                // Do not stack increases using delayed samples that predate
                // our preceding output change, even if their times advance.
                const int next = magnitude_ + config_.step_power;
                magnitude_ = next < config_.max_power ? next : config_.max_power;
                last_regulation_ = now;
            }
        }
        if (magnitude_ != previous_magnitude) last_output_change_ = now;
        out_.requested_power = config_.direction * magnitude_;
        return out_;
    }

private:
    Config config_;
    Sample last_;
    Output out_;
    uint32_t next_session_ = 0, began_ = 0, renewed_ = 0;
    uint32_t last_now_ = 0, last_regulation_ = 0, last_output_change_ = 0;
    int32_t origin_ = 0;
    int magnitude_ = 0;

    static uint32_t elapsed(uint32_t now, uint32_t then) { return now - then; }
    static int64_t magnitude(int32_t x) { return x < 0 ? -int64_t(x) : int64_t(x); }
    Output fault(Reason reason) {
        magnitude_ = 0;
        out_.state = State::FAULT;
        out_.reason = reason;
        out_.requested_power = 0;
        out_.session = 0;
        return out_;
    }
    Reason timing(uint32_t now, bool connected) {
        if (!connected) return Reason::DISCONNECTED;
        if (elapsed(now, last_now_) >= 0x80000000UL) return Reason::CLOCK_REWIND;
        last_now_ = now;
        if (elapsed(now, began_) >= config_.duration_ms) return Reason::DURATION_EXPIRED;
        if (elapsed(now, renewed_) >= config_.lease_ms) return Reason::LEASE_EXPIRED;
        return Reason::NONE;
    }
    template<class T> Reason freshness(const Reading<T>& r, uint32_t now) const {
        if (!r.valid) return Reason::INVALID_SAMPLE;
        if (elapsed(now, r.at) > config_.sample_age_ms) return Reason::STALE_SAMPLE;
        return Reason::NONE;
    }
    template<class T> static Reason forward(const Reading<T>& a, const Reading<T>& b) {
        if (elapsed(a.at, b.at) >= 0x80000000UL) return Reason::SAMPLE_REWIND;
        if (a.at == b.at && a.value != b.value) return Reason::SAMPLE_CHANGED_WITHOUT_TIMESTAMP;
        return Reason::NONE;
    }
    Reason safety(const Sample& s, uint32_t now, bool baseline) const {
#define HOLD_FRESH(field) do { const Reason r = freshness(s.field, now); if (r != Reason::NONE) return r; } while (0)
        HOLD_FRESH(current_cA); HOLD_FRESH(other_current_cA);
        HOLD_FRESH(pwm); HOLD_FRESH(other_pwm); HOLD_FRESH(bus_dV);
        HOLD_FRESH(encoder); HOLD_FRESH(error); HOLD_FRESH(current_limit_cA); HOLD_FRESH(limits);
#undef HOLD_FRESH
        if (s.current_cA.value < -32768 || s.current_cA.value > 32767 ||
            s.other_current_cA.value < -32768 || s.other_current_cA.value > 32767 ||
            s.pwm.value < -32768 || s.pwm.value > 32767 ||
            s.other_pwm.value < -32768 || s.other_pwm.value > 32767 || s.limits.value > 3)
            return Reason::INVALID_SAMPLE;
        if (magnitude(s.current_cA.value) >= config_.trip_cA) return Reason::CURRENT_TRIP;
        if (s.error.value & ~uint32_t(0x03000000)) return Reason::CONTROLLER_WARNING;
        if (s.current_limit_cA.value < 795 || s.current_limit_cA.value > 800)
            return Reason::CURRENT_LIMIT;
        if (s.bus_dV.value < int32_t(config_.min_bus_dV) || s.bus_dV.value > int32_t(config_.max_bus_dV))
            return Reason::VOLTAGE;
        if (s.other_pwm.value != 0 || magnitude(s.other_current_cA.value) > config_.baseline_current_cA)
            return Reason::UNUSED_CHANNEL_ACTIVE;
        if (s.limits.value == 3) return Reason::CONFLICTING_LIMITS;
        if (s.limits.value & (config_.direction > 0 ? 1 : 2)) return Reason::DIRECTION_LIMIT;
        if (baseline && (s.pwm.value != 0 || magnitude(s.current_cA.value) > config_.baseline_current_cA))
            return Reason::BASELINE_NOT_ZERO;
        if (!baseline) {
            const int64_t delta = int64_t(s.encoder.value) - int64_t(origin_);
            const int64_t travel = delta < 0 ? -delta : delta;
            if (travel >= config_.max_travel_ticks) return Reason::TRAVEL_LIMIT;
            if ((s.pwm.value < 0 && config_.direction > 0) || (s.pwm.value > 0 && config_.direction < 0))
                return Reason::PWM_DIRECTION;
        }
        return Reason::NONE;
    }
    Reason chronology(const Sample& s) const {
#define HOLD_FORWARD(field) do { const Reason r = forward(s.field, last_.field); if (r != Reason::NONE) return r; } while (0)
        HOLD_FORWARD(current_cA); HOLD_FORWARD(other_current_cA);
        HOLD_FORWARD(pwm); HOLD_FORWARD(other_pwm); HOLD_FORWARD(bus_dV);
        HOLD_FORWARD(encoder); HOLD_FORWARD(error); HOLD_FORWARD(current_limit_cA); HOLD_FORWARD(limits);
#undef HOLD_FORWARD
        return Reason::NONE;
    }
};
} // namespace actuator_hold
