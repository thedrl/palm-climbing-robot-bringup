#pragma once
// AUTO-GENERATED from safety_contract.json by generate_safety_contract.py.
// Do not edit by hand; edit safety_contract.json and regenerate.
#include <stdint.h>

namespace safety_contract {

constexpr uint32_t ACTUATOR_CURRENT_TARGET_RAW = 800U;
constexpr uint32_t ACTUATOR_CURRENT_MIN_ACCEPTED_RAW = 795U;
constexpr uint32_t ACTUATOR_CURRENT_RAW_SCALE = 100U;
#define SAFETY_ACTUATOR_CURRENT_MIN_A_STR "7.95"
#define SAFETY_ACTUATOR_CURRENT_TARGET_A_STR "8.00"
#define SAFETY_ACTUATOR_CURRENT_RANGE_STR "7.95-8.00 A"

constexpr int ACTUATOR_MANUAL_POWER_DEFAULT = 60;
constexpr int ACTUATOR_MANUAL_POWER_MAX = 60;
constexpr int ACTUATOR_MANUAL_POWER_SCALE = 127;
#define SAFETY_ACTUATOR_MANUAL_POWER_MAX_STR "60"
#define SAFETY_ACTUATOR_MANUAL_POWER_RANGE_STR "1..60"
#define SAFETY_ACTUATOR_MANUAL_POWER_MAX_PCT_STR "47.2%"

constexpr uint32_t ROBOCLAW_WARNING_MASK = 0x03000000U;

struct WheelTuningBound {
    const char* name;
    float min_val;
    float max_val;
};

constexpr WheelTuningBound WHEEL_TUNING_BOUNDS[] = {
    {"vel_gain", 0.05f, 2.0f},
    {"vel_integrator_gain", 0.0f, 15.0f},
    {"vel_integrator_limit", 0.1f, 3.0f},
    {"vel_limit_tolerance", 1.1f, 4.0f},
    {"vel_ramp_rate", 0.5f, 50.0f},
    {"spinout_elec", 10.0f, 300.0f},
    {"spinout_mech", -300.0f, -10.0f},
    {"dc_undervoltage", 30.0f, 44.0f},
    {"dc_overvoltage", 51.0f, 57.0f},
    {"dc_max_pos_current", 5.0f, 60.0f},
    {"dc_max_neg_current", -15.0f, -0.01f},
};
constexpr uint32_t WHEEL_TUNING_BOUND_COUNT = 11U;

}  // namespace safety_contract
