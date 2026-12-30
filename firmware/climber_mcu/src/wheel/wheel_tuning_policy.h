#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "../safety_contract.h"
#include "odrive_sdo.h"

namespace wheel_tuning {

constexpr float VEL_GAIN = 0.5f;
constexpr float VEL_INTEGRATOR_GAIN = 2.5f;
constexpr float VEL_INTEGRATOR_LIMIT = 1.2f;
constexpr float VEL_LIMIT_TOLERANCE = 2.5f;
constexpr float VEL_RAMP_RATE = 10.0f;
constexpr float SPINOUT_MECH_THRESH = -80.0f;
constexpr float SPINOUT_ELEC_THRESH = 80.0f;

using Map = odrive_sdo::TuningMap;

struct ParamField {
    const char* name;
    uint16_t Map::*field;
};

inline bool lookupParam(const char* name, const Map& map,
                        uint16_t& endpoint_out, float& min_out, float& max_out) {
    if (!name || !*name) return false;
    static constexpr ParamField FIELDS[] = {
        {"vel_gain", &Map::vel_gain},
        {"vel_integrator_gain", &Map::vel_integrator_gain},
        {"vel_integrator_limit", &Map::vel_integrator_limit},
        {"vel_limit_tolerance", &Map::vel_limit_tolerance},
        {"vel_ramp_rate", &Map::vel_ramp_rate},
        {"spinout_elec", &Map::spinout_elec_thresh},
        {"spinout_mech", &Map::spinout_mech_thresh},
        {"dc_undervoltage", &Map::dc_undervoltage},
        {"dc_overvoltage", &Map::dc_overvoltage},
        {"dc_max_pos_current", &Map::dc_max_pos_current},
        {"dc_max_neg_current", &Map::dc_max_neg_current},
    };
    static_assert(sizeof(FIELDS) / sizeof(FIELDS[0]) == safety_contract::WHEEL_TUNING_BOUND_COUNT,
                  "wheel_tuning::FIELDS out of sync with safety_contract::WHEEL_TUNING_BOUNDS");
    for (const auto& entry : FIELDS) {
        if (strcmp(name, entry.name) == 0) {
            const uint16_t ep = map.*(entry.field);
            if (ep == 0) return false;
            for (uint32_t i = 0; i < safety_contract::WHEEL_TUNING_BOUND_COUNT; ++i) {
                if (strcmp(name, safety_contract::WHEEL_TUNING_BOUNDS[i].name) == 0) {
                    endpoint_out = ep;
                    min_out = safety_contract::WHEEL_TUNING_BOUNDS[i].min_val;
                    max_out = safety_contract::WHEEL_TUNING_BOUNDS[i].max_val;
                    return true;
                }
            }
            return false;
        }
    }
    return false;
}

inline bool validateValue(float value, float min_val, float max_val) {
    return isfinite(value) && value >= min_val && value <= max_val;
}

inline bool closeEnough(float actual, float target) {
    return isfinite(actual) && isfinite(target) && fabsf(actual - target) <= 1e-3f;
}

}  // namespace wheel_tuning
