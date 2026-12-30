#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "odrive_sdo.h"

namespace wheel_current {
constexpr float SOFT_AMPS = 35.0f;
constexpr float HARD_AMPS = 50.0f;
using Map = odrive_sdo::CurrentMap;
inline bool close(float actual, float wanted) {
    return isfinite(actual) && actual == wanted; // 35 and 50 are exactly representable.
}
struct Result {
    float before_soft = NAN, before_hard = NAN, soft = NAN, hard = NAN;
    bool hard_changed = false;
    const char* failure = "unverified";
};
// IO implements read/write float, idleReady, awaitReady. No arming, clearing,
// saving or reboot action is available to this policy.
template<class IO> bool apply(IO& io, Map map, Result& r) {
    r = {};
    if (!map.soft || !map.hard || !io.idleReady()) { r.failure = "fresh IDLE required"; return false; }
    if (!io.read(map.soft, r.before_soft) || !io.read(map.hard, r.before_hard) ||
        !isfinite(r.before_soft) || !isfinite(r.before_hard) || r.before_soft <= 0 || r.before_hard <= 0) {
        r.failure = "current limit read failed";
        return false;
    }
    // Lower an excessive soft limit before lowering the hard limit. If the
    // existing soft limit is below target, raise it only after hard is set.
    if (r.before_soft > SOFT_AMPS &&
        (!io.idleReady() || !io.write(map.soft, SOFT_AMPS))) { r.failure = "soft limit write failed"; return false; }
    if (!close(r.before_hard, HARD_AMPS)) {
        if (!io.idleReady() || !io.write(map.hard, HARD_AMPS)) { r.failure = "hard limit write failed"; return false; }
        r.hard_changed = true;
    }
    // Hard-limit changes can briefly assert INITIALIZING; require the normal
    // fresh error/heartbeat checks to settle without clearing any error.
    if (!io.awaitReady(r.hard_changed)) { r.failure = "ODrive not ready after limits"; return false; }
    float verified_hard = NAN;
    if (!io.read(map.hard, verified_hard) || !close(verified_hard, HARD_AMPS)) { r.failure = "50 A hard limit not verified"; return false; }
    if (r.before_soft < SOFT_AMPS &&
        (!io.idleReady() || !io.write(map.soft, SOFT_AMPS))) { r.failure = "soft limit write failed"; return false; }
    if (!io.read(map.soft, r.soft) || !io.read(map.hard, r.hard) ||
        !close(r.soft, SOFT_AMPS) || !close(r.hard, HARD_AMPS) || !io.idleReady()) {
        r.failure = "35 A / 50 A readback not verified";
        return false;
    }
    r.failure = nullptr;
    return true;
}
}
