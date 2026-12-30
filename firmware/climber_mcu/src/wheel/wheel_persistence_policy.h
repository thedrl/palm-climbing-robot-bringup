#pragma once
#include <stdint.h>
#include <math.h>
#include "odrive_sdo.h"

namespace wheel_persistence {
inline bool validSnapshot(float soft, float hard, const uint8_t flags[5]) {
    if (!isfinite(soft) || !isfinite(hard) || soft != 35.0f || hard != 50.0f) return false;
    for (unsigned i = 0; i < 5; ++i) if (flags[i] != 0) return false;
    return true;
}
}
