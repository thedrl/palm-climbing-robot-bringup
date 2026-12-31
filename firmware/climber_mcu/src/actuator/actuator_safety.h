#pragma once

#include "actuator_persistence.h"

namespace actuator_safety {

struct CommandClassification {
    bool touches_actuator = false;
    bool normal_manual = false;
    bool explicit_stop = false;
    bool is_hold_command = false;
    bool preserves_hold = false;
};

// Pure classification of serial commands for foreground/background arbitration.
// Ensures non-motion commands (config, limits, current save, voltage) never
// suspend idle state or masquerade as motion commands.
CommandClassification classifyCommand(const char* command);

// Human-readable reason string for any non-VERIFIED persistence result.
const char* persistenceFailureReason(actuator_persistence::Result result);

}  // namespace actuator_safety
