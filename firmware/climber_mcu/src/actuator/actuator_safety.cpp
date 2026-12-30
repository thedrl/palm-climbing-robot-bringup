#include "../safety_contract.h"
#include "actuator_safety.h"

#include <string.h>

namespace actuator_safety {

namespace {

inline bool startsWith(const char* text, const char* prefix) {
    return strncmp(text, prefix, strlen(prefix)) == 0;
}

inline bool equals(const char* a, const char* b) {
    return strcmp(a, b) == 0;
}

}  // namespace

CommandClassification classifyCommand(const char* command) {
    CommandClassification result{};
    if (command == nullptr) {
        return result;
    }
    const bool is_non_motion_act =
        startsWith(command, "act power") ||
        equals(command, "act diag") ||
        equals(command, "act config") ||
        equals(command, "act limits") ||
        equals(command, "act current save") ||
        equals(command, "act voltage") ||
        equals(command, "act voltage apply") ||
        startsWith(command, "act voltage restore-min");

    result.touches_actuator = (startsWith(command, "act ") && !is_non_motion_act) || equals(command, "start");
    result.normal_manual = equals(command, "act fwd") || equals(command, "act rev");
    result.explicit_stop = equals(command, "act stop") || equals(command, "stop") ||
                           equals(command, "s") || equals(command, "estop");
    return result;
}

const char* persistenceFailureReason(actuator_persistence::Result result) {
    switch (result) {
        case actuator_persistence::Result::PRECONDITION:
            return "need prior acknowledged Stop, healthy guards, M1 selected";
        case actuator_persistence::Result::CANCELLED:
            return "USB input/disconnect; save may have occurred if already sent";
        case actuator_persistence::Result::READ_FAILED:
            return "snapshot read failed; no save sent";
        case actuator_persistence::Result::UNSUPPORTED:
            return "requires USB Roboclaw 2x7A v4.4.8; no save sent";
        case actuator_persistence::Result::UNSAFE_STARTUP:
            return "requires known packet config 0x0063 and all input modes zero; reset could start motion, no save sent";
        case actuator_persistence::Result::CURRENT_NOT_PREPARED:
            return "M1 current limit must already be " SAFETY_ACTUATOR_CURRENT_RANGE_STR "; no save sent";
        case actuator_persistence::Result::NOT_STOPPED:
            return "zero PWM/M1 current and healthy status not confirmed";
        case actuator_persistence::Result::ALREADY_ATTEMPTED:
            return "one save was already attempted this ESP boot; no resend";
        case actuator_persistence::Result::TRANSMIT_FAILED:
            return "save packet not transmitted";
        case actuator_persistence::Result::ACK_UNCERTAIN:
            return "settings match but save ACK missing; persistence unverified, no resend";
        case actuator_persistence::Result::RECONNECT_FAILED:
            return "post-save readback timed out; persistence unverified, no resend";
        case actuator_persistence::Result::CHANGED:
            return "post-save settings changed; persistence unverified, no resend";
        default:
            return "unknown";
    }
}

}  // namespace actuator_safety
