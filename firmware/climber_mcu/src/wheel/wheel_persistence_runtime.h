#pragma once
// Include after wheel_current_limits_runtime.h. Uses the shared wheel_sdo global.
// This explicit command never applies settings, clears errors, or arms a motor.
static bool wheelSaveFreshIdle(int index, WheelCurrentSdoIO& io) {
    const uint32_t sequence=odrive_data[index].heartbeat_sequence;
    const uint32_t began=millis();
    while (uint32_t(millis()-began)<1000) {
        if (io.cancelled()) return false;
        pumpCanOnce();
        if (io.cancelled()) return false;
        if (odrive_data[index].heartbeat_sequence!=sequence) {
            return odrive_data[index].last_heartbeat.Axis_State==ODriveAxisState::AXIS_STATE_IDLE &&
                odrive_data[index].last_heartbeat.Axis_Error==0;
        }
        delay(2);
    }
    return false;
}
static bool wheelSaveErrorsClear(int index, WheelCurrentSdoIO& io) {
    Get_Error_msg_t errors;
    if (io.cancelled() || !io.drain() || io.cancelled() ||
        !odrives[index]->getError(errors,100) || io.cancelled()) return false;
    Serial.printf("Wheel save error snapshot: active=0x%08lX disarm=0x%08lX\n",
        (unsigned long)errors.Active_Errors,(unsigned long)errors.Disarm_Reason);
    return errors.Active_Errors==0 && errors.Disarm_Reason==0;
}
bool saveWheelCurrentLimits(int index) {
    if (index<0 || index>=NUM_LOCAL_ODRIVES) return false;
    WheelCurrentSdoIO io{index};
    if (!wheelSaveFreshIdle(index,io) || !wheelSaveErrorsClear(index,io)) {
        Serial.println("Wheel save blocked: fresh healthy IDLE required; no settings saved.");return false;
    }
    Get_Version_msg_t version;
    if (!io.drain() || io.cancelled() || !odrives[index]->getVersion(version,100) || io.cancelled() ||
        !odrive_sdo::supportedVersion(version)) {
        Serial.println("Wheel save blocked: supported ODrive firmware/hardware not verified.");return false;
    }
    uint32_t commit=0;
    odrive_sdo::Endpoints endpoints;
    if (!wheel_sdo.readU32(io,LOCAL_ODRIVE_NODE_ID,odrive_sdo::COMMIT_ENDPOINT,commit) ||
        !odrive_sdo::resolveEndpoints(version,commit,endpoints)) {
        Serial.println("Wheel save blocked: known firmware commit not verified.");return false;
    }
    float soft=NAN,hard=NAN;
    if (!wheel_sdo.readFloat(io,LOCAL_ODRIVE_NODE_ID,endpoints.current.soft,soft) ||
        !wheel_sdo.readFloat(io,LOCAL_ODRIVE_NODE_ID,endpoints.current.hard,hard)) {
        Serial.println("Wheel save blocked: current limit read failed.");return false;
    }
    const uint16_t first=endpoints.startup_first;
    uint8_t flags[5]={255,255,255,255,255};
    for (unsigned i=0;i<5;++i) {
        if (!first || !wheel_sdo.readBool(io,LOCAL_ODRIVE_NODE_ID,first+i,flags[i])) {
            Serial.printf("Wheel save blocked: startup flag endpoint %u not verified.\n",unsigned(first+i));return false;
        }
    }
    Serial.printf("Wheel save snapshot: firmware=0.6.%u commit=0x%08lX soft=%.2f A hard=%.2f A\n",
        unsigned(version.Fw_Version_Revision),(unsigned long)commit,soft,hard);
    Serial.printf("Wheel save startup flags: motor_cal=%u index_search=%u encoder_cal=%u closed_loop=%u homing=%u\n",
        unsigned(flags[0]),unsigned(flags[1]),unsigned(flags[2]),unsigned(flags[3]),unsigned(flags[4]));
    if (!wheel_persistence::validSnapshot(soft,hard,flags)) {
        Serial.println("Wheel save blocked: require existing 35/50 A and all startup motion flags OFF. No settings changed.");return false;
    }
    // Recheck current values and fresh status after the startup reads. No current
    // write or implicit apply is permitted in this persistence-only command.
    if (!wheel_sdo.readFloat(io,LOCAL_ODRIVE_NODE_ID,endpoints.current.soft,soft) ||
        !wheel_sdo.readFloat(io,LOCAL_ODRIVE_NODE_ID,endpoints.current.hard,hard) ||
        !wheel_persistence::validSnapshot(soft,hard,flags) ||
        !wheelSaveFreshIdle(index,io) || !wheelSaveErrorsClear(index,io) ||
        !io.drain() || io.cancelled() ||
        odrive_data[index].last_heartbeat.Axis_State!=ODriveAxisState::AXIS_STATE_IDLE ||
        odrive_data[index].last_heartbeat.Axis_Error!=0) {
        Serial.println("Wheel save blocked: final checks cancelled or changed; no settings saved.");return false;
    }
    // Reboot Action=1 is supported since ODrive 0.6.9. Call once only: a lost
    // acknowledgment or disconnect must never cause automatic repeated saves.
    const bool sent=odrives[index]->reset(ODriveCAN::SaveConfiguration);
    if (!sent) {
        Serial.println("Wheel save transmission failed; persistence NOT verified.");return false;
    }
    Serial.println("Wheel configuration save requested once; ODrive reset expected. Persistence NOT yet verified.");
    Serial.println("After CAN is ready, use 'w0 current' to verify 35/50 A before any apply or movement.");
    return true;
}
