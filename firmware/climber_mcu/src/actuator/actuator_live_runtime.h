#pragma once
#include "roboclaw_packet.h"
#include "actuator_safety.h"
// Read-only, fixed-deadline packet queries. No library retry loop and no writes
// to motor/current-limit/configuration registers from the telemetry path.
inline roboclaw_packet::UartPort makeRoboClawPort(bool (*cancelled_fn)(void*) = nullptr) {
    return roboclaw_packet::UartPort{
        [](void*) -> int { return RoboSerial.availableForWrite(); },
        [](void*) -> int { return RoboSerial.available(); },
        [](void*) -> int { return RoboSerial.read(); },
        [](void*, const uint8_t* data, size_t len) -> size_t { return RoboSerial.write(data, len); },
        [](void*) -> uint32_t { return uint32_t(micros()); },
        [](void*) { delayMicroseconds(50); },
        cancelled_fn,
        nullptr,
    };
}

struct ActuatorLiveIO {
    uint32_t now()const{return millis();}
    bool inputPending()const{return Serial.available()>0 || !Serial;}
    uint8_t limitBits()const{
        return uint8_t((digitalRead(PIN_ACT_LIMIT_OUT)==LOW?1:0) |
                       (digitalRead(PIN_ACT_LIMIT_IN)==LOW?2:0));
    }
    bool writeIfRoom(const char*p,int n)const{return live_telemetry_io.writeIfRoom(p,n);}
    bool readFailed(uint8_t cmd,uint8_t received,uint8_t expected,const char*reason)const{
        // Failure reporting must not delay Stop when the USB reader stalls.
        // Drop this detail if the FIFO is full; the caller retains validity/fault state.
        char line[64];
        const int n=snprintf(line,sizeof(line),"RoboClaw cmd=%u: %s, bytes=%u/%u\n",cmd,reason,received,expected);
        if(n>0 && n<int(sizeof(line)))live_telemetry_io.writeIfRoom(line,n);
        return false;
    }
    bool readOnce(uint8_t cmd,uint8_t count,uint8_t*out)const{
        if(!((cmd==49||cmd==48||cmd==90)&&count==4) && !(cmd==24&&count==2) && !((cmd==135||cmd==136)&&count==8) && !(cmd==59&&count==5) && !(cmd==99&&count==2) && !((cmd==16||cmd==17)&&count==5))return false;
        roboclaw_packet::Error err;
        if(!roboclaw_packet::readFixed(makeRoboClawPort(),roboclaw_addr,cmd,count,out,12000,&err)){
            return readFailed(cmd,err.received,err.expected,err.reason);
        }
        return true;
    }
} actuator_live_io;

// Other actuator procedures have their own stopping/watchdog rules. Background
// UART queries are suspended throughout those procedures and afterwards until
// an explicit Stop confirms both channels. Normal manual fwd/rev is monitored.
struct ActuatorCommandScope {
    bool touches,normal,explicit_stop,is_hold,preserves_hold;
    ActuatorCommandScope(const String&command){
        const actuator_safety::CommandClassification cls=actuator_safety::classifyCommand(command.c_str());
        touches=cls.touches_actuator;
        normal=cls.normal_manual;
        explicit_stop=cls.explicit_stop;
        is_hold=cls.is_hold_command;
        preserves_hold=cls.preserves_hold;
        if(preserves_hold)return;
        if(!is_hold){
            actuator_current_guard.beginCommand();
            actuator_voltage_guard.beginCommand();
        }
        actuator_telemetry.foreground=true;
        actuator_telemetry.manual=normal;
        if(touches && !is_hold){actuator_telemetry.known_idle=false;if(!normal)actuator_telemetry.invalidate();}
    }
    ~ActuatorCommandScope(){
        if(preserves_hold)return;
        actuator_telemetry.foreground=false;
        actuator_telemetry.manual=actuator_telemetry.hold_active;
        if(touches && !normal && !explicit_stop && !is_hold)actuator_telemetry.known_idle=false;
        if(explicit_stop){
            actuator_telemetry.explicitStop();
            if(actuator_telemetry.known_idle){actuator_current_guard.acknowledgeStop();actuator_voltage_guard.acknowledgeStop();}
        }
    }
};
