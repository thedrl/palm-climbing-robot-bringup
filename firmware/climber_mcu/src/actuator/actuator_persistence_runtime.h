#pragma once
#include "../safety_contract.h"
#include "actuator_persistence.h"
#include "actuator_safety.h"
#include "roboclaw_packet.h"
// Include after actuatorStop, all actuator guards, and telemetry adapters are
// defined. Caller must use a foreground ActuatorCommandScope with touches=false.
// No call here clears a prior fault, stops/starts a motor, or changes a setting.
namespace actuator_persistence_runtime {
static bool nvm_attempted=false;
struct IO {
    bool eligible()const{
        return actuator_motor_channel==1&&actuator_telemetry.foreground&&actuator_telemetry.known_idle&&
            !actuator_telemetry.manual&&actuator_telemetry.command_power==0&&!actuator_telemetry.fault&&
            !actuator_current_guard.failed()&&!actuator_voltage_guard.failed();
    }
    bool attempted()const{return nvm_attempted;}
    bool cancelled()const{return Serial.available()>0||!Serial;}
    uint32_t nowMs()const{return millis();}
    void waitMs(uint32_t ms){pumpCanOnce();delay(ms);}
    static roboclaw_packet::UartPort port(){
        return makeRoboClawPort([](void*){return Serial.available()>0||!Serial;});
    }
    // This separate allowlist permits only the snapshot/idle reads needed by
    // the explicit save command; it does not broaden background telemetry.
    bool read(uint8_t cmd,uint8_t count,uint8_t*out){
        if(!((cmd==135||cmd==136)&&count==8)&&!((cmd==59||cmd==75)&&count==5)&&
           !(cmd==99&&count==2)&&!(cmd==15&&count==1)&&!((cmd==48||cmd==49||cmd==90)&&count==4))return false;
        return roboclaw_packet::readFixed(port(),roboclaw_addr,cmd,count,out,30000);
    }
    bool readVersion(char(&text)[49]){
        return roboclaw_packet::readCString(port(),roboclaw_addr,21,text,sizeof(text),50000);
    }
    bool capture(actuator_persistence::Snapshot&s){
        return readVersion(s.version)&&read(135,8,s.current)&&read(136,8,s.current+8)&&
            read(59,5,s.voltage)&&read(99,2,s.config)&&read(75,5,s.pins)&&read(15,1,&s.timeout);
    }
    bool stopped(){
        uint8_t pwm[4]={},current[4]={},status[4]={};
        if(!read(48,4,pwm)||!read(49,4,current)||!read(90,4,status))return false;
        // M2 is physically unused; its known idle-current offset is not a fault.
        // Actual PWM must still be zero on BOTH channels. M1 current is exact 0.
        return pwm[0]==0&&pwm[1]==0&&pwm[2]==0&&pwm[3]==0&&current[0]==0&&current[1]==0&&
            (actuator_persistence::be32(status)&~safety_contract::ROBOCLAW_WARNING_MASK)==0;
    }
    actuator_persistence::SendResult saveOnce(){
        using namespace actuator_persistence;
        const roboclaw_packet::UartPort p=port();
        if(cancelled()||nvm_attempted||!roboclaw_packet::drainRx(p)||RoboSerial.availableForWrite()<8)return SendResult::NOT_SENT;
        uint8_t packet[8];savePacket(roboclaw_addr,packet);
        if(cancelled())return SendResult::NOT_SENT;
        nvm_attempted=true; // latch BEFORE the irreversible write; no retry on ambiguity.
        actuator_telemetry.known_idle=false;
        actuator_telemetry.invalidate();
        roboclaw_safety_timeout_ok=false; // controller reset invalidates cached acknowledgement.
        if(RoboSerial.write(packet,sizeof(packet))!=sizeof(packet))return SendResult::UNCERTAIN;
        const uint32_t began=micros();
        while(uint32_t(micros()-began)<250000){
            if(cancelled())return SendResult::UNCERTAIN;
            if(RoboSerial.available())return RoboSerial.read()==0xFF?SendResult::ACKNOWLEDGED:SendResult::UNCERTAIN;
            delayMicroseconds(50);
        }
        return SendResult::UNCERTAIN;
    }
};
}
bool saveActuatorCurrentLimits(){
    using namespace actuator_persistence;
    actuator_persistence_runtime::IO io;Snapshot before,after;
    const Result result=save(io,before,after);
    if(result==Result::VERIFIED){
        Serial.printf("Actuator current settings saved; post-save M1 limit=%.2f A, regen/min raw=0x%08lX. M2/voltage/config/pins/timeout unchanged. No movement. Press Stop before moving.\n",
            be32(after.current)/100.0f,(unsigned long)be32(after.current+4));
        return true;
    }
    actuator_telemetry.fault=true;
    actuator_telemetry.drain_required=true;
    actuator_telemetry.invalidate();
    Serial.printf("Actuator current save blocked/unverified: %s. Press Stop.\n",
        actuator_safety::persistenceFailureReason(result));
    return false;
}
