// Host-only transport and protocol regression tests. No hardware is accessed.
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <iostream>
#include <string>
#include <vector>
#include <deque>
#include <map>
#include <sstream>
#include "actuator_live_telemetry.h"

static unsigned checks=0;
#define CHECK(x) do {++checks;if(!(x)){std::cerr<<__LINE__<<": " #x "\n";exit(1);}}while(0)
static uint32_t fake_us=0;
uint32_t micros(){return fake_us;}
uint32_t millis(){return fake_us/1000;}
void delayMicroseconds(unsigned us){fake_us+=us;}
static const int PIN_ACT_LIMIT_OUT=10,PIN_ACT_LIMIT_IN=11,LOW=0;
static uint8_t limit_bits=0;
int digitalRead(int pin){return (limit_bits&(pin==PIN_ACT_LIMIT_OUT?1:2))?LOW:1;}
struct FakeUsb {
    bool connected=true;int pending=0;
    int available()const{return pending;}
    operator bool()const{return connected;}
} Serial;
struct FakeUsbOut {
    bool room=true;
    std::vector<std::string> lines;
    bool writeIfRoom(const char*p,int n){if(!room)return false;lines.emplace_back(p,size_t(n));return true;}
} live_telemetry_io;
static uint16_t crcByte(uint16_t crc,uint8_t b){
    crc^=uint16_t(b)<<8;
    for(int i=0;i<8;++i)crc=(crc&0x8000)?uint16_t((crc<<1)^0x1021):uint16_t(crc<<1);
    return crc;
}
struct FakeUart {
    std::deque<uint8_t> rx;
    std::vector<uint8_t> commands;
    std::map<uint8_t,std::vector<uint8_t>> replies;
    int tx_space=128,bad_crc=-1,truncate=-1,pending_after=-1;
    int availableForWrite(){return tx_space;}
    int available(){return int(rx.size());}
    int read(){if(rx.empty())return -1;int b=rx.front();rx.pop_front();return b;}
    size_t write(const uint8_t*p,size_t n){
        CHECK(n==2); // All telemetry packets are read-only address+command.
        CHECK(p[0]==0x80);commands.push_back(p[1]);
        std::vector<uint8_t> data=replies[p[1]];
        uint16_t crc=crcByte(crcByte(0,p[0]),p[1]);
        for(uint8_t b:data)crc=crcByte(crc,b);
        if(p[1]==bad_crc)crc^=1;
        data.push_back(uint8_t(crc>>8));data.push_back(uint8_t(crc));
        if(p[1]==truncate)data.resize(data.size()/2);
        for(uint8_t b:data)rx.push_back(b);
        if(p[1]==pending_after)Serial.pending=1;
        return n;
    }
} RoboSerial;
uint8_t roboclaw_addr=0x80;
struct String {
    std::string s;
    String(const char*p):s(p){}
    const char* c_str()const{return s.c_str();}
    bool startsWith(const char*p)const{return s.compare(0,strlen(p),p)==0;}
    bool operator==(const char*p)const{return s==p;}
    bool operator!=(const char*p)const{return s!=p;}
};
struct FakeGuard{void beginCommand(){}void acknowledgeStop(){}} actuator_current_guard,actuator_voltage_guard;
actuator_live::Telemetry actuator_telemetry;
#include "actuator_live_runtime.h"

static void reset(){
    fake_us=0;Serial=FakeUsb{};RoboSerial=FakeUart{};live_telemetry_io=FakeUsbOut{};limit_bits=0;
    RoboSerial.replies[49]={0xfc,0xa6,0,97}; // -858cA, +97cA
    RoboSerial.replies[48]={0,0,0,0};
    RoboSerial.replies[24]={0,240};
    RoboSerial.replies[90]={2,0,0,0};
    RoboSerial.replies[135]={0,0,3,31,0,0,0,0};
    RoboSerial.replies[136]=RoboSerial.replies[135];
    RoboSerial.replies[16]={0x80,0,0,0,2};
    RoboSerial.replies[17]={0x7f,0xff,0xff,0xff,0};
}
static void tick(actuator_live::Telemetry&t,uint32_t ms,uint8_t channel=1){fake_us=ms*1000;t.tick(ms,3,channel,actuator_live_io);}
static std::vector<std::string> split(const std::string&s){
    std::vector<std::string> out;std::istringstream stream(s);std::string part;
    while(std::getline(stream,part,','))out.push_back(part);
    return out;
}
static std::string record(){
    std::string result;unsigned expected=0,total=0;
    for(const std::string&line:live_telemetry_io.lines){
        if(line.compare(0,10,"\nACT_PART,")!=0)continue;
        CHECK(line.size()<=63);
        size_t at=0;for(int i=0;i<7;++i){at=line.find(',',at);CHECK(at!=std::string::npos);++at;}
        auto head=split(line.substr(1,at-2));CHECK(head.size()==7);CHECK(head[0]=="ACT_PART");CHECK(head[1]=="1");
        const unsigned index=unsigned(std::stoul(head[4]));total=unsigned(std::stoul(head[5]));
        CHECK(total<=11);CHECK(index==expected++);
        result+=line.substr(at,line.size()-at-1);
    }
    CHECK(expected==total);CHECK(total>0);return result;
}
static void pump(actuator_live::Telemetry&t,uint32_t start,uint8_t channel=1){for(uint32_t i=1;i<12;++i)tick(t,start+i,channel);}

static void testCadenceAndRecord(){
    reset();actuator_live::Telemetry t;t.stopResult(true);limit_bits=3;
    tick(t,50);CHECK((RoboSerial.commands==std::vector<uint8_t>{49,16}));
    CHECK(t.current.a==-858);CHECK(t.current.b==97);CHECK(t.encoder.a==INT32_MIN);CHECK(t.encoder_status==2);CHECK(t.encoder.seen);
    tick(t,100);tick(t,150);tick(t,200);pump(t,200);
    CHECK((RoboSerial.commands==std::vector<uint8_t>{49,16,48,24,135}));
    auto f=split(record());CHECK(f.size()==25);CHECK(f[0]=="ACT_LIVE");CHECK(f[1]=="2");
    CHECK(f[2]=="3");CHECK(f[4]=="1");CHECK(f[5]=="1");CHECK(f[12]=="-858");CHECK(f[13]=="97");
    CHECK(f[16]=="799");CHECK(f[18]=="0");CHECK(f[19]=="60");CHECK(f[20]=="200");
    CHECK(f[21]=="150");CHECK(f[22]=="-2147483648");CHECK(f[23]=="2");CHECK(f[24]=="3");
    tick(t,250);tick(t,300);tick(t,350);tick(t,400);
    CHECK((RoboSerial.commands==std::vector<uint8_t>{49,16,48,24,135,49,16,48,24,90}));
    CHECK(!t.fault);CHECK(!t.drain_required);
    reset();actuator_live::Telemetry m2;m2.stopResult(true);tick(m2,50,2);
    CHECK((RoboSerial.commands==std::vector<uint8_t>{49,17}));CHECK(m2.encoder.a==INT32_MAX);CHECK(m2.encoder_status==0);
    tick(m2,100,2);tick(m2,150,2);tick(m2,200,2);CHECK(RoboSerial.commands.back()==136);
    CHECK(actuator_live_io.limitBits()==0);limit_bits=1;CHECK(actuator_live_io.limitBits()==1);limit_bits=2;CHECK(actuator_live_io.limitBits()==2);limit_bits=3;CHECK(actuator_live_io.limitBits()==3);
}
static void testEncoderFailures(){
    for(int mode=0;mode<6;++mode){
        reset();actuator_live::Telemetry t;t.stopResult(true);tick(t,50);const int32_t prior=t.encoder.a;
        tick(t,100);tick(t,150);tick(t,200);
        if(mode==0)RoboSerial.bad_crc=16;
        if(mode==1)RoboSerial.truncate=16;
        if(mode>=2)RoboSerial.replies[16][4]=mode==2?1:mode==3?4:mode==4?0x80:0xff;
        tick(t,250);
        CHECK(!t.encoder.seen);CHECK(t.encoder.age(millis())==-1);CHECK(t.encoder.a==prior);
        CHECK(t.encoder_status==(mode<2?255:RoboSerial.replies[16][4]));
        CHECK(t.current.seen);CHECK(t.current.a==-858);CHECK(!t.fault);CHECK(!t.drain_required);
        // Late/stale bytes from the failed optional query are drained before the next read.
        RoboSerial.rx={0xff,0xaa,0xbb};tick(t,300);CHECK(t.pwm.seen);CHECK(!t.fault);CHECK(RoboSerial.rx.empty());
        tick(t,350);live_telemetry_io.lines.clear();tick(t,400);pump(t,400);
        auto fields=split(record());CHECK(fields[12]=="-858");CHECK(fields[21]=="-1");
        CHECK(fields[22]=="-2147483648");CHECK(fields[23]==std::to_string(t.encoder_status));
        RoboSerial.bad_crc=-1;RoboSerial.truncate=-1;RoboSerial.replies[16][4]=0;
        tick(t,450);CHECK(t.encoder.seen);CHECK(t.encoder_status==0);CHECK(!t.fault);
    }
    for(uint8_t cmd:{uint8_t(49),uint8_t(48),uint8_t(24),uint8_t(135),uint8_t(90)}){
        reset();actuator_live::Telemetry t;t.stopResult(true);RoboSerial.bad_crc=cmd;
        for(uint32_t at=50;at<=400;at+=50)tick(t,at);
        CHECK(t.fault);CHECK(t.drain_required);CHECK(!t.current.seen);CHECK(!t.encoder.seen);
        const size_t reads=RoboSerial.commands.size();tick(t,450);CHECK(RoboSerial.commands.size()==reads);
        if(cmd==49)CHECK((RoboSerial.commands==std::vector<uint8_t>{49}));
    }
}
static void testUsbPriorityAndModes(){
    reset();actuator_live::Telemetry t;t.stopResult(true);Serial.pending=1;tick(t,50);CHECK(RoboSerial.commands.empty());
    Serial.pending=0;Serial.connected=false;tick(t,50);CHECK(RoboSerial.commands.empty());
    Serial.connected=true;RoboSerial.pending_after=49;tick(t,50);
    CHECK((RoboSerial.commands==std::vector<uint8_t>{49}));CHECK(!t.encoder.seen);CHECK(!t.fault);
    CHECK(t.current.seen);tick(t,100);CHECK(RoboSerial.commands.size()==1);
    reset();actuator_live::Telemetry paused;paused.foreground=true;tick(paused,50);CHECK(RoboSerial.commands.empty());
    paused.manual=true;paused.commandResult(60,true,50);tick(paused,50);CHECK(RoboSerial.commands.size()==2);CHECK(paused.state(50)==actuator_live::MOVING);
    reset();actuator_live::Telemetry blocked;blocked.stopResult(true);blocked.fault=true;tick(blocked,50);CHECK(RoboSerial.commands.empty());
    reset();actuator_live::Telemetry disabled;disabled.stopResult(true);disabled.enabled=false;tick(disabled,50);CHECK(RoboSerial.commands.empty());
}
static void testTransportBounds(){
    reset();uint8_t data[8]={};
    CHECK(!actuator_live_io.readOnce(16,4,data));CHECK(!actuator_live_io.readOnce(0,1,data));CHECK(RoboSerial.commands.empty());
    RoboSerial.truncate=16;const uint32_t before=micros();CHECK(!actuator_live_io.readOnce(16,5,data));CHECK(micros()-before==12000);
    RoboSerial.truncate=-1;RoboSerial.rx=std::deque<uint8_t>(65,0xff);
    const size_t reads=RoboSerial.commands.size();CHECK(!actuator_live_io.readOnce(49,4,data));CHECK(RoboSerial.commands.size()==reads);
    CHECK(RoboSerial.rx.size()==1);CHECK(actuator_live_io.readOnce(49,4,data));CHECK(data[0]==0xfc&&data[1]==0xa6);
    RoboSerial.tx_space=1;CHECK(!actuator_live_io.readOnce(17,5,data));
}
// Synthetic IO permits source-clock extrema independent of the fake micros clock.
struct FormatIO {
    uint32_t time=UINT32_MAX-11;std::vector<std::string> lines;
    uint32_t now(){return time;}bool inputPending(){return false;}uint8_t limitBits(){return 3;}
    bool readOnce(uint8_t,uint8_t,uint8_t*){CHECK(false);return false;}
    bool writeIfRoom(const char*p,int n){lines.emplace_back(p,size_t(n));return true;}
};
static void testWorstCaseRecord(){
    reset();actuator_live::Telemetry t;t.foreground=true;t.sequence=UINT32_MAX-1;t.command_power=-127;
    t.voltage.set(0,65535);t.current.set(0,-32768,-32768);t.pwm.set(0,-32768,-32768);
    t.limit.set(0,-1);t.error.set(0,-1);t.encoder.set(0,INT32_MIN);t.encoder_status=255;
    FormatIO io;for(int i=0;i<12;++i){t.tick(io.time,3,2,io);++io.time;}
    // Channel selection invalidates values: seed again after selecting channel2.
    t.sequence=UINT32_MAX-1;t.voltage.set(0,65535);t.current.set(0,-32768,-32768);t.pwm.set(0,-32768,-32768);
    t.limit.set(0,-1);t.error.set(0,-1);t.encoder.set(0,INT32_MIN);t.encoder_status=255;
    io.lines.clear();io.time=1000;for(int i=0;i<12;++i){t.tick(io.time,3,2,io);++io.time;}
    live_telemetry_io.lines=io.lines;const std::string s=record();auto f=split(s);
    CHECK(f.size()==25);CHECK(s.size()<odrive_live::UsbSnapshot::RECORD_BYTES);CHECK(f[3]=="4294967295");CHECK(f[22]=="-2147483648");
    // Directly exercise the full allowed wire-domain age extrema.
    const std::string worst="ACT_LIVE,2,3,4294967295,2,5,-2147483648,-2147483648,-2147483648,-2147483648,-2147483648,65535,-32768,-32768,-32768,-32768,4294967295,4294967295,-127,60,4294967295,-2147483648,-2147483648,255,3";
    CHECK(worst.size()<=192);odrive_live::UsbSnapshot snapshot("ACT_PART");io.lines.clear();io.time=0;
    snapshot.offer(0,3,UINT32_MAX,worst.c_str(),int(worst.size()));
    for(int i=0;i<11;++i)snapshot.pump(io.time++,io);
    CHECK(!snapshot.pending());live_telemetry_io.lines=io.lines;CHECK(record()==worst);
}
int main(){testCadenceAndRecord();testEncoderFailures();testUsbPriorityAndModes();testTransportBounds();testWorstCaseRecord();std::cout<<"actuator telemetry v2: "<<checks<<" checks passed\n";}
