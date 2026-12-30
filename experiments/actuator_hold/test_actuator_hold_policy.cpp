#include "actuator_hold_policy.h"
#include <iostream>
#include <limits.h>
#include <stdlib.h>
#include <vector>
#include <functional>
using namespace actuator_hold;
static unsigned checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { std::cerr << __FILE__ << ':' << __LINE__ << ": " #x "\n"; exit(1); } } while (0)

// All numbers here are synthetic test fixtures, not hardware recommendations.
static Config config(int direction = 1) {
    Config c;
    c.direction = direction; c.target_cA = 200; c.trip_cA = 600;
    c.max_power = 20; c.step_power = 3; c.baseline_current_cA = 25;
    c.max_travel_ticks = 100; c.min_bus_dV = 100; c.max_bus_dV = 250;
    c.sample_age_ms = 100; c.regulation_ms = 20; c.lease_ms = 100; c.duration_ms = 1000;
    return c;
}
template<class T> static Reading<T> value(T v, uint32_t at) {
    Reading<T> r; r.valid = true; r.at = at; r.value = v; return r;
}
static Sample sample(uint32_t at, int current = 0, int32_t encoder = 1234) {
    Sample s;
    s.current_cA = value<int32_t>(current, at); s.other_current_cA = value<int32_t>(0, at);
    s.pwm = value<int32_t>(0, at); s.other_pwm = value<int32_t>(0, at);
    s.bus_dV = value<int32_t>(200, at); s.encoder = value<int32_t>(encoder, at);
    s.error = value<uint32_t>(0x02000000, at); s.current_limit_cA = value<uint32_t>(799, at);
    s.limits = value<uint8_t>(0, at); return s;
}
static void isFault(const Output& o, Reason r) {
    CHECK(o.state == State::FAULT); CHECK(o.reason == r);
    CHECK(o.requested_power == 0); CHECK(o.session == 0);
}
static uint32_t start(Policy& p, uint32_t at = 1000, Config c = config(), Sample s = sample(1000)) {
    const Output o = p.start(c, s, at, true);
    CHECK(o.state == State::ACTIVE); CHECK(o.requested_power == 0); CHECK(o.session != 0);
    return o.session;
}
static void testConfig() {
    Policy p; isFault(p.start(Config(), sample(1000), 1000, true), Reason::INVALID_CONFIG);
    CHECK(p.start(config(), sample(1000), 1000, true).state == State::FAULT);
    p.stop(); CHECK(p.start(config(), sample(1000), 1000, true).state == State::ACTIVE);
    std::vector<std::function<void(Config&)>> invalid = {
        [](Config& c){c.direction=0;}, [](Config& c){c.direction=2;},
        [](Config& c){c.target_cA=0;}, [](Config& c){c.target_cA=c.trip_cA;},
        [](Config& c){c.trip_cA=796;}, [](Config& c){c.max_power=0;},
        [](Config& c){c.max_power=61;}, [](Config& c){c.step_power=0;},
        [](Config& c){c.step_power=9;}, [](Config& c){c.max_travel_ticks=0;},
        [](Config& c){c.min_bus_dV=0;}, [](Config& c){c.max_bus_dV=c.min_bus_dV;},
        [](Config& c){c.max_bus_dV=65536;}, [](Config& c){c.sample_age_ms=0;},
        [](Config& c){c.regulation_ms=0;}, [](Config& c){c.regulation_ms=101;},
        [](Config& c){c.lease_ms=99;}, [](Config& c){c.duration_ms=99;},
        [](Config& c){c.duration_ms=8001;}, [](Config& c){c.baseline_current_cA=-1;},
        [](Config& c){c.baseline_current_cA=c.target_cA;},
        [](Config& c){c.baseline_current_cA=51;},
        [](Config& c){c.max_power=60;c.max_bus_dV=255;}
    };
    for (auto edit : invalid) { Config c=config();edit(c);Policy q;isFault(q.start(c,sample(1000),1000,true),Reason::INVALID_CONFIG); }
    Config c=config();c.target_cA=794;c.trip_cA=795;c.duration_ms=8000;CHECK(validConfig(c));
    c=config();c.max_power=60;c.max_bus_dV=254;CHECK(validConfig(c)); // 12V average exactly
    c.max_bus_dV=255;CHECK(!validConfig(c));
    c=config();c.baseline_current_cA=50;CHECK(validConfig(c));
}
static void testRegulation() {
    for (int direction : {-1,1}) {
        Policy p; Config c=config(direction); const uint32_t id=start(p,1000,c);
        CHECK(p.capturedEncoder()==1234);
        CHECK(p.tick(sample(1000),1000,true).requested_power==0);
        CHECK(p.tick(sample(1010),1010,true).requested_power==0);
        CHECK(p.tick(sample(1010),1020,true).requested_power==0); // cannot reuse sample later
        CHECK(p.tick(sample(1021),1021,true).requested_power==direction*3);
        CHECK(p.tick(sample(1021),1030,true).requested_power==direction*3);
        CHECK(p.tick(sample(1041),1041,true).requested_power==direction*6);
        CHECK(p.tick(sample(1042,201),1042,true).requested_power==direction*3); // immediate reduction
        CHECK(p.tick(sample(1043,-250),1043,true).requested_power==0); // signed magnitude
        CHECK(p.tick(sample(1063),1063,true).requested_power==direction*3);
        CHECK(p.keepalive(id,1063,true).state==State::ACTIVE);
        CHECK(p.tick(sample(1083,200),1083,true).requested_power==direction*3); // exact target
        uint32_t now=1083;
        for(int i=0;i<12;++i){now+=20;Output o=p.tick(sample(now),now,true);CHECK(o.state==State::ACTIVE);CHECK(o.requested_power*direction<=20);p.keepalive(id,now,true);}
        CHECK(p.output().requested_power==direction*20);
        for(int i=0;i<10;++i){++now;Output o=p.tick(sample(now,300),now,true);CHECK(o.requested_power*direction>=0);}
        CHECK(p.output().requested_power==0);
    }
    Policy p; Config c=config();start(p,1000,c);c.max_power=60;c.direction=-1;
    CHECK(p.tick(sample(1020),1020,true).requested_power==3); // captured config copy
    Policy delayed;start(delayed);Sample s=sample(1020);s.current_cA.at=1001;
    CHECK(delayed.tick(s,1020,true).requested_power==3);
    s=sample(1040);s.current_cA.at=1002;
    CHECK(delayed.tick(s,1040,true).requested_power==3); // predates preceding output
    s=sample(1060);s.current_cA.at=1020;
    CHECK(delayed.tick(s,1060,true).requested_power==3); // same time is not after
    s=sample(1061);s.current_cA.at=1021;
    CHECK(delayed.tick(s,1061,true).requested_power==6);
    s=sample(1062,300);s.current_cA.at=1022;
    CHECK(delayed.tick(s,1062,true).requested_power==3); // delayed high current still reduces
}
static void testFaults() {
    typedef std::pair<std::function<void(Sample&)>,Reason> Case;
    std::vector<Case> cases = {
        {[](Sample& s){s.current_cA.valid=false;},Reason::INVALID_SAMPLE},
        {[](Sample& s){s.encoder.valid=false;},Reason::INVALID_SAMPLE},
        {[](Sample& s){s.current_limit_cA.valid=false;},Reason::INVALID_SAMPLE},
        {[](Sample& s){s.pwm.valid=false;},Reason::INVALID_SAMPLE},
        {[](Sample& s){s.current_cA.at=900;},Reason::STALE_SAMPLE},
        {[](Sample& s){s.encoder.at=900;},Reason::STALE_SAMPLE},
        {[](Sample& s){s.error.at=900;},Reason::STALE_SAMPLE},
        {[](Sample& s){s.current_limit_cA.at=900;},Reason::STALE_SAMPLE},
        {[](Sample& s){s.current_cA.at=1021;},Reason::STALE_SAMPLE}, // future
        {[](Sample& s){s.current_cA.value=600;},Reason::CURRENT_TRIP},
        {[](Sample& s){s.current_cA.value=-600;},Reason::CURRENT_TRIP},
        {[](Sample& s){s.current_cA.value=32768;},Reason::INVALID_SAMPLE},
        {[](Sample& s){s.error.value=0x02010000;},Reason::CONTROLLER_WARNING},
        {[](Sample& s){s.error.value=1;},Reason::CONTROLLER_WARNING},
        {[](Sample& s){s.current_limit_cA.value=794;},Reason::CURRENT_LIMIT},
        {[](Sample& s){s.current_limit_cA.value=801;},Reason::CURRENT_LIMIT},
        {[](Sample& s){s.bus_dV.value=99;},Reason::VOLTAGE},
        {[](Sample& s){s.bus_dV.value=251;},Reason::VOLTAGE},
        {[](Sample& s){s.other_pwm.value=1;},Reason::UNUSED_CHANNEL_ACTIVE},
        {[](Sample& s){s.other_current_cA.value=-26;},Reason::UNUSED_CHANNEL_ACTIVE},
        {[](Sample& s){s.limits.value=3;},Reason::CONFLICTING_LIMITS},
        {[](Sample& s){s.limits.value=1;},Reason::DIRECTION_LIMIT},
        {[](Sample& s){s.encoder.value+=100;},Reason::TRAVEL_LIMIT},
        {[](Sample& s){s.encoder.value-=100;},Reason::TRAVEL_LIMIT},
        {[](Sample& s){s.pwm.value=-1;},Reason::PWM_DIRECTION},
        {[](Sample& s){s.current_cA.at=999;},Reason::SAMPLE_REWIND}
    };
    for (const auto& c:cases) {
        Policy p;uint32_t id=start(p);Sample s=sample(1020);c.first(s);
        isFault(p.tick(s,1020,true),c.second);
        isFault(p.tick(sample(1021),1021,true),c.second);
        isFault(p.keepalive(id,1021,true),c.second);
        isFault(p.start(config(),sample(1021),1021,true),c.second);
    }
    for (uint32_t limit : {795u,800u}) {Policy p;Sample s=sample(1000);s.current_limit_cA.value=limit;start(p,1000,config(),s);}
    Policy p;start(p);Sample duplicate=sample(1000);duplicate.error.value=0x10000;
    isFault(p.tick(duplicate,1001,true),Reason::CONTROLLER_WARNING); // duplicate still trips
    Policy q;start(q);Sample mutation=sample(1000);mutation.current_cA.value=100;
    isFault(q.tick(mutation,1001,true),Reason::SAMPLE_CHANGED_WITHOUT_TIMESTAMP);
    Policy r;start(r,1000,config(-1));Sample s=sample(1020);s.limits.value=2;
    isFault(r.tick(s,1020,true),Reason::DIRECTION_LIMIT);
}
static void testBaselineAndTravel() {
    for (int kind=0;kind<4;++kind) {
        Policy p;Sample s=sample(1000);
        if(kind==0)s.pwm.value=1;
        if(kind==1)s.current_cA.value=26;
        if(kind==2)s.other_pwm.value=-1;
        if(kind==3)s.other_current_cA.value=26;
        isFault(p.start(config(),s,1000,true),kind<2?Reason::BASELINE_NOT_ZERO:Reason::UNUSED_CHANNEL_ACTIVE);
    }
    Policy p;start(p,1000,config(),sample(1000,0,INT32_MIN));
    isFault(p.tick(sample(1020,0,INT32_MAX),1020,true),Reason::TRAVEL_LIMIT);
    Policy q;start(q,1000,config(),sample(1000,0,INT32_MAX));
    isFault(q.tick(sample(1020,0,INT32_MIN),1020,true),Reason::TRAVEL_LIMIT);
    Policy r;start(r);CHECK(r.tick(sample(1020,0,1333),1020,true).state==State::ACTIVE);
    isFault(r.tick(sample(1021,0,1334),1021,true),Reason::TRAVEL_LIMIT);
}
static void testTimingAndStop() {
    Policy p;uint32_t id=start(p);
    CHECK(p.tick(sample(1020),1020,true).requested_power==3);
    isFault(p.keepalive(id,1100,true),Reason::LEASE_EXPIRED); // before any tick
    Policy q;id=start(q);CHECK(q.keepalive(id+1,1050,true).state==State::ACTIVE);
    isFault(q.tick(sample(1100),1100,true),Reason::LEASE_EXPIRED); // wrong token did not renew
    Policy r;Config c=config();c.duration_ms=200;id=start(r,1000,c);
    for(uint32_t now:{1050u,1100u,1150u}){r.tick(sample(now),now,true);CHECK(r.keepalive(id,now,true).state==State::ACTIVE);}
    isFault(r.keepalive(id,1200,true),Reason::DURATION_EXPIRED);
    Policy stale;c=config();c.sample_age_ms=30;c.lease_ms=100;id=start(stale,1000,c);
    isFault(stale.keepalive(id,1031,true),Reason::STALE_SAMPLE); // pings cannot replace sensing
    Policy back;start(back);isFault(back.tick(sample(999),999,true),Reason::CLOCK_REWIND);
    Policy link;start(link);isFault(link.tick(sample(1020),1020,false),Reason::DISCONNECTED);
    Policy before;isFault(before.start(config(),sample(1000),1000,false),Reason::DISCONNECTED);
    Policy stop;id=start(stop);stop.tick(sample(1020),1020,true);
    CHECK(stop.stop().requested_power==0);CHECK(stop.output().state==State::OFF);
    CHECK(stop.keepalive(id,1030,true).state==State::OFF);CHECK(stop.tick(sample(1040),1040,true).requested_power==0);
    const uint32_t id2=start(stop,1050,config(),sample(1050));CHECK(id2!=id);
    stop.keepalive(id,1100,true);isFault(stop.keepalive(id2,1150,true),Reason::LEASE_EXPIRED);
    Policy restart;start(restart);isFault(restart.start(config(),sample(1020),1020,true),Reason::START_WHILE_ACTIVE);
}
static void testWrap() {
    Policy p;const uint32_t began=UINT32_MAX-30;uint32_t id=start(p,began,config(),sample(began));
    CHECK(p.tick(sample(began+20),began+20,true).requested_power==3);
    CHECK(p.tick(sample(began+40),began+40,true).requested_power==6);
    CHECK(p.keepalive(id,began+50,true).state==State::ACTIVE);
    CHECK(p.tick(sample(began+100),began+100,true).state==State::ACTIVE);
    isFault(p.keepalive(id,began+150,true),Reason::LEASE_EXPIRED);
    Policy q;start(q,began,config(),sample(began));Sample s=sample(began+40);s.encoder.at=began-1;
    isFault(q.tick(s,began+40,true),Reason::SAMPLE_REWIND);
}
int main() {
    testConfig();testRegulation();testFaults();testBaselineAndTravel();testTimingAndStop();testWrap();
    std::cout<<"actuator Hold policy: "<<checks<<" checks passed\n";
}
