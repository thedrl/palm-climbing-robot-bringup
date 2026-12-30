"""Strict, read-only RoboClaw snapshot display. Never opens ports or sends commands."""
from dataclasses import dataclass, replace
import math,time
import safety_contract
from telemetry_store import FragmentedTelemetryStore, STALE_SECONDS
STATES={0:'Waiting',1:'Idle',2:'Moving',3:'Paused · press Stop for idle readings',4:'Read fault · press Stop',5:'Stop NOT confirmed'}
@dataclass(frozen=True)
class Sample:
    unit:int
    sequence:int
    channel:int
    state:int
    ages:tuple[int,...]
    values:tuple[int,...]
    received:float
    started:float=0.0
    version:int=1
    uptime_ms:int|None=None
    encoder_age_ms:int|None=None
    encoder_ticks:int|None=None
    encoder_status:int|None=None
    limit_bits:int|None=None

def parse_sample(text,unit,now):
    marker=text.find('ACT_LIVE,')
    if marker<0:return None
    fields=text[marker:].strip().split(',')
    if len(fields)<2 or fields[0]!='ACT_LIVE' or fields[1] not in ('1','2'):return None
    version=int(fields[1])
    if len(fields)!=(20 if version==1 else 25):return None
    try:
        data=list(map(int,fields[2:]));board,seq,channel,state=data[:4]
        ages=tuple(data[4:9]);values=tuple(data[9:18])
        if board!=unit or not 0<=board<4 or not 0<=seq<=0xffffffff or channel not in (1,2) or state not in STATES:return None
        if any(not -1<=a<=0xffffffff for a in ages):return None
        v,c1,c2,p1,p2,limit,error,command,setting=values
        if not 0<=v<=65535 or any(not -32768<=x<=32767 for x in (c1,c2,p1,p2)):return None
        if not 0<=limit<=0xffffffff or not 0<=error<=0xffffffff or not -127<=command<=127 or not 1<=setting<=safety_contract.ACTUATOR_MANUAL_POWER_MAX:return None
        if version==1:return Sample(board,seq,channel,state,ages,values,now)
        uptime,encoder_age,encoder_ticks,encoder_status,limit_bits=data[18:]
        if not 0<=uptime<=0xffffffff or not -1<=encoder_age<=0xffffffff:return None
        if not -0x80000000<=encoder_ticks<=0x7fffffff or not 0<=encoder_status<=255 or not 0<=limit_bits<=3:return None
        return Sample(board,seq,channel,state,ages,values,now,version=2,uptime_ms=uptime,
                      encoder_age_ms=encoder_age,encoder_ticks=encoder_ticks,
                      encoder_status=encoder_status,limit_bits=limit_bits)
    except (ValueError,OverflowError):return None

class TelemetryStore(FragmentedTelemetryStore):
    def __init__(self):
        super().__init__(
            part_prefix='ACT_PART',
            parse_sample=parse_sample,
            display_row=display_row,
            on_publish=lambda sample, started: replace(sample, started=started),
            stale_seconds=STALE_SECONDS,
            clock=lambda: time.monotonic(),
        )

def display_row(sample,connected,now):
    # Supply V, selected motor A, output PWM %, configured controller limit A,
    # applied command %, manual ceiling %, channel/status.
    empty=('—',)*6
    if not connected:return (*empty,'Disconnected')
    if sample is None:return (*empty,'Waiting for actuator telemetry')
    age=max(0,now-sample.received)
    if age>STALE_SECONDS:return (*empty,'Stale')
    status=f'M{sample.channel} · {STATES[sample.state]}'
    v,c1,c2,p1,p2,limit,error,command,setting=sample.values
    if sample.state not in (1,2):return (*empty,status)
    def value(number,group,scale,max_age=600):
        a=sample.ages[group]
        return f'{number/scale:.2f}' if a>=0 and a+age*1000<=max_age else '—'
    current=c1 if sample.channel==1 else c2;pwm=p1 if sample.channel==1 else p2
    if sample.ages[4]>=0 and sample.ages[4]+age*1000<=600 and error&~safety_contract.ROBOCLAW_WARNING_MASK:status+=f' · status 0x{error:08X}'
    return (value(v,0,10),value(current,1,100),value(pwm,2,327.67),value(limit,3,100,30000),f'{command*100/127:.1f}',f'{setting*100/127:.1f}',status)
