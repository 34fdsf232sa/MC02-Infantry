"""Static-load protocol responders, not a dynamic plant or vendor firmware."""
import struct
from collections import Counter

IDS=(5,3,4,2) # LF LR RF RR
ZERO=bytes.fromhex('7f ff 7f f0 00 00 07 ff')
ENABLE=b'\xff'*7+b'\xfc'
DISABLE=b'\xff'*7+b'\xfd'
CLEAR=b'\xff'*7+b'\xfb'
HB=bytes.fromhex('fe 01 00 4c 59 4a ef')
SETUP=b'\xfeSETUP\xef'
MOTOR=b'\xfeMOTOR\xef' # hypothesis only
INCIDENT={5:-2.195,3:2.866,4:0.731,2:1.098}
NOMINAL={5:0.1679-.425,3:-1.9874+.225,4:-0.1683+.425,2:1.987-.225}
WHEEL=bytes.fromhex('00 00 00 00 00 00 17 00')

def telemetry(mid,raw,state=0):
    position=round((raw+12.5)*65535/25)
    return struct.pack('>BH',mid|(state<<4),position)+bytes.fromhex('80 08 00 fe ef')

class Motor:
    def __init__(self,mid,position):
        self.id=mid;self.position=position;self.active=False
        self.tx=Counter(); self.rx=Counter()
    def command(self,data):
        tag={ZERO:'zero',ENABLE:'enable',DISABLE:'disable',CLEAR:'clear'}.get(data,'control')
        self.tx[tag]+=1
        if tag=='enable':self.active=True
        if tag=='disable':self.active=False
        return tag
    def reply(self,kind='mit',state=None):
        self.rx[kind]+=1
        if kind=='mit':return telemetry(self.id,self.position,int(self.active) if state is None else state)
        return bytes([self.id])+{'hb':HB,'setup':SETUP,'candidate':MOTOR}[kind]

class Bench:
    def __init__(self,fw,positions=NOMINAL):
        self.fw=fw
        self.motors={k:Motor(k,positions[k]) for k in IDS}
        self.events=[];self.samples=[];self.acks=[];self.pending=[];self.sent=0
    def receive(self,mid,kind='mit',state=None):
        data=self.motors[mid].reply(kind,state)
        self.fw.receive(6,data)
        self.events.append((self.fw.now,'rx',mid,kind,data.hex()))
    def step(self,t,action=None,rule=None,hb=()):
        fw=self.fw;fw.now=t
        for mid,kind,state in self.pending:self.receive(mid,kind,state)
        self.pending=[]
        for mid in hb:self.receive(mid,'hb')
        for mid in (0x202,0x204):fw.receive(mid,WHEEL)
        if action:
            v=fw.command(*action)
            if v:self.acks.append(v)
        if action is None and getattr(self,'waiting',False):
            v=fw.poll()
            if v:self.acks.append(v);self.waiting=False
        if action:self.waiting=v is None
        fw.tick()
        for ms,bus,mid,data,ok in fw.tx[self.sent:]:
            if bus!=1 or mid not in IDS:continue
            m=self.motors[mid];tag=m.command(data) if ok else 'txfail'
            self.events.append((ms,'tx',mid,tag,data.hex()))
            if not ok:continue
            kind=rule(t,mid,tag) if rule else 'mit'
            if kind:self.pending.append((mid,kind,int(m.active)))
        self.sent=len(fw.tx)
        if t%10==0:
            row=fw.snapshot();assert row['mask']==fw.mask(),row
            self.samples.append(row)
