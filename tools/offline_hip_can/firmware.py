"""Offline Thumb-2 execution of MC02 chassis task. No sockets, serial or probe."""
import hashlib, struct, subprocess, io
from pathlib import Path
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_HOOK_CODE
from unicorn.arm_const import (UC_CPU_ARM_MAX, UC_ARM_REG_SP as SP, UC_ARM_REG_LR as LR,
    UC_ARM_REG_PC as PC, UC_ARM_REG_R0 as R0, UC_ARM_REG_R1 as R1, UC_ARM_REG_R2 as R2,
    UC_ARM_REG_R3 as R3, UC_ARM_REG_C1_C0_2, UC_ARM_REG_FPEXC)

# IMU location from each image's PollBmi088Step prologue, relative to app.
IMAGES = {
    'floor': ('6f5c876385a979d33dfd195e2498a211ddd190b2cb0537607efe4f7a2675089a',0x3180),
    'diag': ('4ddf698cd8835ddb56442a5155c8898c56d97cba6c22f632d6a9752ee95e558c',0x3180),
    'before': ('f83c40f66fe0740a38307c8113bb25c665bbecd3c9d6a2a9a892140c4f39dce4',0x3208),
    'after': ('a0bab33fca2b6ea7cd9e074216f48dc0bf3b3e485fb3dc0e5d68b88e6c03ae51',0x3208),
    'incident': ('70c58b179a53efb5ff098c1cb78b682907078ef2040de5f61716b6b1e6d13660',0x3208),
    'guard': ('c04e6a6a2c2dea2560a887408a58cb5be52623e9603f73c1f120a3c6e289c408',0x3260),
}
BASE=0x2404c000  # top of AXI, beyond the trace ring in all tested images
RET=0x080ff000
APP='mc02_rl::ChassisBalanceApp::'
BUS=BASE+0x500

def locate(folder):
    files=[*Path('bsp/mc02/build').glob('*/*.elf'),*Path(folder).glob('*.elf')]
    by_hash={hashlib.sha256(p.read_bytes()).hexdigest():p for p in files}
    return {k:by_hash[h] for k,(h,_) in IMAGES.items()}

class Firmware:
    def __init__(self,path):
        binary=Path(path).read_bytes()
        self.sha=hashlib.sha256(binary).hexdigest()
        self.name,offset=next((k,o) for k,(h,o) in IMAGES.items() if h==self.sha)
        self.symbols={}
        for line in subprocess.check_output(['arm-none-eabi-nm','-C','--defined-only',str(path)],text=True).splitlines():
            addr,_,name=line.split(None,2)
            self.symbols[name]=int(addr,16)
        self.obj=self.addr('(anonymous namespace)::g_chassis_balance')
        self.imu=self.obj+offset
        self.now=0
        self.tx=[]
        self.bus_idle=True
        self.fail_tx=False
        u=self.u=Uc(UC_ARCH_ARM,UC_MODE_THUMB)
        u.ctl_set_cpu_model(UC_CPU_ARM_MAX)
        u.reg_write(UC_ARM_REG_C1_C0_2,0xf00000)
        u.reg_write(UC_ARM_REG_FPEXC,0x40000000)
        for a,n in [(0x8000000,0x100000),(0x20000000,0x20000),(0x24000000,0x50000),
                    (0x38000000,0x4000),(0xe0000000,0x10000)]:u.mem_map(a,n)
        for seg in ELFFile(io.BytesIO(binary)).iter_segments():
            if seg['p_type']=='PT_LOAD' and seg['p_filesz']:u.mem_write(seg['p_vaddr'],seg.data())
        # Single-task RTOS harness. Mutexes available, HAL sensors supplied by the fixture.
        for sym in ['vPortEnterCritical','vPortExitCritical','xQueueCreateMutexStatic','xQueueSemaphoreTake',
                    'xQueueGenericSend','xTaskCreateStatic',APP+'PollBmi088Step(']:
            u.mem_write(self.addr(sym),bytes.fromhex('01207047'))  # movs r0,1 / bx lr
        u.mem_write(self.addr(APP+'AcquireSpi2('),bytes.fromhex('00207047'))
        self.delay=self.addr('vTaskDelayUntil')
        self.hook('LibXR::Timebase::GetMilliseconds()',lambda:self.now)
        self.hook('xTaskGetTickCount',lambda:self.now)
        if 'LibXR::Timebase::GetMicroseconds()' in self.symbols:
            # AAPCS: the 8-byte MicrosecondTimestamp is a C++ composite returned
            # via the caller-provided address in r0 (not a scalar in r0:r1).
            self.hook('LibXR::Timebase::GetMicroseconds()',self.microseconds)
        if 'mc02_fdcan_tx_idle' in self.symbols:self.hook('mc02_fdcan_tx_idle',lambda:int(self.bus_idle))
        self.hook('::SendStdFrame(',self.send)
        self.call('ChassisBalanceApp(')
        self.call('Start(',BUS,BUS+4,BUS+8,0,0)
        self.u.reg_write(SP,0x2001f000)
        self.u.reg_write(R0,self.obj)
        self.run(self.addr(APP+'TaskLoop()'),self.delay)
        self.task=self.u.context_save()
        self.now=100
        self.level()

    def addr(self,key):
        if key in self.symbols:return self.symbols[key]
        matches=[a for n,a in self.symbols.items() if key in n and 'lambda' not in n and 'clone' not in n]
        if len(matches)!=1:raise ValueError((key,matches))
        return matches[0]

    def hook(self,sym,fn):
        addr=self.addr(sym)
        def invoke(u,pc,size,data):
            u.reg_write(R0,fn());u.reg_write(R1,0);u.reg_write(PC,u.reg_read(LR))
        self.u.hook_add(UC_HOOK_CODE,invoke,begin=addr,end=addr)

    def microseconds(self):
        dest=self.u.reg_read(R0)
        assert 0x20000000 <= dest < 0x20020000 or BASE <= dest < BASE+0x4000
        self.u.mem_write(dest,struct.pack('<Q',self.now*1000))
        return dest

    def send(self):
        u=self.u
        bus=(u.reg_read(R0)-BUS)//4
        mid=u.reg_read(R1);payload=bytes(u.mem_read(u.reg_read(R2),8))
        assert 0<=bus<3 and mid in (2,3,4,5,0x200), (bus,mid)
        self.tx.append((self.now,bus,mid,payload,not self.fail_tx))
        return int(not self.fail_tx)

    def run(self,pc,end):
        try:
            self.u.emu_start(pc|1,end,count=8000000)
            if self.u.reg_read(PC)!=end:raise RuntimeError('instruction budget')
        except Exception as e:
            a=self.u.reg_read(PC)
            near=max((v,k) for k,v in self.symbols.items() if v<=a)
            raise RuntimeError(f'{self.name} t={self.now} {pc:x} @ {a:x} {near} LR={self.u.reg_read(LR):x}') from e

    def call(self,sym,*args,result_addr=None):
        u=self.u;sp=BASE+0x3f00
        args=((result_addr,) if result_addr else ())+(self.obj,)+args
        u.reg_write(SP,sp);u.reg_write(LR,RET|1)
        for reg,value in zip([R0,R1,R2,R3],args):u.reg_write(reg,value)
        for j,value in enumerate(args[4:]):u.mem_write(sp+4*j,struct.pack('<I',value))
        self.run(self.addr(APP+sym),RET)
        return u.reg_read(R0)

    def level(self):
        self.u.mem_write(self.imu,struct.pack('<4BI16f',1,1,0,0,self.now,0,0,0,0,0,9.81,0,0,0,0,0,1,1,0,0,0))

    def tick(self):
        self.level()
        self.u.context_restore(self.task)
        assert self.u.reg_read(R1)==2
        self.run(self.u.reg_read(LR),self.delay)
        self.u.context_update(self.task)

    def receive(self,mid,payload,bus=1):
        self.u.mem_write(BASE,payload)
        self.call('OnCanIsr(',bus,mid,0,BASE,len(payload),self.now)

    def mask(self):return self.call('CollectOnlineMotorMask(',self.now)

    def snapshot(self):
        dest=BASE+0x200
        self.call('BuildTelemetryFrame(',1,BASE+0x100,self.now,result_addr=dest)
        b=self.u.mem_read(dest,84)
        assert b[:3]==b'\xa5\x5a\x82' and struct.unpack_from('<I',b,4)[0]==self.now, b.hex()
        return dict(ms=self.now,mode=b[8],fault=b[9],flags=b[10],mask=b[78],temp=b[79],
                    q=struct.unpack_from('<4h',b,32),raw=struct.unpack_from('<4h',b,40))

    def command(self,cmd,arg=0,ints=(0,0,0,0)):
        # Already decoded commands to the app handler (transport is outside the test).
        self.u.mem_write(BASE+0x300,struct.pack('<6B4h14x',165,90,2,12,cmd,arg,*ints))
        if self.call('HandleAppCommand(',BASE+0x300,self.now,BASE+0x400):return self.ack()

    def poll(self):
        if self.call('PollAsyncAck(',self.now,BASE+0x400):return self.ack()

    def ack(self):
        b=self.u.mem_read(BASE+0x400,24)
        return [self.now,b[4],b[5],*struct.unpack_from('<4h',b,6)]
