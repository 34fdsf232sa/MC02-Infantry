"""Close a deterministic replay by verifying the returned TX sequence, including timing."""
import datetime,sys,csv,json
from pathlib import Path
from collections import defaultdict
from firmware import Firmware,locate
from motors import Bench,IDS,INCIDENT,WHEEL,telemetry
from elf_bus import simulate, END


def verify(path,case,folder,policy,fd_reply):
    src=json.loads((folder/'replay'/(case+'-normal.json')).read_text())
    stop=src['stop']; t0=stop-40
    outgoing=[((t-t0)*1000,i,bytes.fromhex(d)) for t,bus,i,d,ok in src['tx']
              if bus==2 and ok and 0<=t-t0<END//1000]
    delivered=[]
    stats=simulate(outgoing,100,0,0,0,fd_reply,policy,delivered=delivered)
    inbound=defaultdict(list)
    for eof,i in delivered:
        if eof<END:
            inbound[t0+((eof+1999)//2000)*2].append((t0+eof//1000,i))
    # Repeat the exact firmware task with wire outcomes. No synthetic MIT / heartbeat
    # substitution during the wire window. Autonomous HB stays off in this short experiment.
    f=Firmware(path);b=Bench(f,INCIDENT);cmds={int(t):v for t,v in src['cmds'].items()}
    assert src['sha']==f.sha
    for t in range(700,t0,2):
        if t in cmds and cmds[t][0]==20:
            import struct
            f.u.mem_write(f.imu+32,struct.pack('<f',0.035))
        b.pending=[(i,k,0) for i,k,_ in b.pending]
        b.step(t,cmds.get(t))
    # Carry over only the final one-tick pending replies from the pre-window fixture.
    f.now=t0
    for i,kind,_ in b.pending:b.receive(i,kind,0)
    begin=len(f.tx);changes=[];last_rx={}
    for t in range(t0,t0+END//1000,2):
        for stamp,i in inbound[t]:
            f.now=stamp
            if i in IDS:
                f.receive(6,telemetry(i,INCIDENT[i]));last_rx[i]=stamp-stop
            else:f.receive(i,WHEEL)
        f.now=t
        if t in cmds:f.command(*cmds[t])
        f.tick()
        if t%10==0:
            r=f.snapshot();x=(r['mask'],r['fault'],r['flags']&8)
            if not changes or changes[-1][1:]!=x:changes.append((t-stop,*x))
    # All four motor directions and the wheel command bytes depend on exact sensor
    # timing while active. Check all hip command ids/time/payload and wheel frames
    # from stop onwards, log any earlier mismatch rather than suppress it.
    back=[((t-t0)*1000,i,data)for t,bus,i,data,ok in f.tx[begin:] if bus==1 and ok]
    return dict(case=case,policy=policy,reply_fd=fd_reply,errors=stats['errors'],
                tx_equal=outgoing==back, tx_equal_after_stop=[x for x in outgoing if x[0]>=40000]==[x for x in back if x[0]>=40000],
                schedule_equal=[x[:2] for x in outgoing]==[x[:2] for x in back],
                tx=len(back),rx=len(delivered),last_rx=last_rx,transitions=changes,mask=hex(changes[-1][1]),
                timing_model_mask=stats['final_mit_mask'])

if __name__=='__main__':
    from concurrent.futures import ProcessPoolExecutor
    folder=Path(sys.argv[1]); paths=locate(folder)
    jobs=[]
    for case in ('191705-before','193401-before','191705-after','193401-after','194158-incident','194158-guard'):
        for policy,reply in (('normal',True),('normal',False),('inhibit',True)):
            jobs.append((paths[case.split('-')[1]],case,folder,policy,reply))
    print(datetime.datetime.now().astimezone().isoformat(),sys.argv)
    with ProcessPoolExecutor(4) as pool:rows=list(pool.map(verify,*zip(*jobs)))
    with (folder/'closed.csv').open('w') as h:
        w=csv.DictWriter(h,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    for r in rows:print(r['case'],r['policy'],r['reply_fd'],r['errors'],r['mask'],r['tx_equal'],r['tx_equal_after_stop'],r['schedule_equal'])
    print(datetime.datetime.now().astimezone().isoformat())
