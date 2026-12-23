"""Reproduce Dec 18 command timing and compare CAN2 submission bursts against counters."""
import argparse,csv,json,struct,sys,datetime
from pathlib import Path
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from firmware import Firmware,locate
from motors import Bench,IDS,INCIDENT,DISABLE


def replay(work):
    tag,version,path,folder,method=work
    with (folder/'history'/'commands.csv').open() as f:
        commands={1000+round(float(r['tx_s'])*500)*2:(int(r['cmd']),int(r['arg']),struct.unpack_from('<4h',bytes.fromhex(r['tx_hex']),6))
                  for r in csv.DictReader(f) if r['tag']==tag}
    assert commands
    times=sorted(commands)
    final=(times[-1]+2050 if tag!='194158' else times[-1]+5600)
    f=Firmware(path);b=Bench(f,INCIDENT)
    # Reuse recorded time of last standby heartbeat for each hip, mapped into this virtual clock.
    with (folder/'history'/'loss.csv').open() as stream:
        loss={int(i['id']):i for i in csv.DictReader(stream) if i['tag']==tag}
    if tag=='194158':
        reference=65955
        origin=times[-1]+48
    else:
        reference={'191705':481517,'193401':538503}[tag]
        origin=times[-1]
    offsets={i:round((int(row['hb_ms'])-reference)/2)*2+origin for i,row in loss.items()}
    def reply(t,i,kind):
        # In these logs bit 4 of payload[0] was clear even under active control.
        if method=='loss' and t >= origin+(3000 if tag=='194158' else 0) and i in loss:return None
        return 'mit'
    for ms in range(700,final,2):
        if ms in commands and commands[ms][0]==20:
            # Recreate a non-stationary calibration rejection, without assuming its real cause.
            f.u.mem_write(f.imu+32,struct.pack('<f',0.035))
        stop=origin+(3000 if tag=='194158' else 0)
        hb=tuple(i for i in IDS if (ms-offsets.get(i,origin-240))%1000==0
                 and (tag!='194158' or not (origin<=ms<stop)) and
                 not (method=='loss' and ms>=stop and i in loss))
        b.pending=[(i,k,0) for i,k,_ in b.pending]
        b.step(ms,commands.get(ms),reply,hb)
    outputs=[(t,bus+1,i,data.hex(),ok) for t,bus,i,data,ok in f.tx if bus==1]
    disable=[row for row in outputs if row[3]==DISABLE.hex()]
    transitions=[]
    for row in b.samples:
        values=[row['ms']-stop,row['mask'],int(bool(row['flags']&8)),row['fault']]
        if not transitions or transitions[-1][1:]!=values[1:]:transitions.append(values)
    last={i:max([ms-stop for ms,d,mid,kind,raw in b.events if mid==i and d=='rx' and kind=='mit'],default=None) for i in IDS}
    observed={i:int(v['mit_ms'])-reference-(3000 if tag=='194158' else 0) for i,v in loss.items()}
    out=folder/'replay';out.mkdir(exist_ok=True)
    (out/(tag+'-'+version+'-'+method+'.json')).write_text(json.dumps(dict(sha=f.sha,cmds=commands,acks=b.acks,
        hip_events=b.events,tx=outputs,stop=stop,samples=b.samples,transitions=transitions,observed_last=observed,
        sim_last=last),separators=(',',':')))
    return dict(tag=tag,version=version,scenario=method,ack=str([(x[1],x[2])for x in b.acks]),
        fd=len(disable),wheel_stop=sum(i==512 and t>=stop and data=='00'*8 for t,_,i,data,_ in outputs),
        simulated_last_mit=last,observed_last_mit=observed,mask_end=hex(b.samples[-1]['mask']),transitions=transitions)

if __name__=='__main__':
    folder=Path(sys.argv[1]);paths=locate(folder);print(sys.argv,datetime.datetime.now().astimezone().isoformat(),flush=True)
    jobs=[(tag,k,paths[k],folder,m) for tag,vs in [('191705',['before','after','guard']),('193401',['before','after','guard']),('194158',['incident','guard'])] for k in vs for m in ['normal','loss']]
    with ProcessPoolExecutor(4) as pool:results=list(pool.map(replay,jobs))
    with (folder/'replay.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=results[0]);writer.writeheader();writer.writerows(results)
    for r in results: print(r['tag'],r['version'],r['scenario'],r['fd'],r['wheel_stop'],r['mask_end'],r['ack'],r['transitions'][-1])
    print(datetime.datetime.now().astimezone().isoformat())
