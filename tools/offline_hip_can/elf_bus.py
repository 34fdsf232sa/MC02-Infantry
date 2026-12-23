"""Feed Cortex firmware submit traces into a separate classic CAN timing model.

Frame time includes IFS. All latency choices are model assumptions, not measurements.
This is one-way from the ELF; event timing is not fed back into the task scheduler.
"""
from collections import deque,Counter
from datetime import datetime
from pathlib import Path
import sys,csv,json,random
from motors import IDS,DISABLE,WHEEL,telemetry,INCIDENT
import can_bus as can

# Synthetic status data from measured raw positions. Only the ID/tail affect arbitration and length.
FB={i:can.wire(6,telemetry(i,INCIDENT[i])) for i in IDS}
W={i:len(can.wire(i,WHEEL)) for i in (0x202,0x204)}
END=350000

def simulate(txs,delay,jitter,phase,seed,reply_fd=True,policy='normal',trace=None,delivered=None):
    """Start 40 ms before stop with TEC=0. Two independent wheel senders at ~1 kHz.
    Error handling is the simplified sender model of can_bus.py, including suspend time.
    policy='inhibit' is a counterfactual lockout at error passive, NOT CAN standard behavior.
    """
    rng=random.Random(seed)
    fifo=deque(txs)
    due={0x202:phase,0x204:(phase+463)%988}
    q={i:deque() for i in IDS}; tec=dict.fromkeys(IDS,0); peak=tec.copy(); suspend=tec.copy()
    rx={i:[0] for i in IDS}; muted=set(); errors=collisions=0
    now=0
    while now<END:
        head=fifo[0][0] if fifo else END
        ready={i:max(suspend[i],v[0]) for i,v in q.items() if v}
        now=max(now,min(head,*due.values(),*ready.values()))
        if now>=END:break
        group=tuple(i for i in ready if ready[i]<=now)
        # Independently arbitrate one MC02 FIFO head, hip replies and the two C620 senders.
        best=min([i for i in due if due[i]<=now]+([fifo[0][1]] if head<=now else [])+([6] if group else []))
        winner=None
        if best in due:
            length=W[best]; due[best]+=989 if best==0x202 else 988; event='wheel_rx'
        elif best!=6:
            _,mid,data=fifo.popleft();length=len(can.wire(mid,data));event='mcu_tx'
            if mid in IDS and mid not in muted and (reply_fd or data!=DISABLE):
                q[mid].append(now+length-3+max(0,delay+rng.randint(-jitter,jitter)))
        else:
            if len(group)>1:
                collisions+=1
                winner,err=can.resolve(group,tuple(i for i in group if tec[i]>=128))
            else:winner,err=group[0],0
            length=err+23 if err else len(FB[winner]); event='collision' if err else 'hip_rx'
            errors+=bool(err)
            for i in group:
                q[i].popleft()
                if i==winner:
                    rx[i].append(now+length-3);tec[i]=max(0,tec[i]-1)
                else:
                    tec[i]+=8;peak[i]=max(peak[i],tec[i]);q[i].appendleft(0)
                    if tec[i]>=256 or (policy=='inhibit' and tec[i]>=128):
                        muted.add(i);q[i].clear()
                if tec[i]>=128:suspend[i]=now+length+8
        if delivered is not None and event in ('hip_rx','wheel_rx'):
            delivered.append((now+length-3,winner if event=='hip_rx' else best))
        if trace is not None and 36000<=now<=55000:
            trace.append(dict(t_us=now-40000,event=event,id=best,duration=length,ready=group,
                              winner=winner,tec=tuple(tec.values())))
        now+=length
    mask=0x30;gap=0
    for j,i in enumerate(IDS):
        if len(rx[i])>1 and END-rx[i][-1]<=120000:mask|=1<<j
        times=rx[i]+[END];gap=max(gap,max(b-a for a,b in zip(times,times[1:])))
    return dict(delay=delay,jitter=jitter,phase=phase,seed=seed,reply_fd=reply_fd,policy=policy,
                errors=errors,collisions=collisions,peak_tec=max(peak.values()),peaks=tuple(peak.values()),
                bus_off=tuple(i for i in IDS if peak[i]>=256),max_gap_us=gap,final_mit_mask=hex(mask))


def write(file,rows):
    with file.open('w',newline='') as h:
        w=csv.DictWriter(h,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def main(out):
    print(datetime.now().astimezone().isoformat(),sys.argv,flush=True)
    rows=[]
    for case in ['191705-before','191705-after','193401-before','193401-after','194158-incident','194158-guard']:
        src=json.loads((out/'replay'/(case+'-normal.json')).read_text())
        txs=[((t-src['stop']+40)*1000,i,bytes.fromhex(d)) for t,bus,i,d,ok in src['tx']
             if bus==2 and ok and -40<=t-src['stop']<310]
        assert txs
        for reply_fd,policy in [(True,'normal'),(False,'normal'),(True,'inhibit')]:
            if policy=='inhibit' and not any(d==DISABLE for t,i,d in txs):continue
            subset=[]
            for delay in (20,50,100,150,200,250,300,400,600):
                for jitter in (0,10,50):
                    for seed in range(8):
                        phase=seed*123
                        trace=[] if (delay,jitter,seed)==(100,0,0) else None
                        row=simulate(txs,delay,jitter,phase,seed,reply_fd,policy,trace)
                        subset.append(dict(case=case,**row))
                        if trace is not None:write(out/f'wire-{case}-{policy}-{int(reply_fd)}.csv',trace)
            rows.extend(subset)
            print(case,policy,'FD replies',reply_fd,len(subset),'errors in',sum(r['errors']>0 for r in subset),
                  'max TEC',max(r['peak_tec'] for r in subset),'max gap',max(r['max_gap_us'] for r in subset),
                  Counter(r['final_mit_mask'] for r in subset),flush=True)
    write(out/'wire.csv',rows)
    print(datetime.now().astimezone().isoformat(),len(rows))

if __name__=='__main__':main(Path(sys.argv[1]))
