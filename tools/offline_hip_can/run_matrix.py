"""Run all tests from repository root. The folder contains hash-checked historical ELFs."""
import argparse, csv, json, sys, datetime, hashlib, time
from pathlib import Path
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from firmware import Firmware, locate, IMAGES
from motors import Bench, IDS, INCIDENT, NOMINAL

SCENARIOS = ('idle_no_hb','idle_hb','idle_stop','idle_stop_state1','timed','fd_no_reply',
             'drop_40ms','drop_200ms','front_silent','front_hb_only','front_setup_only',
             'candidate','can_unavailable','incident_pose','fault_while_running','timed_state0')


def worker(job):
    path,case,folder=job
    f=Firmware(path)
    b=Bench(f, INCIDENT if case in ('incident_pose','candidate') else NOMINAL)
    # All times are virtual milliseconds. Synthetic replies enter the ISR one task tick later.
    timed=case in ('timed','fd_no_reply','drop_40ms','drop_200ms','front_silent','front_hb_only',
                   'front_setup_only','incident_pose','fault_while_running','timed_state0')
    cmds={}
    if case.startswith('idle_stop'):cmds[400]=(12,0)
    if timed:cmds[300]=(13,0,(500,0,0,0))
    if case=='incident_pose':cmds[120]=(7,0,(-1471,4054,7,-91))
    stop_at=None
    def rule(t,mid,tag):
        nonlocal stop_at
        if tag=='disable' and stop_at is None:stop_at=t
        if case=='fd_no_reply' and tag=='disable':return None
        if mid in (4,5):
            if case=='fault_while_running' and t>=550:return None
            if stop_at is not None:
                if case=='drop_40ms' and t<stop_at+40:return None
                if case=='drop_200ms' and t<stop_at+200:return None
                if case=='front_setup_only':return 'setup'
                if case in ('front_silent','front_hb_only'):return None
        return 'mit'
    # Deliberately omit standby heartbeat in the transient test to expose MIT-only timeouts.
    for t in range(100, (3262 if case in ('front_hb_only','front_silent','front_setup_only','idle_hb') else 1522),2):
        hb=()
        if case=='idle_hb' and (t-104)%1000==0:hb=IDS
        if case=='front_hb_only' and (t-900)%1000==0:hb=(4,5)
        if case=='can_unavailable':f.bus_idle=not (400<=t<700)
        if case in ('idle_stop_state1','timed_state0'):
            b.pending=[(i,k,int(case=='idle_stop_state1' and t<=400)) for i,k,_ in b.pending]
        if case=='candidate' and t==400:
            f.now=t
            b.receive(4,'candidate'); b.pending=[item for item in b.pending if item[0]!=4]
        b.step(t,cmds.get(t),rule,hb)
    # Collapse telemetry transitions while preserving motor counts and raw traces.
    changes=[]
    for r in b.samples:
        item=[r['ms'],r['mask'],int(bool(r['flags']&8)),r['mode'],r['fault']]
        if not changes or item[1:]!=changes[-1][1:]:changes.append(item)
    s400=next(r for r in b.samples if r['ms']==400)
    fd=[e for e in b.events if e[3]=='disable']
    end=b.samples[-1];post=[r for r in b.samples if r['ms']>=1000]
    trace={'elf':f.sha,'scenario':case,'tx_calls':[(ms,bus+1,mid,d.hex(),ok) for ms,bus,mid,d,ok in f.tx],
           'hip_events':b.events,'samples':b.samples,'acks':b.acks,'transitions':changes}
    (folder/(f.name+'-'+case+'.json')).write_text(json.dumps(trace,separators=(',',':')))
    row={'version':f.name,'case':case,'end_ms':end['ms'],'mask400':s400['mask'],'rf400':s400['raw'][2],
         'temp400':s400['temp'],'mask_end':end['mask'],'mit_end':int(bool(end['flags']&8)),
         'fault_end':end['fault'],'fc':sum(m.tx['enable'] for m in b.motors.values()),'fd':len(fd),
         'fd_ms':stop_at,'max_fd_same_ms':max(Counter(e[0] for e in fd).values(),default=0),
         'control':sum(m.tx['control'] for m in b.motors.values()),'zero_queries':sum(m.tx['zero'] for m in b.motors.values()),
         'lf_queries_since_1000':sum(e[0]>=1000 and e[2]==5 and e[3]=='zero' for e in b.events),
         'non63_samples_since_1000':sum(r['mask']!=63 for r in post),'transitions':json.dumps(changes,separators=(',',':'))}
    return row


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive',type=Path);parser.add_argument('--jobs',type=int,default=3)
    args=parser.parse_args(); folder=args.archive/'matrix';folder.mkdir(exist_ok=True)
    paths=locate(args.archive)
    def now():return datetime.datetime.now().astimezone().isoformat()
    meta=dict(started=now(),command=sys.argv,images=IMAGES,devices='none',physical_bus='not acquired',
              paths={k:str(v) for k,v in paths.items()})
    print(meta,flush=True)
    jobs=[(p,case,folder) for p in paths.values() for case in SCENARIOS]
    with ProcessPoolExecutor(args.jobs) as pool:rows=list(pool.map(worker,jobs))
    with (args.archive/'matrix.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    for case in SCENARIOS:
        print(case,[(r['version'],r['mask_end'],r['mit_end'],r['fd'],r['fault_end']) for r in rows if r['case']==case])
    meta.update(ended=now(),rows=len(rows)); (args.archive/'matrix_meta.json').write_text(json.dumps(meta,indent=2))

if __name__=='__main__':main()
