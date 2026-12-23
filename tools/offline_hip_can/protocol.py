#!/usr/bin/env python3
"""Offline 0x006 snapshot census. Run with python3 -B tools/offline_hip_can/protocol.py."""
import csv
import hashlib
import json
import re
import struct
import sys
from collections import Counter, defaultdict
from datetime import datetime
from itertools import groupby
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOG = ROOT / 'diagnostics/logs'
OUT = LOG / '20261218-213437-offline-elf-can/protocol'
DOC = ROOT / 'docs/can_bus_diagnostics/2026-12-15/logs'
HIPS = ['LF', 'LR', 'RF', 'RR']
IDS = [5, 3, 4, 2]
SIG = {'fe01004c594aef': 'heartbeat', 'fe5345545550ef': 'SETUP', 'fe4d4f544f52ef': 'MOTOR'}
RX = re.compile(r'RX(\d) t(\w+) b(\d)/(\d) d(\d+) tx(\w+) f(\w+)')
OLD = re.compile(r'0x006\s+n=(\d+).*?Hz\s+(?:距今\d+ms\s+)?((?:[\da-f]{2}\s+){7}[\da-f]{2})\b', re.I)


def save(name, rows):
    with (OUT / (name+'.csv')).open('w', newline='') as f:
        writer = csv.DictWriter(f, list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)


def features(payload):
    b = bytes.fromhex(payload)
    p = int.from_bytes(b[1:3], 'big')
    v = b[3]*16 + (b[4] >> 4)
    t = (b[4] & 15)*256 + b[5]
    return dict(payload=payload, kind=SIG.get(payload[2:], 'other'), mid=b[0]&15, state=b[0]>>4,
                p_be=round(p*25/65535-12.5, 6), p_le=round((b[2]*256+b[1])*25/65535-12.5, 6),
                v=round(v*90/4095-45, 6), torque=round(t*36/4095-18, 6),
                mos=struct.unpack('b', b[6:7])[0], rotor=struct.unpack('b', b[7:])[0])


def census(rows):
    return dict(n=len(rows), distinct=len(set(rows)), kinds=Counter(features(x)['kind'] for x in rows),
                states=Counter(x[0] for x in rows), tails=Counter(x[-4:] for x in rows),
                bytes=[Counter(x[i:i+2] for x in rows) for i in range(0,16,2)])


def analyze():
    inputs = sorted(LOG.glob('can-20261218-*/capture.jsonl')) + sorted(
        LOG.glob('20261218-can-investigation/mc02-diagnostic-*.jsonl'))
    old = sorted(DOC.rglob('*.log'))
    legacy, records, spans, changes, spikes, pages, intervals = [], [], [], [], [], [], []
    errors = Counter()
    order_tests, excluded = [], []
    for f in old:
        for line, s in enumerate(f.open(errors='replace'), 1):
            m = OLD.search(s)
            if m:
                legacy.append(dict(file=str(f.relative_to(DOC)), line=line, shared_count=int(m[1]),
                                   **features(''.join(m[2].split()).lower())))
            elif re.search(r'0x006\s+n=', s):
                errors['legacy_incomplete'] += 1
    for f in inputs:
        key = f.parent.name if f.name=='capture.jsonl' else f.stem
        series = defaultdict(list)
        last = None
        last_ms = -1
        for line, s in enumerate(f.open(), 1):
            try:
                o = json.loads(s)
            except json.JSONDecodeError:
                errors['bad_json'] += 1
                excluded.append(dict(file=key,line=line,reason='bad_json'))
                continue
            if 'motor_online_mask' in o:
                mask = o['motor_online_mask'] & 15
                assert o['uptime_ms'] >= last_ms, (key,line)
                last_ms = o['uptime_ms']
                if mask != last:
                    changes.append(dict(file=key,line=line,ms=last_ms,previous=last,mask=mask,
                                        hw=o['hw_enabled'],elapsed=o['elapsed']))
                last = mask
                if abs(o['p_hip_raw_rf_rad'])>12:
                    spikes.append(dict(file=key,line=line,ms=last_ms,p=o['p_hip_raw_rf_rad'],
                                       q=o['q_hip_rf_rad'],max_temp=o['max_motor_temp_c'],mask=mask))
            m = RX.search(o.get('text',''))
            if m:
                rows = series[4+int(m[1])]
                if rows and 0 <= o['elapsed']-rows[-1]['elapsed'] < .15 and 'dlc' not in rows[-1]:
                    rows[-1].update(stamp=int(m[2],16),bus=int(m[3]),tx_bus=int(m[4]),dlc=int(m[5]),
                                    queued=int(m[6],16),fail=int(m[7],16))
            d = o.get('diagnostic',{})
            if d.get('command') != 19:
                continue
            a = d['argument']
            if d['status']:
                errors['ack_status_'+str(d['status'])] += 1
                excluded.append(dict(file=key,line=line,reason=d['status'],arg=a))
                continue
            if a not in (*range(8), *range(35,39), *range(57,61)):
                continue
            k = a if a<4 else a-4 if a<8 else a-35 if a<39 else a-57
            r = dict(file=key,line=line,elapsed=d['elapsed'],hip=HIPS[k],arg=a,count=d['count'],ms_prev=last_ms,
                     online_prev=None if last is None else (last>>k)&1)
            series[a].append(r)
            words = struct.unpack('<2I',struct.pack('<4h', *d['values']))
            if 4<=a<8:
                payload = struct.pack('<4h', *d['values']).hex()
                assert payload == d['bytes']
                if d['count']:
                    r.update(features(payload))
                    assert r['mid']==IDS[k]
                else:
                    assert payload=='00'*8
                    r.update(kind='empty',payload=payload)
                records.append(r)
            else:
                if a<4:
                    r.update(p_mrad=d['values'][0],state=d['values'][2])
                elif a<39:
                    r.update(mit_stamp=words[0],hb_stamp=words[1])
                else:
                    r.update(setup_count=words[0],setup_stamp=words[1])
                pages.append(r)
        for k,hip in enumerate(HIPS):
            raw = series[k+4]
            # Compare positions only when both surrounding MIT reads agree.
            for x,y in zip(series[k],series[k][1:]):
                if x['count']==0 or x['count']!=y['count'] or x['p_mrad']!=y['p_mrad']:
                    continue
                for r in raw:
                    if x['line']<r['line']<y['line'] and r['kind']=='other':
                        order_tests.append(dict(file=key,hip=hip,line=r['line'],payload=r['payload'],
                                                mit=x['p_mrad'],be=round(1000*r['p_be']),le=round(1000*r['p_le'])))
            for count, group in groupby(raw, key=lambda x:x['count']):
                g = list(group)
                start,end = g[0],g[-1]
                assert len({r['payload'] for r in g})==1
                stamps = {r['stamp'] for r in g if 'stamp' in r}
                assert len(stamps)<=1
                if len(g)<2:
                    continue
                span = dict(file=key,hip=hip,count=count,kind=start['kind'],payload=start['payload'],
                            first=start['line'],last=end['line'],seconds=round(end['elapsed']-start['elapsed'],3),
                            samples=len(g),stamp=next(iter(stamps),None),offline=sum(x['online_prev']==0 for x in g))
                for a,name in [(k,'mit'),(k+35,'hb'),(k+57,'setup'),(k+4,'queued'),(k+4,'fail')]:
                    field = {'setup':'setup_count','queued':'queued','fail':'fail'}.get(name,'count')
                    vals = [x[field] for x in series[a] if start['line']<=x['line']<=end['line'] and field in x]
                    if len(vals)>1:
                        span[name+'_delta']=vals[-1]-vals[0]
                spans.append(span)
            # Compare only raw snapshots strictly inside a flat MIT interval.
            for mcount, group in groupby(series[k],key=lambda x:x['count']):
                g=list(group)
                inside=[x for x in raw if g[0]['line']<x['line']<g[-1]['line']]
                if len(inside)>=2:
                    hb=[r for r in series[k+35] if g[0]['line']<r['line']<g[-1]['line']]
                    intervals.append(dict(file=key,hip=hip,mit=mcount,raw_start=inside[0]['count'],
                                          raw_samples=len(inside),heartbeat_reads=sum(r['kind']=='heartbeat' for r in inside),
                                          hb_first=hb[0]['count'] if hb else None,hb_last=hb[-1]['count'] if hb else None,
                                          raw_end=inside[-1]['count'],first=inside[0]['line'],last=inside[-1]['line']))
    for name,rows in [('byte_order',order_tests),('excluded',excluded),('raw',records),('legacy',legacy),('pages',pages),('plateaus',spans),
                      ('mask',changes),('rf_spikes',spikes),('flat_mit',intervals)]:
        save(name,rows)
    valid=[r for r in records if r['count'] and r.get('dlc',8)==8]
    unique={(r['file'],r['hip'],r['count']):r for r in valid}
    freq=Counter(r['payload'] for r in valid)
    dedup=Counter(r['payload'] for r in unique.values())
    save('payloads',[dict(**features(x),reads=freq[x],by_counter=dedup[x]) for x in sorted(freq)])
    candidates=[dict(**features('04'+x),observed_rf=freq['04'+x]) for x in SIG]
    summary=dict(files=len(inputs),errors=errors,raw_reads=len(records),empty=sum(not r['count'] for r in records),
                 dlc=Counter(str(r.get('dlc','missing')) for r in records if r['count']),
                 raw=census(list(freq.elements())),by_counter=census(list(dedup.elements())),
                 legacy=census([r['payload'] for r in legacy]),rf_hypotheses=candidates,
                 mit_state=Counter(str(r['state']) for r in pages if r['arg']<4),
                 rf_12334_position_codes=[f'{p:04x}' for p in range(65536) if round((p*25/65535-12.5)*1000)==12334],
                 order_tests=len(order_tests),be_match=sum(r['mit']==r['be'] for r in order_tests),
                 le_match=sum(r['mit']==r['le'] for r in order_tests),
                 flat_mit=len(intervals),flat_mit_raw_up=sum(r['raw_end']>r['raw_start'] for r in intervals),
                 spikes=Counter(str((r['p'],r['max_temp'])) for r in spikes))
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    files=inputs+old+sorted(OUT.parent.glob('*.elf'))+[Path(__file__).resolve(),ROOT/'drivers/src/mit_motor.cpp',
        ROOT/'drivers/include/drivers/mit_motor.hpp',ROOT/'bsp/mc02/User/chassis_balance_app.cpp',
        ROOT/'bsp/mc02/User/chassis_balance_app.hpp',LOG/'20261218-can-investigation/can-diagnostic-schema.json']
    (OUT/'sources.sha256').write_text(''.join(f'{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(ROOT)}\n' for p in files))
    print({k:v for k,v in summary.items() if k not in ('raw','by_counter','legacy')})
    for k in ('raw','by_counter','legacy'):
        print(k,{a:b for a,b in summary[k].items() if a!='bytes'})


if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'run.log').open('a') as log:
        print(datetime.now().astimezone().isoformat(), 'python3 -B tools/offline_hip_can/protocol.py',sys.version, file=log,flush=True)
        try:
            analyze()
        except Exception as exc:
            print(datetime.now().astimezone().isoformat(), 'rc=1',repr(exc),file=log)
            raise
        print(datetime.now().astimezone().isoformat(), 'rc=0',file=log)
