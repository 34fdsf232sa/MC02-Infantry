#!/usr/bin/env python3
"""Read-only replay of archived 2026-12-18 captures. No MCU or network libraries."""
from binascii import crc_hqx
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path
import csv
import hashlib
import json
import re
import struct

ROOT = Path(__file__).resolve().parents[2]
LOG = ROOT / 'diagnostics/logs'
OUT = LOG / '20261218-213437-offline-elf-can/history'
FOCUS = ('191705', '193401', '193703', '193807', '194158')
HIPS = dict(LF=5, LR=3, RF=4, RR=2)
FIELDS = json.loads((LOG/'20261218-can-investigation/can-diagnostic-schema.json').read_text())['bus_words']
EXTRA = ([f'clear_{op}_id{i}' for op in ('submitted','completed') for i in range(2,6)] +
         'last_error_ecr last_error_psr status_events bus_off retry_classic retry_fd queue_classic queue_fd pad0 pad1'.split())
PAGE = re.compile(r'(CAN2|CEX2) p([0-9]) t([0-9a-f]+) ([0-9a-f]+) ([0-9a-f]+) ([0-9a-f]+)')
RX = re.compile(r'RX([0-3]) t([0-9a-f]+) b([0-3])/([0-3]) d([0-9]+) tx([0-9a-f]+) f([0-9a-f]+)')


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def save(name, rows):
    keys = dict.fromkeys(k for row in rows for k in row)
    with (OUT/(name+'.csv')).open('w',newline='') as fp:
        w = csv.DictWriter(fp, fieldnames=list(keys))
        w.writeheader()
        w.writerows(rows)


def records(path, bad):
    with path.open('rb') as fp:
        for line, raw in enumerate(fp, 1):
            try:
                yield line, json.loads(raw)
            except json.JSONDecodeError:
                bad.append(f'{path.parent.name}/{path.name}#{line}')


def provenance():
    actions, captures = [], {}
    for p in sorted(LOG.glob('20261218-*/*.command.json')):
        d = json.loads(p.read_text())
        cmd = ' '.join(d.get('command', []))
        if 'capture_' in cmd and 'python' in cmd:
            captures[d['started_at'][11:19].replace(':','')] = d | {'file':str(p.relative_to(LOG))}
        if 'flash' in p.name and 'capture' not in p.name and 'analysis' not in p.name:
            kind = 'flash'
        elif '--build bsp/mc02/build/' in cmd:
            kind = 'build'
        else:
            continue
        log = p.with_name(p.name.replace('.command.json','.log'))
        msg = log.read_text(errors='replace') if log.exists() else ''
        programmed = re.search(r'programmed ([0-9]+) bytes', msg)
        before, after = (d.get('elf_sha256_'+x) for x in ('before','after'))
        ok = d.get('returncode') == 0 and programmed and before and before == after
        actions.append(dict(start=d['started_at'], end=d.get('ended_at'), kind=kind,
                            rc=d.get('returncode'), sha_before=before, sha_after=after,
                            programmed_bytes=programmed[1] if programmed else None,
                            flash_evidence=bool(ok and kind=='flash'), source=str(p.relative_to(LOG))))
    actions.sort(key=lambda a:a['start'])
    save('actions', actions)
    images = []
    for p in sorted(OUT.parent.glob('*.elf')):
        sha = digest(p)
        images.append(dict(image=p.name,sha256=sha,
                           build=' '.join(a['source'] for a in actions if a['kind']=='build' and a['rc']==0 and a['sha_after']==sha),
                           flash=' '.join(a['source'] for a in actions if a['flash_evidence'] and a['sha_after']==sha)))
    save('images',images)
    return captures, [a for a in actions if a['flash_evidence']]


def wire(tag, path, bad):
    # The capture tool timestamps decoded records before recvfrom. Use datagram
    # timestamps for host TX/ACK and join by sequence, not rounded elapsed.
    pending, commands = {}, []
    stats = Counter()
    for ln,r in records(path,bad):
        b = bytes.fromhex(r['hex'])
        if r['direction']=='tx':
            if b[:3]!=bytes.fromhex('a55a02') or len(b)!=28:
                continue
            if crc_hqx(b[:-2],65535)!=int.from_bytes(b[-2:],'little'):
                stats['bad_tx_crc']+=1
                continue
            if b[4]==19:
                stats['diag_tx']+=1
                continue
            row = dict(tag=tag,cmd=b[4],arg=b[5],ints=str(struct.unpack_from('<4h',b,6)),seq=b[3],
                       udp_tx_line=ln,tx_s=round(r['elapsed'],6),tx_host=r['wall_time'],tx_hex=r['hex'])
            commands.append(row)
            pending[b[3],b[4]]=row
        else:
            offset=0
            while offset+4<=len(b):
                size={129:12,130:84,131:24,132:36,133:64}.get(b[offset+2])
                if b[offset:offset+2]!=bytes.fromhex('a55a') or not size or offset+size>len(b):
                    offset+=1
                    continue
                f=b[offset:offset+size]
                offset+=size
                if crc_hqx(f[:-2],65535)!=int.from_bytes(f[-2:],'little'):
                    stats['bad_rx_crc']+=1
                    continue
                if f[2]!=131:
                    continue
                if f[4]==19:
                    stats['diag_ack_wire']+=1
                    continue
                row=pending.pop((f[3],f[4]),None)
                if row:
                    row.update(udp_ack_line=ln,ack_s=round(r['elapsed'],6),ack_host=r['wall_time'],
                               status=f[5],ack_hex=f.hex())
    return stats, commands


def parse(tag,path,bad):
    frames, diags, texts, groups, changes = [], [], [], {}, []
    prev=None
    for n,r in records(path,bad):
        if 'uptime_ms' in r:
            state={k:r[k] for k in ('motor_online_mask','armed','hw_enabled','rl_mode_name','rl_fault_name')}
            if state!=prev:
                changes.append(dict(tag=tag,line=n,elapsed=r['elapsed'],uptime=r['uptime_ms'],**state))
            prev=state
            frames.append((n,r))
        elif 'diagnostic' in r:
            d=r['diagnostic']
            words=struct.unpack('<3I',struct.pack('<4hI',*d['values'],d['count']))
            if 'words' in d and list(words)!=d['words']:
                raise ValueError((tag,n,'invalid words'))
            diags.append(dict(tag=tag,line=n,elapsed=d['elapsed'],cmd=d['command'],arg=d['argument'],
                              status=d['status'],w0=words[0],w1=words[1],w2=words[2],payload=struct.pack('<2I',*words[:2]).hex()))
        elif 'text' in r:
            t=r['text'].strip()
            m=PAGE.fullmatch(t)
            if m:
                kind,pg,stamp=m[1],int(m[2]),int(m[3],16)
                g=groups.setdefault((kind,stamp),dict(tag=tag,kind=kind,stamp=stamp,pages='',lines=''))
                g['pages']+=str(pg)
                g['lines']+=f'{n} '
                words=tuple(int(x,16) for x in m.groups()[3:])
                fields=FIELDS if kind=='CAN2' else EXTRA
                g.update(zip(fields[3*pg:3*pg+3],words))
                if pg==0:
                    g['page0_s']=r['elapsed']
                if diags:
                    d=diags[-1]
                    if d['cmd']==19 and d['arg']==(17 if kind=='CAN2' else 45)+pg and not d['status'] and words==tuple(d[k] for k in ('w0','w1','w2')):
                        g['checked']=g.get('checked',0)+1
            if t.startswith(('RX','HIP','HB')):
                texts.append((n,t))
    return frames,diags,texts,list(groups.values()),changes


def hip_rows(tag,diags,texts):
    rows=[]
    for d in diags:
        if d['cmd']!=19 or d['status']:
            continue
        a=d['arg']
        base=next((b for b in (0,4,35,57) if b<=a<b+4),None)
        if base is None:
            continue
        idx=a-base
        hip=list(HIPS)[idx]
        x=dict(tag=tag,hip=hip,id=HIPS[hip],line=d['line'],elapsed=d['elapsed'],arg=a)
        u,v,w=d['w0'],d['w1'],d['w2']
        if base==0:
            x.update(state=struct.unpack('<h',struct.pack('<H',v&65535))[0],mit_n=w,bus=v>>16)
        elif base==4:
            x.update(raw_n=w,raw8=d['payload'])
            for ln,t in texts:
                if ln<=d['line']:
                    continue
                if ln>d['line']+6:
                    break
                m=RX.fullmatch(t)
                if m and int(m[1])==idx:
                    x.update(rx_line=ln,raw_ms=int(m[2],16),rx_bus=m[3],query_bus=m[4],dlc=m[5],
                             query=int(m[6],16),fail=int(m[7],16))
                    break
        elif base==35:
            x.update(mit_ms=u,hb_ms=v,hb_n=w)
        else:
            x.update(setup_n=u,setup_ms=v,raw_at_setup_read=w)
        rows.append(x)
    return rows


def series(rows,key):
    return ' '.join(str(r[key]) for r in rows if key in r)


def analyze():
    captures,flashes=provenance()
    tables=defaultdict(list)
    bad=[]
    for path in sorted(LOG.glob('can-20261218-*/capture.jsonl')):
        tag=path.parent.name[-6:]
        meta=captures.get(tag) or captures[str(int(tag)-1)]
        udp=path.with_name('capture.udp.jsonl')
        stats,commands=wire(tag,udp,bad)
        frames,diags,texts,groups,changes=parse(tag,path,bad)
        hips=hip_rows(tag,diags,texts)
        bus=[g for g in groups if g['kind']=='CAN2']
        cex=[g for g in groups if g['kind']=='CEX2']
        uptime=[r['uptime_ms'] for _,r in frames]
        known=[a for a in flashes if a['end']<=meta['started_at']]
        tables['captures'].append(dict(tag=tag,source=meta['file'],rc=meta.get('returncode'),
            elf_local_before=meta.get('elf_sha256_before'),elf_local_after=meta.get('elf_sha256_after'),
            last_logged_flash_before_start=known[-1]['sha_after'] if known else '',
            frames=len(frames),uptime_first=uptime[0] if uptime else None,uptime_last=uptime[-1] if uptime else None,
            armed=sum(r['armed'] for _,r in frames),hw=sum(r['hw_enabled'] for _,r in frames),
            masks=str(dict(Counter(r['motor_online_mask'] for _,r in frames))),
            ack_n=len(diags),can2_groups=len(bus),full_can2=sum(g['pages']=='012345678' for g in bus),
            cel=series(bus,FIELDS[25]),capture_sha256=digest(path),udp_sha256=digest(udp),**stats))
        prev=None
        for g in bus:
            for op,total in [('submitted','tx_submitted'),('completed','tx_complete')]:
                keys=[f'{op}_id{i}' for i in range(2,6)]
                if all(k in g for k in keys) and total in g:
                    g['hip_'+op]=sum(g[k] for k in keys)
                    g['other_'+op]=g[total]-g['hip_'+op]
            if tag in FOCUS and prev:
                dt=g['stamp']-prev['stamp']
                a=dict(tag=tag,from_ms=prev['stamp'],to_ms=g['stamp'],dt=dt)
                for k in ('tx_submitted','hip_submitted','other_submitted','tx_complete',
                          'hip_completed','other_completed',FIELDS[25]):
                    if k in g and k in prev:
                        a[k]=g[k]-prev[k]
                if 'hip_submitted' in a and tag!='194158':
                    a['hip_above_8ms_estimate']=a['hip_submitted']-dt/8
                for k in ('ECR','PSR'):
                    if k in g:
                        a[k+'_end']=hex(g[k])
                tables['intervals'].append(a)
            prev=g
        for r in commands:
            for d in diags:
                if d['cmd']==r['cmd'] and d['arg']==r['arg'] and d['status']==r.get('status') and struct.pack('<3I',d['w0'],d['w1'],d['w2']).hex()==r['ack_hex'][12:36] and abs(r['ack_s']-d['elapsed'])<0.15:
                    r.update(ack_line=d['line'],decoded_s=d['elapsed'],
                        prev_ms=next((x['uptime_ms'] for n,x in reversed(frames) if n<d['line']),None),
                        next_ms=next((x['uptime_ms'] for n,x in frames if n>d['line']),None))
                    break
        if tag in FOCUS:
            assert all('ack_line' in r for r in commands)
            assert len(commands)==sum(d['cmd']!=19 for d in diags)
            assert all(g['checked']==len(g['pages']) for g in groups)
            assert stats['diag_ack_wire']==sum(d['cmd']==19 for d in diags)
            assert not stats['bad_rx_crc'] and not stats['bad_tx_crc']
        for key,rows in [('events',changes),('commands',commands),('diagnostics',diags),('hips',hips),('can2',bus),('cex2',cex)]:
            tables[key].extend(rows)
        for hip,mid in HIPS.items():
            h=[r for r in hips if r['hip']==hip]
            bit=1<<list(HIPS).index(hip)
            loss=next((r for r in changes if not r['motor_online_mask']&bit),None)
            summary=dict(tag=tag,hip=hip,id=mid)
            for k in ['mit_n','state','mit_ms','hb_ms','hb_n','raw_ms','raw_n','query','fail','setup_n','raw_at_setup_read','raw8']:
                summary[k]=series(h,k)
            for k in ['raw006','submitted','completed']:
                summary[k]=series(bus,f'{k}_id{mid}')
            tables['series'].append(summary)
            if tag in FOCUS and loss:
                last={k:r[k] for r in h for k in r}
                threshold=max(last['mit_ms']+120,last['hb_ms']+2000)
                raw=[r for r in h if 'query' in r]
                after=[r for r in bus if r['stamp']>last['mit_ms']]
                a=dict(tag=tag,hip=hip,id=mid,mit_ms=last['mit_ms'],hb_ms=last['hb_ms'],
                    expiry_ms=threshold,mask_drop_ms=loss['uptime'],lag_ms=loss['uptime']-threshold,
                    mit_n=last['mit_n'],hb_n=last['hb_n'],raw_n=last['raw_n'],
                    residual=last['raw_n']-last['mit_n']-last['hb_n'],raw8=last['raw8'],
                    raw_ms=last['raw_ms'],query_delta_last_pair=raw[-1]['query']-raw[-2]['query'],
                    query_fail=last['fail'],state=last['state'],setup=last['setup_n'])
                for field in ['raw006','submitted','completed']:
                    k=f'{field}_id{mid}'
                    values=[g[k] for g in after if k in g]
                    a[field+'_delta_post']=values[-1]-values[0] if len(values)>=2 else None
                tables['loss'].append(a)
    assert len(tables['loss'])==7
    assert all(x['residual']==0 and x['raw_ms']==x['mit_ms'] and 0<x['lag_ms']<=20
               for x in tables['loss'])
    (OUT/'checks.json').write_text(json.dumps(dict(skipped=bad,rows={k:len(v) for k,v in tables.items()}),indent=2)+chr(10))
    for k,v in tables.items():
        save(k,v)
    print('skipped malformed records',bad)
    print('rows',{k:len(v) for k,v in tables.items()})
    for r in tables['loss']:
        print(r)


if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    started=datetime.now().astimezone().isoformat()
    result=dict(start=started,command=['python3','-B',str(Path(__file__).relative_to(ROOT))],
                cwd=str(ROOT),script_sha256=digest(Path(__file__)),rc=1)
    try:
        analyze()
        result['rc']=0
    finally:
        result['end']=datetime.now().astimezone().isoformat()
        (OUT/'run.json').write_text(json.dumps(result,indent=2)+chr(10))
