"""Regression checks for the firmware and wire replays. Uses only local outputs."""
from pathlib import Path
import csv,json,sys,hashlib,datetime
from firmware import IMAGES,locate

folder=Path(sys.argv[1]);print(datetime.datetime.now().astimezone().isoformat(),sys.argv)
if not __debug__:raise RuntimeError('assertions required')
def read(file):
    with (folder/file).open() as h:return list(csv.DictReader(h))
for k,p in locate(folder).items():
    assert hashlib.sha256(p.read_bytes()).hexdigest()==IMAGES[k][0]
    print(k,IMAGES[k][0],p)
mx=read('matrix.csv');assert len(mx)==96
M={(r['version'],r['case']):r for r in mx};assert len(M)==96
for (name,case),r in M.items():
    d=json.loads((folder/'matrix'/f'{name}-{case}.json').read_text());assert d['elf']==IMAGES[name][0]
    assert all((x[1] in (1,2,3) and x[2] in (2,3,4,5,512) and len(x[3])==16) for x in d['tx_calls'])
    if case=='timed':assert (int(r['fc']),int(r['fd']))==(4,8) and int(r['control'])>200
    if case=='idle_hb':assert r['mask_end']=='63'
for name in ('floor','diag'):
    assert M[name,'timed']['mask_end']=='48' and M[name,'idle_no_hb']['zero_queries']=='0'
    assert M[name,'idle_hb']['mit_end']=='0'
for name in ('before','after','incident','guard'):
    for case in ('timed','drop_40ms','drop_200ms','can_unavailable','fd_no_reply'):
        assert M[name,case]['mask_end']=='63' and M[name,case]['mit_end']=='1'
    assert M[name,'front_silent']['mask_end']=='58' and int(M[name,'front_silent']['lf_queries_since_1000'])>60
    assert M[name,'front_hb_only']['mask_end']=='63' and M[name,'front_hb_only']['mit_end']=='0'
    assert M[name,'front_setup_only']['mask_end']=='58'
    assert M[name,'fault_while_running']['fault_end']=='2'
    assert M[name,'idle_stop']['fd']==('8' if name=='before' else '0')
    assert (M[name,'candidate']['rf400'],M[name,'candidate']['temp400'])==(('731','23') if name=='guard' else ('12334','82'))
    assert M[name,'incident_pose']['fc']==('4' if name=='incident' else '0')
print('PASS 96 ELF cases including polling, timeout, mask, rejected frame and retained failure state')
replay=read('replay.csv');assert len(replay)==16
for r in replay:
    assert r['mask_end']==('0x3f' if r['scenario']=='normal' else ('0x38' if r['tag']=='191705' else '0x3a'))
    assert (r['fd'],r['wheel_stop'])==(('8','5') if r['version'] in ('before','incident') else ('0','0'))
print('PASS 16 command replays. No response loss unless injected.')
wire=read('wire.csv');normal=[r for r in wire if r['policy']=='normal'];assert len(normal)==2592
assert all(r['bus_off']=='()' and r['final_mit_mask']=='0x3f' and int(r['max_gap_us'])<120000 for r in normal)
assert all(r['errors']=='0' for r in normal if r['reply_fd']=='False')
print('PASS wire scans',len(wire),'baseline',len(normal),'errors',sum(int(r['errors'])>0 for r in normal),'largest gap us',max(int(r['max_gap_us']) for r in normal))
closed=read('closed.csv');assert len(closed)==18
assert all(r['tx_equal']=='True' and r['mask']==r['timing_model_mask'] for r in closed)
print('PASS 18 feedback replays match CAN2 TX time/ID/data and predicted masks')
assert len(json.loads((folder/'read_only.json').read_text()))==24
print('PASS 24 diagnostic vectors'); print(datetime.datetime.now().astimezone().isoformat())
