"""Standalone, synthetic Classic CAN2 experiment. Run with python3 -B can_bus.py.

Time in us at 1 Mbit/s. Each scenario specifies command enqueue times, not
observed wire times. Only transmit errors caused by shared-ID data mismatch
are injected. See the generated notes for assumptions and exclusions.
"""
import csv
import hashlib
import sys
from collections import deque
from datetime import datetime
from functools import lru_cache
from pathlib import Path
from random import Random

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'diagnostics/logs/20261218-213437-offline-elf-can/bus'
IDS = (5, 3, 4, 2)  # LF LR RF RR, also the controller's FIFO order
FD = bytes.fromhex('ff ff ff ff ff ff ff fd')
ZERO = bytes.fromhex('7f ff 7f f0 00 00 07 ff')
REPLY = {i: bytes([i]) + bytes.fromhex('7f ff 7f f7 ff 19 19') for i in IDS}


def bits(n, width):
    return tuple((n >> i) & 1 for i in reversed(range(width)))


def crc15(seq):
    reg = 0
    for b in seq:
        top = (reg >> 14) ^ b
        reg = ((reg << 1) & 0x7fff) ^ (0x4599 if top else 0)
    return reg


@lru_cache(None)
def wire(identifier, data):
    # SOF, base ID, RTR, IDE, r0, DLC, data, CRC-15/CAN. Stuff through CRC.
    body = (0,) + bits(identifier, 11) + (0, 0, 0) + bits(len(data), 4)
    body += tuple(b for x in data for b in bits(x, 8))
    stuffed = []
    run = 0
    for b in body + bits(crc15(body), 15):
        run = run + 1 if stuffed and b == stuffed[-1] else 1
        stuffed.append(b)
        if run == 5:
            stuffed.append(1 - b)
            run = 1
    # CRC delimiter, acknowledged slot, ACK delimiter, EOF, intermission
    return tuple(stuffed) + (1, 0, 1) + (1,) * 10


FB = {i: wire(6, data) for i, data in REPLY.items()}


def schedule(mode, end):
    if mode == 'burst':
        yield from ((0, i, FD) for i in IDS)
        start = 2000
    elif mode == 'paced':
        yield from ((2000 * k, i, FD) for k, i in enumerate(IDS))
        start = 8000
    else:
        start = 0
    period = 8000 if mode == 'idle8' else 2000
    for k, t in enumerate(range(start, end, period)):
        yield t, IDS[k % 4], ZERO


@lru_cache(None)
def resolve(group, passive):
    """Shared 006 after arbitration. Return survivor or active error bit (1-based)."""
    remaining = list(group)
    # A passive recessive sender detects a bit error but its recessive flag
    # need not destroy the dominant transmitter's valid data stream.
    for pos in range(min(len(FB[i]) for i in group)):
        dominant = [i for i in remaining if not FB[i][pos]]
        if not dominant or len(dominant) == len(remaining):
            continue
        if any(i not in passive and FB[i][pos] for i in remaining):
            return None, pos + 1
        remaining = dominant
        if len(remaining) == 1:
            return remaining[0], 0
    raise ValueError('expected distinct replies')


def simulate(mode, delays, *, end=320000, retry=True, fd_reply=True,
             flag=12, trace=None, commands=None, jitter=0, seed=0):
    """delays in IDS order from command EOF. Optional custom FIFO (us, ID, bytes)."""
    assert mode in ('burst', 'paced', 'poll', 'idle8')
    delay = dict(zip(IDS, delays, strict=True))
    assert min(delays) >= 0 and 6 <= flag <= 12 and end > 0
    rng = Random(seed) if jitter else None
    assert 0 <= jitter <= min(delays)
    fifo = deque(schedule(mode, end) if commands is None else commands)
    queues = {i: deque() for i in IDS}
    tec = dict.fromkeys(IDS, 0)
    peak = tec.copy()
    suspend = tec.copy()
    rx = {i: [] for i in IDS}
    now = active = clashes = arb = tx = failed = retries = dropped = busy = 0
    while now < end:
        due = fifo[0][0] if fifo else end
        ready = {i: max(q[0][0], suspend[i]) for i, q in queues.items() if q}
        now = max(now, min(due, min(ready.values(), default=end)))
        if now >= end:
            break
        group = tuple(i for i in ready if ready[i] <= now)
        err_bit = 0
        if due <= now:
            # One controller FIFO head. IDs 2..5 always win against 006.
            _, mid, data = fifo.popleft()
            length = len(wire(mid, data))
            eof = now + length - 3
            if eof > end:
                busy += end - now
                break
            arb += len(group)
            tx += 1
            if tec[mid] < 256 and (data != FD or fd_reply):
                offset = rng.randint(-jitter, jitter) if rng else 0
                queues[mid].append((eof + delay[mid] + offset, False))
            event, winner = 'cmd', mid
        else:
            mid = 6
            winner = group[0]
            if len(group) > 1:
                passive = tuple(i for i in group if tec[i] >= 128)
                winner, err_bit = resolve(group, passive)
            length = err_bit + flag + 8 + 3 if err_bit else len(FB[winner])
            eof = now + length - 3
            if eof > end:
                busy += end - now
                break
            event = 'error' if err_bit else 'rx'
            data = REPLY[winner] if winner else b''
            clashes += int(len(group) > 1)
            active += int(bool(err_bit))
            for i in group:
                _, again = queues[i].popleft()
                retries += int(again)
                if i == winner:
                    tec[i] = max(0, tec[i] - 1)
                    rx[i].append(eof)
                else:
                    failed += 1
                    tec[i] += 8
                    peak[i] = max(peak[i], tec[i])
                    if tec[i] >= 256:
                        dropped += 1 + len(queues[i])
                        queues[i].clear()  # latched bus-off assumption
                    elif retry:
                        queues[i].appendleft((0, True))
                    else:
                        dropped += 1
                if tec[i] >= 128:
                    suspend[i] = now + length + 8
        if trace is not None:
            trace.append(dict(sof_us=now, slot_us=length, event=event, can_id=mid,
                              data=data.hex(), ready_006=group, winner=winner,
                              active_error_bit=err_bit, tec=tuple(tec.values())))
        busy += min(end - now, length)
        now += length
    result = dict(mode=mode, delay_us=tuple(delays), jitter_us=jitter, seed=seed,
                  end_us=end, retry=retry,
                  reply_fd=fd_reply, error_flag_bits=flag, commands=tx, arb_losses=arb,
                  co_tx=clashes, active_errors=active, failed_tx=failed, retries=retries,
                  drops=dropped, occupied_pct=round(100 * busy / end, 3),
                  max_tec=max(peak.values()), passive_ids=tuple(i for i in IDS if peak[i] >= 128),
                  bus_off=tuple(i for i in IDS if tec[i] >= 256),
                  stale_ids=tuple(i for i in IDS if not rx[i] or end - rx[i][-1] > 120000))
    gaps = []
    for i, times in rx.items():
        bounds = [0, *times, end]
        gaps.append(max(b-a for a, b in zip(bounds, bounds[1:])))
        result.update({f'rx{i}': len(times), f'first{i}_us': times[0] if times else None,
                       f'gap{i}_us': gaps[-1], f'peak{i}': peak[i], f'tec{i}': tec[i]})
    return dict(result, max_gap_us=max(gaps))


def tests():
    assert crc15(b for x in b'123456789' for b in bits(x, 8)) == 0x059e
    for i in IDS:
        for ident, payload in [(i, FD), (i, ZERO), (6, REPLY[i])]:
            seq = wire(ident, payload)[:-13]
            source = []
            run = 0
            for k, b in enumerate(seq):
                if run == 5:
                    assert b != seq[k-1]
                else:
                    source.append(b)
                run = run + 1 if k and seq[k-1] == b else 1
            assert len(source) == 98 and crc15(source) == 0
            assert tuple(source[19:83]) == bits(int.from_bytes(payload, 'big'), 64)
    assert resolve((5, 2), ())[0] is None
    assert resolve((5, 2), (5,))[0] == 2
    assert resolve((5, 2), (2,))[0] is None
    t = []
    burst = simulate('burst', [0]*4, trace=t)
    assert [row['winner'] for row in t[:4]] == list(IDS)
    assert burst['arb_losses'] == 6 and burst['active_errors'] == 16
    assert burst['max_tec'] >= 128 and not burst['bus_off'] and not burst['stale_ids']
    assert all(burst[f'tec{i}'] < 128 for i in IDS)
    assert t[20]['sof_us'] == t[19]['sof_us'] + t[19]['slot_us'] + 8
    assert simulate('burst', [0]*4, fd_reply=False)['co_tx'] == 0
    assert simulate('burst', [0]*4, retry=False)['drops'] == 4
    for mode in ('paced', 'poll', 'idle8'):
        row = simulate(mode, [100]*4)
        assert row['max_tec'] == 0 and not row['stale_ids']
    # Two regular replies synchronised exactly at EOF+delay each round.
    pair = [2100 + len(wire(3, ZERO)) - len(wire(5, ZERO)), 100, 100, 100]
    bad = simulate('poll', pair, retry=False, end=500000)
    assert bad['bus_off'] == (5,) and bad['stale_ids'] == (5,)
    locked = simulate('poll', pair, end=500000)
    assert locked['bus_off'] == (5,) and locked['rx5'] > 0
    for step in (-1, 1):
        assert simulate('poll', [pair[0]+step, *pair[1:]])['co_tx'] == 0
    print('PASS CRC-15/CAN check, destuff x12, FIFO/arbitration, active/passive, suspend, retry, bus-off, schedules')


def write_csv(name, rows):
    with (OUT / name).open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def experiment():
    frames = []
    for i in IDS:
        for mid, payload in [(i, FD), (i, ZERO), (6, REPLY[i])]:
            seq = wire(mid, payload)
            frames.append(dict(can_id=mid, data=payload.hex(), stuff=len(seq)-111,
                               slot_us=len(seq), wire_bits=''.join(map(str, seq))))
    write_csv('frames.csv', frames)
    rows = []
    for mode in ('burst', 'paced', 'poll', 'idle8'):
        for d in range(601):
            rows.append(simulate(mode, [d]*4))
        for d in range(0, 4001, 25):
            rows.append(simulate(mode, [d+100, 100, 100, 100]))
    write_csv('scan.csv', rows)
    for mode in ('burst', 'paced', 'poll', 'idle8'):
        subset = [r for r in rows if r['mode'] == mode]
        for name, part in [('common', subset[:601]), ('offset5', subset[601:])]:
            ds = [r['delay_us'][0] for r in part if r['co_tx']]
            print(mode, name, len(part), 'with co-TX', len(ds), 'delay5 range',
                  (min(ds), max(ds)) if ds else None, 'peak TEC', max(r['max_tec'] for r in part),
                  'max gap', max(r['max_gap_us'] for r in part), 'off / stale',
                  sum(bool(r['bus_off']) for r in part), sum(bool(r['stale_ids']) for r in part))
    cases = []
    pair = [2100 + len(wire(3, ZERO)) - len(wire(5, ZERO)), 100, 100, 100]
    fine = [simulate('poll', [d, 100, 100, 100]) for d in range(1950, 2251)]
    write_csv('fine.csv', fine)
    print('fine scan, ID5 delays with bus-off', [r['delay_us'][0] for r in fine if r['bus_off']])
    noise = []
    for j in (1, 5, 20, 50):
        part = [simulate('poll', pair, jitter=j, seed=k, end=3000000) for k in range(32)]
        print('aligned jitter +/-', j, 'off / 32', sum(bool(r['bus_off']) for r in part),
              'max gap', max(r['max_gap_us'] for r in part))
        noise.extend(part)
    write_csv('jitter.csv', noise)
    for name, mode, delays, opts in [
            ('burst', 'burst', [100]*4, {}), ('short_flag', 'burst', [100]*4, dict(flag=6)),
            ('silent_fd', 'burst', [100]*4, dict(fd_reply=False)),
            ('single_shot', 'burst', [100]*4, dict(retry=False)),
            ('paced', 'paced', [100]*4, {}), ('poll', 'poll', [100]*4, {}),
            ('idle8', 'idle8', [100]*4, {}), ('aligned', 'poll', pair, {}),
            ('aligned_single', 'poll', pair, dict(retry=False)),
            ('skew_early', 'poll', [pair[0]-1, *pair[1:]], {}),
            ('skew_late', 'poll', [pair[0]+1, *pair[1:]], {})]:
        trace = []
        row = simulate(mode, delays, end=3000000, trace=trace, **opts)
        cases.append(dict(case=name, **row))
        write_csv(name + '.csv', trace)
        print(name, {k:row[k] for k in ('active_errors','co_tx','max_tec','bus_off','stale_ids','max_gap_us')})
    write_csv('cases.csv', cases)


if __name__ == '__main__':
    if '--out' in sys.argv:
        name = sys.argv[sys.argv.index('--out') + 1]
        if not name.isidentifier():
            raise ValueError('choose a simple run name under bus/')
        OUT = OUT / name
    OUT.mkdir(parents=True, exist_ok=True)
    print(datetime.now().astimezone().isoformat(), sys.version, sys.argv, flush=True)
    print('script SHA-256', hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    if not __debug__:
        raise RuntimeError('tests require assertions')
    tests()
    if '--test' not in sys.argv:
        experiment()
    print(datetime.now().astimezone().isoformat(), 'completed')
