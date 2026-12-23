"""Offline stop replay from repository root. Pass guard itself for baseline only.
With any other SHA-256, run both images and exit nonzero on regression.
"""
import argparse
from collections import Counter
from datetime import datetime
import hashlib
import json
from pathlib import Path
import sys
from unittest.mock import patch

import elf_bus
from firmware import Firmware, IMAGES
from motors import Bench, CLEAR, DISABLE, ENABLE, IDS, NOMINAL, WHEEL, ZERO, telemetry

GUARD_SHA, GUARD_OFFSET = IMAGES['guard']
GUARD_PATH = Path('bsp/mc02/build/20261218-203725-standguard-clean-p2/MC02.elf')
WHEEL_ID = 0x200
CAN2 = 1  # firmware.py uses zero-based bus indices
RUN, ESTOP = 0x0D, 0x01
# Duration, explicit stop times, fail every submission at the first stop instant.
# At 601 ms the next task tick is only 1 ms away.
CASES = {
    'timed': (500, (), False),
    'active_estop': (2400, (2000,), False),
    'repeated_estop': (2400, tuple(range(2000, 2017, 2)), False),
    'between_ticks': (500, (601, 602, 604, 606), False),
    'retry': (500, (600,), True),
}


def now():
    return datetime.now().astimezone().isoformat()


def save(path, data):
    path.write_text(json.dumps(data, indent=2) + chr(10))


def load_image(path, sha, offset):
    # Firmware installs the microsecond clock hook during construction only
    # for the guard entry. Give each guard-derived ELF that entry temporarily.
    with patch.dict(IMAGES, {'guard': (sha, offset)}, clear=True):
        fw = Firmware(path)
    if fw.sha != sha:
        raise ValueError(f'ELF changed during replay: {path}')
    return fw


def replay(fw, case, target):
    duration, requests, fail = CASES[case]
    bench = Bench(fw, NOMINAL)
    commands = {300: (RUN, 0, (duration, 0, 0, 0)), **{t: (ESTOP,) for t in requests}}
    for t in range(100, 500, 2):
        bench.step(t, commands.get(t))
    if len(bench.acks) != 1 or bench.acks[0][1:4] != [RUN, 0, duration]:
        raise RuntimeError(f'{case}: timed run not accepted, check ELF/IMU offset: {bench.acks}')
    stop = requests[0] if requests else bench.acks[0][0] + duration
    for t in range(500, stop + 311, 2):
        if t - 1 in commands:
            fw.now = t - 1
            bench.acks.append(fw.command(*commands[t - 1]))
        fw.fail_tx = fail and t == stop
        bench.step(t, commands.get(t))
    raw = dict(sha256=fw.sha, stop_ms=stop, commands=commands, acks=bench.acks,
               tx_calls=[(t, b+1, i, d.hex(), ok) for t, b, i, d, ok in fw.tx],
               hip_events=bench.events, wheel_rx_hex=WHEEL.hex(), samples=bench.samples)
    target.write_text(json.dumps(raw, separators=(',', ':')) + chr(10))
    return stop, bench


def check(case, stop, bench):
    _, requests, fail = CASES[case]
    tx = bench.fw.tx
    pre = [x for x in tx if stop-40 <= x[0] < stop and x[4]]
    post = [x for x in tx if x[0] >= stop]
    attempts = [(t, b, i) for t, b, i, d, ok in post if i in IDS and d == DISABLE]
    sent = [(t, b, i) for t, b, i, d, ok in post if i in IDS and d == DISABLE and ok]
    zeros = [t for t, b, i, d, ok in post if b == CAN2 and i == WHEEL_ID and d == bytes(8) and ok]
    failed = [(t, b, i) for t, b, i, d, ok in post if not ok]
    unsafe = [i for _, _, i, d, _ in post
              if (d != bytes(8) if i == WHEEL_ID else d not in (ZERO, DISABLE))]
    gaps = []
    for bus in {b for _, b, _ in attempts}:
        times = [t for t, b, _ in attempts if b == bus]
        gaps.extend(y-x for x, y in zip(times, times[1:]))
    before = [r for r in bench.samples if r['ms'] < stop][-1]
    end = bench.samples[-1]
    expected = Counter((CAN2, i) for i in IDS)
    rounds = [Counter((b, i) for t,b,i in sent[k:k+4]) for k in range(0, len(sent), 4)]
    wheel_first = bool(post) and post[0][:4] == (stop, CAN2, WHEEL_ID, bytes(8))
    first_ok = next((x for x in post if x[4]), None)
    controls = {i for _, b, i, d, _ in pre
                if b == CAN2 and i in IDS and d not in (ENABLE, DISABLE, CLEAR, ZERO)}
    checks = {
        'run_confirmed': before['mode'] == (2 if case in ('active_estop', 'repeated_estop') else 1)
            and before['fault'] == 0 and before['mask'] == 63 and bool(before['flags'] & 8)
            and controls == set(IDS) and any(i == WHEEL_ID and b == CAN2 and any(d) for t,b,i,d,ok in pre),
        'estop_ack': [a and a[:3] for a in bench.acks[1:]] == [[t, ESTOP, 0] for t in requests],
        'wheel_first': wheel_first and bool(zeros) and zeros[0] <= stop + (2 if fail else 0)
            and first_ok[1:4] == (CAN2, WHEEL_ID, bytes(8)),
        'safe_after_stop': not unsafe,
        'disabled_online': end['mode'] == end['fault'] == 0 and end['mask'] == 63 and bool(end['flags'] & 8),
        'all_routes': {(b, i) for t, b, i in sent} == set(expected),
        'retry': (any(i in IDS for t,b,i in failed) and all(t == stop for t,b,i in failed)) if fail else not failed,
        'one_immediate_hip': sum(t == stop for t,b,i in attempts) == 1,
        'spacing_2ms': bool(gaps) and min(gaps) >= 2,
        'two_rounds': rounds == [expected, expected],
    }
    return dict(stop_ms=stop, mode_before=before['mode'], fd_ok=len(sent), fd_attempts=len(attempts),
                peak_same_bus_ms=max(Counter((t,b) for t,b,i in attempts).values(), default=0),
                min_gap_ms=min(gaps, default=None), wheel_zero_ms=zeros[:1], unsafe=len(unsafe),
                fd_schedule=[(t-stop, b+1, i) for t,b,i in sent], checks=checks)


def wire_scan(tx, stop, out, label):
    # Same FIFO, background traffic and latency grid as elf_bus.py. Use fixed
    # nominal feedback for both wire length and shared-ID bit disagreement.
    frames = [((t-stop+40)*1000, i, d) for t,b,i,d,ok in tx
              if b == CAN2 and ok and 0 <= (t-stop+40)*1000 < elf_bus.END]
    fb = {i: elf_bus.can.wire(6, telemetry(i, NOMINAL[i])) for i in IDS}
    rows, summary = [], {}
    with patch.dict(elf_bus.FB, fb), patch.dict(elf_bus.can.FB, fb):
        elf_bus.can.resolve.cache_clear()
        for reply in (True, False):
            group = [elf_bus.simulate(frames, delay, jitter, seed*123, seed, reply_fd=reply)
                     for delay in (20, 50, 100, 150, 200, 250, 300, 400, 600)
                     for jitter in (0, 10, 50) for seed in range(8)]
            rows.extend(group)
            summary['reply' if reply else 'silent_fd'] = dict(
                runs=len(group), collisions=sum(r['collisions'] for r in group),
                affected=sum(r['collisions'] > 0 for r in group), errors=sum(r['errors'] for r in group),
                peak_tec=max(r['peak_tec'] for r in group), bus_off=sum(bool(r['bus_off']) for r in group))
    elf_bus.can.resolve.cache_clear()
    elf_bus.write(out / f'{label}-wire.csv', rows)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', required=True, type=Path)
    parser.add_argument('--sha256', required=True, type=str.lower)
    parser.add_argument('--offset', type=lambda s: int(s, 0), default=0x3260)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--guard', type=Path, default=GUARD_PATH)
    args = parser.parse_args()
    if not __debug__:
        parser.error('firmware.py requires assertions, remove -O')
    baseline = args.sha256 == GUARD_SHA
    images = {'guard': (args.elf if baseline else args.guard, GUARD_SHA, GUARD_OFFSET)}
    if not baseline:
        images['candidate'] = (args.elf, args.sha256, args.offset)
    for path, sha, offset in images.values():
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if digest != sha:
            parser.error(f'{path}: expected full SHA-256 {sha}, got {digest}')
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    if (out / 'summary.json').exists() or any(out.glob('guard-*.json')) or any(out.glob('candidate-*.json')):
        parser.error(f'previous replay exists, choose a fresh output directory: {out}')
    report = dict(started_at=now(), command=sys.orig_argv, cwd=str(Path.cwd()),
                  physical_bus='not acquired', simulation='nominal static CAN2, one-way wire replay',
                  fd_schedule_columns=['relative_ms', 'bus_1_based', 'hip_id'],
                  tx_columns=['ms', 'bus_1_based', 'id', 'data_hex', 'accepted'],
                  images={k: dict(path=str(p), sha256=h, imu_offset=hex(o)) for k,(p,h,o) in images.items()},
                  baseline_only=baseline, results={}, failures=[])
    print(report, flush=True)
    code = 2
    try:
        for version, (path, sha, offset) in images.items():
            for case in CASES:
                label = f'{version}-{case}'
                fw = load_image(path, sha, offset)
                stop, bench = replay(fw, case, out / f'{label}.json')
                row = check(case, stop, bench)
                row['wire'] = wire_scan(fw.tx, stop, out, label)
                checks = row['checks']
                if version == 'guard':
                    # Guard violations are expected observations, never candidate passes.
                    required = set(checks) - {'one_immediate_hip', 'spacing_2ms', 'two_rounds'}
                    checks['burst_reproduced'] = row['peak_same_bus_ms'] >= 4
                    required.add('burst_reproduced')
                else:
                    old = report['results'][f'guard-{case}']['wire']
                    delta = {k: s['collisions'] - old[k]['collisions'] for k,s in row['wire'].items()}
                    row['collision_delta'] = delta
                    checks['collisions'] = all(v <= 0 for v in delta.values()) and (
                        not old['reply']['collisions'] or delta['reply'] < 0)
                    required = set(checks)
                report['results'][label] = row
                report['failures'].extend(f'{label}/{k}' for k in sorted(required) if not checks[k])
                print(label, {k:v for k,v in row.items() if k != 'fd_schedule'}, flush=True)
                save(out / 'summary.json', report)
        code = int(bool(report['failures']))
        print('FAIL' if code else 'BASELINE ONLY' if baseline else 'PASS', report['failures'], flush=True)
        return code
    except Exception as exc:
        report['error'] = repr(exc)
        raise
    finally:
        report.update(ended_at=now(), returncode=code)
        save(out / 'summary.json', report)


if __name__ == '__main__':
    sys.exit(main())
