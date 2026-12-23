#!/usr/bin/env python3
"""Decode saved 'rl trace <index>' CLI output from stdin to CSV, oldest first.

Use one frozen run per input. No serial connection or MCU commands are issued.
"""
import csv
import re
import struct
import sys

FRAME = struct.Struct("<III12f6h27f4h12B")
HIPS = ("lf", "lr", "rf", "rr")
WHEELS = ("wl", "wr")
ALL = HIPS + WHEELS


def columns(prefix, axes):
    return [f"{prefix}_{axis}" for axis in axes]


HEADER = (["us", "period_us", "tick"] + columns("q_rad", HIPS) + columns("dq_rads", HIPS)
          + columns("target_rad", HIPS) + columns("mit_mNm", HIPS)
          + columns("wheel_centirad_s", WHEELS) + columns("action", ALL)
          + columns("pd_nm", HIPS) + columns("bias_nm", HIPS) + columns("before_limit_nm", ALL)
          + ["assist_nm"] + columns("command_nm", ALL) + ["up_z_1e4", "gyro_y_mrad_s"]
          + columns("c620_counts", WHEELS) + columns("age_ms", ALL + ("imu",))
          + ["sent_hips", "rejected_hips", "flags", "mode", "fault"])


def decode(lines):
    frames = {}
    for line in lines:
        match = re.search(r"\bT1 (\d+) (\d+) (\d+) ([0-9a-fA-F]+)\s*$", line)
        if not match:
            continue
        tick, index, offset = map(int, match.groups()[:3])
        chunk = bytes.fromhex(match[4])
        data = frames.setdefault(index, bytearray())
        if offset != len(data) or len(chunk) != min(32, FRAME.size - offset):
            raise ValueError(f"trace {index} has missing, duplicate or corrupt data at {offset}")
        data.extend(chunk)
        if struct.unpack_from("<I", data, 8)[0] != tick:
            raise ValueError(f"trace {index} mixes records")
    if not frames:
        raise ValueError("no T1 records")
    for index, data in sorted(frames.items()):
        if len(data) != FRAME.size:
            raise ValueError(f"incomplete trace {index}")
        yield [index, *FRAME.unpack(data)]


if __name__ == "__main__":
    writer = csv.writer(sys.stdout)
    writer.writerow(["index", *HEADER])
    writer.writerows(decode(sys.stdin))
