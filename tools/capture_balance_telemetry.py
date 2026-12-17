#!/usr/bin/env python3
"""Capture strictly balance-only telemetry for MC02 v6.3 RL deployment.

Supported sources:
  - serial: Reads passive UART/USB-CDC output (raw CLI text, 0x85 CLI RX frames,
            or 0x82 telemetry frames) or optionally polls passive `rl status` /
            `rl dump` commands while stripping any non-balance output.
  - udp:    Sends 0x03 DS5_MSG_APP_HELLO heartbeats (2 Hz) to Pico 2 W bridge
            and decodes 0x82 84-byte ds5_telemetry_frame_t packets with
            CRC-16/CCITT-FALSE validation.
  - csv:    Ingests an Android Companion App session CSV, retaining only
            balance-domain columns and normalizing into the canonical schema.

Outputs into --out-dir (default: /home/zhuo-skadi/Documents/MC02-Balance-Tuning-Sandbox/telemetry/live):
  - latest_snapshot.json
  - balance_telemetry_<YYYYMMDD_HHMMSS>_<source>.csv
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import re
import socket
import struct
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

DEFAULT_OUT_DIR = "/home/zhuo-skadi/Documents/MC02-Balance-Tuning-Sandbox/telemetry/live"

SOF0 = 0xA5
SOF1 = 0x5A
MSG_APP_HELLO = 0x03
MSG_TELEMETRY_DOWN = 0x82
MSG_CLI_RX_DOWN = 0x85

TELEMETRY_FRAME_SIZE = 84
HELLO_FRAME_SIZE = 8
CLI_RX_FRAME_SIZE = 64
CLI_RX_CHUNK_BYTES = 57

# Little-endian packed layout matching ds5_telemetry_frame_t in drivers/include/ds5_remote/protocol.h
_TLM_STRUCT = struct.Struct("<4B I 4B 4h 3h 3h 4h 4h 4h 2h 2h 3h 2B 3H 4B H")
assert _TLM_STRUCT.size == TELEMETRY_FRAME_SIZE

_HELLO_STRUCT = struct.Struct("<6BH")
assert _HELLO_STRUCT.size == HELLO_FRAME_SIZE

_CLI_RX_STRUCT = struct.Struct(f"<5B{CLI_RX_CHUNK_BYTES}sH")
assert _CLI_RX_STRUCT.size == CLI_RX_FRAME_SIZE

RL_MODE_NAMES = {
    0: "Disabled",
    1: "SoftStart",
    2: "Active",
    3: "Fault",
}

RL_FAULT_NAMES = {
    0: "None",
    1: "ImuTimeout",
    2: "HipTimeout",
    3: "WheelTimeout",
    4: "TiltExceeded",
    5: "JointLimitExceeded",
    6: "InferenceFailed",
    7: "StandupTimeout",
    8: "CanTxFailed",
}

BALANCE_CSV_COLUMNS = [
    "host_ts_utc",
    "source",
    "seq",
    "uptime_ms",
    "rl_mode",
    "rl_mode_name",
    "rl_fault",
    "rl_fault_name",
    "armed",
    "hw_enabled",
    "imu_online",
    "hips_online",
    "wheels_online",
    "ds5_online",
    "ds5_deadman",
    "full_model",
    "mit_pure_torque",
    "wl_esc_id",
    "wr_esc_id",
    "wl_sign",
    "wr_sign",
    "pico_bt_online",
    "qw",
    "qx",
    "qy",
    "qz",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
    "up_x",
    "up_y",
    "up_z",
    "gyro_x_rad_s",
    "gyro_y_rad_s",
    "gyro_z_rad_s",
    "acc_x_m_s2",
    "acc_y_m_s2",
    "acc_z_m_s2",
    "q_hip_lf_rad",
    "q_hip_lr_rad",
    "q_hip_rf_rad",
    "q_hip_rr_rad",
    "p_hip_raw_lf_rad",
    "p_hip_raw_lr_rad",
    "p_hip_raw_rf_rad",
    "p_hip_raw_rr_rad",
    "tau_hip_lf_nm",
    "tau_hip_lr_nm",
    "tau_hip_rf_nm",
    "tau_hip_rr_nm",
    "dq_wheel_l_rad_s",
    "dq_wheel_r_rad_s",
    "tau_wheel_l_nm",
    "tau_wheel_r_nm",
    "cmd_vx_mps",
    "cmd_wz_rad_s",
    "cmd_dz_m",
    "torque_scale",
    "imu_axis_code",
    "loop_hz",
    "infer_last_us",
    "infer_max_us",
    "motor_online_mask",
    "max_motor_temp_c",
    "ds5_battery",
    "link_meta",
]

_NON_BALANCE_PATTERNS = (
    "gimbal",
    "云台",
    "4310",
    "4438",
    "htdw",
    "dm-j",
    "fric",
    "摩擦轮",
    "loader",
    "拨弹",
    "shoot",
    "ammo",
    "发射",
    "turret",
)

_ANSI_RE = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]")


def crc16_ccitt_false(data: bytes) -> int:
    """Compute CRC-16/CCITT-FALSE (poly=0x1021, init=0xFFFF) matching protocol.h."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_app_hello_frame(seq: int, client_caps: int = 0x01) -> bytes:
    """Build an 8-byte 0x03 DS5_MSG_APP_HELLO UDP discovery/subscription frame."""
    header = struct.pack("<6B", SOF0, SOF1, MSG_APP_HELLO, seq & 0xFF, client_caps & 0xFF, 0)
    crc = crc16_ccitt_false(header)
    return header + struct.pack("<H", crc)


def quat_to_up_and_rpy_deg(qw: float, qx: float, qy: float, qz: float) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
    """Compute up_in_body and ZYX RPY (degrees) matching MahonyAhrs::UpInBody & RollPitchYaw."""
    norm2 = qw * qw + qx * qx + qy * qy + qz * qz
    if norm2 > 1e-12:
        inv = 1.0 / math.sqrt(norm2)
        qw, qx, qy, qz = qw * inv, qx * inv, qy * inv, qz * inv
    else:
        qw, qx, qy, qz = 1.0, 0.0, 0.0, 0.0

    up_x = 2.0 * (qx * qz - qw * qy)
    up_y = 2.0 * (qy * qz + qw * qx)
    up_z = 1.0 - 2.0 * (qx * qx + qy * qy)

    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    rad2deg = 180.0 / math.pi
    return (up_x, up_y, up_z), (roll * rad2deg, pitch * rad2deg, yaw * rad2deg)


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def decode_telemetry_frame(frame: bytes, source: str = "udp") -> Dict[str, Any]:
    """Decode and CRC-validate an 84-byte 0x82 ds5_telemetry_frame_t packet."""
    if len(frame) != TELEMETRY_FRAME_SIZE:
        raise ValueError(f"Expected {TELEMETRY_FRAME_SIZE}B telemetry frame, got {len(frame)}B")
    fields = _TLM_STRUCT.unpack(frame)
    sof0, sof1, msg_type, seq = fields[0:4]
    if sof0 != SOF0 or sof1 != SOF1:
        raise ValueError(f"Invalid SOF bytes: 0x{sof0:02X} 0x{sof1:02X}")
    if msg_type != MSG_TELEMETRY_DOWN:
        raise ValueError(f"Unexpected msg_type 0x{msg_type:02X}, expected 0x{MSG_TELEMETRY_DOWN:02X}")

    expected_crc = crc16_ccitt_false(frame[:-2])
    actual_crc = fields[-1]
    if actual_crc != expected_crc:
        raise ValueError(f"CRC16 mismatch: actual=0x{actual_crc:04X} expected=0x{expected_crc:04X}")

    uptime_ms = fields[4]
    rl_mode, rl_fault, status_flags, config_flags = fields[5:9]
    qw, qx, qy, qz = (v / 32767.0 for v in fields[9:13])
    gx, gy, gz = (v * 0.001 for v in fields[13:16])
    ax, ay, az = (v * 0.01 for v in fields[16:19])
    q_hip = [v * 0.001 for v in fields[19:23]]
    p_hip_raw = [v * 0.001 for v in fields[23:27]]
    tau_hip = [v * 0.01 for v in fields[27:31]]
    dq_wheel = [v * 0.01 for v in fields[31:33]]
    tau_wheel = [v * 0.001 for v in fields[33:35]]
    cmd_vx = fields[35] * 0.001
    cmd_wz = fields[36] * 0.001
    cmd_dz = fields[37] * 0.0001
    torque_scale_pct = fields[38]
    imu_axis_code = fields[39]
    loop_hz, infer_last_us, infer_max_us = fields[40:43]
    motor_online_mask, max_motor_temp_c, ds5_battery, link_meta = fields[43:47]

    (up_x, up_y, up_z), (roll_deg, pitch_deg, yaw_deg) = quat_to_up_and_rpy_deg(qw, qx, qy, qz)

    return {
        "host_ts_utc": utc_now_iso(),
        "source": source,
        "seq": seq,
        "uptime_ms": uptime_ms,
        "rl_mode": rl_mode,
        "rl_mode_name": RL_MODE_NAMES.get(rl_mode, f"Unknown({rl_mode})"),
        "rl_fault": rl_fault,
        "rl_fault_name": RL_FAULT_NAMES.get(rl_fault, f"Unknown({rl_fault})"),
        "armed": int(bool(status_flags & (1 << 0))),
        "hw_enabled": int(bool(status_flags & (1 << 1))),
        "imu_online": int(bool(status_flags & (1 << 2))),
        "hips_online": int(bool(status_flags & (1 << 3))),
        "wheels_online": int(bool(status_flags & (1 << 4))),
        "ds5_online": int(bool(status_flags & (1 << 5))),
        "ds5_deadman": int(bool(status_flags & (1 << 6))),
        "full_model": int(bool(status_flags & (1 << 7))),
        "mit_pure_torque": int(bool(config_flags & (1 << 0))),
        "wl_esc_id": ((config_flags >> 1) & 0x03) + 1,
        "wr_esc_id": ((config_flags >> 3) & 0x03) + 1,
        "wl_sign": -1 if (config_flags & (1 << 5)) else 1,
        "wr_sign": -1 if (config_flags & (1 << 6)) else 1,
        "pico_bt_online": int(bool(config_flags & (1 << 7))),
        "qw": round(qw, 6),
        "qx": round(qx, 6),
        "qy": round(qy, 6),
        "qz": round(qz, 6),
        "roll_deg": round(roll_deg, 3),
        "pitch_deg": round(pitch_deg, 3),
        "yaw_deg": round(yaw_deg, 3),
        "up_x": round(up_x, 5),
        "up_y": round(up_y, 5),
        "up_z": round(up_z, 5),
        "gyro_x_rad_s": round(gx, 4),
        "gyro_y_rad_s": round(gy, 4),
        "gyro_z_rad_s": round(gz, 4),
        "acc_x_m_s2": round(ax, 3),
        "acc_y_m_s2": round(ay, 3),
        "acc_z_m_s2": round(az, 3),
        "q_hip_lf_rad": round(q_hip[0], 4),
        "q_hip_lr_rad": round(q_hip[1], 4),
        "q_hip_rf_rad": round(q_hip[2], 4),
        "q_hip_rr_rad": round(q_hip[3], 4),
        "p_hip_raw_lf_rad": round(p_hip_raw[0], 4),
        "p_hip_raw_lr_rad": round(p_hip_raw[1], 4),
        "p_hip_raw_rf_rad": round(p_hip_raw[2], 4),
        "p_hip_raw_rr_rad": round(p_hip_raw[3], 4),
        "tau_hip_lf_nm": round(tau_hip[0], 3),
        "tau_hip_lr_nm": round(tau_hip[1], 3),
        "tau_hip_rf_nm": round(tau_hip[2], 3),
        "tau_hip_rr_nm": round(tau_hip[3], 3),
        "dq_wheel_l_rad_s": round(dq_wheel[0], 3),
        "dq_wheel_r_rad_s": round(dq_wheel[1], 3),
        "tau_wheel_l_nm": round(tau_wheel[0], 4),
        "tau_wheel_r_nm": round(tau_wheel[1], 4),
        "cmd_vx_mps": round(cmd_vx, 4),
        "cmd_wz_rad_s": round(cmd_wz, 4),
        "cmd_dz_m": round(cmd_dz, 5),
        "torque_scale": round(torque_scale_pct / 100.0, 2),
        "imu_axis_code": imu_axis_code,
        "loop_hz": loop_hz,
        "infer_last_us": infer_last_us,
        "infer_max_us": infer_max_us,
        "motor_online_mask": motor_online_mask,
        "max_motor_temp_c": max_motor_temp_c,
        "ds5_battery": ds5_battery,
        "link_meta": link_meta,
    }


def _contains_non_balance(text: str) -> bool:
    low = text.lower()
    return any(pat in low for pat in _NON_BALANCE_PATTERNS)


def _blank_record(source: str) -> Dict[str, Any]:
    rec: Dict[str, Any] = {col: "" for col in BALANCE_CSV_COLUMNS}
    rec["host_ts_utc"] = utc_now_iso()
    rec["source"] = source
    return rec


def _atomic_write_json(path: Path, payload: Dict[str, Any]) -> None:
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    os.replace(tmp, path)


class TelemetrySink:
    """Writes balance-only CSV rows and atomically refreshes latest_snapshot.json."""

    def __init__(self, out_dir: Path, source_tag: str) -> None:
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = self.out_dir / f"balance_telemetry_{stamp}_{source_tag}.csv"
        self.snapshot_path = self.out_dir / "latest_snapshot.json"
        self._csv_file = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._csv_file, fieldnames=BALANCE_CSV_COLUMNS)
        self._writer.writeheader()
        self._csv_file.flush()
        self.count = 0
        self.last_record: Optional[Dict[str, Any]] = None

    def write(self, record: Dict[str, Any]) -> None:
        clean_row = {col: record.get(col, "") for col in BALANCE_CSV_COLUMNS}
        self._writer.writerow(clean_row)
        self._csv_file.flush()
        self.count += 1
        self.last_record = clean_row

    def flush_snapshot(self, source: str, extra: Optional[Dict[str, Any]] = None) -> None:
        payload: Dict[str, Any] = {
            "updated_utc": utc_now_iso(),
            "source": source,
            "sample_count": self.count,
            "csv_file": str(self.csv_path),
            "streaming": self.count > 0,
            "latest": self.last_record,
        }
        if extra:
            payload.update(extra)
        _atomic_write_json(self.snapshot_path, payload)

    def close(self) -> None:
        if not self._csv_file.closed:
            self._csv_file.flush()
            self._csv_file.close()


class SerialLineBalanceParser:
    """Parses passive `rl status`, `rl diag`, `rl run`, or `rl dump` CLI output."""

    _RE_MODEL = re.compile(r"模型:\s*(\S+).*?last=(\d+)us\s+max=(\d+)us")
    _RE_STATE = re.compile(
        r"armed=(\d+)\s+hw_en=(\d+)\s+mode=(\w+)\s+fault=(\w+)\s*\|\s*MIT=(\S+)\s+scale=([0-9.nan+-]+)\s*\|\s*loop=(\d+)Hz"
    )
    _RE_IMU = re.compile(
        r"IMU\s*:\s*online=(\d+).*?RPY=\(([^,]+),\s*([^,]+),\s*([^)]+)\)deg\s+up=\(([^,]+),\s*([^,]+),\s*([^)]+)\)\s+gyro=\(([^,]+),\s*([^,]+),\s*([^)]+)\)rad/s"
    )
    _RE_HIP = re.compile(
        r"Hip\[(LF|LR|RF|RR)\].*?p_mot=([^\s]+)\s*->\s*q=([^\s]+).*?cmd_tau=([^\s]+)Nm\s+(\d+)C"
    )
    _RE_WHEEL = re.compile(
        r"Whl\[(L|R)\].*?->\s*dq=([^\s]+)rad/s\s+cmd_tau=([^\s]+)Nm\s+(\d+)C"
    )
    _RE_CMD = re.compile(r"CMD\s*:\s*en=(\d+)\s+vx=([^\s]+)m/s\s+wz=([^\s]+)rad/s\s+dz=([^\s]+)m")
    _RE_DIAG = re.compile(
        r"R=([^\s]+)\s+P=([^\s]+)deg\s+upX=([^\s]+)\s+upZ=([^\s]+)\s*\|\s*qHip=\[([^,]+),([^,]+),([^,]+),([^\]]+)\]\s*\|\s*dqW=\[([^,]+),([^\]]+)\]"
    )
    _RE_RUN = re.compile(
        r"\[(\w+)\]\s+R=([^\s]+)\s+P=([^\s]+)deg\s*\|\s*dqW=\(([^,]+),([^)]+)\)\s+tauW=\(([^,]+),([^)]+)\)Nm\s*\|\s*infer=(\d+)us"
    )

    def __init__(self, source_name: str = "serial") -> None:
        self.source_name = source_name
        self._cur: Optional[Dict[str, Any]] = None
        self._max_temp: Optional[int] = None

    def _ensure_block(self) -> Dict[str, Any]:
        if self._cur is None:
            self._cur = _blank_record(self.source_name)
            self._max_temp = None
        return self._cur

    @staticmethod
    def _to_float(s: str) -> Any:
        try:
            v = float(s)
            return v if math.isfinite(v) else ""
        except ValueError:
            return ""

    def feed_line(self, raw_line: str) -> Optional[Dict[str, Any]]:
        line = _ANSI_RE.sub("", raw_line).strip()
        if not line or _contains_non_balance(line):
            return None

        # JSON line from `rl dump` (if emitted)
        if line.startswith("{") and line.endswith("}"):
            try:
                obj = json.loads(line)
                if isinstance(obj, dict):
                    rec = _blank_record(self.source_name)
                    for k, v in obj.items():
                        if not _contains_non_balance(str(k)) and k in rec:
                            rec[k] = v
                    return rec
            except json.JSONDecodeError:
                pass

        # Key=value line from `rl dump` (e.g. "RL_DUMP uptime_ms=... pitch_deg=... ...")
        if line.startswith("RL_DUMP ") or ("uptime_ms=" in line and "q_hip" in line):
            rec = _blank_record(self.source_name)
            for token in line.split():
                if "=" in token:
                    k, v = token.split("=", 1)
                    if not _contains_non_balance(k) and k in rec:
                        fval = self._to_float(v)
                        rec[k] = fval if fval != "" else v
            return rec

        # `rl status` multi-line block
        if "=== RL" in line:
            self._cur = _blank_record(self.source_name)
            self._max_temp = None
            return None

        if (m := self._RE_MODEL.search(line)):
            cur = self._ensure_block()
            cur["full_model"] = 1 if "full" in m.group(1).lower() or "145" in m.group(1) else 0
            cur["infer_last_us"] = int(m.group(2))
            cur["infer_max_us"] = int(m.group(3))
            return None

        if (m := self._RE_STATE.search(line)):
            cur = self._ensure_block()
            cur["armed"] = int(m.group(1))
            cur["hw_enabled"] = int(m.group(2))
            cur["rl_mode_name"] = m.group(3)
            cur["rl_fault_name"] = m.group(4)
            cur["mit_pure_torque"] = 1 if "tau" in m.group(5) else 0
            cur["torque_scale"] = self._to_float(m.group(6))
            cur["loop_hz"] = int(m.group(7))
            return None

        if (m := self._RE_IMU.search(line)):
            cur = self._ensure_block()
            cur["imu_online"] = int(m.group(1))
            cur["roll_deg"] = self._to_float(m.group(2))
            cur["pitch_deg"] = self._to_float(m.group(3))
            cur["yaw_deg"] = self._to_float(m.group(4))
            cur["up_x"] = self._to_float(m.group(5))
            cur["up_y"] = self._to_float(m.group(6))
            cur["up_z"] = self._to_float(m.group(7))
            cur["gyro_x_rad_s"] = self._to_float(m.group(8))
            cur["gyro_y_rad_s"] = self._to_float(m.group(9))
            cur["gyro_z_rad_s"] = self._to_float(m.group(10))
            return None

        if (m := self._RE_HIP.search(line)):
            cur = self._ensure_block()
            key = m.group(1).lower()
            cur[f"p_hip_raw_{key}_rad"] = self._to_float(m.group(2))
            cur[f"q_hip_{key}_rad"] = self._to_float(m.group(3))
            cur[f"tau_hip_{key}_nm"] = self._to_float(m.group(4))
            temp = int(m.group(5))
            self._max_temp = temp if self._max_temp is None else max(self._max_temp, temp)
            cur["max_motor_temp_c"] = self._max_temp
            return None

        if (m := self._RE_WHEEL.search(line)):
            cur = self._ensure_block()
            key = m.group(1).lower()
            cur[f"dq_wheel_{key}_rad_s"] = self._to_float(m.group(2))
            cur[f"tau_wheel_{key}_nm"] = self._to_float(m.group(3))
            temp = int(m.group(4))
            self._max_temp = temp if self._max_temp is None else max(self._max_temp, temp)
            cur["max_motor_temp_c"] = self._max_temp
            return None

        if (m := self._RE_CMD.search(line)):
            cur = self._ensure_block()
            cur["ds5_deadman"] = int(m.group(1))
            cur["cmd_vx_mps"] = self._to_float(m.group(2))
            cur["cmd_wz_rad_s"] = self._to_float(m.group(3))
            cur["cmd_dz_m"] = self._to_float(m.group(4))
            self._cur = None
            self._max_temp = None
            return cur

        if (m := self._RE_DIAG.search(line)):
            rec = _blank_record(self.source_name)
            rec["roll_deg"] = self._to_float(m.group(1))
            rec["pitch_deg"] = self._to_float(m.group(2))
            rec["up_x"] = self._to_float(m.group(3))
            rec["up_z"] = self._to_float(m.group(4))
            rec["q_hip_lf_rad"] = self._to_float(m.group(5))
            rec["q_hip_lr_rad"] = self._to_float(m.group(6))
            rec["q_hip_rf_rad"] = self._to_float(m.group(7))
            rec["q_hip_rr_rad"] = self._to_float(m.group(8))
            rec["dq_wheel_l_rad_s"] = self._to_float(m.group(9))
            rec["dq_wheel_r_rad_s"] = self._to_float(m.group(10))
            return rec

        if (m := self._RE_RUN.search(line)):
            rec = _blank_record(self.source_name)
            rec["rl_mode_name"] = m.group(1)
            rec["roll_deg"] = self._to_float(m.group(2))
            rec["pitch_deg"] = self._to_float(m.group(3))
            rec["dq_wheel_l_rad_s"] = self._to_float(m.group(4))
            rec["dq_wheel_r_rad_s"] = self._to_float(m.group(5))
            rec["tau_wheel_l_nm"] = self._to_float(m.group(6))
            rec["tau_wheel_r_nm"] = self._to_float(m.group(7))
            rec["infer_last_us"] = int(m.group(8))
            return rec

        return None


def _resolve_serial_port(port_spec: str) -> str:
    """Resolve explicit path or glob (e.g. /dev/ttyACM*), preferring STM32 CDC."""
    if not any(ch in port_spec for ch in "*?[]"):
        return port_spec
    matches = sorted(glob.glob(port_spec))
    if not matches:
        raise FileNotFoundError(f"No serial port matched '{port_spec}'")
    if len(matches) == 1:
        return matches[0]

    # Prefer STM32 CDC (0483:5740) or Horco CMSIS-DAP UART bridge (ef1a:74e5) over Espressif/Pico
    preferred: List[Tuple[int, str]] = []
    for dev in matches:
        name = Path(dev).name
        sys_usb = Path(f"/sys/class/tty/{name}/device/../..")
        vid_pid = ""
        try:
            vid = (sys_usb / "idVendor").read_text(encoding="utf-8").strip().lower()
            pid = (sys_usb / "idProduct").read_text(encoding="utf-8").strip().lower()
            vid_pid = f"{vid}:{pid}"
        except OSError:
            pass
        if vid_pid == "0483:5740":
            preferred.append((0, dev))
        elif vid_pid == "ef1a:74e5":
            preferred.append((1, dev))
        elif vid_pid == "2e8a:0009":
            preferred.append((2, dev))
        else:
            preferred.append((3, dev))
    preferred.sort(key=lambda x: x[0])
    return preferred[0][1]


def capture_udp(
    host: str,
    port: int,
    sink: TelemetrySink,
    duration: Optional[float],
    count: Optional[int],
) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.settimeout(0.25)
    t_start = time.monotonic()
    last_hello = 0.0
    hello_seq = 0
    bad_crc = 0

    try:
        while True:
            now = time.monotonic()
            if duration is not None and (now - t_start) >= duration:
                break
            if count is not None and sink.count >= count:
                break

            if (now - last_hello) >= 0.5:
                pkt = build_app_hello_frame(hello_seq, client_caps=0x01)
                hello_seq = (hello_seq + 1) & 0xFF
                try:
                    sock.sendto(pkt, (host, port))
                except OSError:
                    pass
                last_hello = now

            try:
                data, _addr = sock.recvfrom(1024)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.05)
                continue

            # Extract any 0x82 frames in datagram
            offset = 0
            while offset + TELEMETRY_FRAME_SIZE <= len(data):
                if data[offset] == SOF0 and data[offset + 1] == SOF1 and data[offset + 2] == MSG_TELEMETRY_DOWN:
                    chunk = data[offset : offset + TELEMETRY_FRAME_SIZE]
                    try:
                        rec = decode_telemetry_frame(chunk, source="udp")
                        sink.write(rec)
                        sink.flush_snapshot("udp", {"host": host, "port": port, "bad_crc": bad_crc})
                        offset += TELEMETRY_FRAME_SIZE
                        if count is not None and sink.count >= count:
                            break
                        continue
                    except ValueError:
                        bad_crc += 1
                offset += 1
    finally:
        sock.close()
        sink.flush_snapshot("udp", {"host": host, "port": port, "bad_crc": bad_crc})


def capture_serial(
    port_spec: str,
    baud: int,
    serial_cmd: str,
    poll_interval: float,
    sink: TelemetrySink,
    duration: Optional[float],
    count: Optional[int],
) -> None:
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise RuntimeError("pyserial is required for --source serial") from exc

    dev = _resolve_serial_port(port_spec)
    parser = SerialLineBalanceParser(source_name="serial")
    raw_buf = bytearray()
    text_buf = ""
    t_start = time.monotonic()
    last_poll = 0.0

    with serial.Serial(dev, baudrate=baud, timeout=0.1) as ser:
        while True:
            now = time.monotonic()
            if duration is not None and (now - t_start) >= duration:
                break
            if count is not None and sink.count >= count:
                break

            if serial_cmd in ("status", "dump") and (now - last_poll) >= poll_interval:
                cmd_str = f"rl {serial_cmd}\r\n".encode("ascii")
                ser.write(cmd_str)
                last_poll = now

            chunk = ser.read(512)
            if not chunk:
                continue
            raw_buf.extend(chunk)

            # Demux binary 0x82 / 0x85 frames when SOF appears, passing non-frame bytes to text parser
            while raw_buf:
                sof_idx = raw_buf.find(bytes([SOF0, SOF1]))
                if sof_idx == -1:
                    # Keep trailing 0xA5 in case SOF1 arrives in next read
                    flush_len = len(raw_buf) - 1 if raw_buf[-1] == SOF0 else len(raw_buf)
                    if flush_len > 0:
                        text_buf += bytes(raw_buf[:flush_len]).decode("utf-8", errors="ignore")
                        del raw_buf[:flush_len]
                    break
                if sof_idx > 0:
                    text_buf += bytes(raw_buf[:sof_idx]).decode("utf-8", errors="ignore")
                    del raw_buf[:sof_idx]

                if len(raw_buf) < 4:
                    break
                mtype = raw_buf[2]
                if mtype == MSG_TELEMETRY_DOWN:
                    if len(raw_buf) < TELEMETRY_FRAME_SIZE:
                        break
                    frame = bytes(raw_buf[:TELEMETRY_FRAME_SIZE])
                    try:
                        rec = decode_telemetry_frame(frame, source="serial_bin")
                        sink.write(rec)
                        sink.flush_snapshot("serial", {"port": dev, "baud": baud})
                        del raw_buf[:TELEMETRY_FRAME_SIZE]
                        if count is not None and sink.count >= count:
                            break
                        continue
                    except ValueError:
                        del raw_buf[0]
                elif mtype == MSG_CLI_RX_DOWN:
                    if len(raw_buf) < CLI_RX_FRAME_SIZE:
                        break
                    frame = bytes(raw_buf[:CLI_RX_FRAME_SIZE])
                    unpacked = _CLI_RX_STRUCT.unpack(frame)
                    dlen = min(unpacked[4], CLI_RX_CHUNK_BYTES)
                    expected_crc = crc16_ccitt_false(frame[:-2])
                    if unpacked[6] == expected_crc:
                        text_buf += unpacked[5][:dlen].decode("utf-8", errors="ignore")
                        del raw_buf[:CLI_RX_FRAME_SIZE]
                        continue
                    del raw_buf[0]
                else:
                    text_buf += chr(raw_buf[0])
                    del raw_buf[0]

            while "\n" in text_buf:
                line, text_buf = text_buf.split("\n", 1)
                rec = parser.feed_line(line)
                if rec is not None:
                    sink.write(rec)
                    sink.flush_snapshot("serial", {"port": dev, "baud": baud})
                    if count is not None and sink.count >= count:
                        break

    sink.flush_snapshot("serial", {"port": dev, "baud": baud})


_CSV_ALIAS_MAP = {
    "timestamp": "host_ts_utc",
    "ts": "host_ts_utc",
    "time_utc": "host_ts_utc",
    "host_ts_utc": "host_ts_utc",
    "seq": "seq",
    "uptime_ms": "uptime_ms",
    "t_ms": "uptime_ms",
    "rl_mode": "rl_mode",
    "mode": "rl_mode_name",
    "rl_mode_name": "rl_mode_name",
    "rl_fault": "rl_fault",
    "fault": "rl_fault_name",
    "rl_fault_name": "rl_fault_name",
    "armed": "armed",
    "hw_enabled": "hw_enabled",
    "imu_online": "imu_online",
    "hips_online": "hips_online",
    "wheels_online": "wheels_online",
    "ds5_online": "ds5_online",
    "ds5_deadman": "ds5_deadman",
    "full_model": "full_model",
    "mit_pure_torque": "mit_pure_torque",
    "wl_esc_id": "wl_esc_id",
    "wr_esc_id": "wr_esc_id",
    "wl_sign": "wl_sign",
    "wr_sign": "wr_sign",
    "pico_bt_online": "pico_bt_online",
    "qw": "qw",
    "q_w": "qw",
    "qx": "qx",
    "q_x": "qx",
    "qy": "qy",
    "q_y": "qy",
    "qz": "qz",
    "q_z": "qz",
    "roll_deg": "roll_deg",
    "pitch_deg": "pitch_deg",
    "yaw_deg": "yaw_deg",
    "up_x": "up_x",
    "up_y": "up_y",
    "up_z": "up_z",
    "gx": "gyro_x_rad_s",
    "gy": "gyro_y_rad_s",
    "gz": "gyro_z_rad_s",
    "gyro_x": "gyro_x_rad_s",
    "gyro_y": "gyro_y_rad_s",
    "gyro_z": "gyro_z_rad_s",
    "gyro_x_rad_s": "gyro_x_rad_s",
    "gyro_y_rad_s": "gyro_y_rad_s",
    "gyro_z_rad_s": "gyro_z_rad_s",
    "ax": "acc_x_m_s2",
    "ay": "acc_y_m_s2",
    "az": "acc_z_m_s2",
    "acc_x": "acc_x_m_s2",
    "acc_y": "acc_y_m_s2",
    "acc_z": "acc_z_m_s2",
    "acc_x_m_s2": "acc_x_m_s2",
    "acc_y_m_s2": "acc_y_m_s2",
    "acc_z_m_s2": "acc_z_m_s2",
    "q_lf": "q_hip_lf_rad",
    "q_lr": "q_hip_lr_rad",
    "q_rf": "q_hip_rf_rad",
    "q_rr": "q_hip_rr_rad",
    "q_hip_0": "q_hip_lf_rad",
    "q_hip_1": "q_hip_lr_rad",
    "q_hip_2": "q_hip_rf_rad",
    "q_hip_3": "q_hip_rr_rad",
    "q_hip_lf": "q_hip_lf_rad",
    "q_hip_lr": "q_hip_lr_rad",
    "q_hip_rf": "q_hip_rf_rad",
    "q_hip_rr": "q_hip_rr_rad",
    "q_hip_lf_rad": "q_hip_lf_rad",
    "q_hip_lr_rad": "q_hip_lr_rad",
    "q_hip_rf_rad": "q_hip_rf_rad",
    "q_hip_rr_rad": "q_hip_rr_rad",
    "p_raw_lf": "p_hip_raw_lf_rad",
    "p_raw_lr": "p_hip_raw_lr_rad",
    "p_raw_rf": "p_hip_raw_rf_rad",
    "p_raw_rr": "p_hip_raw_rr_rad",
    "p_hip_raw_lf_rad": "p_hip_raw_lf_rad",
    "p_hip_raw_lr_rad": "p_hip_raw_lr_rad",
    "p_hip_raw_rf_rad": "p_hip_raw_rf_rad",
    "p_hip_raw_rr_rad": "p_hip_raw_rr_rad",
    "tau_lf": "tau_hip_lf_nm",
    "tau_lr": "tau_hip_lr_nm",
    "tau_rf": "tau_hip_rf_nm",
    "tau_rr": "tau_hip_rr_nm",
    "tau_hip_0": "tau_hip_lf_nm",
    "tau_hip_1": "tau_hip_lr_nm",
    "tau_hip_2": "tau_hip_rf_nm",
    "tau_hip_3": "tau_hip_rr_nm",
    "tau_hip_lf_nm": "tau_hip_lf_nm",
    "tau_hip_lr_nm": "tau_hip_lr_nm",
    "tau_hip_rf_nm": "tau_hip_rf_nm",
    "tau_hip_rr_nm": "tau_hip_rr_nm",
    "dq_l": "dq_wheel_l_rad_s",
    "dq_r": "dq_wheel_r_rad_s",
    "dq_wheel_0": "dq_wheel_l_rad_s",
    "dq_wheel_1": "dq_wheel_r_rad_s",
    "dq_wheel_l": "dq_wheel_l_rad_s",
    "dq_wheel_r": "dq_wheel_r_rad_s",
    "dq_wheel_l_rad_s": "dq_wheel_l_rad_s",
    "dq_wheel_r_rad_s": "dq_wheel_r_rad_s",
    "tau_wl": "tau_wheel_l_nm",
    "tau_wr": "tau_wheel_r_nm",
    "tau_wheel_0": "tau_wheel_l_nm",
    "tau_wheel_1": "tau_wheel_r_nm",
    "tau_wheel_l": "tau_wheel_l_nm",
    "tau_wheel_r": "tau_wheel_r_nm",
    "tau_wheel_l_nm": "tau_wheel_l_nm",
    "tau_wheel_r_nm": "tau_wheel_r_nm",
    "cmd_vx": "cmd_vx_mps",
    "cmd_vx_mps": "cmd_vx_mps",
    "cmd_wz": "cmd_wz_rad_s",
    "cmd_wz_rad_s": "cmd_wz_rad_s",
    "cmd_dz": "cmd_dz_m",
    "cmd_dz_m": "cmd_dz_m",
    "torque_scale": "torque_scale",
    "imu_axis_code": "imu_axis_code",
    "loop_hz": "loop_hz",
    "infer_last_us": "infer_last_us",
    "infer_max_us": "infer_max_us",
    "motor_online_mask": "motor_online_mask",
    "max_motor_temp_c": "max_motor_temp_c",
    "ds5_battery": "ds5_battery",
    "link_meta": "link_meta",
}


def capture_csv(
    csv_path: Path,
    sink: TelemetrySink,
    count: Optional[int],
) -> None:
    if not csv_path.is_file():
        raise FileNotFoundError(f"Input CSV not found: {csv_path}")

    with csv_path.open("r", newline="", encoding="utf-8-sig") as fh:
        reader = csv.DictReader(fh)
        if not reader.fieldnames:
            sink.flush_snapshot("csv", {"input_csv": str(csv_path)})
            return

        col_mapping: Dict[str, str] = {}
        for raw_col in reader.fieldnames:
            norm = raw_col.strip().lower()
            if _contains_non_balance(norm):
                continue
            if norm in _CSV_ALIAS_MAP:
                col_mapping[raw_col] = _CSV_ALIAS_MAP[norm]

        for row in reader:
            if count is not None and sink.count >= count:
                break
            rec = _blank_record("csv")
            for raw_col, canonical_col in col_mapping.items():
                val = row.get(raw_col, "")
                if val is not None and val != "":
                    rec[canonical_col] = val.strip()
            # Fill derived orientation fields if quaternion present and RPY/up missing
            if rec["qw"] != "" and rec["qx"] != "" and rec["qy"] != "" and rec["qz"] != "" and rec["up_z"] == "":
                try:
                    up, rpy = quat_to_up_and_rpy_deg(
                        float(rec["qw"]), float(rec["qx"]), float(rec["qy"]), float(rec["qz"])
                    )
                    rec["up_x"], rec["up_y"], rec["up_z"] = (round(v, 5) for v in up)
                    rec["roll_deg"], rec["pitch_deg"], rec["yaw_deg"] = (round(v, 3) for v in rpy)
                except ValueError:
                    pass
            sink.write(rec)

    sink.flush_snapshot("csv", {"input_csv": str(csv_path)})


def run_self_test() -> int:
    """Self-test CRC-16/CCITT-FALSE, 0x03 HELLO builder, 0x82 decoder, and CSV/text filtering."""
    # 1. Standard CRC-16/CCITT-FALSE check vector ("123456789" -> 0x29B1)
    assert crc16_ccitt_false(b"123456789") == 0x29B1, "CRC16 check vector mismatch"

    # 2. 0x03 APP_HELLO builder check
    hello = build_app_hello_frame(seq=7, client_caps=0x01)
    assert len(hello) == HELLO_FRAME_SIZE
    assert hello[0:4] == bytes([SOF0, SOF1, MSG_APP_HELLO, 7])
    assert struct.unpack("<H", hello[6:8])[0] == crc16_ccitt_false(hello[:6])

    # 3. 0x82 84B telemetry round-trip & corruption rejection
    body = _TLM_STRUCT.pack(
        SOF0, SOF1, MSG_TELEMETRY_DOWN, 42,
        123456,          # uptime_ms
        2, 0,            # rl_mode=Active, rl_fault=None
        0xFF, 0x01,      # all status bits set, pure torque + wl_esc=1, wr_esc=1
        32767, 0, 0, 0,  # identity quaternion
        100, -200, 300,  # gyro_mrad_s -> 0.1, -0.2, 0.3
        0, 0, 981,       # acc_cm_s2 -> 0, 0, 9.81
        425, -225, 425, -225,  # q_hip_mrad
        500, -300, 500, -300,  # p_hip_raw_mrad
        520, -574, 520, -572,  # tau_hip_cNm
        150, -150,       # dq_wheel_cs -> 1.5, -1.5
        1200, -1200,     # tau_wheel_mNm -> 1.2, -1.2
        500, -250, 100,  # cmd_vx=0.5, cmd_wz=-0.25, cmd_dz=0.01
        50, 0,           # torque_scale=50%, imu_axis_code=0
        500, 410, 450,   # loop_hz=500, infer_last=410, infer_max=450
        0x3F, 42, 95, 1, # motor_online_mask, temp=42C, ds5_bat=95, link_meta=1
        0,               # placeholder crc
    )
    crc = crc16_ccitt_false(body[:-2])
    pkt = body[:-2] + struct.pack("<H", crc)
    decoded = decode_telemetry_frame(pkt, source="self_test")
    assert decoded["seq"] == 42
    assert decoded["uptime_ms"] == 123456
    assert decoded["rl_mode_name"] == "Active"
    assert abs(decoded["up_z"] - 1.0) < 1e-4
    assert abs(decoded["acc_z_m_s2"] - 9.81) < 1e-3
    assert abs(decoded["q_hip_lf_rad"] - 0.425) < 1e-4
    assert abs(decoded["tau_wheel_l_nm"] - 1.2) < 1e-4
    assert decoded["torque_scale"] == 0.5
    assert decoded["infer_last_us"] == 410

    corrupted = bytearray(pkt)
    corrupted[10] ^= 0x01
    try:
        decode_telemetry_frame(bytes(corrupted), source="self_test")
        raise AssertionError("Corrupted frame should have failed CRC")
    except ValueError:
        pass

    # 4. Serial parser strips non-balance lines cleanly
    parser = SerialLineBalanceParser()
    assert parser.feed_line("gimbal pitch=0.12 fric=1500 loader=0") is None
    assert parser.feed_line("=== RL 底盘平衡状态 ===") is None
    assert parser.feed_line("  模型: full_actor | init=1 | 推理: 10次 (失败0) 耗时 last=412us max=455us") is None
    assert parser.feed_line("  状态: armed=0 hw_en=0 mode=Disabled fault=None | MIT=imp(20kHz) scale=0.35 | loop=500Hz stack余=900W") is None
    assert parser.feed_line("  IMU : online=1 (acc=0x1E gyro=0x0F) RPY=(0.2, -0.5, 1.0)deg up=(0.008, 0.003, 0.999) gyro=(0.01, -0.02, 0.00)rad/s") is None
    assert parser.feed_line("  Hip[LF] ID=5 CAN1 age=4ms st=0 | p_mot=0.593 -> q=0.425 (nom=0.425 off=0.168) cmd_tau=0.00Nm 34C") is None
    assert parser.feed_line("  Whl[L] ESC=2 CAN2 age=2ms | rpm=0 (sgn=1) -> dq=0.00rad/s cmd_tau=0.00Nm 31C") is None
    rec = parser.feed_line("  CMD : en=0 vx=0.00m/s wz=0.00rad/s dz=0.000m")
    assert rec is not None
    assert rec["loop_hz"] == 500
    assert rec["torque_scale"] == 0.35
    assert rec["q_hip_lf_rad"] == 0.425
    assert rec["max_motor_temp_c"] == 34

    # 5. CSV ingestion strips non-balance columns and writes snapshot + CSV
    import tempfile
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_path = Path(tmpdir)
        in_csv = tmp_path / "app_session.csv"
        in_csv.write_text(
            "uptime_ms,mode,qw,qx,qy,qz,q_lf,gimbal_yaw,fric_rpm,loader_state\n"
            "1000,Active,1.0,0.0,0.0,0.0,0.425,0.5,3000,1\n",
            encoding="utf-8",
        )
        out_dir = tmp_path / "out"
        sink = TelemetrySink(out_dir=out_dir, source_tag="csv")
        try:
            capture_csv(in_csv, sink, count=None)
        finally:
            sink.close()
        assert sink.count == 1
        snap = json.loads((out_dir / "latest_snapshot.json").read_text(encoding="utf-8"))
        assert snap["sample_count"] == 1
        assert snap["latest"]["q_hip_lf_rad"] == "0.425"
        assert abs(float(snap["latest"]["up_z"]) - 1.0) < 1e-4
        csv_text = sink.csv_path.read_text(encoding="utf-8")
        assert "gimbal" not in csv_text and "fric" not in csv_text and "loader" not in csv_text

    print("capture_balance_telemetry.py self-test PASSED")
    return 0


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture balance-only MC02 RL telemetry into JSON snapshot + CSV."
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run built-in unit self-test for 0x82/CRC16/parser and exit.",
    )
    parser.add_argument(
        "--source",
        choices=("serial", "udp", "csv"),
        help="Telemetry source: serial, udp, or csv.",
    )
    parser.add_argument(
        "csv_positional",
        nargs="?",
        help="Optional CSV path when using `--source csv <path>`.",
    )
    parser.add_argument("--input", dest="csv_input", help="Input CSV path for `--source csv`.")
    parser.add_argument("--port", default="/dev/ttyACM*", help="Serial port or glob for serial source (or UDP port if integer).")
    parser.add_argument("--baud", type=int, default=921600, help="Serial baudrate (default: 921600).")
    parser.add_argument(
        "--serial-cmd",
        choices=("none", "status", "dump"),
        default="none",
        help="Passive CLI poll mode over serial (default: none = pure listen).",
    )
    parser.add_argument("--poll-interval", type=float, default=0.5, help="Serial poll interval in seconds.")
    parser.add_argument("--host", default="192.168.4.1", help="UDP bridge host (default: 192.168.4.1).")
    parser.add_argument("--udp-port", type=int, default=14550, help="UDP port (default: 14550).")
    parser.add_argument("--out-dir", default=DEFAULT_OUT_DIR, help=f"Output directory (default: {DEFAULT_OUT_DIR}).")
    parser.add_argument("--duration", type=float, default=None, help="Capture duration in seconds.")
    parser.add_argument("--count", type=int, default=None, help="Maximum number of telemetry records to capture.")
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    if not args.source:
        print("Error: --source {serial,udp,csv} (or --self-test) is required.", file=sys.stderr)
        return 2

    out_dir = Path(args.out_dir)
    sink = TelemetrySink(out_dir=out_dir, source_tag=args.source)
    try:
        if args.source == "udp":
            udp_port = args.udp_port
            if args.port and args.port.isdigit():
                udp_port = int(args.port)
            capture_udp(
                host=args.host,
                port=udp_port,
                sink=sink,
                duration=args.duration,
                count=args.count,
            )
        elif args.source == "serial":
            capture_serial(
                port_spec=args.port,
                baud=args.baud,
                serial_cmd=args.serial_cmd,
                poll_interval=args.poll_interval,
                sink=sink,
                duration=args.duration,
                count=args.count,
            )
        elif args.source == "csv":
            csv_arg = args.csv_input or args.csv_positional
            if not csv_arg:
                print("Error: --source csv requires a CSV path (`--source csv <path>`).", file=sys.stderr)
                return 2
            capture_csv(csv_path=Path(csv_arg), sink=sink, count=args.count)
    except KeyboardInterrupt:
        pass
    finally:
        sink.close()

    print(f"Captured {sink.count} balance telemetry rows -> {sink.csv_path} (snapshot: {sink.snapshot_path})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
