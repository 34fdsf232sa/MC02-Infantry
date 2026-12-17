#!/usr/bin/env python3
"""Continuous dual-link wireless telemetry sync (Wi-Fi UDP + BlueZ BLE GATT) for NUC.

Listens concurrently to Pico 2 W (`MC02-RL-*`) over:
  1. Wi-Fi SoftAP UDP (192.168.4.1:14550, 2 Hz 0x03 HELLO subscription)
  2. BlueZ BLE GATT Nordic UART Service (6E400001/6E400003 notify via D-Bus on hci0)

Decodes 0x82 (84 B telemetry), 0x83 (24 B ACK), 0x84 (36 B bridge status), and
0x85 (64 B CLI mirror) with CRC-16/CCITT-FALSE verification, deduplicates 0x82/0x84
frames across Wi-Fi & BLE, logs strictly balance-only streams under --out-dir, and
auto-segments each powered run into `runs/run_NNN_*_summary.json` + CSV for GPT-6.3-Astra.
"""

from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import os
import signal
import socket
import struct
import sys
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Deque, Dict, List, Optional, Tuple

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import capture_balance_telemetry as cbt  # noqa: E402

DEFAULT_OUT_DIR = cbt.DEFAULT_OUT_DIR
DEFAULT_UDP_HOST = "192.168.4.1"
DEFAULT_UDP_PORT = 14550
DEFAULT_BLE_PREFIX = "MC02"

NUS_SERVICE_UUID = "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
NUS_RX_CHAR_UUID = "6e400002-b5a3-f393-e0a9-e50e24dcca9e"
NUS_TX_CHAR_UUID = "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

MSG_ACK_DOWN = 0x83
MSG_BRIDGE_STATUS_DOWN = 0x84
ACK_FRAME_SIZE = 24
BRIDGE_FRAME_SIZE = 36

_ACK_STRUCT = struct.Struct("<4B2B4h2IH")
assert _ACK_STRUCT.size == ACK_FRAME_SIZE

_BRIDGE_STRUCT = struct.Struct("<4BI2B6s4h5HH")
assert _BRIDGE_STRUCT.size == BRIDGE_FRAME_SIZE

EXTENDED_CSV_COLUMNS = list(cbt.BALANCE_CSV_COLUMNS) + [
    "hip_diff_l_rad",
    "hip_diff_r_rad",
]

BRIDGE_CSV_COLUMNS = [
    "host_ts_utc",
    "source",
    "seq",
    "pico_uptime_ms",
    "bt_connected",
    "deadman_l1",
    "mc02_alive",
    "mac_locked",
    "ble_connected",
    "wifi_ap_up",
    "ds5_battery",
    "ds5_mac",
    "lx",
    "ly",
    "rx",
    "ry",
    "l2",
    "r2",
    "buttons",
    "mc02_rx_frames_lo",
    "uart_tx_frames_lo",
]


def _frame_size_for_type(msg_type: int) -> int:
    if msg_type == cbt.MSG_TELEMETRY_DOWN:
        return cbt.TELEMETRY_FRAME_SIZE
    if msg_type == MSG_ACK_DOWN:
        return ACK_FRAME_SIZE
    if msg_type == MSG_BRIDGE_STATUS_DOWN:
        return BRIDGE_FRAME_SIZE
    if msg_type == cbt.MSG_CLI_RX_DOWN:
        return cbt.CLI_RX_FRAME_SIZE
    return 0


def decode_ack_frame(frame: bytes, source: str) -> Dict[str, Any]:
    if len(frame) != ACK_FRAME_SIZE:
        raise ValueError(f"Expected {ACK_FRAME_SIZE}B ACK, got {len(frame)}B")
    fields = _ACK_STRUCT.unpack(frame)
    sof0, sof1, msg_type, seq, cmd_id, status = fields[0:6]
    if sof0 != cbt.SOF0 or sof1 != cbt.SOF1 or msg_type != MSG_ACK_DOWN:
        raise ValueError("Invalid ACK header")
    if fields[-1] != cbt.crc16_ccitt_false(frame[:-2]):
        raise ValueError("ACK CRC16 mismatch")
    return {
        "host_ts_utc": cbt.utc_now_iso(),
        "source": source,
        "seq": seq,
        "cmd_id": cmd_id,
        "status": status,
        "result_i16": list(fields[6:10]),
        "detail_u32": fields[10],
    }


def decode_bridge_frame(frame: bytes, source: str) -> Dict[str, Any]:
    if len(frame) != BRIDGE_FRAME_SIZE:
        raise ValueError(f"Expected {BRIDGE_FRAME_SIZE}B bridge status, got {len(frame)}B")
    fields = _BRIDGE_STRUCT.unpack(frame)
    sof0, sof1, msg_type, seq, pico_uptime_ms, flags, battery, mac_raw = fields[0:8]
    if sof0 != cbt.SOF0 or sof1 != cbt.SOF1 or msg_type != MSG_BRIDGE_STATUS_DOWN:
        raise ValueError("Invalid bridge status header")
    if fields[-1] != cbt.crc16_ccitt_false(frame[:-2]):
        raise ValueError("Bridge status CRC16 mismatch")
    mac_str = ":".join(f"{b:02X}" for b in mac_raw)
    return {
        "host_ts_utc": cbt.utc_now_iso(),
        "source": source,
        "seq": seq,
        "pico_uptime_ms": pico_uptime_ms,
        "bt_connected": int(bool(flags & (1 << 0))),
        "deadman_l1": int(bool(flags & (1 << 1))),
        "mc02_alive": int(bool(flags & (1 << 2))),
        "mac_locked": int(bool(flags & (1 << 3))),
        "ble_connected": int(bool(flags & (1 << 4))),
        "wifi_ap_up": int(bool(flags & (1 << 5))),
        "ds5_battery": battery,
        "ds5_mac": mac_str,
        "lx": fields[8],
        "ly": fields[9],
        "rx": fields[10],
        "ry": fields[11],
        "l2": fields[12],
        "r2": fields[13],
        "buttons": fields[14],
        "mc02_rx_frames_lo": fields[15],
        "uart_tx_frames_lo": fields[16],
    }


def decode_cli_rx_frame(frame: bytes) -> str:
    if len(frame) != cbt.CLI_RX_FRAME_SIZE:
        raise ValueError(f"Expected {cbt.CLI_RX_FRAME_SIZE}B CLI frame, got {len(frame)}B")
    sof0, sof1, msg_type, _seq, length, payload, crc = cbt._CLI_RX_STRUCT.unpack(frame)
    if sof0 != cbt.SOF0 or sof1 != cbt.SOF1 or msg_type != cbt.MSG_CLI_RX_DOWN:
        raise ValueError("Invalid CLI RX header")
    if crc != cbt.crc16_ccitt_false(frame[:-2]):
        raise ValueError("CLI RX CRC16 mismatch")
    n = min(int(length), cbt.CLI_RX_CHUNK_BYTES)
    return bytes(payload[:n]).decode("utf-8", errors="replace")


class DualModeStreamParser:
    """Resynchronizing byte-stream parser supporting 0x82/0x83/0x84/0x85 frames."""

    def __init__(self, max_buf: int = 4096) -> None:
        self._buf = bytearray()
        self._max_buf = max_buf
        self.crc_errors = 0

    def feed(self, chunk: bytes) -> List[Tuple[int, bytes]]:
        if chunk:
            self._buf.extend(chunk)
        if len(self._buf) > self._max_buf:
            drop = len(self._buf) - self._max_buf
            del self._buf[:drop]

        out: List[Tuple[int, bytes]] = []
        while len(self._buf) >= 3:
            if self._buf[0] != cbt.SOF0:
                idx = self._buf.find(bytes((cbt.SOF0,)))
                if idx < 0:
                    self._buf.clear()
                    break
                del self._buf[:idx]
                continue
            if self._buf[1] != cbt.SOF1:
                del self._buf[:1]
                continue

            msg_type = self._buf[2]
            expected = _frame_size_for_type(msg_type)
            if expected == 0:
                self.crc_errors += 1
                del self._buf[:1]
                continue
            if len(self._buf) < expected:
                break

            candidate = bytes(self._buf[:expected])
            calc = cbt.crc16_ccitt_false(candidate[:-2])
            wire = struct.unpack_from("<H", candidate, expected - 2)[0]
            if calc != wire:
                self.crc_errors += 1
                del self._buf[:1]
                continue

            out.append((msg_type, candidate))
            del self._buf[:expected]
        return out


class _TrialAccumulator:
    """Accumulates one non-disabled stand/balance run into CSV + summary metrics."""

    def __init__(self, run_index: int, runs_dir: Path, first_rec: Dict[str, Any]) -> None:
        self.run_index = run_index
        self.started_utc = cbt.utc_now_iso()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.stem = f"run_{run_index:03d}_{stamp}"
        self.csv_path = runs_dir / f"{self.stem}.csv"
        self.summary_path = runs_dir / f"{self.stem}_summary.json"
        self._fp = self.csv_path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._fp, fieldnames=EXTENDED_CSV_COLUMNS)
        self._writer.writeheader()

        self.start_uptime_ms = int(first_rec["uptime_ms"])
        self.last_uptime_ms = self.start_uptime_ms
        self.last_host_mono = time.monotonic()
        self.sample_count = 0
        self.source_links: set[str] = set()
        self.final_mode = int(first_rec["rl_mode"])
        self.final_mode_name = str(first_rec["rl_mode_name"])
        self.saw_fault = False
        self.fault_code = 0
        self.fault_name = "None"
        self.first_fault_uptime_ms: Optional[int] = None

        self.max_abs_roll = 0.0
        self.max_abs_pitch = 0.0
        self.sum_sq_roll = 0.0
        self.sum_sq_pitch = 0.0
        self.min_up_z = 1.0
        self.max_abs_q_hip = 0.0
        self.min_diff_l = 1e9
        self.max_diff_l = -1e9
        self.min_diff_r = 1e9
        self.max_diff_r = -1e9
        self.peak_abs_tau_hip = 0.0
        self.peak_abs_tau_wheel = 0.0
        self.max_abs_dq_wheel = 0.0
        self.max_infer_us = 0
        self.min_loop_hz = 1_000_000
        self.max_motor_temp_c = 0
        self.torque_scale_pct = 0
        self.mit_pure_torque = int(first_rec["mit_pure_torque"])
        self.full_model = int(first_rec["full_model"])
        self.seq_gaps = 0
        self._prev_seq: Optional[int] = None

    def add(self, rec: Dict[str, Any], flush_now: bool = True) -> None:
        self._writer.writerow({k: rec.get(k, "") for k in EXTENDED_CSV_COLUMNS})
        if flush_now:
            self._fp.flush()

        self.sample_count += 1
        self.source_links.add(str(rec["source"]))
        self.last_uptime_ms = int(rec["uptime_ms"])
        self.last_host_mono = time.monotonic()

        seq = int(rec["seq"])
        if self._prev_seq is not None:
            diff = (seq - self._prev_seq) & 0xFF
            if diff != 1 and diff != 0:
                self.seq_gaps += (diff - 1) if diff > 1 else 1
        self._prev_seq = seq

        mode = int(rec["rl_mode"])
        fault = int(rec["rl_fault"])
        self.final_mode = mode
        self.final_mode_name = str(rec["rl_mode_name"])
        if (mode == 3 or fault != 0) and not self.saw_fault:
            self.saw_fault = True
            self.fault_code = fault
            self.fault_name = str(rec["rl_fault_name"])
            self.first_fault_uptime_ms = int(rec["uptime_ms"])

        roll = float(rec["roll_deg"])
        pitch = float(rec["pitch_deg"])
        self.max_abs_roll = max(self.max_abs_roll, abs(roll))
        self.max_abs_pitch = max(self.max_abs_pitch, abs(pitch))
        self.sum_sq_roll += roll * roll
        self.sum_sq_pitch += pitch * pitch
        self.min_up_z = min(self.min_up_z, float(rec["up_z"]))

        for k in ("lf", "lr", "rf", "rr"):
            self.max_abs_q_hip = max(self.max_abs_q_hip, abs(float(rec[f"q_hip_{k}_rad"])))
            self.peak_abs_tau_hip = max(self.peak_abs_tau_hip, abs(float(rec[f"tau_hip_{k}_nm"])))

        dl = float(rec["hip_diff_l_rad"])
        dr = float(rec["hip_diff_r_rad"])
        self.min_diff_l = min(self.min_diff_l, dl)
        self.max_diff_l = max(self.max_diff_l, dl)
        self.min_diff_r = min(self.min_diff_r, dr)
        self.max_diff_r = max(self.max_diff_r, dr)

        for w in ("l", "r"):
            self.peak_abs_tau_wheel = max(
                self.peak_abs_tau_wheel, abs(float(rec[f"tau_wheel_{w}_nm"]))
            )
            self.max_abs_dq_wheel = max(
                self.max_abs_dq_wheel, abs(float(rec[f"dq_wheel_{w}_rad_s"]))
            )

        self.max_infer_us = max(self.max_infer_us, int(rec["infer_last_us"]), int(rec["infer_max_us"]))
        hz = int(rec["loop_hz"])
        if hz > 0:
            self.min_loop_hz = min(self.min_loop_hz, hz)
        self.max_motor_temp_c = max(self.max_motor_temp_c, int(rec["max_motor_temp_c"]))
        self.torque_scale_pct = int(round(float(rec["torque_scale"]) * 100.0))
        self.mit_pure_torque = int(rec["mit_pure_torque"])
        self.full_model = int(rec["full_model"])

    def close(self, close_reason: str) -> Dict[str, Any]:
        if not self._fp.closed:
            self._fp.flush()
            self._fp.close()

        duration_s = max(0.0, (self.last_uptime_ms - self.start_uptime_ms) / 1000.0)
        n = max(1, self.sample_count)
        summary = {
            "run_index": self.run_index,
            "stem": self.stem,
            "started_utc": self.started_utc,
            "ended_utc": cbt.utc_now_iso(),
            "close_reason": close_reason,
            "csv_file": str(self.csv_path),
            "source_links_seen": sorted(self.source_links),
            "sample_count": self.sample_count,
            "duration_s": round(duration_s, 3),
            "final_mode": self.final_mode,
            "final_mode_name": self.final_mode_name,
            "fault_code": self.fault_code,
            "fault_name": self.fault_name,
            "first_fault_uptime_ms": self.first_fault_uptime_ms,
            "max_abs_roll_deg": round(self.max_abs_roll, 3),
            "max_abs_pitch_deg": round(self.max_abs_pitch, 3),
            "rms_roll_deg": round(math.sqrt(self.sum_sq_roll / n), 3),
            "rms_pitch_deg": round(math.sqrt(self.sum_sq_pitch / n), 3),
            "min_up_z": round(self.min_up_z, 5),
            "max_abs_q_hip_rad": round(self.max_abs_q_hip, 4),
            "min_hip_diff_l_rad": round(self.min_diff_l if self.sample_count else 0.0, 4),
            "max_hip_diff_l_rad": round(self.max_diff_l if self.sample_count else 0.0, 4),
            "min_hip_diff_r_rad": round(self.min_diff_r if self.sample_count else 0.0, 4),
            "max_hip_diff_r_rad": round(self.max_diff_r if self.sample_count else 0.0, 4),
            "peak_abs_tau_hip_nm": round(self.peak_abs_tau_hip, 3),
            "peak_abs_tau_wheel_nm": round(self.peak_abs_tau_wheel, 4),
            "max_abs_dq_wheel_rad_s": round(self.max_abs_dq_wheel, 3),
            "max_infer_us": self.max_infer_us,
            "min_loop_hz": 0 if self.min_loop_hz == 1_000_000 else self.min_loop_hz,
            "max_motor_temp_c": self.max_motor_temp_c,
            "seq_gaps": self.seq_gaps,
            "torque_scale_pct": self.torque_scale_pct,
            "mit_pure_torque": self.mit_pure_torque,
            "full_model": self.full_model,
        }
        cbt._atomic_write_json(self.summary_path, summary)
        return summary


class SyncPipeline:
    """Thread-safe deduplication, continuous persistence, and trial segmentation."""

    def __init__(self, out_dir: Path, mode: str, trial_quiet_s: float = 2.0) -> None:
        self.out_dir = out_dir
        self.mode = mode
        self.trial_quiet_s = trial_quiet_s
        self.lock = threading.Lock()

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.session_dir = out_dir / "sessions" / stamp
        self.runs_dir = out_dir / "runs"
        self.session_dir.mkdir(parents=True, exist_ok=True)
        self.runs_dir.mkdir(parents=True, exist_ok=True)

        self.sync_status_path = out_dir / "SYNC_STATUS.json"
        self.snapshot_path = out_dir / "latest_snapshot.json"

        self._tlm_fp = (self.session_dir / "telemetry_0x82.csv").open("w", newline="", encoding="utf-8")
        self._tlm_writer = csv.DictWriter(self._tlm_fp, fieldnames=EXTENDED_CSV_COLUMNS)
        self._tlm_writer.writeheader()
        self._tlm_fp.flush()

        self._bridge_fp = (self.session_dir / "bridge_0x84.csv").open("w", newline="", encoding="utf-8")
        self._bridge_writer = csv.DictWriter(self._bridge_fp, fieldnames=BRIDGE_CSV_COLUMNS)
        self._bridge_writer.writeheader()
        self._bridge_fp.flush()

        self._ack_fp = (self.session_dir / "ack_0x83.jsonl").open("a", encoding="utf-8")
        self._cli_fp = (self.session_dir / "cli_mirror_0x85.log").open("a", encoding="utf-8")
        self._raw_fp = (self.session_dir / "raw_frames.bin").open("ab")

        self._cli_buf = ""
        self._dedup_0x82: Dict[Tuple[int, int], float] = {}
        self._dedup_0x82_order: Deque[Tuple[int, int]] = collections.deque()
        self._dedup_0x84: Dict[Tuple[int, int], float] = {}
        self._dedup_0x84_order: Deque[Tuple[int, int]] = collections.deque()

        self.rx_counts = {
            "wifi_0x82": 0,
            "ble_0x82": 0,
            "wifi_0x84": 0,
            "ble_0x84": 0,
            "rx_0x83": 0,
            "rx_0x85": 0,
            "dedup_0x82": 0,
            "dedup_0x84": 0,
            "crc_errors": 0,
            "seq_gaps": 0,
        }
        self._prev_seq_0x82: Optional[int] = None
        self.latest_0x82: Optional[Dict[str, Any]] = None
        self.latest_0x84: Optional[Dict[str, Any]] = None
        self.last_link_rx_mono: Dict[str, float] = {}
        self.ble_device: str = ""
        self.ble_state: str = "disabled" if mode == "wifi" else "scanning"
        self.wifi_state: str = "disabled" if mode == "ble" else "listening"
        self.last_frame_utc: str = ""

        self._active_trial: Optional[_TrialAccumulator] = None
        self._run_counter = self._discover_next_run_index()
        self.completed_trials: List[str] = []
        self._last_flush_mono = time.monotonic()

    def _discover_next_run_index(self) -> int:
        max_idx = 0
        for p in self.runs_dir.glob("run_*_summary.json"):
            parts = p.name.split("_")
            if len(parts) >= 2 and parts[1].isdigit():
                max_idx = max(max_idx, int(parts[1]))
        return max_idx + 1

    def set_link_state(self, link: str, state: str, device: str = "") -> None:
        with self.lock:
            if link == "wifi":
                self.wifi_state = state
            elif link == "ble":
                self.ble_state = state
                if device:
                    self.ble_device = device

    def add_crc_errors(self, delta: int) -> None:
        if delta <= 0:
            return
        with self.lock:
            self.rx_counts["crc_errors"] += delta

    @staticmethod
    def _is_dup(
        cache: Dict[Tuple[int, int], float],
        order: Deque[Tuple[int, int]],
        key: Tuple[int, int],
        now_m: float,
        window_s: float = 0.15,
    ) -> bool:
        prev = cache.get(key)
        if prev is not None and (now_m - prev) <= window_s:
            return True
        cache[key] = now_m
        order.append(key)
        while len(order) > 128:
            old = order.popleft()
            cache.pop(old, None)
        return False

    def ingest_frame(self, link: str, msg_type: int, raw_frame: bytes) -> None:
        now_m = time.monotonic()
        with self.lock:
            self.last_link_rx_mono[link] = now_m
            self._raw_fp.write(raw_frame)

            if msg_type == cbt.MSG_TELEMETRY_DOWN:
                rec = cbt.decode_telemetry_frame(raw_frame, source=link)
                rec["hip_diff_l_rad"] = round(
                    float(rec["q_hip_lf_rad"]) - float(rec["q_hip_lr_rad"]), 4
                )
                rec["hip_diff_r_rad"] = round(
                    float(rec["q_hip_rf_rad"]) - float(rec["q_hip_rr_rad"]), 4
                )
                self.rx_counts[f"{link}_0x82"] = self.rx_counts.get(f"{link}_0x82", 0) + 1
                self.last_frame_utc = str(rec["host_ts_utc"])
                if self._is_dup(
                    self._dedup_0x82,
                    self._dedup_0x82_order,
                    (int(rec["uptime_ms"]), int(rec["seq"])),
                    now_m,
                ):
                    self.rx_counts["dedup_0x82"] += 1
                    return

                seq = int(rec["seq"])
                if self._prev_seq_0x82 is not None:
                    diff = (seq - self._prev_seq_0x82) & 0xFF
                    if diff != 1 and diff != 0:
                        self.rx_counts["seq_gaps"] += (diff - 1) if diff > 1 else 1
                self._prev_seq_0x82 = seq

                self.latest_0x82 = rec
                self._tlm_writer.writerow({k: rec.get(k, "") for k in EXTENDED_CSV_COLUMNS})
                self._update_trial_locked(rec)

            elif msg_type == MSG_BRIDGE_STATUS_DOWN:
                rec = decode_bridge_frame(raw_frame, source=link)
                self.rx_counts[f"{link}_0x84"] = self.rx_counts.get(f"{link}_0x84", 0) + 1
                self.last_frame_utc = str(rec["host_ts_utc"])
                if self._is_dup(
                    self._dedup_0x84,
                    self._dedup_0x84_order,
                    (int(rec["pico_uptime_ms"]), int(rec["seq"])),
                    now_m,
                ):
                    self.rx_counts["dedup_0x84"] += 1
                    return
                self.latest_0x84 = rec
                self._bridge_writer.writerow({k: rec.get(k, "") for k in BRIDGE_CSV_COLUMNS})

            elif msg_type == MSG_ACK_DOWN:
                ack = decode_ack_frame(raw_frame, source=link)
                self.rx_counts["rx_0x83"] += 1
                self.last_frame_utc = str(ack["host_ts_utc"])
                self._ack_fp.write(json.dumps(ack, ensure_ascii=False) + "\n")

            elif msg_type == cbt.MSG_CLI_RX_DOWN:
                text = decode_cli_rx_frame(raw_frame)
                self.rx_counts["rx_0x85"] += 1
                self.last_frame_utc = cbt.utc_now_iso()
                self._cli_buf += text
                while "\n" in self._cli_buf:
                    line, self._cli_buf = self._cli_buf.split("\n", 1)
                    clean = cbt._ANSI_RE.sub("", line).rstrip("\r")
                    if clean and not cbt._contains_non_balance(clean):
                        self._cli_fp.write(f"[{cbt.utc_now_iso()}] {clean}\n")

            if (now_m - self._last_flush_mono) >= 0.2:
                self._flush_files_locked()

    def _update_trial_locked(self, rec: Dict[str, Any]) -> None:
        rl_mode = int(rec["rl_mode"])
        if rl_mode == 0:
            if self._active_trial is not None:
                summary = self._active_trial.close("returned_disabled")
                self.completed_trials.append(summary["stem"])
                self._active_trial = None
            return

        if (
            self._active_trial is not None
            and self._active_trial.saw_fault
            and rl_mode in (1, 2)
        ):
            summary = self._active_trial.close("restarted_after_fault")
            self.completed_trials.append(summary["stem"])
            self._active_trial = None

        if self._active_trial is None:
            self._active_trial = _TrialAccumulator(self._run_counter, self.runs_dir, rec)
            self._run_counter += 1
        self._active_trial.add(rec, flush_now=True)

    def _flush_files_locked(self) -> None:
        self._tlm_fp.flush()
        self._bridge_fp.flush()
        self._ack_fp.flush()
        self._cli_fp.flush()
        self._raw_fp.flush()
        self._last_flush_mono = time.monotonic()

    def periodic_tick(self) -> None:
        now_m = time.monotonic()
        with self.lock:
            if (
                self._active_trial is not None
                and (now_m - self._active_trial.last_host_mono) > self.trial_quiet_s
            ):
                summary = self._active_trial.close("stream_quiet_timeout")
                self.completed_trials.append(summary["stem"])
                self._active_trial = None

            self._flush_files_locked()

            wifi_active = (now_m - self.last_link_rx_mono.get("wifi", -1e9)) <= 2.5
            ble_active = (now_m - self.last_link_rx_mono.get("ble", -1e9)) <= 2.5
            total_0x82 = (
                self.rx_counts["wifi_0x82"]
                + self.rx_counts["ble_0x82"]
                - self.rx_counts["dedup_0x82"]
            )
            total_0x84 = (
                self.rx_counts["wifi_0x84"]
                + self.rx_counts["ble_0x84"]
                - self.rx_counts["dedup_0x84"]
            )
            status_payload = {
                "updated_utc": cbt.utc_now_iso(),
                "pid": os.getpid(),
                "mode": self.mode,
                "wifi_state": self.wifi_state,
                "wifi_active": wifi_active,
                "ble_state": self.ble_state,
                "ble_active": ble_active,
                "ble_device": self.ble_device,
                "rx_0x82": total_0x82,
                "rx_0x82_wifi": self.rx_counts["wifi_0x82"],
                "rx_0x82_ble": self.rx_counts["ble_0x82"],
                "dedup_0x82": self.rx_counts["dedup_0x82"],
                "rx_0x83": self.rx_counts["rx_0x83"],
                "rx_0x84": total_0x84,
                "rx_0x84_wifi": self.rx_counts["wifi_0x84"],
                "rx_0x84_ble": self.rx_counts["ble_0x84"],
                "rx_0x85": self.rx_counts["rx_0x85"],
                "crc_errors": self.rx_counts["crc_errors"],
                "seq_gaps": self.rx_counts["seq_gaps"],
                "active_session_dir": str(self.session_dir),
                "active_trial": self._active_trial.stem if self._active_trial else None,
                "completed_trials_count": len(self.completed_trials),
                "recent_completed_trials": self.completed_trials[-10:],
                "last_frame_utc": self.last_frame_utc,
            }
            cbt._atomic_write_json(self.sync_status_path, status_payload)

            if self.latest_0x82 is not None or self.latest_0x84 is not None:
                snap = {
                    "updated_utc": cbt.utc_now_iso(),
                    "source": "nuc_wireless_sync",
                    "sample_count": total_0x82,
                    "csv_file": str(self.session_dir / "telemetry_0x82.csv"),
                    "streaming": wifi_active or ble_active,
                    "wifi_active": wifi_active,
                    "ble_active": ble_active,
                    "latest": self.latest_0x82,
                    "bridge": self.latest_0x84,
                }
                cbt._atomic_write_json(self.snapshot_path, snap)

    def close(self) -> None:
        with self.lock:
            if self._active_trial is not None:
                summary = self._active_trial.close("daemon_shutdown")
                self.completed_trials.append(summary["stem"])
                self._active_trial = None
            if self._cli_buf:
                clean = cbt._ANSI_RE.sub("", self._cli_buf).strip()
                if clean and not cbt._contains_non_balance(clean):
                    self._cli_fp.write(f"[{cbt.utc_now_iso()}] {clean}\n")
                self._cli_buf = ""
            self._flush_files_locked()
            self._tlm_fp.close()
            self._bridge_fp.close()
            self._ack_fp.close()
            self._cli_fp.close()
            self._raw_fp.close()


def run_wifi_worker(
    pipeline: SyncPipeline,
    stop_event: threading.Event,
    udp_host: str,
    udp_port: int,
) -> None:
    parser = DualModeStreamParser()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", 0))
    sock.settimeout(0.25)
    seq = 0
    last_hello = 0.0
    try:
        while not stop_event.is_set():
            now_m = time.monotonic()
            if (now_m - last_hello) >= 0.5:
                try:
                    sock.sendto(cbt.build_app_hello_frame(seq, 0x01), (udp_host, udp_port))
                    seq = (seq + 1) & 0xFF
                    pipeline.set_link_state("wifi", "listening")
                except OSError:
                    pipeline.set_link_state("wifi", "waiting_network")
                last_hello = now_m
            try:
                data, _addr = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.2)
                continue
            before_crc = parser.crc_errors
            frames = parser.feed(data)
            if parser.crc_errors > before_crc:
                pipeline.add_crc_errors(parser.crc_errors - before_crc)
            for msg_type, raw in frames:
                try:
                    pipeline.ingest_frame("wifi", msg_type, raw)
                except ValueError:
                    pipeline.add_crc_errors(1)
    finally:
        sock.close()


def run_ble_worker(
    pipeline: SyncPipeline,
    stop_event: threading.Event,
    ble_name_prefix: str,
    ble_address: Optional[str],
) -> None:
    try:
        import dbus  # type: ignore
        import dbus.mainloop.glib  # type: ignore
        from gi.repository import GLib  # type: ignore
    except Exception as exc:
        pipeline.set_link_state("ble", f"unavailable:{type(exc).__name__}")
        return

    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    try:
        sys_bus = dbus.SystemBus()
        om = dbus.Interface(
            sys_bus.get_object("org.bluez", "/"), "org.freedesktop.DBus.ObjectManager"
        )
    except Exception as exc:
        pipeline.set_link_state("ble", f"dbus_error:{type(exc).__name__}")
        return

    parser = DualModeStreamParser()
    loop = GLib.MainLoop()
    state: Dict[str, Any] = {
        "adapter_path": None,
        "dev_path": None,
        "tx_char_path": None,
        "connecting": False,
        "notifying": False,
        "discovering": False,
    }

    def _find_adapter() -> Optional[str]:
        try:
            objs = om.GetManagedObjects()
        except Exception:
            return None
        for path, ifaces in objs.items():
            if "org.bluez.Adapter1" in ifaces:
                return str(path)
        return None

    def _ensure_adapter_powered(adapter_path: str) -> None:
        try:
            props = dbus.Interface(
                sys_bus.get_object("org.bluez", adapter_path),
                "org.freedesktop.DBus.Properties",
            )
            if not bool(props.Get("org.bluez.Adapter1", "Powered")):
                props.Set("org.bluez.Adapter1", "Powered", dbus.Boolean(True))
        except Exception:
            pass

    def _start_discovery(adapter_path: str) -> None:
        if state["discovering"]:
            return
        try:
            adapter = dbus.Interface(
                sys_bus.get_object("org.bluez", adapter_path), "org.bluez.Adapter1"
            )
            try:
                adapter.SetDiscoveryFilter({"Transport": dbus.String("le")})
            except Exception:
                pass
            adapter.StartDiscovery()
            state["discovering"] = True
        except Exception as exc:
            if "InProgress" in str(exc):
                state["discovering"] = True

    def _stop_discovery(adapter_path: str) -> None:
        if not state["discovering"]:
            return
        try:
            adapter = dbus.Interface(
                sys_bus.get_object("org.bluez", adapter_path), "org.bluez.Adapter1"
            )
            adapter.StopDiscovery()
        except Exception:
            pass
        state["discovering"] = False

    def _try_subscribe_tx(dev_path: str) -> bool:
        if state["notifying"]:
            return True
        try:
            objs = om.GetManagedObjects()
        except Exception:
            return False
        for path, ifaces in objs.items():
            spath = str(path)
            if not spath.startswith(dev_path):
                continue
            char_props = ifaces.get("org.bluez.GattCharacteristic1")
            if not char_props:
                continue
            if str(char_props.get("UUID", "")).lower() == NUS_TX_CHAR_UUID:
                try:
                    char_iface = dbus.Interface(
                        sys_bus.get_object("org.bluez", spath),
                        "org.bluez.GattCharacteristic1",
                    )
                    char_iface.StartNotify()
                    state["tx_char_path"] = spath
                    state["notifying"] = True
                    pipeline.set_link_state("ble", "streaming")
                    return True
                except Exception as exc:
                    if "Already notifying" in str(exc):
                        state["tx_char_path"] = spath
                        state["notifying"] = True
                        pipeline.set_link_state("ble", "streaming")
                        return True
        return False

    def _matches_target(props: Dict[str, Any]) -> bool:
        addr = str(props.get("Address", "")).upper()
        if ble_address:
            return addr == ble_address.upper()
        name = str(props.get("Name", "") or props.get("Alias", ""))
        uuids = [str(u).lower() for u in props.get("UUIDs", [])]
        if NUS_SERVICE_UUID in uuids:
            return True
        if name.upper().startswith(ble_name_prefix.upper()):
            return True
        return False

    def _on_props_changed(iface: str, changed: Dict[str, Any], _inv: Any, path: str = "") -> None:
        if stop_event.is_set():
            return
        if path == state["tx_char_path"] and iface == "org.bluez.GattCharacteristic1":
            if "Value" in changed:
                raw_bytes = bytes(int(b) & 0xFF for b in changed["Value"])
                before_crc = parser.crc_errors
                frames = parser.feed(raw_bytes)
                if parser.crc_errors > before_crc:
                    pipeline.add_crc_errors(parser.crc_errors - before_crc)
                for msg_type, raw in frames:
                    try:
                        pipeline.ingest_frame("ble", msg_type, raw)
                    except ValueError:
                        pipeline.add_crc_errors(1)
        elif path == state["dev_path"] and iface == "org.bluez.Device1":
            if "Connected" in changed and not bool(changed["Connected"]):
                state["connecting"] = False
                state["notifying"] = False
                state["tx_char_path"] = None
                state["dev_path"] = None
                pipeline.set_link_state("ble", "scanning")
            elif "ServicesResolved" in changed and bool(changed["ServicesResolved"]):
                _try_subscribe_tx(path)

    sys_bus.add_signal_receiver(
        _on_props_changed,
        dbus_interface="org.freedesktop.DBus.Properties",
        signal_name="PropertiesChanged",
        path_keyword="path",
    )

    def _poll() -> bool:
        if stop_event.is_set():
            if state["adapter_path"]:
                _stop_discovery(state["adapter_path"])
            loop.quit()
            return False

        if not state["adapter_path"]:
            state["adapter_path"] = _find_adapter()
            if not state["adapter_path"]:
                pipeline.set_link_state("ble", "no_adapter")
                return True
            _ensure_adapter_powered(state["adapter_path"])

        if state["dev_path"]:
            try:
                props = dbus.Interface(
                    sys_bus.get_object("org.bluez", state["dev_path"]),
                    "org.freedesktop.DBus.Properties",
                )
                connected = bool(props.Get("org.bluez.Device1", "Connected"))
                resolved = bool(props.Get("org.bluez.Device1", "ServicesResolved"))
                if connected and resolved and not state["notifying"]:
                    _try_subscribe_tx(state["dev_path"])
                    return True
                if connected:
                    return True
            except Exception:
                pass
            state["dev_path"] = None
            state["connecting"] = False
            state["notifying"] = False
            state["tx_char_path"] = None

        if state["connecting"]:
            return True

        _start_discovery(state["adapter_path"])
        try:
            objs = om.GetManagedObjects()
        except Exception:
            return True

        for path, ifaces in objs.items():
            dev_props = ifaces.get("org.bluez.Device1")
            if not dev_props or not _matches_target(dev_props):
                continue
            spath = str(path)
            dev_name = str(dev_props.get("Name", "") or dev_props.get("Address", ""))
            state["dev_path"] = spath
            state["connecting"] = True
            _stop_discovery(state["adapter_path"])
            pipeline.set_link_state("ble", "connecting", device=dev_name)

            def _on_conn_ok(p: str = spath, dn: str = dev_name) -> None:
                state["connecting"] = False
                pipeline.set_link_state("ble", "connected", device=dn)
                _try_subscribe_tx(p)

            def _on_conn_err(_err: Any) -> None:
                state["connecting"] = False
                state["dev_path"] = None
                pipeline.set_link_state("ble", "scanning")

            try:
                dev_iface = dbus.Interface(
                    sys_bus.get_object("org.bluez", spath), "org.bluez.Device1"
                )
                dev_iface.Connect(reply_handler=_on_conn_ok, error_handler=_on_conn_err)
            except Exception:
                state["connecting"] = False
                state["dev_path"] = None
            break

        return True

    GLib.timeout_add_seconds(2, _poll)
    _poll()
    try:
        loop.run()
    finally:
        if state["adapter_path"]:
            _stop_discovery(state["adapter_path"])


def _build_synthetic_tlm(seq: int, uptime_ms: int, rl_mode: int, rl_fault: int = 0) -> bytes:
    header = struct.pack(
        "<4B I 4B 4h 3h 3h 4h 4h 4h 2h 2h 3h 2B 3H 4B",
        cbt.SOF0,
        cbt.SOF1,
        cbt.MSG_TELEMETRY_DOWN,
        seq & 0xFF,
        uptime_ms,
        rl_mode,
        rl_fault,
        0x7F if rl_mode in (1, 2) else 0x5D,
        0x5B,
        32767, 0, 100, 0,
        10, -20, 5,
        0, 0, 981,
        426, -231, 426, -230,
        250, -1760, 250, 1760,
        690, -786, 706, -805,
        120, 125,
        1500, -1500,
        0, 0, 0,
        35, 0,
        500, 410, 450,
        0x3F, 41, 180, 0x20,
    )
    return header + struct.pack("<H", cbt.crc16_ccitt_false(header))


def _build_synthetic_ack(seq: int, cmd_id: int, status: int) -> bytes:
    header = struct.pack("<4B2B4h2I", cbt.SOF0, cbt.SOF1, MSG_ACK_DOWN, seq, cmd_id, status, 1, 2, 3, 4, 0, 0)
    return header + struct.pack("<H", cbt.crc16_ccitt_false(header))


def _build_synthetic_bridge(seq: int, up_ms: int) -> bytes:
    header = struct.pack(
        "<4BI2B6s4h5H",
        cbt.SOF0,
        cbt.SOF1,
        MSG_BRIDGE_STATUS_DOWN,
        seq,
        up_ms,
        0x35,
        180,
        b"\xAA\xBB\xCC\xDD\xEE\xFF",
        0, 0, 0, 0,
        0, 0,
        0x10,
        100,
        200,
    )
    return header + struct.pack("<H", cbt.crc16_ccitt_false(header))


def _build_synthetic_cli(seq: int, text: str) -> bytes:
    raw = text.encode("utf-8")[: cbt.CLI_RX_CHUNK_BYTES]
    padded = raw + b"\x00" * (cbt.CLI_RX_CHUNK_BYTES - len(raw))
    header = struct.pack(f"<5B{cbt.CLI_RX_CHUNK_BYTES}s", cbt.SOF0, cbt.SOF1, cbt.MSG_CLI_RX_DOWN, seq, len(raw), padded)
    return header + struct.pack("<H", cbt.crc16_ccitt_false(header))


def run_self_test() -> int:
    with tempfile.TemporaryDirectory(prefix="mc02_nuc_sync_test_") as tmp:
        out_dir = Path(tmp)
        pipe = SyncPipeline(out_dir=out_dir, mode="both", trial_quiet_s=0.5)

        # Fragmented 0x82 + 0x84 + 0x83 + 0x85 across MTU-20 chunks with leading noise
        f_dis = _build_synthetic_tlm(1, 1000, rl_mode=0)
        f_soft = _build_synthetic_tlm(2, 1020, rl_mode=1)
        f_act = _build_synthetic_tlm(3, 2500, rl_mode=2)
        f_done = _build_synthetic_tlm(4, 7000, rl_mode=0)
        f_ack = _build_synthetic_ack(9, 0x0C, 0)
        f_br = _build_synthetic_bridge(5, 3000)
        f_cli = _build_synthetic_cli(1, "rl status: pure_torque ok\nfricroom ignore\n")

        stream = b"\xFF\x00" + f_dis + f_soft + f_act + f_ack + f_br + f_cli + f_done
        ble_parser = DualModeStreamParser()
        decoded_ble: List[Tuple[int, bytes]] = []
        for idx in range(0, len(stream), 20):
            decoded_ble.extend(ble_parser.feed(stream[idx : idx + 20]))
        assert len(decoded_ble) == 7, f"Expected 7 BLE frames, got {len(decoded_ble)}"

        for mtype, raw in decoded_ble:
            pipe.ingest_frame("ble", mtype, raw)
        # Re-ingest f_act and f_br over wifi -> must deduplicate without duplicating CSV/trial rows
        pipe.ingest_frame("wifi", cbt.MSG_TELEMETRY_DOWN, f_act)
        pipe.ingest_frame("wifi", MSG_BRIDGE_STATUS_DOWN, f_br)

        pipe.periodic_tick()
        pipe.close()

        status = json.loads(pipe.sync_status_path.read_text(encoding="utf-8"))
        assert status["rx_0x82"] == 4, status
        assert status["dedup_0x82"] == 1, status
        assert status["rx_0x84"] == 1, status
        assert status["rx_0x83"] == 1, status
        assert status["rx_0x85"] == 1, status
        assert status["completed_trials_count"] == 1, status

        summaries = list((out_dir / "runs").glob("*_summary.json"))
        assert len(summaries) == 1
        summary = json.loads(summaries[0].read_text(encoding="utf-8"))
        assert summary["sample_count"] == 2
        assert abs(summary["duration_s"] - 1.48) < 1e-3, summary
        assert abs(summary["peak_abs_tau_wheel_nm"] - 1.5) < 1e-3, summary
        cli_log = (pipe.session_dir / "cli_mirror_0x85.log").read_text(encoding="utf-8")
        assert "pure_torque ok" in cli_log and "fric" not in cli_log.lower()

    print("SELF_TEST_PASS")
    return 0


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="NUC dual-link Pico 2 W Wi-Fi UDP + BLE telemetry sync")
    ap.add_argument("--mode", choices=("both", "wifi", "ble"), default="both")
    ap.add_argument("--out-dir", default=DEFAULT_OUT_DIR)
    ap.add_argument("--udp-host", default=DEFAULT_UDP_HOST)
    ap.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    ap.add_argument("--ble-prefix", default=DEFAULT_BLE_PREFIX)
    ap.add_argument("--ble-address", default=None)
    ap.add_argument("--trial-quiet-s", type=float, default=2.0)
    ap.add_argument("--self-test", action="store_true")
    return ap.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    stop_event = threading.Event()
    pipeline = SyncPipeline(
        out_dir=Path(args.out_dir),
        mode=args.mode,
        trial_quiet_s=args.trial_quiet_s,
    )

    def _on_sig(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    threads: List[threading.Thread] = []
    if args.mode in ("both", "wifi"):
        t_wifi = threading.Thread(
            target=run_wifi_worker,
            args=(pipeline, stop_event, args.udp_host, args.udp_port),
            name="mc02-wifi-udp",
            daemon=True,
        )
        t_wifi.start()
        threads.append(t_wifi)
    if args.mode in ("both", "ble"):
        t_ble = threading.Thread(
            target=run_ble_worker,
            args=(pipeline, stop_event, args.ble_prefix, args.ble_address),
            name="mc02-ble-gatt",
            daemon=True,
        )
        t_ble.start()
        threads.append(t_ble)

    try:
        while not stop_event.is_set():
            pipeline.periodic_tick()
            stop_event.wait(0.5)
    finally:
        stop_event.set()
        for t in threads:
            t.join(timeout=2.0)
        pipeline.periodic_tick()
        pipeline.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
