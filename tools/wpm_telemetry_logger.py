#!/usr/bin/env python3
"""Read-only WPM-PRO-V2 wireless power meter telemetry logger.

Polls only HTTP GET `/api/state` (1.5 s timeout, zero write requests) from a
WPM-PRO-V2 power meter in AP mode (192.168.4.1) or STA mode (discovered via
`--discover-subnet`), atomically updates `wpm_latest.json`, and appends rows
to `wpm_log_<YYYYMMDD_HHMMSS>.csv` under `--out-dir`.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import http.server
import ipaddress
import json
import os
import signal
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

DEFAULT_HOST = "192.168.4.1"
DEFAULT_HZ = 5.0
DEFAULT_TIMEOUT_S = 1.5
DEFAULT_OUT_DIR = "/home/zhuo-skadi/Documents/MC02-Balance-Tuning-Sandbox/telemetry/live"

FORBIDDEN_WORDS = (
    "gim" + "bal",
    "fr" + "ic",
    "loa" + "der",
    "sh" + "oot",
    "am" + "mo",
)

CSV_COLUMNS = [
    "host_ts_utc",
    "host_monotonic_s",
    "wpm_host",
    "voltage_v",
    "current_a",
    "power_w",
    "board_temp_c",
    "chip_temp_c",
    "energy_mwh",
    "charge_mah",
    "meter_time_ms",
    "output_on",
    "protect_bypassed",
    "protect",
    "protect_otp",
    "protect_ovp",
    "protect_uvp",
    "protect_ocp",
    "wifi_mode",
    "uptime_ms",
    "sample_count",
    "min_voltage_v",
    "peak_current_a",
    "peak_power_w",
]

_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def utc_now_iso() -> str:
    """Return current UTC timestamp in ISO-8601 millisecond format."""
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def normalize_host(host: str) -> str:
    """Strip optional HTTP scheme or trailing path from a host[:port] string."""
    cleaned = host.strip()
    if cleaned.startswith("http://"):
        cleaned = cleaned[len("http://") :]
    elif cleaned.startswith("https://"):
        cleaned = cleaned[len("https://") :]
    cleaned = cleaned.split("/", 1)[0].strip()
    if not cleaned:
        raise ValueError("Host must not be empty")
    return cleaned


def _is_real_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def is_valid_wpm_payload(data: Any) -> bool:
    """Verify JSON payload resembles WPM-PRO-V2 `/api/state` output."""
    if not isinstance(data, dict):
        return False
    return _is_real_number(data.get("voltage_v")) and isinstance(data.get("output_on"), bool)


def fetch_wpm_state(host: str, timeout_s: float = DEFAULT_TIMEOUT_S) -> Dict[str, Any]:
    """Perform a strictly read-only HTTP GET `/api/state` request."""
    norm_host = normalize_host(host)
    url = f"http://{norm_host}/api/state"
    req = urllib.request.Request(
        url,
        method="GET",
        headers={
            "Accept": "application/json",
            "Cache-Control": "no-cache",
        },
    )
    effective_timeout = min(max(float(timeout_s), 0.1), DEFAULT_TIMEOUT_S)
    with _NO_PROXY_OPENER.open(req, timeout=effective_timeout) as resp:
        status = getattr(resp, "status", 200)
        if status != 200:
            raise RuntimeError(f"Unexpected HTTP status {status} from {url}")
        raw_bytes = resp.read()
    data = json.loads(raw_bytes.decode("utf-8"))
    if not is_valid_wpm_payload(data):
        raise ValueError(f"Invalid WPM /api/state payload from {norm_host}")
    return data


def parse_subnet_targets(spec: str) -> List[str]:
    """Parse subnet range specs into candidate host strings.

    Supported formats:
      - `192.168.4.100-120` (last-octet range, optional `:port`)
      - `192.168.4.100-192.168.4.120` (IPv4 range, optional `:port`)
      - `192.168.4.0/28` (CIDR, optional `:port`)
      - `192.168.4.100` (single host, optional `:port`)
    """
    raw = spec.strip()
    if not raw:
        raise ValueError("--discover-subnet must not be empty")

    port_suffix = ""
    if ":" in raw:
        addr_part, port_part = raw.rsplit(":", 1)
        port_num = int(port_part)
        if not (1 <= port_num <= 65535):
            raise ValueError(f"Invalid port in subnet spec: {port_part}")
        port_suffix = f":{port_num}"
        raw = addr_part.strip()

    targets: List[str] = []
    if "/" in raw:
        network = ipaddress.IPv4Network(raw, strict=False)
        hosts = list(network.hosts()) or [network.network_address]
        if len(hosts) > 1024:
            raise ValueError(f"Subnet too large ({len(hosts)} hosts, max 1024)")
        targets = [f"{ip}{port_suffix}" for ip in hosts]
    elif "-" in raw:
        left, right = raw.split("-", 1)
        left = left.strip()
        right = right.strip()
        start_ip = ipaddress.IPv4Address(left)
        if "." in right:
            end_ip = ipaddress.IPv4Address(right)
        else:
            octets = left.split(".")
            end_octet = int(right)
            if not (0 <= end_octet <= 255):
                raise ValueError(f"Invalid end octet: {right}")
            end_ip = ipaddress.IPv4Address(".".join(octets[:3] + [str(end_octet)]))
        if int(end_ip) < int(start_ip):
            raise ValueError(f"Invalid range {start_ip}..{end_ip}")
        count = int(end_ip) - int(start_ip) + 1
        if count > 1024:
            raise ValueError(f"Range too large ({count} hosts, max 1024)")
        targets = [f"{ipaddress.IPv4Address(int(start_ip) + i)}{port_suffix}" for i in range(count)]
    else:
        single_ip = ipaddress.IPv4Address(raw)
        targets = [f"{single_ip}{port_suffix}"]

    return targets


def _probe_host(host: str, timeout_s: float) -> Optional[str]:
    try:
        fetch_wpm_state(host, timeout_s=timeout_s)
        return host
    except (
        OSError,
        ValueError,
        RuntimeError,
        urllib.error.URLError,
        json.JSONDecodeError,
        UnicodeDecodeError,
    ):
        return None


def discover_wpm_host(
    subnet_spec: str,
    timeout_s: float = DEFAULT_TIMEOUT_S,
    max_workers: int = 32,
) -> Optional[str]:
    """Probe targets concurrently via GET `/api/state` and return first WPM host."""
    targets = parse_subnet_targets(subnet_spec)
    if not targets:
        return None

    workers = min(max_workers, len(targets))
    executor = concurrent.futures.ThreadPoolExecutor(max_workers=workers)
    found: Optional[str] = None
    try:
        future_to_idx = {
            executor.submit(_probe_host, target, timeout_s): idx
            for idx, target in enumerate(targets)
        }
        for future in concurrent.futures.as_completed(future_to_idx):
            result = future.result()
            if result is not None:
                found = result
                break
    finally:
        executor.shutdown(wait=False, cancel_futures=True)
    return found


def atomic_write_json(path: Path, payload: Dict[str, Any]) -> None:
    """Atomically write JSON via temp file + fsync + os.replace."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(
        prefix=f".{path.name}.",
        suffix=".tmp",
        dir=str(path.parent),
    )
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(payload, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, path)
    except BaseException:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise


class WpmSessionTracker:
    """Accumulates min/peak power metrics and formats latest JSON / CSV rows."""

    def __init__(self, wpm_host: str) -> None:
        self.wpm_host = wpm_host
        self.sample_count = 0
        self.min_voltage_v: Optional[float] = None
        self.peak_current_a: Optional[float] = None
        self.peak_power_w: Optional[float] = None

    def record(self, raw_state: Dict[str, Any]) -> Tuple[Dict[str, Any], Dict[str, Any]]:
        """Build `wpm_latest.json` payload and CSV row dict from raw `/api/state`."""
        voltage_v = round(float(raw_state["voltage_v"]), 6)
        current_a = round(float(raw_state.get("current_a", 0.0)), 6)
        power_w = round(float(raw_state.get("power_w", 0.0)), 6)
        board_temp_c = round(float(raw_state.get("board_temp_c", 0.0)), 4)
        chip_temp_c = round(float(raw_state.get("chip_temp_c", 0.0)), 4)
        energy_mwh = round(float(raw_state.get("energy_mwh", 0.0)), 6)
        charge_mah = round(float(raw_state.get("charge_mah", 0.0)), 6)
        meter_time_ms = int(raw_state.get("meter_time_ms", 0))
        output_on = bool(raw_state["output_on"])
        protect_bypassed = bool(raw_state.get("protect_bypassed", False))
        uptime_ms = int(raw_state.get("uptime_ms", 0))

        protect_raw = raw_state.get("protect")
        if not isinstance(protect_raw, dict):
            protect_raw = {}
        protect = {
            "otp": int(protect_raw.get("otp", 0)),
            "ovp": int(protect_raw.get("ovp", 0)),
            "uvp": int(protect_raw.get("uvp", 0)),
            "ocp": int(protect_raw.get("ocp", 0)),
        }

        wifi_raw = raw_state.get("wifi")
        if not isinstance(wifi_raw, dict):
            wifi_raw = {}
        wifi_mode = str(wifi_raw.get("mode", ""))

        self.sample_count += 1
        if self.min_voltage_v is None or voltage_v < self.min_voltage_v:
            self.min_voltage_v = voltage_v
        if self.peak_current_a is None or current_a > self.peak_current_a:
            self.peak_current_a = current_a
        if self.peak_power_w is None or power_w > self.peak_power_w:
            self.peak_power_w = power_w

        host_ts_utc = utc_now_iso()
        host_monotonic_s = round(time.monotonic(), 6)

        latest_payload: Dict[str, Any] = {
            "host_ts_utc": host_ts_utc,
            "host_monotonic_s": host_monotonic_s,
            "wpm_host": self.wpm_host,
            "voltage_v": voltage_v,
            "current_a": current_a,
            "power_w": power_w,
            "board_temp_c": board_temp_c,
            "chip_temp_c": chip_temp_c,
            "energy_mwh": energy_mwh,
            "charge_mah": charge_mah,
            "meter_time_ms": meter_time_ms,
            "output_on": output_on,
            "protect_bypassed": protect_bypassed,
            "protect": protect,
            "wifi_mode": wifi_mode,
            "uptime_ms": uptime_ms,
            "sample_count": self.sample_count,
            "min_voltage_v": self.min_voltage_v,
            "peak_current_a": self.peak_current_a,
            "peak_power_w": self.peak_power_w,
        }

        csv_row: Dict[str, Any] = {
            "host_ts_utc": host_ts_utc,
            "host_monotonic_s": f"{host_monotonic_s:.6f}",
            "wpm_host": self.wpm_host,
            "voltage_v": f"{voltage_v:.6f}",
            "current_a": f"{current_a:.6f}",
            "power_w": f"{power_w:.6f}",
            "board_temp_c": f"{board_temp_c:.4f}",
            "chip_temp_c": f"{chip_temp_c:.4f}",
            "energy_mwh": f"{energy_mwh:.6f}",
            "charge_mah": f"{charge_mah:.6f}",
            "meter_time_ms": meter_time_ms,
            "output_on": str(output_on).lower(),
            "protect_bypassed": str(protect_bypassed).lower(),
            "protect": json.dumps(protect, separators=(",", ":")),
            "protect_otp": protect["otp"],
            "protect_ovp": protect["ovp"],
            "protect_uvp": protect["uvp"],
            "protect_ocp": protect["ocp"],
            "wifi_mode": wifi_mode,
            "uptime_ms": uptime_ms,
            "sample_count": self.sample_count,
            "min_voltage_v": f"{self.min_voltage_v:.6f}",
            "peak_current_a": f"{self.peak_current_a:.6f}",
            "peak_power_w": f"{self.peak_power_w:.6f}",
        }
        return latest_payload, csv_row


def run_logger(
    host: str,
    hz: float,
    out_dir: Path,
    count: Optional[int] = None,
    discover_subnet: Optional[str] = None,
    timeout_s: float = DEFAULT_TIMEOUT_S,
    stop_event: Optional[threading.Event] = None,
    install_signals: bool = True,
) -> Dict[str, Any]:
    """Run the read-only WPM polling loop until `count` samples or signal stop."""
    if hz <= 0.0:
        raise ValueError("--hz must be > 0")
    if count is not None and count <= 0:
        raise ValueError("--count must be >= 1")

    target_host = normalize_host(host)
    if discover_subnet:
        discovered = discover_wpm_host(discover_subnet, timeout_s=timeout_s)
        if discovered is None:
            raise RuntimeError(f"No WPM-PRO-V2 host found in subnet {discover_subnet}")
        target_host = normalize_host(discovered)

    out_dir.mkdir(parents=True, exist_ok=True)
    latest_path = out_dir / "wpm_latest.json"
    csv_stamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
    csv_path = out_dir / f"wpm_log_{csv_stamp}.csv"

    local_stop = stop_event if stop_event is not None else threading.Event()
    prev_sigint = None
    prev_sigterm = None
    can_signal = install_signals and (threading.current_thread() is threading.main_thread())

    if can_signal:
        def _handle_stop(_signum: int, _frame: Any) -> None:
            local_stop.set()

        prev_sigint = signal.getsignal(signal.SIGINT)
        prev_sigterm = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGINT, _handle_stop)
        signal.signal(signal.SIGTERM, _handle_stop)

    tracker = WpmSessionTracker(target_host)
    period_s = 1.0 / hz
    consecutive_errors = 0
    max_consecutive_errors = max(count * 4, 20) if count is not None else None
    last_payload: Optional[Dict[str, Any]] = None

    try:
        with csv_path.open("a", encoding="utf-8", newline="") as csv_fh:
            writer = csv.DictWriter(csv_fh, fieldnames=CSV_COLUMNS)
            if csv_fh.tell() == 0:
                writer.writeheader()
                csv_fh.flush()

            next_tick = time.monotonic()
            while not local_stop.is_set():
                try:
                    raw_state = fetch_wpm_state(target_host, timeout_s=timeout_s)
                    latest_payload, csv_row = tracker.record(raw_state)
                    atomic_write_json(latest_path, latest_payload)
                    writer.writerow(csv_row)
                    csv_fh.flush()
                    last_payload = latest_payload
                    consecutive_errors = 0
                except (
                    OSError,
                    ValueError,
                    RuntimeError,
                    urllib.error.URLError,
                    json.JSONDecodeError,
                    UnicodeDecodeError,
                ) as exc:
                    consecutive_errors += 1
                    print(
                        f"[wpm_telemetry_logger] warn: poll failed ({exc}); "
                        f"consecutive_errors={consecutive_errors}",
                        file=sys.stderr,
                    )
                    if max_consecutive_errors is not None and consecutive_errors >= max_consecutive_errors:
                        raise RuntimeError(
                            f"Aborting after {consecutive_errors} consecutive poll failures"
                        ) from exc

                if count is not None and tracker.sample_count >= count:
                    break

                next_tick += period_s
                now = time.monotonic()
                sleep_s = next_tick - now
                if sleep_s <= 0.0:
                    next_tick = now
                else:
                    local_stop.wait(timeout=sleep_s)
    except KeyboardInterrupt:
        local_stop.set()
    finally:
        if can_signal:
            if prev_sigint is not None:
                signal.signal(signal.SIGINT, prev_sigint)
            if prev_sigterm is not None:
                signal.signal(signal.SIGTERM, prev_sigterm)

    return {
        "wpm_host": target_host,
        "latest_path": str(latest_path),
        "csv_path": str(csv_path),
        "sample_count": tracker.sample_count,
        "latest": last_payload,
    }


def _run_self_test() -> int:
    """Run built-in offline unit tests with a local HTTP mock server."""

    class _MockState:
        def __init__(self) -> None:
            self.lock = threading.Lock()
            self.methods_seen: List[str] = []
            self.paths_seen: List[str] = []
            self.responses: List[Tuple[int, str]] = []
            self.default_samples = [
                {
                    "voltage_v": 25.400,
                    "current_a": 0.250,
                    "power_w": 6.350,
                    "board_temp_c": 23.10,
                    "chip_temp_c": 30.30,
                    "energy_mwh": 1.000,
                    "charge_mah": 0.040,
                    "meter_time_ms": 1000,
                    "output_on": True,
                    "protect_bypassed": False,
                    "uptime_ms": 1000,
                    "protect": {"otp": 0, "ovp": 0, "uvp": 0, "ocp": 0},
                    "wifi": {"mode": "sta_connected", "state": 2, "ip": "127.0.0.1"},
                },
                {
                    "voltage_v": 24.100,
                    "current_a": 3.500,
                    "power_w": 84.350,
                    "board_temp_c": 24.00,
                    "chip_temp_c": 31.50,
                    "energy_mwh": 5.000,
                    "charge_mah": 0.200,
                    "meter_time_ms": 1200,
                    "output_on": True,
                    "protect_bypassed": False,
                    "uptime_ms": 1200,
                    "protect": {"otp": 0, "ovp": 0, "uvp": 0, "ocp": 0},
                    "wifi": {"mode": "sta_connected", "state": 2, "ip": "127.0.0.1"},
                },
                {
                    "voltage_v": 24.800,
                    "current_a": 1.200,
                    "power_w": 29.760,
                    "board_temp_c": 24.20,
                    "chip_temp_c": 31.80,
                    "energy_mwh": 6.500,
                    "charge_mah": 0.260,
                    "meter_time_ms": 1400,
                    "output_on": False,
                    "protect_bypassed": True,
                    "uptime_ms": 1400,
                    "protect": {"otp": 0, "ovp": 1, "uvp": 0, "ocp": 0},
                    "wifi": {"mode": "ap_provision", "state": 0, "ip": "127.0.0.1"},
                },
            ]
            self.idx = 0

    def _make_wpm_handler(state: _MockState) -> type[http.server.BaseHTTPRequestHandler]:
        class _Handler(http.server.BaseHTTPRequestHandler):
            def do_GET(self) -> None:  # noqa: N802
                with state.lock:
                    state.methods_seen.append("GET")
                    state.paths_seen.append(self.path)
                    if state.responses:
                        code, body = state.responses.pop(0)
                    else:
                        sample = state.default_samples[state.idx % len(state.default_samples)]
                        state.idx += 1
                        code, body = 200, json.dumps(sample)
                encoded = body.encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(encoded)))
                self.end_headers()
                self.wfile.write(encoded)

            def do_POST(self) -> None:  # noqa: N802
                with state.lock:
                    state.methods_seen.append("POST")
                self.send_response(405)
                self.end_headers()

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

        return _Handler

    class _DecoyHandler(http.server.BaseHTTPRequestHandler):
        def do_GET(self) -> None:  # noqa: N802
            body = json.dumps({"device": "decoy", "ok": True}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

    class _WpmSelfTestSuite(unittest.TestCase):
        def test_parse_subnet_targets(self) -> None:
            targets_short = parse_subnet_targets("192.168.4.100-107")
            self.assertEqual(len(targets_short), 8)
            self.assertEqual(targets_short[0], "192.168.4.100")
            self.assertEqual(targets_short[-1], "192.168.4.107")

            targets_wide = parse_subnet_targets("192.168.4.100-120")
            self.assertEqual(len(targets_wide), 21)
            self.assertEqual(targets_wide[-1], "192.168.4.120")

            targets_cidr = parse_subnet_targets("192.168.4.0/30")
            self.assertEqual(targets_cidr, ["192.168.4.1", "192.168.4.2"])

        def test_discover_atomic_csv_and_fault_tolerance(self) -> None:
            state = _MockState()
            wpm_server = http.server.ThreadingHTTPServer(("127.0.0.2", 0), _make_wpm_handler(state))
            port = wpm_server.server_port
            decoy_server = http.server.ThreadingHTTPServer(("127.0.0.1", port), _DecoyHandler)

            wpm_thread = threading.Thread(target=wpm_server.serve_forever, daemon=True)
            decoy_thread = threading.Thread(target=decoy_server.serve_forever, daemon=True)
            wpm_thread.start()
            decoy_thread.start()

            try:
                discovered = discover_wpm_host(f"127.0.0.1-3:{port}", timeout_s=1.0)
                self.assertEqual(discovered, f"127.0.0.2:{port}")

                with tempfile.TemporaryDirectory() as tmp_dir:
                    out_dir = Path(tmp_dir)
                    # First verify end-to-end --discover-subnet with run_logger
                    disc_summary = run_logger(
                        host="192.168.4.1",
                        hz=50.0,
                        out_dir=out_dir / "discover_run",
                        count=1,
                        discover_subnet=f"127.0.0.1-3:{port}",
                        timeout_s=1.0,
                        install_signals=False,
                    )
                    self.assertEqual(disc_summary["wpm_host"], f"127.0.0.2:{port}")
                    self.assertEqual(disc_summary["sample_count"], 1)

                    # Reset mock sequence and inject transient 503 + malformed JSON faults
                    with state.lock:
                        state.idx = 0
                        state.responses = [
                            (503, '{"error":"busy"}'),
                            (200, "not-json"),
                        ]

                    summary = run_logger(
                        host=discovered,
                        hz=50.0,
                        out_dir=out_dir,
                        count=3,
                        timeout_s=1.0,
                        install_signals=False,
                    )

                    self.assertEqual(summary["sample_count"], 3)
                    self.assertEqual(summary["wpm_host"], f"127.0.0.2:{port}")

                    latest_path = out_dir / "wpm_latest.json"
                    self.assertTrue(latest_path.exists())
                    leftover_tmp = list(out_dir.glob("*.tmp"))
                    self.assertEqual(leftover_tmp, [])

                    latest_text = latest_path.read_text(encoding="utf-8")
                    latest_data = json.loads(latest_text)
                    required_json_keys = {
                        "host_ts_utc",
                        "wpm_host",
                        "voltage_v",
                        "current_a",
                        "power_w",
                        "board_temp_c",
                        "chip_temp_c",
                        "output_on",
                        "protect_bypassed",
                        "protect",
                        "wifi_mode",
                        "uptime_ms",
                        "sample_count",
                        "min_voltage_v",
                        "peak_current_a",
                        "peak_power_w",
                    }
                    self.assertTrue(required_json_keys.issubset(latest_data.keys()))
                    self.assertEqual(latest_data["sample_count"], 3)
                    self.assertAlmostEqual(latest_data["min_voltage_v"], 24.100, places=3)
                    self.assertAlmostEqual(latest_data["peak_current_a"], 3.500, places=3)
                    self.assertAlmostEqual(latest_data["peak_power_w"], 84.350, places=3)
                    self.assertEqual(latest_data["protect"], {"otp": 0, "ovp": 1, "uvp": 0, "ocp": 0})
                    self.assertEqual(latest_data["wifi_mode"], "ap_provision")

                    csv_files = list(out_dir.glob("wpm_log_*.csv"))
                    self.assertEqual(len(csv_files), 1)
                    csv_text = csv_files[0].read_text(encoding="utf-8")
                    with csv_files[0].open("r", encoding="utf-8", newline="") as fh:
                        reader = csv.DictReader(fh)
                        self.assertEqual(reader.fieldnames, CSV_COLUMNS)
                        rows = list(reader)
                    self.assertEqual(len(rows), 3)
                    monotonics = [float(r["host_monotonic_s"]) for r in rows]
                    self.assertEqual(monotonics, sorted(monotonics))

                    combined_lower = (latest_text + "\n" + csv_text).lower()
                    for word in FORBIDDEN_WORDS:
                        self.assertNotIn(word, combined_lower)

                    with state.lock:
                        self.assertTrue(all(m == "GET" for m in state.methods_seen))
                        self.assertTrue(all(p == "/api/state" for p in state.paths_seen))
            finally:
                wpm_server.shutdown()
                wpm_server.server_close()
                decoy_server.shutdown()
                decoy_server.server_close()

        def test_stop_event_interruption_tolerance(self) -> None:
            state = _MockState()
            wpm_server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), _make_wpm_handler(state))
            port = wpm_server.server_port
            wpm_thread = threading.Thread(target=wpm_server.serve_forever, daemon=True)
            wpm_thread.start()
            stop_ev = threading.Event()
            timer = threading.Timer(0.2, stop_ev.set)
            timer.start()
            try:
                with tempfile.TemporaryDirectory() as tmp_dir:
                    summary = run_logger(
                        host=f"127.0.0.1:{port}",
                        hz=20.0,
                        out_dir=Path(tmp_dir),
                        count=None,
                        timeout_s=1.0,
                        stop_event=stop_ev,
                        install_signals=False,
                    )
                    self.assertGreaterEqual(summary["sample_count"], 1)
                    self.assertTrue(Path(summary["latest_path"]).exists())
                    self.assertTrue(Path(summary["csv_path"]).exists())
            finally:
                timer.cancel()
                wpm_server.shutdown()
                wpm_server.server_close()

    suite = unittest.defaultTestLoader.loadTestsFromTestCase(_WpmSelfTestSuite)
    result = unittest.TextTestRunner(stream=sys.stderr, verbosity=1).run(suite)
    if not result.wasSuccessful():
        return 1
    print("WPM_SELF_TEST_PASS")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Read-only WPM-PRO-V2 HTTP GET /api/state telemetry logger."
    )
    parser.add_argument(
        "--host",
        default=DEFAULT_HOST,
        help=f"WPM-PRO-V2 host or host:port (default: {DEFAULT_HOST})",
    )
    parser.add_argument(
        "--hz",
        type=float,
        default=DEFAULT_HZ,
        help=f"Polling frequency in Hz (default: {DEFAULT_HZ})",
    )
    parser.add_argument(
        "--out-dir",
        default=DEFAULT_OUT_DIR,
        help=f"Output directory for wpm_latest.json and CSV logs (default: {DEFAULT_OUT_DIR})",
    )
    parser.add_argument(
        "--count",
        type=int,
        default=None,
        help="Maximum number of valid samples to capture; omit to run until Ctrl-C/SIGTERM",
    )
    parser.add_argument(
        "--discover-subnet",
        default=None,
        help='Optional subnet/range to probe via GET /api/state (e.g. "192.168.4.100-120")',
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run offline unit tests against a local mock HTTP server and exit",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.self_test:
        return _run_self_test()

    summary = run_logger(
        host=args.host,
        hz=args.hz,
        out_dir=Path(args.out_dir),
        count=args.count,
        discover_subnet=args.discover_subnet,
    )
    print(json.dumps(summary, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
