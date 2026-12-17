#!/usr/bin/env bash
# 启动 NUC 双路无线（Wi-Fi UDP + BLE GATT）实时遥测同步与自动试车切片落盘守护进程。
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_DIR="${MC02_TELEMETRY_OUT:-/home/zhuo-skadi/Documents/MC02-Balance-Tuning-Sandbox/telemetry/live}"
exec python3 "$ROOT/tools/nuc_wireless_sync.py" --mode both --out-dir "$OUT_DIR" "$@"
