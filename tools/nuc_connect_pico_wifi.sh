#!/usr/bin/env bash
# 将 NUC 空闲无线网卡接入 Pico 2 W SoftAP (默认不抢占主网卡默认网关，不影响外网访问)。
#
# 用法：tools/nuc_connect_pico_wifi.sh [--ssid MC02-RL-DAFA] [--pass mc02balance] [--iface wlp4s0]
set -euo pipefail

SSID="${MC02_PICO_SSID:-MC02-RL-DAFA}"
PASS="${MC02_PICO_PASS:-mc02balance}"
IFACE=""

while [[ $# -gt 0 ]]; do
  case "$1" in
    --ssid) SSID="$2"; shift 2 ;;
    --pass) PASS="$2"; shift 2 ;;
    --iface) IFACE="$2"; shift 2 ;;
    -h|--help)
      echo "用法: $0 [--ssid MC02-RL-DAFA] [--pass mc02balance] [--iface wlp4s0]"
      exit 0
      ;;
    *)
      echo "未知参数: $1" >&2
      exit 1
      ;;
  esac
done

if [[ -z "$IFACE" ]]; then
  if nmcli -t -f DEVICE,TYPE dev status | grep -q '^wlp4s0:wifi$'; then
    IFACE="wlp4s0"
  else
    IFACE="$(nmcli -t -f DEVICE,TYPE dev status | awk -F: '$2=="wifi"{print $1; exit}')"
  fi
fi

if [[ -z "$IFACE" ]]; then
  echo "未找到可用的 Wi-Fi 网卡" >&2
  exit 1
fi

echo "正在使用网卡 $IFACE 扫描并连接 $SSID（不更改默认网关）..."
nmcli dev wifi rescan ifname "$IFACE" || true
CON_NAME="pico-${SSID}"
if nmcli -t -f NAME con show | grep -Fxq "$CON_NAME"; then
  nmcli con modify "$CON_NAME" connection.interface-name "$IFACE" connection.autoconnect-priority 100 802-11-wireless.powersave 2 ipv4.never-default yes ipv6.method ignore
  nmcli con up "$CON_NAME"
else
  nmcli dev wifi connect "$SSID" password "$PASS" ifname "$IFACE" name "$CON_NAME"
  nmcli con modify "$CON_NAME" connection.autoconnect-priority 100 802-11-wireless.powersave 2 ipv4.never-default yes ipv6.method ignore
  nmcli con up "$CON_NAME"
fi

ip -br a show dev "$IFACE"
