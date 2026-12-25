#!/bin/bash
# Sends the compiled ESP32 firmware through the Pi, over their normal UART wires. The robot must stand still.
#   arduino-cli compile --fqbn esp32:esp32:esp32 --output-dir /tmp/lanex_base ../src/lanex_robot/firmware/lanex_base
#   bash update_esp32.sh /tmp/lanex_base/lanex_base.ino.bin [pi-address]      default 192.168.4.1 (the robot's own Wi-Fi)
# If it fails, the ESP32 keeps its old program. Needs firmware v2 or newer on the ESP32.
set -euo pipefail
BIN="$1"; IP="${2:-192.168.4.1}"; PI="lanex@$IP"; TOOL="$(cd "$(dirname "$0")/../src/lanex_robot/firmware" && pwd)/esp32_uart_update.py"
O=(-o BatchMode=yes -o ConnectTimeout=8)
curl -s -m 8 "http://$IP:8000/api/state" | python3 -c "
import json,sys
d=json.load(sys.stdin); w=d['wheels']; s=(d['follower'] or {}).get('state')
sys.exit('The robot is not standing still ('+str(s)+'). Nothing was changed.' if d['driving'] or s in ('FOLLOW','CHANGE','BLOCKED','MANUAL') or (w and max(map(abs,w[:4]))>0.05) else 0)"
scp -q "${O[@]}" "$BIN" "$PI:/tmp/lanex_base.bin"
scp -q "${O[@]}" "$TOOL" "$PI:/tmp/"
ssh "${O[@]}" "$PI" 'sudo systemctl stop lanex; p=$(ls /dev/ttyUSB* 2>/dev/null | head -1); python3 /tmp/esp32_uart_update.py /tmp/lanex_base.bin ${p:-/dev/ttyAMA0}; r=$?; sudo systemctl start lanex; exit $r'
