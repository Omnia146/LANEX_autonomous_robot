#!/bin/bash
# Installs this laptop's lanex_robot and lanex_autonomy packages on the Pi, rebuilds it and restarts the robot service.
# It does not erase or re-flash the SD card, and it does not touch the ESP32.
#   bash update_pi.sh [pi-address]        default 10.42.0.47
# Undo on the Pi: the previous versions are kept in ~/backups/<package>_<date>
set -euo pipefail
PI="lanex@${1:-10.42.0.47}"
SRC="$(cd "$(dirname "$0")" && pwd)/../src"
PKGS="lanex_robot lanex_autonomy"
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=8)   # over the cable, or its Wi-Fi: 192.168.4.1
STAMP=$(date +%Y%m%d_%H%M%S)

[ -f "$SRC/lanex_robot/package.xml" ] || { echo "Not found: $SRC"; exit 1; }
"${SSH[@]}" "$PI" true || { echo "Cannot log in to the Pi at $PI. Is it on, and is the Ethernet cable in?"; exit 1; }

echo "== 1/4 Backing up the Pi's current version"
"${SSH[@]}" "$PI" "mkdir -p ~/backups && for p in $PKGS; do cp -a ~/lanex_ws/src/\$p ~/backups/\${p}_$STAMP; done"

echo "== 2/4 Copying the new version"
for p in $PKGS; do rsync -a --delete --exclude __pycache__ -e "ssh -o BatchMode=yes" "$SRC/$p/" "$PI:lanex_ws/src/$p/"; done

echo "== 3/4 Building on the Pi"
"${SSH[@]}" "$PI" "source /opt/ros/jazzy/setup.bash && cd ~/lanex_ws && colcon build --symlink-install --packages-select $PKGS"

echo "== 4/4 Restarting the robot service (the wheels wait for Start)"
"${SSH[@]}" "$PI" "sudo systemctl restart lanex"
sleep 15
"${SSH[@]}" "$PI" 'echo "service: $(systemctl is-active lanex)"; vcgencmd get_throttled
  ls -l /dev/ttyAMA0
  grep -q "^dtoverlay=disable-bt" /boot/firmware/config.txt && echo "UART: Bluetooth off, ok" || echo "UART: dtoverlay=disable-bt MISSING"
  grep -q "console=serial0" /boot/firmware/cmdline.txt && echo "UART: console still on serial0, REMOVE it" || echo "UART: console off, ok"
  journalctl -u lanex --since "-15 s" --no-pager -o cat | grep -E "ESP32|zed_uvc|web_gui" | tail -8'
echo "DONE"
