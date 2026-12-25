#!/bin/bash
# The robot's own Wi-Fi network, so a phone can open the control page without a router or a laptop.
#   sudo bash setup_wifi_ap.sh            create it (a password is made the first time and kept after that)
#   sudo bash setup_wifi_ap.sh remove     remove it again
# Network LANEX, robot at 192.168.4.1. Uses only wpa_supplicant and systemd-networkd, both already part of Ubuntu.
# The Ethernet port is not touched.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
CONF=/etc/lanex/wifi_ap.conf; NET=/etc/systemd/network/10-lanex-ap.network; UNIT=/etc/systemd/system/lanex-ap.service
if [ "${1:-}" = remove ]; then
  systemctl disable --now lanex-ap.service || true
  rm -f "$UNIT" "$NET" "$CONF"; systemctl daemon-reload; networkctl reload; ip addr flush dev wlan0 || true
  echo "removed"; exit 0
fi
mkdir -p /etc/lanex
if [ ! -f "$CONF" ]; then
  PASS="lanex-$(python3 -c 'import secrets; print("".join(secrets.choice("abcdefghjkmnpqrstuvwxyz23456789") for _ in range(8)))')"
  umask 077
  cat > "$CONF" <<EOF
country=EG
network={
  ssid="LANEX"
  mode=2
  frequency=2437
  key_mgmt=WPA-PSK
  proto=RSN
  pairwise=CCMP
  psk="$PASS"
}
EOF
  umask 022
fi
chmod 600 "$CONF"
cat > "$NET" <<EOF
[Match]
Name=wlan0

[Network]
Address=192.168.4.1/24
DHCPServer=yes
ConfigureWithoutCarrier=yes
LinkLocalAddressing=no

[Link]
RequiredForOnline=no

[DHCPServer]
PoolOffset=50
PoolSize=50
# no router and no DNS: phones keep using mobile data for the internet
EmitRouter=no
EmitDNS=no
EOF
chmod 644 "$NET"
cat > "$UNIT" <<EOF
[Unit]
Description=LANEX robot Wi-Fi network
After=systemd-networkd.service sys-subsystem-net-devices-wlan0.device
Wants=sys-subsystem-net-devices-wlan0.device

[Service]
ExecStart=/usr/sbin/wpa_supplicant -i wlan0 -D nl80211 -c $CONF
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF
systemctl daemon-reload
networkctl reload
systemctl enable --now lanex-ap.service
sleep 6
systemctl is-active lanex-ap.service
ip -br addr show wlan0
