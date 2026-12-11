#!/bin/bash
# MQTT broker setup, run once on the Pi:  bash ~/desklamp/pi/iot/setup_broker.sh
# Accounts: lamp (Pi services) and mac (read all, write only cmd topics). Ports 1883 and 9001 (WebSockets).
set -euo pipefail

sudo apt-get update -qq
sudo apt-get install -y mosquitto mosquitto-clients python3-paho-mqtt

mkdir -p ~/.config/desklamp && chmod 700 ~/.config/desklamp
gen() { python3 -c 'import secrets; print(secrets.token_urlsafe(18))'; }
for who in lamp mac; do
  f=~/.config/desklamp/mqtt.json; [ "$who" = mac ] && f=~/.config/desklamp/mqtt_mac.json
  if [ ! -f "$f" ]; then
    (umask 077; printf '{"user": "%s", "password": "%s"}\n' "$who" "$(gen)" > "$f")
  fi
done

# password file: write user:plaintext to a root-only temp file, hash it in place (-U), install it
tmp=$(sudo mktemp)
python3 - <<'EOF' | sudo tee "$tmp" >/dev/null
import json, os
for f in ("mqtt.json", "mqtt_mac.json"):
    c = json.load(open(os.path.expanduser("~/.config/desklamp/" + f)))
    print(f"{c['user']}:{c['password']}")
EOF
sudo mosquitto_passwd -U "$tmp"
sudo install -o root -g mosquitto -m 0640 "$tmp" /etc/mosquitto/passwd
sudo rm -f "$tmp"

sudo tee /etc/mosquitto/desklamp.acl >/dev/null <<'EOF'
user lamp
topic readwrite desklamp/#

user mac
topic read desklamp/#
topic write desklamp/+/cmd/#
EOF
sudo chown root:mosquitto /etc/mosquitto/desklamp.acl && sudo chmod 0640 /etc/mosquitto/desklamp.acl

sudo tee /etc/mosquitto/conf.d/desklamp.conf >/dev/null <<'EOF'
# desk lamp broker (pi/iot/setup_broker.sh)
per_listener_settings false
allow_anonymous false
password_file /etc/mosquitto/passwd
acl_file /etc/mosquitto/desklamp.acl

listener 1883
protocol mqtt

listener 9001
protocol websockets
EOF

sudo systemctl enable mosquitto
sudo systemctl restart mosquitto
sleep 1
systemctl is-active mosquitto
echo "broker ready: 1883 (mqtt) + 9001 (websockets), accounts lamp and mac."
