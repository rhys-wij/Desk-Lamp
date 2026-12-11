#!/bin/bash
# Pi setup (Pi 5, Raspberry Pi OS). Run once on the Pi:
#   git clone <repo> ~/desklamp && bash ~/desklamp/pi/install.sh
# Packages, user groups, config.txt (PWM on GPIO12/13, I2C 1 + 3), MQTT broker, systemd service.
# Then on the Mac: bash mac/get_creds.sh
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
if [ "$REPO" != "$HOME/desklamp" ]; then
  echo "note: the service file expects the repo at ~/desklamp (it is at $REPO); edit pi/systemd/desklamp.service if that is intended"
fi

echo "== 1. packages"
sudo apt-get update -qq
sudo apt-get install -y python3-numpy python3-scipy python3-serial python3-smbus2 python3-lgpio python3-paho-mqtt

echo "== 2. groups"
sudo usermod -aG dialout,i2c,gpio "$USER"

echo "== 3. config.txt"
CFG=/boot/firmware/config.txt
reboot_needed=0
for line in "dtoverlay=pwm-2chan,pin=12,func=4,pin2=13,func2=4" "dtparam=i2c_arm=on" "dtoverlay=i2c3,pins_4_5"; do
  if ! grep -qxF "$line" "$CFG"; then
    echo "$line" | sudo tee -a "$CFG" >/dev/null
    echo "added: $line"
    reboot_needed=1
  fi
done

echo "== 4. MQTT broker"
bash "$REPO/pi/iot/setup_broker.sh"

echo "== 5. service"
mkdir -p "$REPO/sessions"
sudo install -m 644 "$REPO/pi/systemd/desklamp.service" /etc/systemd/system/desklamp.service
sudo systemctl daemon-reload
sudo systemctl enable desklamp.service

if [ "$reboot_needed" = 1 ]; then
  echo "config.txt changed: reboot now (sudo reboot); the service starts at boot"
else
  sudo systemctl restart desklamp.service
  echo "lamp service started: journalctl -u desklamp -f"
fi
