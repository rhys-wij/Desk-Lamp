#!/bin/bash
# Copy the Mac's MQTT account from the Pi and write mac/config.local.js (not in git).
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
mkdir -p ~/.config/desklamp && chmod 700 ~/.config/desklamp
(umask 077; ssh lamp-pi.local 'cat ~/.config/desklamp/mqtt_mac.json' > ~/.config/desklamp/mqtt.json)
(umask 077; python3 - "$HERE" <<'PY'
import json, os, sys
c = json.load(open(os.path.expanduser("~/.config/desklamp/mqtt.json")))
cfg = json.load(open(os.path.join(sys.argv[1], "..", "hardware", "mqtt.json")))
out = {"user": c["user"], "password": c["password"], "host": cfg.get("lan_host", "lamp-pi.local"),
       "ws_port": cfg.get("ws_port", 9001), "device": cfg.get("device", "lamp1")}
open(os.path.join(sys.argv[1], "config.local.js"), "w").write("window.DESKLAMP_MQTT = " + json.dumps(out) + ";\n")
PY
)
echo "credentials in ~/.config/desklamp/mqtt.json and mac/config.local.js (user: mac)"
