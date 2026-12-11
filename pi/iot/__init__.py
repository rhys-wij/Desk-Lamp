"""MQTT link for the lamp. Broker and device id: hardware/mqtt.json; credentials: ~/.config/desklamp/mqtt.json.
Best effort: if the broker is down, publish() does nothing.
"""
import json
import os
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "mqtt.json")
CRED = os.path.expanduser(os.environ.get("DESKLAMP_MQTT_CRED", "~/.config/desklamp/mqtt.json"))


def load_cfg():
    try:
        with open(CFG) as f:
            c = json.load(f)
    except (OSError, ValueError):
        c = {}
    c.setdefault("host", "localhost")
    c.setdefault("port", 1883)
    c.setdefault("device", "lamp1")
    c.setdefault("enabled", True)
    return c


def base(cfg=None):
    return f"desklamp/{(cfg or load_cfg())['device']}"


class Link:
    """One MQTT client. on_cmd(subtopic, payload) is called for messages under <base>/cmd/#."""

    def __init__(self, name, lwt_topic=None, on_cmd=None, on_connected=None, host=None):
        self.cfg, self.c, self.name, self.connected = load_cfg(), None, name, False
        self.base = base(self.cfg)
        self.on_cmd, self.on_connected = on_cmd, on_connected
        if not self.cfg["enabled"]:
            return
        try:
            import paho.mqtt.client as mqtt
            with open(CRED) as f:
                cred = json.load(f)
        except (ImportError, OSError, ValueError) as e:
            self.err = repr(e)
            return
        cid = f"{self.base.replace('/', '-')}-{name}-{os.getpid()}"
        try:
            c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=cid)
        except AttributeError:                      # paho 1.x
            c = mqtt.Client(client_id=cid)
        c.username_pw_set(cred["user"], cred["password"])
        self.status_topic = f"{self.base}/{lwt_topic}" if lwt_topic else None
        if self.status_topic:
            c.will_set(self.status_topic, json.dumps({"online": False}), qos=1, retain=True)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        c.reconnect_delay_set(1, 30)
        c.connect_async(host or self.cfg["host"], int(self.cfg["port"]), keepalive=30)
        c.loop_start()
        self.c = c

    def _on_connect(self, c, userdata, flags, rc, *props):
        self.connected = True
        if self.status_topic:
            c.publish(self.status_topic, json.dumps({"online": True, "t": time.time()}), qos=1, retain=True)
        if self.on_cmd:
            c.subscribe(f"{self.base}/cmd/#", qos=1)
        if self.on_connected:
            threading.Thread(target=self.on_connected, daemon=True).start()

    def _on_disconnect(self, *a):
        self.connected = False

    def _on_message(self, c, userdata, msg):
        sub = msg.topic[len(self.base) + 5:] if msg.topic.startswith(self.base + "/cmd/") else None
        if sub is None or not self.on_cmd:
            return
        try:
            p = json.loads(msg.payload.decode() or "{}")
        except ValueError:
            p = {"raw": msg.payload.decode(errors="replace")}
        if not isinstance(p, dict):
            p = {"value": p}
        try:
            self.on_cmd(sub, p)
        except Exception as e:                       # a bad command must never kill the client
            self.publish("reply", {"cmd": sub, "ok": False, "out": repr(e), "t": time.time()}, qos=1)

    def publish(self, sub, payload, qos=0, retain=False):
        if self.c is None:
            return False
        try:
            r = self.c.publish(f"{self.base}/{sub}", json.dumps(payload, separators=(",", ":"), default=float),
                               qos=qos, retain=retain)
            return r.rc == 0
        except Exception:
            return False

    def close(self):
        if self.c is None:
            return
        if self.status_topic:
            try:
                self.c.publish(self.status_topic, json.dumps({"online": False, "t": time.time()}), qos=1, retain=True).wait_for_publish(2)
            except Exception:
                pass
        self.c.disconnect()
        self.c.loop_stop()
        self.c = None
