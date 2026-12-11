"""MQTT logger: subscribes to desklamp/# and stores every message in SQLite.

    .venv/bin/python mac/store.py [--db mac/data/iot.db] [--host lamp-pi.local]
"""
import argparse
import json
import os
import queue
import sqlite3
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SCHEMA = """
CREATE TABLE IF NOT EXISTS messages(t_rx REAL, topic TEXT, payload TEXT);
CREATE TABLE IF NOT EXISTS detection(t REAL, ping INT, state TEXT, present INT, confirmed INT, snr_db REAL,
    R REAL, F REAL, pan REAL, tilt REAL, zoom REAL, moved INT, light_duty REAL, proc_ms REAL, z REAL, range_cm REAL);
CREATE TABLE IF NOT EXISTS head(t REAL, pan REAL, tilt REAL, zoom REAL);
CREATE TABLE IF NOT EXISTS light(t REAL, duty REAL);
CREATE TABLE IF NOT EXISTS pose(t REAL, lower REAL, upper REAL, head REAL);
CREATE TABLE IF NOT EXISTS status(t REAL, mode TEXT, online INT);
CREATE TABLE IF NOT EXISTS event(t REAL, type TEXT, json TEXT);
CREATE TABLE IF NOT EXISTS reply(t_rx REAL, cmd TEXT, ok INT, out TEXT, t_sent REAL, t_done REAL);
CREATE INDEX IF NOT EXISTS i_msg ON messages(t_rx);
CREATE INDEX IF NOT EXISTS i_det ON detection(t);
CREATE INDEX IF NOT EXISTS i_pose ON pose(t);
"""


def rows(sub, p, t_rx):
    """typed row(s) for one message: [(table, values)]"""
    t = p.get("t", t_rx)
    if sub == "detection":
        a = p.get("aim") or {}
        rf = p.get("sound_RF") or [None, None]
        return [("detection", (t, p.get("ping"), p.get("state"), int(bool(p.get("present"))), int(bool(p.get("confirmed"))),
                               p.get("snr_db"), rf[0], rf[1], a.get("pan"), a.get("tilt"), p.get("zoom"),
                               int(bool(p.get("moved"))), p.get("light_duty"), p.get("proc_ms"), p.get("desk_z"), p.get("range_cm")))]
    if sub == "head":
        return [("head", (t, p.get("pan"), p.get("tilt"), p.get("zoom")))]
    if sub == "light":
        return [("light", (t, p.get("duty")))]
    if sub == "pose":
        return [("pose", (t, p.get("lower"), p.get("upper"), p.get("head")))]
    if sub == "status":
        return [("status", (t, p.get("mode"), int(bool(p.get("online")))))]
    if sub == "event":
        return [("event", (t, p.get("type"), json.dumps(p)))]
    if sub == "reply":
        return [("reply", (t_rx, p.get("cmd"), int(bool(p.get("ok"))), str(p.get("out")), p.get("t_sent"), p.get("t_done")))]
    return []


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--db", default=os.path.join(HERE, "data", "iot.db"))
    ap.add_argument("--host", default="lamp-pi.local")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--cred", default=os.path.expanduser("~/.config/desklamp/mqtt.json"))
    a = ap.parse_args()
    import paho.mqtt.client as mqtt
    cred = json.load(open(a.cred))
    os.makedirs(os.path.dirname(a.db), exist_ok=True)
    db = sqlite3.connect(a.db)
    db.execute("PRAGMA journal_mode=WAL")
    db.executescript(SCHEMA)
    cols = [r[1] for r in db.execute("PRAGMA table_info(detection)")]
    for col in ("z", "range_cm"):             # databases from older versions
        if col not in cols:
            db.execute(f"ALTER TABLE detection ADD COLUMN {col} REAL")
    q = queue.Queue()

    def on_connect(c, u, f, rc, *props):
        print(time.strftime("%H:%M:%S"), "connected", rc, flush=True)
        c.subscribe("desklamp/#", qos=1)

    def on_message(c, u, m):
        q.put((time.time(), m.topic, m.payload.decode(errors="replace"), m.retain))

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"desklamp-mac-store-{os.getpid()}")
    c.username_pw_set(cred["user"], cred["password"])
    c.on_connect, c.on_message = on_connect, on_message
    c.on_disconnect = lambda *x: print(time.strftime("%H:%M:%S"), "disconnected (reconnecting)", flush=True)
    c.reconnect_delay_set(1, 30)
    c.connect_async(a.host, a.port, keepalive=30)
    c.loop_start()
    n, last = 0, time.time()
    try:
        while True:
            try:
                t_rx, topic, payload, retained = q.get(timeout=1)
            except queue.Empty:
                t_rx = None
            if t_rx is not None and not retained:      # retained = an old value replayed on (re)connect: skip
                db.execute("INSERT INTO messages VALUES (?,?,?)", (t_rx, topic, payload))
                parts = topic.split("/")
                try:
                    p = json.loads(payload)
                except ValueError:
                    p = {}
                if isinstance(p, dict) and len(parts) >= 3:
                    for table, vals in rows("/".join(parts[2:]), p, t_rx):
                        db.execute(f"INSERT INTO {table} VALUES ({','.join('?' * len(vals))})", vals)
                n += 1
            if time.time() - last >= 1:
                db.commit()
                last = time.time()
                if n and n % 600 < 5:
                    print(time.strftime("%H:%M:%S"), n, "messages stored", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        db.commit()
        db.close()
        c.loop_stop()
        print("stored", n, "messages in", a.db)


if __name__ == "__main__":
    sys.exit(main())
