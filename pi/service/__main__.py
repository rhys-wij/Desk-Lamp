"""Lamp service: all control over MQTT.   cd ~/desklamp/pi && python3 -m service

  desklamp/<dev>/cmd/mode   {"mode": "follow" | "watch" | "stop"}
  desklamp/<dev>/cmd/light  {"duty": 0-100} | {"off": true}
  desklamp/<dev>/cmd/aim    {"R": cm, "F": cm, "zoom": mm}
  desklamp/<dev>/cmd/flash  {"n": 3, "period": 0.25}
Replies on desklamp/<dev>/reply. State out: status, head, light (retained), pose, event.
"""
import json
import math
import os
import queue
import signal
import subprocess
import sys
import threading
import time

from imu import CFG as IMU_CFG, MPU, load_cfg as imu_cfg, mount_angle

PI_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
ROOT = os.path.dirname(PI_DIR)
FOLLOW_CFG = os.path.join(ROOT, "hardware", "follow.json")
FOLLOW_STATUS = os.path.join(ROOT, "sessions", "_follow.json")
FOLLOW_LOG = os.path.join(ROOT, "sessions", "follow_last.log")


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


def follow_cfg():
    try:
        with open(FOLLOW_CFG) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


# IMUs: arm pose for the pose topic
class IMUReader(threading.Thread):
    daemon = True

    def __init__(self):
        super().__init__()
        self.data = {}

    def run(self):
        while True:
            try:
                cfg, mt = imu_cfg(), os.path.getmtime(IMU_CFG)
                imus = {}
                for n in cfg["imus"]:
                    try:
                        imus[n] = MPU(cfg, n)
                    except OSError as e:
                        self.data[n] = {"error": str(e)}
                ema = {}
                while os.path.getmtime(IMU_CFG) == mt:
                    for n, m in imus.items():
                        try:
                            acc = m.read()[0]
                        except OSError as e:
                            self.data[n] = {"error": str(e)}
                            continue
                        e = [0.8 * a + 0.2 * b for a, b in zip(ema.get(n, acc), acc)]
                        ema[n] = e
                        mount = cfg["imus"][n].get("mount")
                        self.data[n] = {"angle": round(mount_angle(e, mount), 2) if mount else None}
                    time.sleep(0.05)
            except Exception as e:          # keep running whatever happens on the I2C bus
                log("imu:", repr(e))
                time.sleep(1)


imu_reader = IMUReader()


# motors: one head command at a time, through the head CLI
busy = threading.Lock()


def run_head(args):
    if follow_owns_motors():
        return {"ok": False, "out": "following sound (it owns the motors): send mode stop or watch first"}
    if not busy.acquire(blocking=False):
        return {"ok": False, "out": "busy: another head command is still running"}
    try:
        p = subprocess.run([sys.executable, "-m", "head", *args], cwd=PI_DIR, capture_output=True, text=True, timeout=180)
        return {"ok": p.returncode == 0, "out": (p.stdout + p.stderr).strip()}
    except subprocess.TimeoutExpired:
        return {"ok": False, "out": "head command timed out"}
    finally:
        busy.release()


# aim worker: always drives to the latest target
aim_mx = threading.Lock()
aim_q = {"target": None, "zoom": None, "seq": 0, "done": 0, "running": False}


def _aim_worker():
    while True:
        with aim_mx:
            if aim_q["seq"] == aim_q["done"]:
                aim_q["running"] = False
                return
            seq, (R, F), z = aim_q["seq"], aim_q["target"], aim_q["zoom"]
            aim_q["zoom"] = None
        args = ["aim", f"{R:.1f}", f"{F:.1f}"] + (["--zoom", f"{z:.2f}"] if z is not None else [])
        t_end = time.time() + 20
        while True:
            res = run_head(args)
            if res["ok"] or not res["out"].startswith("busy") or time.time() > t_end:
                break
            time.sleep(0.2)
        with aim_mx:
            aim_q["done"] = seq
            if not res["ok"] and res["out"].startswith("following"):
                aim_q["done"] = aim_q["seq"]      # drop queued targets: the tracker owns the motors
        if not res["ok"]:
            log("aim failed:", res["out"][-200:])


def aim(R, F, zoom=None):
    if not all(math.isfinite(v) for v in (R, F) + ((zoom,) if zoom is not None else ())):
        return {"ok": False, "out": "bad value"}
    if follow_owns_motors():
        return {"ok": False, "out": "following sound (it owns the motors): send mode stop or watch first"}
    box = follow_cfg().get("target_box_RF") or {"R": [-60, 60], "F": [-60, 60]}
    R = min(max(R, box["R"][0]), box["R"][1])      # the spot's centre stays on the taped mat
    F = min(max(F, box["F"][0]), box["F"][1])
    with aim_mx:
        aim_q["target"], aim_q["seq"] = (R, F), aim_q["seq"] + 1
        if zoom is not None:
            aim_q["zoom"] = zoom
        start = not aim_q["running"]
        aim_q["running"] = True
    if start:
        threading.Thread(target=_aim_worker, daemon=True).start()
    return {"ok": True, "out": [round(R, 1), round(F, 1)]}


# light: the lamp driver as-is
light, light_mx = None, threading.Lock()


def set_light(duty):
    """duty 0-100 (0 = off). The lock is only held while the light is on, so the tracker can take it."""
    global light
    from lamp.driver import Lamp
    if follow_owns_motors():
        return {"ok": False, "out": "following sound (it drives the light): send mode stop or watch first"}
    with light_mx:
        try:
            duty = min(100.0, max(0.0, float(duty)))
            if duty <= 0:
                if light:
                    light.off(source="service")
                    light.close()
                    light = None
            else:
                light = light or Lamp("service")
                light.set_duty(duty, 0.0, source="service")
            return {"ok": True, "out": round(light_duty(), 1)}
        except Exception as e:
            if light:
                try:
                    light.close()
                except Exception:
                    pass
                light = None
            return {"ok": False, "out": str(e)}


def light_duty():
    if follow_owns_motors():
        try:
            with open(FOLLOW_STATUS) as f:
                return float((json.load(f).get("last") or {}).get("light_duty") or 0)
        except (OSError, ValueError):
            return 0.0
    return float((light.state.get("duty_w") or 0)) if light else 0.0


def flash(n=3, duty=70, period=0.25):
    if follow_owns_motors():
        return {"ok": False, "out": "following sound (it drives the light)"}
    n, duty, period = int(min(max(n, 1), 10)), float(min(max(duty, 5), 100)), float(min(max(period, 0.05), 2.0))

    def blink():
        from lamp.driver import Lamp
        with light_mx:
            mine = light is None
            try:
                lp = light or Lamp("flash")
            except Exception as e:
                log("flash:", e)
                return
            before = lp.duty["warm"]
            try:
                for _ in range(n):
                    lp.set_duty(duty, 0, source="flash", ramp=False)
                    time.sleep(period)
                    lp.set_duty(0, 0, source="flash", ramp=False)
                    time.sleep(period)
                if before > 0:
                    lp.set_duty(before, 0, source="flash", ramp=False)
            finally:
                if mine:
                    lp.close()
    threading.Thread(target=blink, daemon=True).start()
    return {"ok": True, "out": f"flashing {n}x"}


# sound tracker (python3 -m follow run) as a child process
follow_proc, follow_moves, follow_started = None, True, 0.0


def following():
    return follow_proc is not None and follow_proc.poll() is None


def follow_owns_motors():
    return following() and follow_moves


def pico_users():
    """processes holding the Pico's serial port (two readers on one port corrupt both)"""
    out = []
    for pid in os.listdir("/proc") if os.path.isdir("/proc") else []:
        if not pid.isdigit():
            continue
        try:
            for fd in os.listdir(f"/proc/{pid}/fd"):
                if os.readlink(f"/proc/{pid}/fd/{fd}").startswith("/dev/ttyACM"):
                    with open(f"/proc/{pid}/cmdline", "rb") as f:
                        out.append(f.read().replace(b"\0", b" ").decode(errors="replace").strip()[:60])
                    break
        except OSError:
            continue
    return out


def start_follow(move):
    global follow_proc, follow_moves, follow_started, light
    if following():
        if move == follow_moves:
            return {"ok": False, "out": "already running"}
        stop_follow()                                   # follow <-> watch: restart in the other mode
    if move:
        with aim_mx:
            aim_q["done"] = aim_q["seq"]                # drop queued aims: the tracker is taking the motors
        t_end = time.time() + 15
        while aim_q["running"] and time.time() < t_end:
            time.sleep(0.1)
    if not busy.acquire(blocking=False):
        return {"ok": False, "out": "a head command is still running"}
    try:
        users = pico_users()
        if users:
            return {"ok": False, "out": "the Pico is in use by another program (" + ", ".join(users) + ")"}
        if move:
            with light_mx:                              # the tracker drives the light itself: hand over the lamp lock
                if light is not None:
                    light.off(source="service")
                    light.close()
                    light = None
        args = [sys.executable, "-m", "follow", "run", "--note", "started by the lamp service (MQTT)"]
        if not move:
            args.append("--no-move")
        follow_moves, follow_started = bool(move), time.time()
        os.makedirs(os.path.dirname(FOLLOW_LOG), exist_ok=True)
        follow_proc = subprocess.Popen(args, cwd=PI_DIR, stdout=open(FOLLOW_LOG, "w"), stderr=subprocess.STDOUT,
                                       start_new_session=True)
        log("follow started", "move" if move else "watch only", "pid", follow_proc.pid)
        return {"ok": True, "out": "started"}
    finally:
        busy.release()


def stop_follow():
    if not following():
        return {"ok": True, "out": "not running"}
    follow_proc.send_signal(signal.SIGTERM)
    try:
        follow_proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        follow_proc.kill()
    log("follow stopped")
    return {"ok": True, "out": "stopped"}


# MQTT
mq = None
jobs = queue.Queue()
last = {}


def on_cmd(sub, p):          # paho thread: never block here
    p["_rx"] = time.time()
    jobs.put((sub, p))


def run_cmd(sub, p):
    if sub == "mode":
        m = p.get("mode", p.get("value"))
        if m in ("follow", "watch"):
            return start_follow(m == "follow")
        if m in ("stop", "idle"):
            return stop_follow()
        return {"ok": False, "out": "mode must be follow, watch or stop"}
    if sub == "light":
        if p.get("off") or p.get("value") in ("off", 0):
            return set_light(0)
        d = p.get("duty", p.get("value"))
        return set_light(d) if d is not None else {"ok": False, "out": "need duty"}
    if sub == "aim":
        try:
            z = p.get("zoom")
            return aim(float(p["R"]), float(p["F"]), None if z is None else float(z))
        except (KeyError, TypeError, ValueError):
            return {"ok": False, "out": "aim needs numeric R and F (cm)"}
    if sub == "flash":
        return flash(p.get("n", 3), p.get("duty", 70), p.get("period", 0.25))
    return {"ok": False, "out": f"unknown command {sub!r} (mode, light, aim, flash)"}


def cmd_worker():
    while True:
        sub, p = jobs.get()
        try:
            r = run_cmd(sub, p)
        except Exception as e:
            r = {"ok": False, "out": repr(e)}
        mq.publish("reply", {"cmd": sub, "id": p.get("id"), "ok": bool(r.get("ok")), "out": r.get("out"),
                             "t_sent": p.get("t_sent"), "t_rx": round(p["_rx"], 3), "t_done": round(time.time(), 3)}, qos=1)
        log("cmd", sub, "ok" if r.get("ok") else "refused", str(r.get("out"))[:120])
        publish_state(force=True)


def mode():
    if following():
        return "follow" if follow_moves else "watch"
    return "busy" if busy.locked() or aim_q["running"] else "idle"


def tape_marks(fc):
    """the taped mat's corners (A-B-D-C, seat frame cm) for the map: follow.json tape_RF"""
    t = fc.get("tape_RF")
    return [t[k] for k in "ABDC"] if isinstance(t, dict) else t


def publish_state(force=False):
    from head import load_state
    now = time.time()
    try:
        hs = load_state()["axes"]
        head = {ax: round(hs[ax]["pos"], 2) for ax in ("pan", "tilt", "zoom") if hs.get(ax) and hs[ax].get("pos") is not None}
    except Exception:
        head = {}
    if "pan" in head and "tilt" in head and (head["pan"], head["tilt"]) != last.get("pt"):
        try:                       # where the spot lands on the desk (measured table in the tilted pose, else the model)
            from head.aim import load_follow, pantilt_to_desk
            d = pantilt_to_desk(load_follow(), head["pan"], head["tilt"])
            last["desk_RF"] = None if d is None else [round(float(d[0]), 1), round(float(d[1]), 1)]
        except Exception:
            last["desk_RF"] = None
        last["pt"] = (head["pan"], head["tilt"])
    if head:
        head["desk_RF"] = last.get("desk_RF")
    duty = round(light_duty(), 1)
    fc = follow_cfg()
    status = {"online": True, "mode": mode(), "box_RF": fc.get("target_box_RF"), "tape_RF": tape_marks(fc)}
    for key, val in (("head", head), ("light", {"duty": duty, "on": duty > 0}), ("status", status)):
        if force or val != last.get(key) or now - last.get(key + "_t", 0) > 30:
            mq.publish(key, dict(val, t=round(now, 3)), qos=1, retain=True)
            last[key], last[key + "_t"] = val, now
    if now - last.get("pose_t", 0) >= 1.0:
        pose = {n: v["angle"] for n, v in imu_reader.data.items() if v.get("angle") is not None}
        if pose:
            mq.publish("pose", dict(pose, t=round(now, 3)))
        last["pose_t"] = now


def state_loop():
    was_following = False
    while True:
        try:
            if was_following and not following():          # the tracker ended by itself (e.g. Pico unplugged)
                rc = follow_proc.returncode
                if rc not in (0, -signal.SIGTERM, 143):
                    mq.publish("event", {"event": "follow_exit", "code": rc, "log": "sessions/follow_last.log",
                                         "t": round(time.time(), 3)}, qos=1)
                    log("follow exited with code", rc)
            was_following = following()
            publish_state()
        except Exception as e:
            log("state:", repr(e))
        time.sleep(0.25)


def shutdown(*_):
    log("stopping")
    try:
        stop_follow()
        set_light(0)
    finally:
        if mq:
            mq.close()
        sys.exit(0)                        # atexit: the lamp driver zeroes every channel


def main():
    global mq
    from iot import Link
    from lamp.driver import install_safety
    install_safety()                       # light to 0 if this process exits or is killed
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    mq = Link("service", lwt_topic="status", on_cmd=on_cmd, on_connected=lambda: publish_state(force=True))
    if mq.c is None:
        sys.exit(f"MQTT not available: {getattr(mq, 'err', 'disabled in hardware/mqtt.json')}")
    imu_reader.start()
    threading.Thread(target=cmd_worker, daemon=True).start()
    threading.Thread(target=state_loop, daemon=True).start()
    log("lamp service on", mq.base, "(commands: mode, light, aim, flash)")
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()
