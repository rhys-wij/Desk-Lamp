"""Head follows hand.   cd ~/desklamp/pi

  python3 -m follow run [--secs 0] [--no-move]   ping -> track -> aim until stopped
  python3 -m follow replay <session>             run the tracker over a recorded session
"""
import argparse
import csv
import json
import os
import struct
import sys
import time

import numpy as np

from . import ROOT, LiveTracker, MotionTracker, aim, frame_signals, in_box, load_cal, load_cfg, mic_geometry

STATUS = os.path.join(ROOT, "sessions", "_follow.json")


def write_status(d):
    tmp = STATUS + ".tmp"
    with open(tmp, "w") as f:
        json.dump(d, f)
    os.replace(tmp, STATUS)


def make_tracker(cfg, pos, cal):
    if (cfg.get("box3d") or {}).get("enabled"):
        from . import BoxTracker
        return BoxTracker(cfg, pos, cal)
    if cfg.get("mode", "motion") != "motion":
        return LiveTracker(pos, cal)
    t = MotionTracker(pos, cal)
    t.desk_margin_cm = cfg.get("desk_margin_cm", 5.0)
    t.desk_range_cm = cfg.get("desk_range_cm")
    t.min_range_cm = cfg.get("min_range_cm", 24.0)
    t.rel_min_db = cfg.get("rel_min_db", -4.0)
    return t


def replay(session, tag="current"):
    cfg = load_cfg()
    rows = []
    slots, pos = mic_geometry()
    cal, src = load_cal(cfg, len(pos))
    if not cfg.get("phase_cal", True):
        cal, src = np.ones_like(cal), "none (phase_cal false)"
    tr = make_tracker(cfg, pos, cal)
    man = list(csv.DictReader(open(os.path.join(session, "manifest.csv"))))
    ref = {}
    rp = os.path.join(session, "derived", "hand_track.json")
    if os.path.exists(rp):
        ref = {p["ping"]: p for p in json.load(open(rp))["pings"]}
    print(f"cal from {src}")
    xs, xr, ts, dl, dr = [], [], [], [], []
    for k, row in enumerate(man, 1):
        raw = open(os.path.join(session, row["file"]), "rb").read()
        trig = struct.unpack("<4sHHIQIHIIHII", raw[:44])[8]
        t0 = time.perf_counter()
        o = tr.update(frame_signals(np.frombuffer(raw[44:], dtype="<u4"), trig, slots))
        ts.append(time.perf_counter() - t0)
        r = ref.get(k, {})
        line = f"{k:3d} {ts[-1]*1000:5.0f} ms  "
        if o.get("learning") or o.get("warming"):
            line += "learning" if o.get("learning") else "first ping"
        else:
            line += f"present {int(o['present'])} snr {o['snr_db']:5.1f} R {o['range_cm']:5.1f}"
            if "x_cm" in o:
                line += f"  live ({o['x_cm']:+6.1f},{o['y_cm']:+6.1f})"
            if "x_cm" in r:
                line += f"  offline ({r['x_cm']:+6.1f},{r['y_cm']:+6.1f})"
                if "x_cm" in o:
                    xs.append((o["x_cm"], o["y_cm"]))
                    xr.append((r["x_cm"], r["y_cm"]))
                    u = lambda d: np.array([d["x_cm"], d["y_cm"], d["z_cm"]]) / np.linalg.norm([d["x_cm"], d["y_cm"], d["z_cm"]])
                    dl.append(u(o)); dr.append(u(r))
        print(line)
        rows.append({"ping": k, "ms": round(ts[-1] * 1000), "present": int(bool(o.get("present"))), "snr_db": o.get("snr_db"),
                     "rel_db": o.get("rel_db"), "range_cm": o.get("range_cm"), "desk_cm": o.get("desk_cm"),
                     "x_cm": o.get("x_cm"), "y_cm": o.get("y_cm"), "z_cm": o.get("z_cm")})
    os.makedirs(os.path.join(session, "derived"), exist_ok=True)
    out = os.path.join(session, "derived", f"replay_{tag}.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print("per-ping replay saved to", out)
    if len(xs) > 3:
        a, b = np.array(xs), np.array(xr)
        print(f"pings with both: {len(a)}; r(x) {np.corrcoef(a[:,0], b[:,0])[0,1]:.2f}  r(y) {np.corrcoef(a[:,1], b[:,1])[0,1]:.2f}  "
              f"median |diff| {np.median(np.linalg.norm(a-b, axis=1)):.1f} cm")
        da, db_ = np.array(dl), np.array(dr)
        ang = np.degrees(np.arccos(np.clip((da * db_).sum(1), -1, 1)))
        print(f"direction (what the aim uses): median angle between live and offline {np.median(ang):.1f} deg, "
              f"within 10 deg on {np.mean(ang < 10) * 100:.0f}% of pings")
    print(f"processing per ping: median {np.median(ts)*1000:.0f} ms, max {max(ts)*1000:.0f} ms")




def read_angles(imus, mount_angle, n=3):
    out = {}
    for name, (m, mt) in imus.items():
        acc = []
        for _ in range(n):
            try:
                acc.append(m.read()[0])
            except OSError:
                pass
        if acc:
            out[name] = round(mount_angle([sum(v) / len(acc) for v in zip(*acc)], mt), 2)
    return out


def run(secs, move, note, cue=0.0):
    import micarray as al
    from arm import load_cfg as arm_load
    from head import Head
    from . import SpotSizer, array_pose, arr_to_flu, flu_to_arr, flu_to_world, world_to_flu
    cfg = load_cfg()
    lk, sp, lc = cfg.get("lock", {}), cfg.get("spot", {}), cfg.get("light", {})
    acfg = arm_load()
    slots, pos = mic_geometry()
    cal, cal_src = load_cal(cfg, len(pos))
    if not cfg.get("phase_cal", True):   # v6: the stored per-mic phases made directions worse against the camera
        cal, cal_src = np.ones_like(cal), "none (phase_cal false)"
    tr = make_tracker(cfg, pos, cal)
    sizer = SpotSizer(cfg)
    sess = al.new_session("follow")
    os.makedirs(os.path.join(sess, "frames"), exist_ok=True)
    man = open(os.path.join(sess, "manifest.csv"), "w", newline="")
    mw = csv.writer(man)
    mw.writerow(["frame", "file", "pi_time_ns"])
    tj = open(os.path.join(sess, "track.jsonl"), "w")
    json.dump({"type": "header", "config": cfg, "arm": acfg, "cal_from": cal_src, "move": move, "note": note}, tj)
    tj.write("\n")
    for f in ("mic_map.csv",):
        open(os.path.join(sess, f), "w").write(open(os.path.join(ROOT, "hardware", f)).read())

    imus, mount_angle = {}, None
    try:
        from imu import MPU, load_cfg as imu_cfg, mount_angle as _ma
        icfg, mount_angle = imu_cfg(), _ma
        for n in icfg["imus"]:
            if icfg["imus"][n].get("mount"):
                try:
                    imus[n] = (MPU(icfg, n), icfg["imus"][n]["mount"])
                except OSError:
                    pass
    except Exception:
        pass

    lamp = None
    if move and lc.get("enabled"):
        try:
            from lamp.driver import Lamp, install_safety
            install_safety()          # SIGTERM from the GUI -> light 0 and sys.exit, so the finally below runs
            lamp = Lamp("follow")
        except Exception as e:
            print("light not available:", e)
    if lamp is None:
        import signal
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    light_now = None

    def light(duty):
        nonlocal light_now
        if lamp is not None and duty != light_now:
            lamp.set_duty(duty, 0, source="follow")
            light_now = duty

    head = Head() if move else None
    hp = (cfg["home"]["pan"], cfg["home"]["tilt"])
    p = cfg["ping"]
    s = al.open_pico()
    ok, tries, bad = al.ensure_clean(s)
    status = {"state": "learning", "session": os.path.basename(sess), "started": time.time(), "move": move,
              "mics_clean": ok, "bad": bad}
    write_status(status)
    try:                                   # MQTT (pi/iot): best effort, the loop never waits on the network
        from iot import Link
        link = Link("follow")
    except Exception:
        link = None

    def mq(sub, payload, qos=0):
        if link is not None:
            link.publish(sub, payload, qos=qos)
    mq("event", {"type": "follow_start", "t": time.time(), "move": move, "session": os.path.basename(sess)}, qos=1)
    t_start, k, last_seen, homed, n_present, n_moves = time.time(), 0, 0.0, True, 0, 0
    world, ang_prev, pose, last_zoom_t, n_arm = None, None, None, 0.0, 0
    n_fk_fail = [0]

    def safe_pose(a, prev):
        """arm pose from the IMUs, or the last good one if the linkage model can't solve."""
        try:
            return array_pose(cfg, a, acfg)
        except ValueError:
            n_fk_fail[0] += 1
            return prev
    spot, cand, med_hist = None, [], []
    light(lc.get("duty_idle", 0))

    def drive(target, zoom=None):
        """move pan/tilt (and zoom) to target, inside the soft limits, with the deadbands. True if anything moved."""
        nonlocal n_moves, last_zoom_t
        moved = False
        if head is None:
            return False
        want = {}
        for ax, val in zip(("pan", "tilt"), target):
            if val is None:
                continue
            lo, hi = head.cfg["axes"][ax]["soft_limits"]
            val = min(max(val, lo), hi)
            cur = head.pos(ax)
            if cur is not None and abs(val - cur) >= cfg["deadband_deg"]:
                want[ax] = val
        if zoom is not None and sp.get("enabled") and time.time() - last_zoom_t > sp.get("zoom_min_interval_s", 2.0):
            lo, hi = head.cfg["axes"]["zoom"]["soft_limits"]
            z, cur = min(max(zoom, lo), hi), head.pos("zoom")
            if cur is not None and abs(z - cur) >= sp.get("zoom_deadband_mm", 2.0):
                want["zoom"] = z
                last_zoom_t = time.time()
        if want:
            head.goto_many(want)     # all axes at once
            n_moves += 1 if ("pan" in want or "tilt" in want) else 0
            moved = True
        return moved

    def aim_world():
        """pan/tilt for the stored world target with the arm where it is now"""
        tgt = flu_to_arr(cfg, world_to_flu(world, pose if lk.get("enabled", True) else None))
        if head is not None:
            a = aim(cfg, tgt, head.pos("pan"), head.cfg["axes"]["pan"]["soft_limits"], head.cfg["axes"]["tilt"]["soft_limits"])
        else:
            a = aim(cfg, tgt)
        return a, tgt

    next_cue = time.time() + 3 if cue else None
    try:
        while not secs or time.time() - t_start < secs:
            if next_cue and time.time() >= next_cue and lamp is not None:
                # cue for a test run: 2 slow flashes = move the hand somewhere new (the spotlight owns the light)
                for _ in range(2):
                    lamp.set_duty(80, 0, source="cue", ramp=False)
                    time.sleep(0.6)
                    lamp.set_duty(0, 0, source="cue", ramp=False)
                    time.sleep(0.6)
                if light_now is not None:
                    lamp.set_duty(light_now, 0, source="cue", ramp=False)
                next_cue = time.time() + cue
                tj.write(json.dumps({"event": "cue", "t": time.time_ns()}) + "\n")
                mq("event", {"type": "cue", "t": time.time()}, qos=1)
                tr.reset()
                cand.clear()
                med_hist.clear()
            # arm moved: keep the spot on the same world point
            ang = read_angles(imus, mount_angle) if imus else {}
            pose = safe_pose(ang, pose) if ang else None
            if lk.get("enabled", True) and ang_prev and ang and \
                    max(abs(ang[n] - ang_prev[n]) for n in ang if n in ang_prev) > lk.get("move_deg", 1.0):
                n_arm += 1
                still_since, ref = time.time(), ang
                status.update(state="arm moving: holding the spot" if world is not None else "arm moving", t=time.time())
                write_status(status)
                while time.time() - still_since < lk.get("still_s", 1.0):
                    time.sleep(0.1)
                    ang = read_angles(imus, mount_angle)
                    if any(abs(ang[n] - ref[n]) > 0.5 * lk.get("move_deg", 1.0) for n in ang if n in ref):
                        still_since, ref = time.time(), ang
                        pose = safe_pose(ang, pose)
                        if world is not None:
                            a, _ = aim_world()
                            drive((a["pan"] if a["pan_valid"] else None, a["tilt"]))
                pose = safe_pose(ang, pose)
                if world is not None:
                    a, _ = aim_world()
                    drive((a["pan"] if a["pan_valid"] else None, a["tilt"]))
                tr.reset()
                tj.write(json.dumps({"event": "arm_moved", "t": time.time_ns(), "imu": ang}) + "\n")
                mq("event", {"type": "arm_moved", "t": time.time(), "imu": ang}, qos=1)
            ang_prev = ang

            t_ping = time.time_ns()
            h, raw, w = al.capture(s, p["n_words"], p["trig_word"], p["cycles"])
            k += 1
            if cfg.get("save_raw", True):
                fn = f"frames/{k:06d}.bin"
                open(os.path.join(sess, fn), "wb").write(raw)
                mw.writerow([k, fn, t_ping])
            trig = struct.unpack("<4sHHIQIHIIHII", raw[:44])[8]
            o = tr.update(frame_signals(w, trig, slots))
            rec = {"ping": k, "pi_time_ns": t_ping, **o}
            if "desk_RFz" in o:  # box tracker: already on the desk
                rec["sound_RF"] = o["desk_RFz"][:2]
            elif "x_cm" in o:  # raw detection on the desk in the seat frame (R, F), for the Steer page map
                f_, l_, _ = arr_to_flu(cfg, [o["x_cm"], o["y_cm"], o["z_cm"]])
                rec["sound_RF"] = [round(float(-f_), 1), round(float(-l_), 1)]
            target, zoom = None, None
            wn = None
            if o.get("present") and "x_cm" in o and "desk_RFz" not in o and not in_box(cfg, [o["x_cm"], o["y_cm"], o["z_cm"]]):
                rec["outside_box"] = True      # bounding box: not a place anyone works
                o = dict(o, present=False)
            if o.get("present") and "x_cm" in o:
                wn = flu_to_world(arr_to_flu(cfg, [o["x_cm"], o["y_cm"], o["z_cm"]]), pose if lk.get("enabled", True) else None)
                med_hist = (med_hist + [wn])[-cfg.get("median_pings", 3):]   # v6: median of the last targets
                wn = np.median(np.array(med_hist), 0)
                # must be seen on confirm_pings consecutive pings within confirm_cm of each other before the head moves
                cand.append(wn)
                del cand[:-cfg.get("confirm_pings", 2)]
                confirmed = len(cand) >= cfg.get("confirm_pings", 2) and \
                    max(np.linalg.norm(c_ - cand[-1]) for c_ in cand) <= cfg.get("confirm_cm", 15.0)
                rec["confirmed"] = bool(confirmed)
                if not confirmed:
                    wn = None
            else:
                cand.clear()
            if wn is not None:
                n_present += 1
                world = wn if world is None else cfg["smooth"] * wn + (1 - cfg["smooth"]) * world
                a, tgt = aim_world()
                pf, pl, pu = cfg["pivot_from_array_cm"]
                fl = arr_to_flu(cfg, tgt)
                dist = float(np.linalg.norm(fl - np.array([pf, pl, pu])))
                spot = sizer.update(o, wn, dist)
                zoom = spot["zoom"]
                rec["aim"] = {kk: (round(v, 2) if isinstance(v, float) else v) for kk, v in a.items()}
                if "desk_RFz" in o:   # tilted pose: the model's desk_RF is in its flat frame; show the real desk point
                    rec["aim"]["desk_RF"] = o["desk_RFz"][:2]
                rec["hand_smooth_cm"] = [round(float(v), 1) for v in tgt]
                rec["world_cm"] = [round(float(v), 1) for v in world]
                rec["spot"] = spot
                last_seen, homed = time.time(), False
                target = (a["pan"] if a["pan_valid"] else None, a["tilt"])
                light(lc.get("duty_tracking", 60))
            elif not o.get("learning") and not o.get("warming") and not homed and time.time() - last_seen > cfg["lost_after_s"]:
                world, homed, target = None, True, hp
                sizer.reset()
                spot = None
                rec["homing"] = True
                mq("event", {"type": "homing", "t": time.time()}, qos=1)
                light(lc.get("duty_idle", 0))
            moved = drive(target, zoom) if target is not None else False
            if head is not None:
                rec["head"] = {ax: head.pos(ax) for ax in ("pan", "tilt", "zoom")}
            if ang:
                rec["imu"] = ang
            if pose is not None:
                rec["array_world_cm"] = [round(float(v), 1) for v in pose[0]]
            rec["light_duty"] = light_now
            if moved:
                time.sleep(cfg.get("settle_s", 1.2))  # let the arm stop wobbling: its echo change looks like movement
                tr.reset()  # the head's own motion must not count as movement
                cand.clear()
                med_hist.clear()
            disp = {kk: rec.pop(kk) for kk in ("profile", "image") if kk in rec}
            tj.write(json.dumps(rec) + "\n")
            tj.flush()
            mq("detection", {
                "t": round(t_ping / 1e9, 3), "ping": k,
                "state": "learning" if o.get("learning") else ("tracking" if o.get("present") else "waiting"),
                "present": bool(o.get("present")), "confirmed": bool(rec.get("confirmed", False)),
                "snr_db": o.get("snr_db"), "sound_RF": rec.get("sound_RF"),
                "desk_z": (o.get("desk_RFz") or [None] * 3)[2], "range_cm": o.get("range_cm"),
                "aim": {kk: rec["aim"].get(kk) for kk in ("pan", "tilt", "desk_RF")} if "aim" in rec else None,
                "zoom": (spot or {}).get("zoom") if "aim" in rec else None, "moved": bool(moved),
                "light_duty": light_now, "proc_ms": round((time.time_ns() - t_ping) / 1e6)})
            rec.update(disp)
            status.update(state="learning" if o.get("learning") else ("tracking" if o.get("present") else "waiting"),
                          mode=cfg.get("mode", "motion"), proc_ms=round((time.time_ns() - t_ping) / 1e6),
                          ping=k, last=rec, t=time.time(), n_present=n_present, n_moves=n_moves, n_arm=n_arm,
                          spot=spot, locked=world is not None, lock_on=bool(lk.get("enabled", True) and pose is not None))
            write_status(status)
    finally:
        dur = time.time() - t_start
        if lamp is not None:
            lamp.off(source="follow")
            lamp.close()
        man.close()
        tj.close()
        s.close()
        status.update(state="stopped", t=time.time())
        write_status(status)
        mq("event", {"type": "follow_stop", "t": time.time(), "pings": k, "present": n_present, "moves": n_moves}, qos=1)
        if link is not None:
            link.close()
        al.write_session_docs(
            sess, status=f"Complete ({k} pings, {dur:.0f} s).",
            what=("Spotlight-on-movement run: ping-to-ping motion energy per range bin -> nearest strong mover's range, "
                  "direction by delay-and-sum on that shell, " if cfg.get("mode", "motion") == "motion" else
                  "Head-follows-hand run: live hand tracking from the array (causal version of the offline tracker) ")
                 + ("aiming the pan/tilt head at it; target held in world coordinates from the arm IMUs (stays on the spot "
                    "when the arm is moved); zoom from the activity's spread; light on while tracking." if move else
                    "with the motors disabled (--no-move)."),
            setup=f"Full assembly, array fixed to the 2020 extrusion. Ping {p['n_words']} words, burst at {p['trig_word']}, "
                  f"{p['cycles']} cycles 40 kHz. Focus phases from {cal_src}. Settings: hardware/follow.json (copied in track.jsonl header). {note}",
            results=f"{n_present} pings with movement, {n_moves} head moves, {n_arm} arm movements. Mics clean at start: {ok} (tries {tries}).",
            caveats="Base yaw is not sensed (only the arm's vertical plane). Geometry values marked PLACEHOLDER in follow.json until measured.",
            files="frames/*.bin + manifest.csv (raw, same format as the logger), "
                  "track.jsonl (header + one line per ping: tracker output, aim, world target, spot size, head, IMU angles, light; arm_moved events), mic_map.csv.",
            use="Closed-loop demo evidence: target vs head angles over time, spot size vs activity, lock during arm moves.",
            index_summary=f"follow: {k} pings, {n_present} with movement, {n_moves} moves, {n_arm} arm moves{'' if move else ' (no-move)'}")
        print(f"session {sess}: {k} pings, {n_present} with movement, {n_moves} moves")


def main():
    ap = argparse.ArgumentParser(prog="follow")
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--secs", type=float, default=0)
    r.add_argument("--no-move", action="store_true")
    r.add_argument("--note", default="")
    r.add_argument("--cue", type=float, default=0.0, help="test runs: 2 slow flashes every CUE s = move the hand")
    r = sub.add_parser("replay")
    r.add_argument("session")
    r.add_argument("--tag", default="current", help="name for derived/replay_<tag>.csv (one per pipeline version)")
    a = ap.parse_args()
    if a.cmd == "replay":
        replay(a.session, a.tag)
    else:
        run(a.secs, not a.no_move, a.note, a.cue)


if __name__ == "__main__":
    main()
