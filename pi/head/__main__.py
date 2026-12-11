"""head CLI.  Run from ~/desklamp/pi.  Positions are saved in sessions/head_state.json.

  python3 -m head status
  python3 -m head plug tilt
  python3 -m head zero tilt [0]
  python3 -m head calibrate tilt 3.5
  python3 -m head jog tilt 5 [--force] [--open]
  python3 -m head goto tilt 45 [--open]
  python3 -m head gotoall --pan 10 --tilt -30 [--zoom 50]
  python3 -m head flip tilt
  python3 -m head setlimits pan -120 60
  python3 -m head limit tilt min|max
  python3 -m head measured zoom 38.5
  python3 -m head fbcal [--around 35]
  python3 -m head fbfit sessions/fbcal_X.csv
  python3 -m head fbcheck [--n 8]
  python3 -m head fbsync | fbdown | fbstatus
  python3 -m head aim 10 5 [--zoom 50]
"""
import argparse
import json
import os
import sys
import time

from . import CFG, Head, load_cfg, load_state, per_unit, save_json, STATE


def main():
    p = argparse.ArgumentParser(prog="head")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    for name in ("plug", "flip"):
        sub.add_parser(name).add_argument("axis", choices=("pan", "tilt", "zoom"))
    s = sub.add_parser("zero")
    s.add_argument("axis", choices=("pan", "tilt", "zoom"))
    s.add_argument("value", type=float, nargs="?", default=0.0)
    for name in ("jog", "goto"):
        s = sub.add_parser(name)
        s.add_argument("axis", choices=("pan", "tilt", "zoom"))
        s.add_argument("value", type=float)
        s.add_argument("--rate", type=float)
        s.add_argument("--open", action="store_true", help="open loop (no IMU correction)")
        if name == "jog":
            s.add_argument("--force", action="store_true")
    s = sub.add_parser("calibrate")
    s.add_argument("axis", choices=("pan", "tilt", "zoom"))
    s.add_argument("value", type=float)
    s = sub.add_parser("measured")
    s.add_argument("axis", choices=("pan", "tilt", "zoom"))
    s.add_argument("value", type=float)
    s = sub.add_parser("setlimits")
    s.add_argument("axis", choices=("pan", "tilt", "zoom"))
    s.add_argument("lo", type=float)
    s.add_argument("hi", type=float)
    s = sub.add_parser("limit")
    s.add_argument("axis", choices=("pan", "tilt", "zoom"))
    s.add_argument("end", choices=("min", "max"))
    s.add_argument("--margin", type=float, default=2.0)
    s = sub.add_parser("aim")
    s.add_argument("R", type=float)
    s.add_argument("F", type=float)
    s.add_argument("--zoom", type=float)
    s.add_argument("--deadband", type=float, default=0.3, help="skip an axis that would move less than this (deg/mm)")
    s = sub.add_parser("gotoall")
    s.add_argument("--pan", type=float)
    s.add_argument("--tilt", type=float)
    s.add_argument("--zoom", type=float)
    s.add_argument("--open", action="store_true")
    s = sub.add_parser("fbcal")
    s.add_argument("--around", type=float, help="only move pan within +-this many deg of where it is now (wires)")
    s.add_argument("--tilt-rate", type=float, default=300)
    sub.add_parser("fbfit").add_argument("csv")
    sub.add_parser("fbsync")
    sub.add_parser("fbdown")
    sub.add_parser("fbstatus")
    s = sub.add_parser("fbcheck")
    s.add_argument("--n", type=int, default=8)
    s.add_argument("--span", type=float, default=40.0, help="targets within +-span deg of where each axis is now")
    s.add_argument("--rate", type=float)
    a = p.parse_args()
    cfg, st = load_cfg(), load_state()

    if a.cmd == "status":
        for ax, c in cfg["axes"].items():
            s = st["axes"].get(ax)
            pos = "UNKNOWN" if s is None else f"{s['pos']:8.2f} {c['unit']}  ({s['note']}, {s['time']})"
            print(f"{ax:5s} {pos}\n      board {c['board']}  {per_unit(cfg, ax):.2f} half-steps/{c['unit']}  sign {c['sign']:+d}"
                  f"{'' if c.get('sign_checked') else ' (unchecked)'}  soft {c['soft_limits']}  CAD {c['cad_limits']}")
        print("plugged:", st.get("plugged", {}))
        return
    if a.cmd == "plug":
        st.setdefault("plugged", {})[cfg["axes"][a.axis]["board"]] = a.axis
        save_json(st, STATE)
        print(f"{cfg['axes'][a.axis]['board']} now drives {a.axis}")
        return
    if a.cmd == "flip":
        c = cfg["axes"][a.axis]
        c["sign"], c["sign_checked"] = -c["sign"], True
        s = st["axes"].get(a.axis)
        if s is not None:  # moves since the last zero went the other way: mirror position AND limits about the zero reference
            r = s["ref"]
            s["pos"], s["note"] = round(2 * r - s["pos"], 3), "mirrored by flip"
            for k in ("soft_limits", "cad_limits"):
                c[k] = sorted(round(2 * r - x, 2) for x in c[k])
            save_json(st, STATE)
        save_json(cfg, CFG)
        print(f"{a.axis} sign now {c['sign']:+d}; position corrected to {s['pos'] if s else 'unknown'}")
        from .feedback import invalidate
        msg = invalidate(a.axis, f"head flip {a.axis}")
        if msg:
            print(msg)
        return
    if a.cmd == "measured":
        c, s = cfg["axes"][a.axis], st["axes"].get(a.axis)
        if s is None:
            sys.exit("position unknown: zero it first")
        believed, actual = s["pos"] - s["ref"], a.value - s["ref"]
        if abs(believed) < 0.5:
            sys.exit(f"only {believed:.2f} {c['unit']} moved since the zero; jog further before measuring")
        f = actual / believed
        hs_old = c.get("motor_half_steps_per_rev", cfg["motor_half_steps_per_rev"])
        c["motor_half_steps_per_rev"] = round(hs_old / abs(f), 2)
        if f < 0:
            c["sign"] = -c["sign"]
        c["sign_checked"] = True
        c["_calibrated"] = (f"{time.strftime('%Y-%m-%d %H:%M')}: believed {believed:+.2f}, measured {actual:+.2f} {c['unit']} since zero "
                            f"-> motor {c['motor_half_steps_per_rev']} half-steps/rev (standard 4075.8), sign {c['sign']:+d}")
        save_json(cfg, CFG)
        s["pos"], s["ref"], s["note"] = a.value, a.value, "measured (new zero reference)"
        save_json(st, STATE)
        print(c["_calibrated"])
        from .feedback import invalidate
        msg = invalidate(a.axis, f"head measured {a.axis}")
        if msg:
            print(msg)
        print(f"now {per_unit(cfg, a.axis):.2f} half-steps/{c['unit']}; {a.axis} = {a.value}. "
              f"Jog again and run `measured` again to refine.")
        return
    if a.cmd == "calibrate":
        c, s = cfg["axes"][a.axis], st["axes"].get(a.axis)
        if s is None:
            st["axes"][a.axis] = {"pos": a.value, "ref": a.value, "time": time.strftime("%Y-%m-%dT%H:%M:%S"),
                                  "note": "calibrated (was unknown)"}
            save_json(st, STATE)
            print(f"{a.axis} = {a.value} (was unknown; limits unchanged {c['soft_limits']})")
            return
        delta = a.value - s["pos"]
        for k in ("soft_limits", "cad_limits"):
            c[k] = [round(x + delta, 2) for x in c[k]]
        c["_recalibrated"] = f"{time.strftime('%Y-%m-%d %H:%M')}: {s['pos']:+.2f} -> {a.value:+.2f} (limits shifted {delta:+.2f})"
        save_json(cfg, CFG)
        # the camera-fitted aiming model (hardware/follow.json point_model) is in these readings: shift it too
        fpath = os.path.join(os.path.dirname(CFG), "follow.json")
        key = {"pan": "pan0_deg", "tilt": "straight_down_deg"}.get(a.axis)
        if key and os.path.exists(fpath):
            fc = json.load(open(fpath))
            pm = fc.get("point_model")
            if pm and key in pm:
                pm[key] = round(pm[key] + delta, 2)
                pm.setdefault("_relabels", []).append(f"{time.strftime('%Y-%m-%d %H:%M')} {a.axis} {delta:+.2f}")
                save_json(fc, fpath)
                print(f"follow.json point_model {key} shifted {delta:+.2f} -> {pm[key]}")
        from .feedback import shift_labels
        msg = shift_labels(a.axis, delta)
        if msg:
            print(msg)
        s["pos"], s["ref"], s["time"], s["note"] = a.value, round(s["ref"] + delta, 3), time.strftime("%Y-%m-%dT%H:%M:%S"), "calibrated"
        save_json(st, STATE)
        print(f"{a.axis} = {a.value} (shifted {delta:+.2f}); soft {c['soft_limits']}  CAD {c['cad_limits']}")
        return
    if a.cmd == "fbfit":
        from .feedback import refit
        print("\n".join(refit(a.csv)))
        return
    if a.cmd == "fbstatus":
        from .feedback import FB_CFG, Feedback, load_fb, tilt_from
        fc = load_fb()
        print(f"{FB_CFG}: enabled {fc['enabled']}, imu {fc['imu']!r}  {fc.get('_calibrated', 'NOT CALIBRATED')}")
        for ax in ("pan", "tilt"):
            print(f"  {ax}: {json.dumps(fc[ax])}")
        if fc["tilt"].get("s") is not None:
            try:
                fb = Feedback(fc)
                pan = (st["axes"].get("pan") or {}).get("pos")
                t = fb.tilt_now(pan)
                cur = (st["axes"].get("tilt") or {}).get("pos")
                print(f"  tilt: IMU says {t:+.2f}, steps say {cur}")
            except Exception as e:
                print(f"  IMU not readable: {e}")
        return
    if a.cmd == "setlimits":
        c = cfg["axes"][a.axis]
        lo, hi = sorted((a.lo, a.hi))
        c["soft_limits"] = [round(lo, 2), round(hi, 2)]
        clo, chi = c["cad_limits"]
        c["cad_limits"] = [min(clo, lo), max(chi, hi)]
        c["_limits_typed"] = time.strftime("%Y-%m-%d %H:%M") + f": typed in the GUI [{lo}, {hi}]"
        save_json(cfg, CFG)
        print(f"{a.axis} soft limits now {c['soft_limits']}")
        return
    if a.cmd == "limit":
        c, s = cfg["axes"][a.axis], st["axes"].get(a.axis)
        if s is None:
            sys.exit("position unknown")
        i = 0 if a.end == "min" else 1
        c["soft_limits"][i] = round(s["pos"] + (a.margin if i == 0 else -a.margin), 2)
        c["soft_limits"].sort()
        lo, hi = c["cad_limits"]  # a stop found past the CAD range widens it, so plain jogs can reach it
        c["cad_limits"] = [min(lo, s["pos"]), max(hi, s["pos"])]
        save_json(cfg, CFG)
        print(f"{a.axis} soft limits now {c['soft_limits']}")
        return

    h = Head()
    if a.cmd == "zero":
        old = h.pos(a.axis)
        h.set_pos(a.axis, a.value, "zeroed by hand", ref=a.value)
        from .feedback import invalidate, shift_labels
        # tilt model is absolute; the pan lean terms follow the label change
        if a.axis == "pan":
            msg = shift_labels("pan", a.value - old) if old is not None else invalidate("pan", "head zero pan (was unknown)")
            if msg:
                print(msg)
        print(f"{a.axis} = {a.value}")
    elif a.cmd == "jog":
        print(f"{a.axis}: {h.pos(a.axis)} -> {h.move(a.axis, a.value, a.rate, ignore_limits=True, force=a.force, note='jog', closed=False if a.open else None):.2f}")
    elif a.cmd == "goto":
        print(f"{a.axis}: -> {h.goto(a.axis, a.value, a.rate, closed=False if a.open else None):.2f}")
    elif a.cmd == "gotoall":
        got = h.goto_many({"pan": a.pan, "tilt": a.tilt, "zoom": a.zoom}, closed=False if a.open else None)
        print(json.dumps({k: (round(v, 2) if v is not None else None) for k, v in got.items()}))
    elif a.cmd == "aim":
        from .aim import desk_to_pantilt, load_follow, pantilt_to_desk
        fc = load_follow()
        lim = {ax: h.cfg["axes"][ax]["soft_limits"] for ax in ("pan", "tilt", "zoom")}
        for ax in ("pan", "tilt"):
            if h.pos(ax) is None:
                sys.exit(f"{ax} position unknown: home it first")
        r = desk_to_pantilt(fc, a.R, a.F, 0.0, pan_now=h.pos("pan"), pan_lim=lim["pan"], tilt_lim=lim["tilt"])
        want = {"pan": min(max(r["pan"], lim["pan"][0]), lim["pan"][1]),
                "tilt": min(max(r["tilt"], lim["tilt"][0]), lim["tilt"][1])}
        if not r["pan_matters"]:
            want["pan"] = h.pos("pan")  # (nearly) straight down: pan only spins the beam, don't move it
        if a.zoom is not None:
            want["zoom"] = min(max(a.zoom, lim["zoom"][0]), lim["zoom"][1])
        h.goto_many({ax: v for ax, v in want.items() if h.pos(ax) is not None and abs(v - h.pos(ax)) >= a.deadband})
        got = pantilt_to_desk(fc, h.pos("pan"), h.pos("tilt"))
        print(json.dumps({"target": [a.R, a.F], "pan": round(h.pos("pan"), 2), "tilt": round(h.pos("tilt"), 2),
                          "zoom": h.pos("zoom"), "spot_RF": [round(x, 1) for x in got] if got else None,
                          "clamped": r["over_limit_deg"] > 0.05}))
    elif a.cmd == "fbcal":
        from .feedback import calibrate
        log = os.path.join(os.path.dirname(STATE), f"fbcal_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        _, lines = calibrate(h, around=a.around, tilt_rate=a.tilt_rate, log_path=log)
        print("\n".join(lines))
    elif a.cmd == "fbcheck":
        from .feedback import check
        os.makedirs(os.path.join(os.path.dirname(STATE)), exist_ok=True)
        path = os.path.join(os.path.dirname(STATE), f"fbcheck_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        rows = check(h, n=a.n, rate=a.rate, log_path=path, span=a.span)
        for ax in ("pan", "tilt"):
            d = sorted(abs(r["diff"]) for r in rows if r["axis"] == ax)
            if d:
                print(f"{ax}: |steps - imu| median {d[len(d) // 2]:.2f}, max {d[-1]:.2f} deg over {len(d)} moves")
        print("->", path)
    elif a.cmd == "fbdown":
        from .feedback import record_down
        print("\n".join(record_down(h)))
    elif a.cmd == "fbsync":
        from .feedback import Feedback, load_fb
        fc = load_fb()
        if not fc["tilt"].get("enabled"):
            sys.exit("tilt feedback not calibrated: python3 -m head fbcal")
        from .feedback import PoseChanged
        try:
            t = Feedback(fc).tilt_now(h.pos("pan"))
        except PoseChanged as e:
            sys.exit(f"not synced: {e}")
        old = h.pos("tilt")
        h.set_pos("tilt", t, "fbsync (IMU)")
        print(f"tilt: {old} -> {t:+.2f} (from the IMU)")


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as e:
        sys.exit(f"refused: {e}")
