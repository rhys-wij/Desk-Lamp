"""Closed-loop pan/tilt from the IMU on the head (the "beam" IMU).

pan: gyro rotation about gravity during each move. tilt: absolute, from the gravity vector about the hinge.
Calibrated with `python3 -m head fbcal`; falls back to open loop if a check fails.
"""
import json
import math
import os
import threading
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
FB_CFG = os.path.join(ROOT, "hardware", "head_feedback.json")

DEFAULT = {
    "_note": "Closed-loop pan/tilt from the IMU on the moving head (pi/head/feedback.py). Fill with `python3 -m head fbcal`.",
    "enabled": True,
    "imu": "beam",
    "ref_imu": "head",
    "bias_secs": 0.15,
    "tail_secs": 0.12,
    "settle_secs": 0.15,
    "read_secs": 0.25,
    "pose_tol_deg": 2.0,          # + the extrusion sag fbcal measured over all head poses (ref_spread_deg)
    "arm_move_deg": 3.0,          # extrusion change during one pan move that counts as "the arm moved"
    "pan": {"enabled": False, "gain": None, "tol_deg": 0.6, "tol_frac": 0.04, "max_corrections": 4,
            "max_rel_err": 0.5, "relabel_base_deg": 5.0, "relabel_frac": 0.35},
    "tilt": {"enabled": False, "hinge": None, "centre": [0.0, 0.0], "s": None, "c": None, "a": 0.0, "b": 0.0,
             "phase_ref": 0.0, "pan_span": None, "ref_g": None, "tol_deg": 0.6, "max_corrections": 4,
             "max_jump_deg": 15.0, "relabel_base_deg": 5.0, "relabel_frac": 0.35, "rms_deg": None},
}


class IMUFault(RuntimeError):
    """the IMU isn't giving believable data: stop using it"""


class PoseChanged(RuntimeError):
    """the arm (extrusion) isn't where it was at fbcal / moved during the move: skip this correction"""


class SkipReading(PoseChanged):
    """this one reading is unusable (gappy samples): keep the step count for this move, try again next move"""


def load_fb():
    cfg = json.loads(json.dumps(DEFAULT))
    if os.path.exists(FB_CFG):
        with open(FB_CFG) as f:
            user = json.load(f)
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict):
                cfg[k].update(v)
            else:
                cfg[k] = v
    return cfg


def save_fb(cfg):
    tmp = FB_CFG + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    os.replace(tmp, FB_CFG)


def _unit(v):
    m = math.sqrt(sum(x * x for x in v)) or 1.0
    return [x / m for x in v]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _rot(k, ang, v):
    """Rodrigues: v rotated by ang (rad) about unit axis k"""
    c, s_ = math.cos(ang), math.sin(ang)
    kxv = [k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]]
    kv = _dot(k, v)
    return [v[i] * c + kxv[i] * s_ + k[i] * kv * (1 - c) for i in range(3)]


def _angle(a, b):
    """angle (deg) between two vectors"""
    return math.degrees(math.acos(max(-1.0, min(1.0, _dot(_unit(a), _unit(b))))))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def _basis(hinge):
    from imu import _hinge_basis
    return _hinge_basis(hinge)


def tilt_phase(acc, t):
    """angle (deg) of the accel vector about the hinge, measured about the fitted circle centre"""
    _, u, v = _basis(t["hinge"])
    cx, cy = t.get("centre") or (0.0, 0.0)
    return math.degrees(math.atan2(_dot(acc, v) - cy, _dot(acc, u) - cx))


def tilt_from(acc, pan_deg, t):
    """absolute tilt (deg) from the beam IMU's accel vector, the current pan and the fbcal tilt model"""
    ph = wrap(tilt_phase(acc, t) - t["phase_ref"])
    p = pan_deg or 0.0
    if t.get("pan_span"):  # never extrapolate the lean terms past the pans fbcal saw
        p = min(max(p, t["pan_span"][0]), t["pan_span"][1])
    p = math.radians(p * (t.get("pan_scale") or 1.0))   # physical pan angle (label / pan gain)
    return t["s"] * ph + t["c"] + t["a"] * math.cos(p) + t["b"] * math.sin(p)


def check_window(samples, what, min_n=3):
    """raise IMUFault unless the (t, acc, gyr) samples look like a live, sane MPU at ~1 g"""
    if len(samples) < min_n:
        raise IMUFault(f"{what}: only {len(samples)} good IMU samples")
    g = sum(math.sqrt(sum(x * x for x in a)) for _, a, _ in samples) / len(samples)
    if not 0.85 < g < 1.15:
        raise IMUFault(f"{what}: |a| = {g:.2f} g (expect ~1): IMU reset or not calibrated?")
    if len(samples) >= 5 and len({tuple(a) + tuple(w) for _, a, w in samples}) == 1:
        raise IMUFault(f"{what}: IMU data frozen (identical samples)")


class Sampler(threading.Thread):
    """reads the IMU at ~rate_hz into a list while running (only during a move)"""
    daemon = True

    def __init__(self, mpu, hz):
        super().__init__()
        self.mpu, self.dt, self.samples, self.stop_ev, self.errors = mpu, 1.0 / hz, [], threading.Event(), 0
        self.t_start = self.t_stop = None

    def run(self):
        self.t_start = nxt = time.perf_counter()
        while not self.stop_ev.is_set():
            try:
                acc, gyr, _ = self.mpu.read()
                self.samples.append((time.perf_counter(), acc, gyr))
            except OSError:
                self.errors += 1
            nxt += self.dt
            s = nxt - time.perf_counter()
            if s > 0:
                time.sleep(s)
            else:
                nxt = time.perf_counter()

    def stop(self):
        self.t_stop = time.perf_counter()
        self.stop_ev.set()
        self.join(1.0)
        return self.samples


class Feedback:
    def __init__(self, cfg=None):
        from imu import MPU, load_cfg as imu_cfg
        self.cfg = cfg or load_fb()
        self.icfg = imu_cfg()
        if self.cfg["imu"] not in self.icfg["imus"]:
            raise RuntimeError(f"IMU {self.cfg['imu']!r} not in hardware/imu.json")
        self.mpu = MPU(self.icfg, self.cfg["imu"])
        self.hz = self.icfg.get("rate_hz", 100)
        self.ref = None
        r = self.cfg.get("ref_imu")
        if r and r in self.icfg["imus"]:
            try:
                self.ref = MPU(self.icfg, r)
            except OSError as e:
                print(f"head: reference IMU {r!r} not answering ({e}): arm-pose checks off, tilt feedback off", flush=True)
        self.relabelled = {"pan": 0.0, "tilt": 0.0}   # this process's total corrections ...
        self.travel = {"pan": 0.0, "tilt": 0.0}       # ... must stay a small fraction of the distance driven
        self.pending = 0.0                            # pan shortfalls too small to correct one by one, summed
        self.skipped = 0                              # unusable readings in a row (5 -> pan loop off)
        self._s = None

    def budget_ok(self, axis, correction):
        """count a correction about to be applied; False if this run's corrections are too big a share of the
        distance driven (runaway guard). Travel is counted by the move loops on every move."""
        c = self.cfg[axis]
        self.relabelled[axis] += abs(correction)
        return self.relabelled[axis] <= c["relabel_base_deg"] + c["relabel_frac"] * self.travel[axis]

    def disable(self, axis, why):
        """turn one axis's closed loop off for the rest of this process (not saved)"""
        if self.cfg[axis].get("enabled"):
            self.cfg[axis]["enabled"] = False
            print(f"head: {axis} closed loop OFF for this run: {why}", flush=True)

    # at rest
    @staticmethod
    def _still(mpu, secs, hz, what):
        """mean accel and gyro over secs at rest; IMUFault (never a hang) if the IMU doesn't answer sanely"""
        smp, errors, t_end = [], 0, time.perf_counter() + secs
        deadline = t_end + 0.5
        while time.perf_counter() < deadline and (time.perf_counter() < t_end or len(smp) < 3):
            try:
                a, g, _ = mpu.read()
                smp.append((time.perf_counter(), a, g))
            except OSError:
                errors += 1
            time.sleep(1.0 / hz)
        check_window(smp, f"{what} ({errors} read errors)")
        n = len(smp)
        return [sum(s[1][i] for s in smp) / n for i in range(3)], [sum(s[2][i] for s in smp) / n for i in range(3)]

    def still(self, secs):
        return self._still(self.mpu, secs, self.hz, self.cfg["imu"])

    def ref_g(self, secs=0.1):
        """accel vector of the reference (extrusion) IMU, or None if there isn't one"""
        if self.ref is None:
            return None
        return self._still(self.ref, secs, self.hz, self.cfg["ref_imu"])[0]

    def pose_ok(self):
        """raise PoseChanged if the extrusion has tilted since fbcal (the tilt model is for that arm pose)"""
        cal = self.cfg["tilt"].get("ref_g")
        if cal is None:
            return
        if self.ref is None:
            raise PoseChanged("reference IMU missing, can't check the arm pose")
        d = _angle(self.ref_g(), cal)
        if d > self.cfg["pose_tol_deg"] + (self.cfg["tilt"].get("ref_spread_deg") or 0.0):
            raise PoseChanged(f"the arm has moved {d:.1f} deg since fbcal: re-run `python3 -m head fbcal`")

    def tilt_now(self, pan_deg):
        self.pose_ok()
        acc, _ = self.still(self.cfg["read_secs"])
        return tilt_from(acc, pan_deg, self.cfg["tilt"])

    # around a move
    def begin(self):
        """call at rest just before a move: bias + gravity direction (+ arm pose), then start sampling"""
        acc, bias = self.still(self.cfg["bias_secs"])
        self._g, self._bias = _unit(acc), bias
        self._ref0 = self.ref_g(0.05) if self.ref is not None else None
        self._s = Sampler(self.mpu, self.hz)
        self._s.start()

    def abort(self):
        try:
            if self._s is not None:
                self._s.stop()
        except Exception:
            pass

    def end_rotation(self, hinge=None):
        """after the move: rotation (deg) about gravity during it, before gain."""
        time.sleep(self.cfg["tail_secs"])
        s = self._s
        smp = s.stop()
        check_window(smp, "during the move")
        dt = 1.0 / self.hz
        gaps = [b[0] - a[0] for a, b in zip(smp, smp[1:])]
        if smp[0][0] - s.t_start > 0.1 or s.t_stop - smp[-1][0] > 0.1 or max(gaps) > 0.25:
            raise SkipReading(f"IMU samples don't cover the move (largest gap {max(gaps) * 1000:.0f} ms)")
        if s.errors > 2:
            raise SkipReading(f"{s.errors} IMU read errors during the move")
        if self._ref0 is not None:
            d = _angle(self.ref_g(0.05), self._ref0)
            if d > self.cfg["arm_move_deg"]:   # the springy arm flexes ~1 deg as the head swings: that's not a move
                raise PoseChanged(f"the arm moved {d:.1f} deg during the pan move")
        tot, prev = 0.0, None
        h = _unit(hinge) if hinge else None
        g0 = list(self._g)
        if h is not None:   # drop gravity's hinge component
            hk = _dot(g0, h)
            g0 = _unit([x - hk * y for x, y in zip(g0, h)])
        a, theta, t_prev = list(g0), 0.0, None
        for t, _, g in smp:
            wv = [x - b for x, b in zip(g, self._bias)]
            if h is not None:
                if t_prev is not None:
                    theta += math.radians(_dot(wv, h)) * (t - t_prev)
                t_prev = t
                a = _rot(h, -theta, g0)
            w = _dot(wv, a)
            if prev is not None:
                tot += 0.5 * (w + prev[1]) * (t - prev[0])
            prev = (t, w)
        return tot


_fb, _fb_err = None, None


def get_feedback():
    """the shared Feedback, or None (and a one-time warning) if disabled / not calibrated / IMU missing"""
    global _fb, _fb_err
    if _fb is not None or _fb_err is not None:
        return _fb
    try:
        cfg = load_fb()
        if not cfg.get("enabled"):
            _fb_err = "disabled"
        elif not (cfg["pan"]["enabled"] or cfg["tilt"]["enabled"]):
            _fb_err = "not calibrated (python3 -m head fbcal)"
        else:
            _fb = Feedback(cfg)
    except Exception as e:  # missing IMU, I2C error, bad config: run open loop
        _fb_err = str(e)
    if _fb_err and _fb_err != "disabled":
        print(f"head: closed loop off, open-loop moves ({_fb_err})", flush=True)
    return _fb


# calibration and checks

def shift_labels(axis, delta):
    """`head calibrate` (or `zero`) re-labelled an axis by delta: keep the tilt model in the same labels"""
    if not os.path.exists(FB_CFG):
        return None
    cfg = load_fb()
    t = cfg["tilt"]
    if t.get("s") is None:
        return None
    if axis == "tilt":
        t["c"] = round(t["c"] + delta, 3)
    elif axis == "pan":  # a cos(q - d) + b sin(q - d) in the new labels (q = label * pan_scale)
        d = math.radians(delta * (t.get("pan_scale") or 1.0))
        a, b = t["a"], t["b"]
        t["a"], t["b"] = round(a * math.cos(d) - b * math.sin(d), 4), round(a * math.sin(d) + b * math.cos(d), 4)
        if t.get("pan_span"):
            t["pan_span"] = [round(x + delta, 2) for x in t["pan_span"]]
    else:
        return None
    save_fb(cfg)
    return f"head_feedback.json tilt model kept in step with the {axis} relabel ({delta:+.2f})"


def record_down(head):
    """the beam is pointing straight down (set by hand): store the absolute tilt anchor and label tilt to match.
    Takes ~1.5 s, nothing moves. Re-run fbcal (or fbfit) afterwards so the tilt model uses it."""
    from .aim import load_follow
    cfg = load_fb()
    fb = Feedback(cfg)
    beam, _ = fb.still(1.0)
    ext = fb.ref_g(0.5)
    sd = load_follow()["point_model"]["straight_down_deg"]
    cfg["down_ref"] = {"beam_acc_g": [round(x, 5) for x in beam], "extrusion_acc_g": [round(x, 5) for x in ext] if ext else None,
                       "pan_label": head.pos("pan"), "label": sd, "date": time.strftime("%Y-%m-%d %H:%M"),
                       "note": "beam pointing straight down (set by hand): absolute tilt anchor = point_model straight_down_deg"}
    save_fb(cfg)
    old = head.pos("tilt")
    head.set_pos("tilt", sd, "fbdown: beam straight down")
    return [f"straight-down reference saved (beam |a| {math.sqrt(sum(x * x for x in beam)):.3f} g, pan label {head.pos('pan')})",
            f"tilt label {old} -> {sd:+.2f} (point_model straight_down_deg)",
            "now re-run `python3 -m head fbcal --around 35` (or `fbfit` on the last samples) so the tilt model uses it"]


def invalidate(axis, why):
    """the axis's frame or scale changed (flip / measured): switch its stored closed loop off until fbcal"""
    if axis not in ("pan", "tilt") or not os.path.exists(FB_CFG):
        return None
    cfg = load_fb()
    hit = [ax for ax in ("pan", "tilt") if cfg[ax].get("enabled") and (ax == axis or axis == "pan")]
    # the tilt model also uses pan (lean terms), so a pan change invalidates both
    for ax in hit:
        cfg[ax]["enabled"] = False
    if not hit:
        return None
    cfg["_invalidated"] = f"{time.strftime('%Y-%m-%d %H:%M')}: {why}"
    save_fb(cfg)
    return f"closed loop for {', '.join(hit)} switched OFF ({why}): run `python3 -m head fbcal`"


def _circle_fit(x, y):
    """algebraic least-squares circle x^2+y^2+Dx+Ey+F=0 -> centre (cx, cy), radius"""
    import numpy as np
    x, y = np.asarray(x), np.asarray(y)
    A = np.column_stack([x, y, np.ones_like(x)])
    (D, E, F), *_ = np.linalg.lstsq(A, -(x * x + y * y), rcond=None)
    cx, cy = -D / 2, -E / 2
    return float(cx), float(cy), float(np.sqrt(max(cx * cx + cy * cy - F, 0.0)))


def _rotation_during(fb, head, axis, d, rate, note="fbcal"):
    p = head.pos(axis)
    fb.begin()
    try:
        now = head._move_open(axis, d, rate, note=note)
    except BaseException:
        fb.abort()
        raise
    return now - p, fb.end_rotation()


TUNING = {"pan": ("tol_deg", "tol_frac", "max_corrections", "max_rel_err", "relabel_base_deg", "relabel_frac"),
          "tilt": ("tol_deg", "max_corrections", "max_jump_deg", "relabel_base_deg", "relabel_frac")}


def apply_tuning(cfg):
    """a (re)calibration also brings the tuning values up to the current defaults"""
    for ax, keys in TUNING.items():
        for k in keys:
            cfg[ax][k] = DEFAULT[ax][k]
    for k in ("pose_tol_deg", "arm_move_deg"):
        cfg[k] = DEFAULT[k]
    for k in ("max_total_relabel_deg",):
        for ax in ("pan", "tilt"):
            cfg[ax].pop(k, None)


def fit_pan(cfg, raw):
    """pan gyro gain from (steps_deg, gyro_deg) moves."""
    pc, out = cfg["pan"], []
    good = [(d, r) for d, r in raw if r is not None and abs(d) > 2 and abs(r) > 0.3 * abs(d)]
    if len(good) < 3:
        pc["enabled"] = False
        return [f"pan: the IMU barely turns with pan {raw}: is it on the moving head? pan feedback OFF"]
    ratios = [float(d) / float(r) for d, r in good]
    sign = 1 if sum(1 for x in ratios if x > 0) > len(ratios) / 2 else -1
    mags = sorted(abs(x) for x in ratios if x * sign > 0)
    low = mags[:max(1, (len(mags) + 1) // 2)]          # the moves that lost least ...
    g = sign * low[len(low) // 2]                       # ... their median (one overshoot/backlash reading can't decide it)
    lost = [round(float(100 * (1 - abs(r * g / d))), 1) for d, r in good]   # % of each move lost to skipped steps
    ok = bool(len(mags) >= len(ratios) - 1 and 0.85 < abs(g) < 1.15)
    pc.update(gain=round(g, 4), enabled=ok, lost_pct_at_cal=lost)
    out.append(f"pan: gain {g:+.4f} (from the {len(low)} least-skipping of {len(good)} moves; steps lost per move at cal: {lost} %)"
               f" -> {'ON' if ok else 'OFF (gain not near +-1: check the IMU mount)'}")
    return out


def fit_tilt(cfg, rows, refs, ref1):
    """tilt model from (pan_label, tilt_label, acc) rows: hinge axis, circle centre, reference."""
    import numpy as np
    tc, out = cfg["tilt"], []
    if len(rows) < 5:
        tc["enabled"] = False
        return ["tilt: too few samples, tilt feedback OFF"]
    A = np.array([r[2] for r in rows])
    _, sv, vt = np.linalg.svd(A - A.mean(axis=0))
    hinge = [float(x) for x in vt[-1] / np.linalg.norm(vt[-1])]
    _, u, v = _basis(hinge)
    cx, cy, radius = _circle_fit([_dot(a, u) for a in A], [_dot(a, v) for a in A])
    flat = float(sv[-1] / np.sqrt(len(A)))           # spread off the plane: big if pan moved the plane (lean)
    if radius < 0.3:
        tc["enabled"] = False
        return [f"tilt: gravity hardly moves in the IMU over the tilt sweep (circle radius {radius:.3f} g): "
                f"IMU not on the tilt stage? tilt feedback OFF"]
    tmp = {"hinge": hinge, "centre": [cx, cy]}
    ref = tilt_phase(rows[0][2], tmp)
    ph = np.array([wrap(tilt_phase(r[2], tmp) - ref) for r in rows])
    lab = np.array([r[1] for r in rows])
    s = 1.0 if np.polyfit(lab, ph, 1)[0] > 0 else -1.0   # direction only: + phase with + tilt label or not
    # pan-axis lean from gravity's component along the hinge
    gain = cfg["pan"].get("gain") if cfg["pan"].get("enabled") else None
    pan_scale = 1.0 / gain if gain else 1.0
    q = np.radians(np.array([r[0] for r in rows]) * pan_scale)
    mm = np.array([_dot(_unit(r[2]), hinge) for r in rows])
    a_l = b_l = 0.0
    lean = "no lean terms (pan spread too small)"
    if len(set(round(r[0], 1) for r in rows)) >= 3 and np.ptp(np.degrees(q)) >= 40:
        Ml = np.column_stack([np.ones_like(q), np.cos(q), np.sin(q)])
        if np.linalg.cond(Ml) < 1e3:
            (k0, al, be), *_ = np.linalg.lstsq(Ml, mm, rcond=None)
            a_l, b_l = float(np.degrees(s * be)), float(np.degrees(-s * al))
            lean = f"pan axis lean {math.degrees(math.hypot(al, be)):.1f} deg (from the IMU)"
    down = cfg.get("down_ref") or {}
    try:
        from .aim import load_follow
        sd = load_follow()["point_model"]["straight_down_deg"]
    except Exception:
        sd = None
    lean_at = lambda qq: a_l * math.cos(qq) + b_l * math.sin(qq)
    if down.get("label") is not None:   # label the reference was taken at
        sd = down["label"]
    if down.get("beam_acc_g") and sd is not None:
        q_down = math.radians(down["pan_label"] * pan_scale) if down.get("pan_label") is not None else None
        c = sd - s * wrap(tilt_phase(down["beam_acc_g"], tmp) - ref) - (lean_at(q_down) if q_down is not None else 0.0)
        how = f"absolute from the straight-down reference ({down.get('date', '?')}) = {sd:+.2f}"
        if q_down is None and (a_l or b_l):
            how += f" (reference has no pan angle: up to {math.hypot(a_l, b_l):.1f} deg lean error at the anchor)"
    else:
        c = float(np.median(lab - s * ph - (a_l * np.cos(q) + b_l * np.sin(q))))
        how = "offset from the step labels (no straight-down reference: less reliable if steps were lost)"
    model = s * ph + c + a_l * np.cos(q) + b_l * np.sin(q)
    dev = model - lab                                  # how far the labels were from the IMU: lost steps
    ok = bool(abs(math.hypot(cx, cy)) < 0.2 and 0.85 < radius < 1.15 and flat < 0.08)
    tc.update(hinge=[round(x, 5) for x in hinge], centre=[round(cx, 5), round(cy, 5)], phase_ref=round(ref, 3),
              s=float(s), c=round(float(c), 3), a=round(a_l, 4), b=round(b_l, 4), pan_scale=round(pan_scale, 5),
              radius_g=round(radius, 4), off_plane_g=round(flat, 4),
              pan_span=[round(min(r[0] for r in rows), 2), round(max(r[0] for r in rows), 2)],
              label_dev_deg=[round(float(x), 2) for x in dev],
              ref_g=[round(x, 5) for x in ref1] if ref1 is not None else None,
              ref_spread_deg=round(max(_angle(r, ref1) for r in refs), 2) if ref1 is not None and refs and refs[0] is not None else None,
              rms_deg=None, enabled=ok)
    out.append(f"tilt: hinge {tc['hinge']}, circle radius {radius:.3f} g (centre offset {math.hypot(cx, cy):.3f} g, "
               f"off-plane {flat:.3f} g), direction {s:+.0f}, {lean}, {how} -> {'ON' if ok else 'OFF (circle fit poor)'}")
    out.append(f"  step labels vs IMU over the sweep: {tc['label_dev_deg']} deg (non-zero = steps lost during cal)")
    if tc.get("ref_spread_deg") is not None:
        out.append(f"  extrusion sag over the head poses: up to {tc['ref_spread_deg']:.2f} deg (allowed for in the arm-pose check)")
    return out


def refit(csv_path):
    """re-run the fits on a saved fbcal sample file (no motor moves); saves head_feedback.json"""
    import csv
    cfg = load_fb()
    rows, refs, raw = [], [], []
    with open(csv_path) as f:
        for r in csv.reader(f):
            if not r or r[0] == "pan_label":
                continue
            if r[0].startswith("pan_cal_moves"):
                raw = [tuple(float(x) for x in m.split("/")) for m in r[1:]]
                continue
            rows.append((float(r[0]), float(r[1]), [float(x) for x in r[2:5]]))
            refs.append([float(x) for x in r[5:8]] if r[5] else None)
    ref1 = refs[-1] if refs and refs[-1] else None
    apply_tuning(cfg)
    out = fit_pan(cfg, raw) + fit_tilt(cfg, rows, refs, ref1)
    dev = sorted(abs(x) for x in cfg["tilt"].get("label_dev_deg") or [0])
    if cfg["tilt"].get("enabled") and dev[len(dev) // 2] > cfg["tilt"]["tol_deg"]:
        out.append(f"  tilt labels were ~{dev[len(dev) // 2]:.1f} deg off the IMU at cal time: run `python3 -m head fbsync` "
                   f"before relying on tilt (the loop won't take a jump bigger than {cfg['tilt']['max_jump_deg']:g} deg itself)")
    cfg.pop("_invalidated", None)
    cfg["_calibrated"] = f"{time.strftime('%Y-%m-%d %H:%M')} refit from {os.path.basename(csv_path)}"
    save_fb(cfg)
    return out


def calibrate(head, pan_span=20.0, pan_rate=150, tilt_points=7, tilt_margin=6.0, settle=0.4, around=None, tilt_rate=300,
              log_path=None):
    """around: only use pan within +-around deg of where it is now (wires!); default = the whole soft range"""
    """drive pan/tilt through known moves and fit the beam IMU models; returns (cfg, report lines)"""
    import numpy as np
    for ax in ("pan", "tilt"):
        if head.pos(ax) is None:
            raise RuntimeError(f"{ax} position unknown: home it first")
    cfg = load_fb()
    fb = Feedback(cfg)
    out = []
    p0, t0 = head.pos("pan"), head.pos("tilt")
    from .envelope import clamp
    plo, phi = clamp("pan", *head.cfg["axes"]["pan"]["soft_limits"])      # automatic motion: approved envelope only
    tlo, thi = clamp("tilt", *head.cfg["axes"]["tilt"]["soft_limits"])
    if not (plo <= p0 <= phi and tlo - 3 <= t0 <= thi + 3):
        raise RuntimeError(f"head at pan {p0:+.1f} tilt {t0:+.1f} is outside the approved envelope "
                           f"pan [{plo:+.1f}, {phi:+.1f}] tilt [{tlo:+.1f}, {thi:+.1f}]: go Home first")
    out.append(f"envelope: pan [{plo:+.1f}, {phi:+.1f}], tilt [{tlo:+.1f}, {thi:+.1f}]")
    if around:
        plo, phi = max(plo, p0 - around), min(phi, p0 + around)
        out.append(f"pan limited to [{plo:+.1f}, {phi:+.1f}] (+-{around:g} around {p0:+.1f})")
    ref0 = fb.ref_g(0.3)

    # quick "is anything moving at all" check, before the long routine: motors unpowered -> stop here
    span = max(3.0, min(pan_span, (phi - plo) / 2 - 3))
    pmid = min(max(p0, plo + span + 2), phi - span - 2)
    tc0 = min(max(t0, tlo + 1), thi - 1)
    done, rot = _rotation_during(fb, head, "pan", pmid - p0 if abs(pmid - p0) > 3 else -5.0, pan_rate)
    measured = [(done, rot)]                     # every pan move's (steps, gyro): the label is fixed from these below
    if abs(done) > 2 and abs(rot) < 0.2 * abs(done):
        # nothing turned: put the label back (the head never moved) and stop
        head.set_pos("pan", head.pos("pan") - done, "fbcal: pan did not move (motor power?), label restored")
        raise RuntimeError(f"pan was sent {done:+.1f} deg but the IMU saw {rot:+.2f}: motors not turning "
                           f"(bench supply? motor plugs?) or the IMU isn't on the moving head. Nothing calibrated.")

    # pan: out and back, slow (so few skips), gain = steps / gyro
    try:
        measured.append(_rotation_during(fb, head, "pan", pmid - head.pos("pan"), pan_rate))
    except SkipReading:
        pass
    gains, raw = [], []
    for d in (span, -span, -span, span, span / 2, -span / 2):
        try:
            done, rot = _rotation_during(fb, head, "pan", d, pan_rate)
        except SkipReading as e:
            out.append(f"  (one pan cal move dropped: {e})")
            continue
        raw.append((done, rot))
        if abs(rot) > 0.2 * abs(done) > 0:
            gains.append(done / rot)
    apply_tuning(cfg)
    out += fit_pan(cfg, raw)
    g = cfg["pan"].get("gain")
    g = g if g and 0.85 < abs(g) < 1.15 else None
    if g:  # the steps lost so far (cable drag) would leave the pan label off: put the IMU's view into the label
        lost = sum(dn - g * rt for dn, rt in measured + raw)
        if abs(lost) > 0.3:
            head.set_pos("pan", head.pos("pan") - lost, f"fbcal: {lost:+.2f} deg of lost pan steps put back")
            out.append(f"pan label corrected by {-lost:+.2f} deg for steps lost during the gain moves")

    def pan_to(target):
        """pan move during fbcal; with a gain, re-label from the gyro after it (lost steps don't pile up)"""
        p = head.pos("pan")
        if not g:
            head._move_open("pan", target - p, pan_rate, note="fbcal")
            return
        try:
            dn, rt = _rotation_during(fb, head, "pan", target - p, pan_rate)
        except SkipReading:
            return
        if abs(dn - g * rt) > 0.3:
            head.set_pos("pan", p + g * rt, f"fbcal: lost {dn - g * rt:+.2f} deg, label from the gyro")

    # tilt: sweeps at three pans, each point approached upwards
    lo, hi = max(tlo + tilt_margin, -60.0), min(thi - tilt_margin, 80.0)
    tilts = [lo + (hi - lo) * i / (tilt_points - 1) for i in range(tilt_points)]
    pans = [round((plo + phi) / 2, 2), round(plo + 3, 2), round(phi - 3, 2)]   # middle first (hinge fit), then both ends
    pans = [pans[0]] + [p for p in pans[1:] if abs(p - pans[0]) > 10]
    rows, refs = [], []
    for pn in pans:
        pan_to(pn)
        head._move_open("tilt", lo - 3 - head.pos("tilt") if lo - 3 > tlo else lo - head.pos("tilt"), tilt_rate, note="fbcal")
        for tv in tilts:
            head._move_open("tilt", tv - head.pos("tilt"), tilt_rate, note="fbcal")
            time.sleep(settle)
            acc, _ = fb.still(0.4)
            rows.append((head.pos("pan"), head.pos("tilt"), acc))
            refs.append(fb.ref_g(0.1))
    pan_to(min(max(p0, plo), phi))
    head._move_open("tilt", tc0 - head.pos("tilt"), tilt_rate, note="fbcal")
    ref1 = fb.ref_g(0.3)
    if log_path:
        import csv
        with open(log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["pan_label", "tilt_label", "ax", "ay", "az", "ref_ax", "ref_ay", "ref_az"])
            for r, rf in zip(rows, refs):
                w.writerow([round(r[0], 3), round(r[1], 3)] + [round(x, 5) for x in r[2]] + ([round(x, 5) for x in rf] if rf else ["", "", ""]))
            w.writerow([])
            w.writerow(["pan_cal_moves: steps_deg, gyro_deg"] + [f"{a:.2f}/{b:.2f}" for a, b in raw])
        out.append(f"samples -> {log_path}")
    if ref0 is not None and _angle(ref0, ref1) > cfg["arm_move_deg"]:
        out.append(f"WARNING: the arm moved {_angle(ref0, ref1):.1f} deg during fbcal: results not saved, run again")
        return cfg, out

    out += fit_tilt(cfg, rows, refs, ref1)
    if cfg["tilt"].get("enabled"):   # fb shares this cfg: read the absolute tilt now and put it into the label
        try:
            t_imu = fb.tilt_now(head.pos("pan"))
            if abs(t_imu - head.pos("tilt")) > cfg["tilt"]["tol_deg"]:
                out.append(f"tilt label synced from the IMU: {head.pos('tilt'):+.2f} -> {t_imu:+.2f}")
                head.set_pos("tilt", t_imu, "fbcal: synced from the IMU")
        except Exception as e:
            out.append(f"tilt label NOT synced ({e}): run `python3 -m head fbsync`")
    cfg.pop("_invalidated", None)
    cfg["_calibrated"] = (f"{time.strftime('%Y-%m-%d %H:%M')} at pan {p0:+.1f}, tilt {t0:+.1f}. "
                          f"Tilt model is for this arm pose: re-run fbcal after moving the arm.")
    save_fb(cfg)
    return cfg, out


def check(head, n=8, seed=1, rate=None, log_path=None, span=40.0):
    """open-loop moves to spread-out targets; compare the step count with the IMU each time (CSV + summary)"""
    import csv
    import random
    cfg = load_fb()
    fb = Feedback(cfg)
    rnd = random.Random(seed)
    rows = []
    for ax in ("pan", "tilt"):
        if not cfg[ax].get("enabled"):
            continue
        from .envelope import clamp
        lo, hi = clamp(ax, *head.cfg["axes"][ax]["soft_limits"])
        lo, hi = lo + 3, hi - 3
        home = min(max(head.pos(ax), lo), hi)
        for i in range(n + 1):
            tgt = home if i == n else rnd.uniform(max(lo, home - span), min(hi, home + span))
            p = head.pos(ax)
            if ax == "pan":
                try:
                    done, rot = _rotation_during(fb, head, "pan", tgt - p, rate, note="fbcheck")
                except SkipReading as e:
                    print(f"pan move skipped in the check: {e}", flush=True)
                    continue
                imu = cfg["pan"]["gain"] * rot
                err = done - imu
                head.set_pos("pan", p + imu, "fbcheck: label from the gyro")   # lost steps mustn't pile up
            else:
                now = head._move_open("tilt", tgt - p, rate, note="fbcheck")
                time.sleep(cfg["settle_secs"])
                meas = fb.tilt_now(head.pos("pan"))
                done, imu, err = now - p, meas - p, now - meas
                head.set_pos("tilt", meas, "fbcheck: label from the IMU")
            rows.append({"axis": ax, "from": round(p, 2), "steps_delta": round(done, 2), "imu_delta": round(imu, 2),
                         "diff": round(err, 2)})
            print(f"{ax:4s} {p:+7.2f} -> {p + done:+7.2f}   steps {done:+7.2f}  imu {imu:+7.2f}  diff {err:+6.2f}",
                  flush=True)
    if log_path and rows:
        with open(log_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    return rows
