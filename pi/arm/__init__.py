"""Arm forward kinematics: two four-bars in series (side view, XZ plane), bar angles from vertical."""
import json
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "arm.json")


def load_cfg():
    with open(CFG) as f:
        return json.load(f)


TOL = 2.0  # mm a linkage may be "over" a toggle point (measurement error, arm on its stop) before giving up


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1])


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _along(p, theta, L):
    t = math.radians(theta)
    return (p[0] + L * math.sin(t), p[1] + L * math.cos(t))


def _circles(c0, r0, c1, r1):
    """both intersections of two circles (raises if they don't meet)"""
    d = _dist(c0, c1)
    if d == 0 or d > r0 + r1 + TOL or d < abs(r0 - r1) - TOL:
        raise ValueError("linkage cannot close at this angle")
    d = min(max(d, abs(r0 - r1)), r0 + r1)  # within TOL of a toggle point: treat as just closed
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(max(0.0, r0 * r0 - a * a))
    ex, ez = (c1[0] - c0[0]) / d, (c1[1] - c0[1]) / d
    mx, mz = c0[0] + a * ex, c0[1] + a * ez
    return (mx - h * ez, mz + h * ex), (mx + h * ez, mz - h * ex)


def _mirrored(local, ref, a, b, c):
    """True if the plate's local frame is left-handed relative to world XZ (checked on the reference pose)"""
    sl = _cross(_sub(local[b], local[a]), _sub(local[c], local[a]))
    sw = _cross(_sub(ref[b], ref[a]), _sub(ref[c], ref[a]))
    return sl * sw < 0


def _plate(p_w, q_w, p_l, q_l, pts_l, mirror=False):
    """rigid 2D transform taking local p,q onto world p,q, applied to pts_l (local z negated first if mirror)"""
    if mirror:
        pts_l = {k: (v[0], -v[1]) for k, v in pts_l.items()}
        p_l, q_l = (p_l[0], -p_l[1]), (q_l[0], -q_l[1])
    ang = math.atan2(q_w[1] - p_w[1], q_w[0] - p_w[0]) - math.atan2(q_l[1] - p_l[1], q_l[0] - p_l[0])
    c, s = math.cos(ang), math.sin(ang)
    out = {}
    for k, v in pts_l.items():
        x, z = v[0] - p_l[0], v[1] - p_l[1]
        out[k] = (p_w[0] + c * x - s * z, p_w[1] + s * x + c * z)
    return out, math.degrees(ang)


def _section(cfg, theta, bar, b_lo, b_hi, lo_names, plate_l, ref, prefix_l):
    """solve one four-bar section. b_lo/b_hi: fixed lower pivots of the two bars (first = bar 1 or 3).
    lo_names: names of the upper pivots on the moving plate for (first bar, second bar)."""
    L = cfg["bar_mm"]
    n1, n2 = lo_names
    coupler = _dist(plate_l[n1], plate_l[n2])
    if bar == prefix_l[0]:  # IMU on the first bar
        p1 = _along(b_lo, theta, L)
        cands = _circles(b_hi, L, p1, coupler)
        # choose p2 so that (b_hi->p2) x (b_hi->p1) keeps the reference sign
        sref = _cross(_sub(ref[n2], b_hi), _sub(ref[n1], b_hi))
        p2 = next((c for c in cands if _cross(_sub(c, b_hi), _sub(p1, b_hi)) * sref > 0), cands[0])
    else:  # IMU on the second bar
        p2 = _along(b_hi, theta, L)
        cands = _circles(b_lo, L, p2, coupler)
        sref = _cross(_sub(ref[n1], b_lo), _sub(ref[n2], b_lo))
        p1 = next((c for c in cands if _cross(_sub(c, b_lo), _sub(p2, b_lo)) * sref > 0), cands[0])
    return p1, p2


def fk(theta_lower, theta_upper, cfg=None, lower_bar=None, upper_bar=None):
    """points (x, z mm) of the whole arm, plate rotations, and the head mount H"""
    cfg = cfg or load_cfg()
    lower_bar = lower_bar or cfg["lower_imu_bar"]
    upper_bar = upper_bar or cfg["upper_imu_bar"]
    ref, el, tl = cfg["reference"], cfg["elbow_local"], cfg["top_local"]
    B1, B2 = tuple(cfg["base"]["B1"]), tuple(cfg["base"]["B2"])
    A, D = _section(cfg, theta_lower, lower_bar, B1, B2, ("A", "D"), el, ref, (1, 2))
    elbow, elbow_rot = _plate(A, D, el["A"], el["D"], el, _mirrored(el, ref, "A", "D", "B"))
    B, C = elbow["B"], elbow["C"]
    # upper section: bar 3 from B to T2, bar 4 from C to T3
    upl = {"T2": tl["T2"], "T3": tl["T3"]}
    T2, T3 = _section(cfg, theta_upper, upper_bar, B, C, ("T2", "T3"), upl, ref, (3, 4))
    top, top_rot = _plate(T2, T3, tl["T2"], tl["T3"], tl, _mirrored(tl, ref, "T2", "T3", "H"))
    return {"B1": B1, "B2": B2, "A": A, "D": D, "B": B, "C": C, "T2": T2, "T3": T3, "H": top["H"],
            "elbow_rot_deg": elbow_rot, "top_rot_deg": top_rot}


def fk_clamped(theta_lower, theta_upper, cfg=None):
    """fk, but if a section can't close (arm on a stop / calibration a few degrees off) use the nearest angle
    that does, searching up to 15 deg. Returns (points, {"lower": used, "upper": used} or None if unchanged)."""
    cfg = cfg or load_cfg()
    try:
        return fk(theta_lower, theta_upper, cfg), None
    except ValueError:
        pass
    def near(th, f):
        for d in [x / 2 for x in range(1, 31)]:
            for t in (th - d, th + d):
                try:
                    f(t)
                    return t
                except ValueError:
                    pass
        raise ValueError("linkage cannot close within 15 deg of the measured angles")
    lo = theta_lower
    try:
        fk(lo, 17.83, cfg)
    except ValueError:
        lo = near(theta_lower, lambda t: fk(t, 17.83, cfg))
    up = theta_upper
    try:
        fk(lo, up, cfg)
    except ValueError:
        up = near(theta_upper, lambda t: fk(lo, t, cfg))
    return fk(lo, up, cfg), {"lower": lo, "upper": up}


def bar_angle(p_lo, p_hi):
    return math.degrees(math.atan2(p_hi[0] - p_lo[0], p_hi[1] - p_lo[1]))
