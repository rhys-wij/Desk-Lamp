"""Desk point <-> pan/tilt with the fitted pointing model (hardware/follow.json point_model). R right, F forward, cm."""
import json
import math
import os

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
FOLLOW_CFG = os.path.join(ROOT, "hardware", "follow.json")


# tilted extrusion (follow.json box3d)

def _tilt(cfg):
    b = cfg.get("box3d") or {}
    if not b.get("enabled") or b.get("point_model_in_desk_frame"):   # top-down pose: point_model fitted in the desk frame
        return None
    return math.radians(b["tilt_deg"]), math.radians(b["yaw_deg"]), float(b["array_above_desk_cm"]), \
        float(cfg["point_model"]["array_above_desk_cm"])


def _desk_to_virtual(cfg, R, F, z, vec=False):
    th, ps, Ha, Hm = _tilt(cfg)
    dz = z if vec else z - Ha
    c, s = math.cos(ps), math.sin(ps)
    R0, F0 = c * R + s * F, -s * R + c * F
    f2, l, u2 = -R0, -F0, dz
    f, u = f2 * math.cos(th) + u2 * math.sin(th), -f2 * math.sin(th) + u2 * math.cos(th)
    return -f, -l, (u if vec else Hm + u)


def _virtual_to_desk(cfg, Rv, Fv, zv, vec=False):
    th, ps, Ha, Hm = _tilt(cfg)
    f, l, u = -Rv, -Fv, (zv if vec else zv - Hm)
    f2, u2 = f * math.cos(th) - u * math.sin(th), f * math.sin(th) + u * math.cos(th)
    R0, F0 = -f2, -l
    c, s = math.cos(ps), math.sin(ps)
    return c * R0 - s * F0, s * R0 + c * F0, (u2 if vec else u2 + Ha)


# measured lookup table (hardware/aim_lut.json), for the tilted pose

def _wfit(pts, x, y, k=8, reach=18.0):
    """pts: [(x, y, out1, out2)]; weighted linear fit out = a + b x + c y over the k nearest; None if too far out"""
    near = sorted(pts, key=lambda p: (p[0] - x) ** 2 + (p[1] - y) ** 2)[:k]
    if not near or math.hypot(near[0][0] - x, near[0][1] - y) > reach:
        return None
    res = []
    for j in (2, 3):
        S = [[0.0] * 3 for _ in range(3)]; b = [0.0] * 3
        for p in near:
            w = 1.0 / ((p[0] - x) ** 2 + (p[1] - y) ** 2 + 4.0)
            v = (1.0, p[0] - x, p[1] - y)
            for r in range(3):
                b[r] += w * v[r] * p[j]
                for c in range(3):
                    S[r][c] += w * v[r] * v[c]
        for r in range(3):
            S[r][r] += 1e-6
        # 3x3 solve (Cramer); a = value at (x, y)
        det = lambda M: (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
                         + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]))
        d = det(S)
        if abs(d) < 1e-12:
            res.append(sum(p[j] for p in near) / len(near)); continue
        M = [[b[r]] + S[r][1:] for r in range(3)]
        res.append(det(M) / d)
    return res


def lut_pantilt(cfg, R, F):
    pts = [(p["R"], p["F"], p["pan"], p["tilt"]) for p in cfg.get("aim_lut") or []]
    return _wfit(pts, R, F) if pts else None


def lut_desk(cfg, pan, tilt):
    pts = [(p["pan"], p["tilt"], p["R"], p["F"]) for p in cfg.get("aim_lut") or []]
    return _wfit(pts, pan, tilt, reach=12.0) if pts else None


def _with_lut(cfg):
    if (cfg.get("box3d") or {}).get("enabled") and "aim_lut" not in cfg:
        try:
            with open(os.path.join(ROOT, "hardware", "aim_lut.json")) as f:
                cfg["aim_lut"] = json.load(f)["points"]
        except (OSError, ValueError, KeyError):
            cfg["aim_lut"] = []
    return cfg


def load_follow():
    with open(FOLLOW_CFG) as f:
        return _with_lut(json.load(f))


def desk_to_pantilt(cfg, R, F, z=0.0, pan_now=None, pan_lim=(-180, 180), tilt_lim=(-180, 180)):
    """pan/tilt (deg) that put the beam on desk point (R, F, z); same option search as follow.aim_model:
    the 6 pan/tilt pairs that reach the point, preferring ones inside the limits, then the least pan travel"""
    m = cfg["point_model"]
    lt = lut_pantilt(cfg, R, F) if cfg.get("aim_lut") else None
    if lt is not None:
        pan, tilt = lt
        over = max(0.0, pan_lim[0] - pan, pan - pan_lim[1], tilt_lim[0] - tilt, tilt - tilt_lim[1])
        return {"pan": pan, "tilt": tilt, "off_vertical": None, "horiz_cm": None, "over_limit_deg": over,
                "pan_matters": True, "source": "lut"}
    if _tilt(cfg):
        R, F, z = _desk_to_virtual(cfg, R, F, z)
    pR, pF, pz = m["pivot_RFz_cm"]
    dR, dF, dz = R - pR, F - pF, z - pz
    horiz = math.hypot(dR, dF)
    az = math.degrees(math.atan2(dF, dR))
    off = math.degrees(math.atan2(horiz, -dz))          # degrees away from straight down
    opts = []
    for a_, sgn in [(az + w, 1) for w in (0, 360, -360)] + [((az + 180 if az <= 0 else az - 180) + w, -1) for w in (0, 360, -360)]:
        pan, tilt = m["pan0_deg"] + m["pan_sign"] * a_ / m["pan_gain"], m["straight_down_deg"] + m["tilt_sign"] * sgn * off
        over = max(0.0, pan_lim[0] - pan, pan - pan_lim[1], tilt_lim[0] - tilt, tilt - tilt_lim[1])
        cost = abs(pan - pan_now) if pan_now is not None else abs(pan)
        opts.append((over > cfg.get("clamp_ok_deg", 30.0), over + cost, pan, tilt, over))
    _, _, pan, tilt, over = min(opts)
    return {"pan": pan, "tilt": tilt, "off_vertical": off, "horiz_cm": horiz, "over_limit_deg": over,
            "pan_matters": horiz >= cfg.get("min_horizontal_cm", 0) and off >= 3.0}


def pantilt_to_desk(cfg, pan, tilt):
    """where the beam centre lands on the desk (z = 0) for a pan/tilt; None if it points at or above the horizon"""
    m = cfg["point_model"]
    if cfg.get("aim_lut"):
        d = lut_desk(cfg, pan, tilt)
        if d is not None:
            return d
    pR, pF, pz = m["pivot_RFz_cm"]
    off = m["tilt_sign"] * (tilt - m["straight_down_deg"])
    az = m["pan_sign"] * (pan - m["pan0_deg"]) * m["pan_gain"]
    if off < 0:                     # tilted "behind": same as the opposite azimuth
        off, az = -off, az + 180.0
    if _tilt(cfg):   # beam ray in the virtual flat frame -> real desk, intersect z = 0
        o, a = math.radians(off), math.radians(az)
        p0 = _virtual_to_desk(cfg, pR, pF, pz)
        dv = _virtual_to_desk(cfg, math.sin(o) * math.cos(a), math.sin(o) * math.sin(a), -math.cos(o), vec=True)
        if dv[2] > -0.05:
            return None
        t = -p0[2] / dv[2]
        return [p0[0] + t * dv[0], p0[1] + t * dv[1]]
    if off >= 85.0:
        return None
    horiz = pz * math.tan(math.radians(off))
    return [pR + horiz * math.cos(math.radians(az)), pF + horiz * math.sin(math.radians(az))]


def spot_diameter_cm(cfg, zoom_mm, R, F):
    """beam diameter on the desk at (R, F) for a zoom, from the measured spot.zoom_points (d at height h);
    None if there are no zoom points"""
    pts = sorted((p["zoom"], 2 * math.atan(p["d_cm"] / (2 * p["h_cm"]))) for p in cfg.get("spot", {}).get("zoom_points", []))
    if not pts or zoom_mm is None:
        return None
    if zoom_mm <= pts[0][0]:
        ang = pts[0][1]
    elif zoom_mm >= pts[-1][0]:
        ang = pts[-1][1]
    else:
        for (z0, a0), (z1, a1) in zip(pts, pts[1:]):
            if z0 <= zoom_mm <= z1:
                ang = a0 + (a1 - a0) * (zoom_mm - z0) / (z1 - z0)
                break
    pR, pF, pz = cfg["point_model"]["pivot_RFz_cm"]
    dist = math.sqrt((R - pR) ** 2 + (F - pF) ** 2 + pz ** 2)
    return 2 * dist * math.tan(ang / 2)


def pan_for_spot(cfg, R, F, tilt, pan_now):
    """pan label that puts the beam on (R, F) at this tilt. Returns (pan, info) or (None, reason)."""
    m = cfg["point_model"]
    pR, pF, pz = m["pivot_RFz_cm"]
    dR, dF = R - pR, F - pF
    horiz = math.hypot(dR, dF)
    if horiz < 8.0:
        return None, f"that point is only {horiz:.0f} cm from straight under the lamp: pan can't be read there (aim further out first)"
    off = m["tilt_sign"] * (tilt - m["straight_down_deg"])
    if abs(off) < 10.0:
        return None, f"the beam is only {abs(off):.0f} deg from straight down: pan hardly moves the spot there (tilt it out first)"
    implied = math.degrees(math.atan2(horiz, pz))
    if abs(implied - abs(off)) > 8.0:
        return None, (f"that point is {implied:.0f} deg out from straight down but tilt says {abs(off):.0f} deg: too far apart "
                      f"for a pan error (click the centre of the light, or check tilt)")
    az = math.degrees(math.atan2(dF, dR))
    if off < 0:                      # tilted "behind": the beam leaves on the opposite azimuth
        az += 180.0
    base = m["pan0_deg"] + m["pan_sign"] * az / m["pan_gain"]
    period = 360.0 / m["pan_gain"]
    k = round((pan_now - base) / period)
    pan = base + k * period          # the equivalent pan nearest the current label
    return pan, {"horiz_cm": horiz, "tilt_off_vertical_now": abs(off), "tilt_off_vertical_clicked": implied}
