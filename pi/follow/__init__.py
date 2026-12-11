"""Live hand tracking from the array, and head aiming."""
import csv
import json
import math
import os

import numpy as np
from scipy import ndimage as nd, signal

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "follow.json")

C = 343.0
PDM = 3_125_000
DEC = 8
FS = PDM / DEC
PRE, N = 200, 3600
BAND = (34000, 46000)
N_BG = 8
STILL_DB = 17.0
PRESENT_DB = 14.0
ZONE_CM = (22, 68)
DESK_MARGIN_CM = 4
HALF_M, STEP_M = 0.05, 0.01        # offline: 0.005 step; 0.01 halves the cost with the same 10 cm window
UU = np.arange(-0.8, 0.8001, 0.02)
MAX_U = 0.62
LAM = 12.0
HEADER_FMT_TRIG_INDEX = 8          # trigger_offset_words in the 44-byte frame header


def load_cfg():
    with open(CFG) as f:
        return json.load(f)


def mic_geometry():
    mm = list(csv.DictReader(open(os.path.join(ROOT, "hardware", "mic_map.csv"))))
    slots = [(int(r["gpio"]), r["edge"]) for r in mm]
    pos = np.array([[float(r["port_x_mm"]) / 1000, float(r["port_y_mm"]) / 1000, 0.0] for r in mm])
    return slots, pos


def load_cal(cfg, n):
    p = os.path.join(ROOT, cfg.get("cal_from") or "")
    try:
        deg = json.load(open(p))["cal_deg"]
        if len(deg) == n:
            return np.exp(1j * np.radians(np.array(deg))), p
    except (OSError, KeyError, ValueError):
        pass
    return np.ones(n, complex), None


_SOS = signal.butter(4, BAND, btype="bandpass", fs=FS, output="sos")


def frame_signals(words, trig, slots):
    """complex 40 kHz band signal per mic, PRE samples before the burst start + N after (as hand_track.load)"""
    X = np.zeros((len(slots), N), complex)
    clk = (words >> 27) & 1
    idx_e = {e: np.flatnonzero(clk == (0 if e == "L" else 1)) for e in "LR"}
    for m, (g, e) in enumerate(slots):
        idx = idx_e[e]
        idx = idx[idx > 0]
        b = ((words[idx] >> g) & 1).astype(np.float32) * 2 - 1
        k0 = np.searchsorted(idx, trig) - PRE * DEC
        x = signal.decimate(b[max(k0, 0):], DEC, ftype="fir", zero_phase=True)
        y = signal.hilbert(signal.sosfiltfilt(_SOS, x))[:N]
        X[m, :len(y)] = y
    return X


def _sample(xm, tau):
    f = tau * FS + PRE
    i = np.floor(f).astype(int)
    a = f - i
    i = np.clip(i, 0, xm.shape[-1] - 2)
    return xm[i] * (1 - a) + xm[i + 1] * a


MOTION_DB = 10.0                   # motion energy this far over the zone median = something moved
U_COARSE = np.arange(-0.8, 0.8001, 0.04)


class MotionTracker:
    """Ping-to-ping motion energy per mic: range = most motion, direction = delay-and-sum on that range."""

    def __init__(self, pos, cal, du=0.04, pick="strongest", yaw_deg=0.0):
        self.pos, self.cal = pos, cal
        self.U, self.du, self.pick, self.yaw = np.arange(-0.8, 0.8001, du), du, pick, math.radians(yaw_deg)
        self.r_cm = C * (np.arange(N) - PRE) / FS / 2 * 100
        self.zone = (self.r_cm > ZONE_CM[0]) & (self.r_cm < 75)
        self.prev = None
        UG = np.stack(np.meshgrid(self.U, self.U, indexing="ij"), -1)
        self.UG, self.W = UG, np.sqrt(np.clip(1 - (UG ** 2).sum(-1), 0, 1))
        self.cone = (UG ** 2).sum(-1) >= MAX_U ** 2
        self.last = None
        self.learning = False
        # display bins: 1 cm steps across the zone
        self.disp_edges = np.arange(ZONE_CM[0], 76, 1.0)

    desk_margin_cm = 5.0      # set from follow.json; movement this close to the desk echo (or beyond it) is ignored
    desk_range_cm = None      # fixed desk range from follow.json, else found from the strongest static echo
    static = None
    desk_edge_cm = 1e9
    min_range_cm = 24.0       # inside this the transducer is still ringing (false movement at the zone edge)
    rel_reg = 0.05            # regulariser for the relative direction map (fraction of the strongest static direction)
    rel_min_db = -4.0         # a target must change its echo by at least this much relative to the steady echo

    def reset(self):
        self.prev = None

    def desk_cm(self, X):
        """the desk: the strongest static echo past 30 cm (EMA of the per-bin echo power). Its echo is so strong that
        ping-to-ping timing jitter makes it look like movement, so the motion search stops short of it."""
        P = (np.abs(X) ** 2).mean(0)[self.zone]
        self.static = P if self.static is None else 0.8 * self.static + 0.2 * P
        rz = self.r_cm[self.zone]
        Ps = np.convolve(self.static, np.ones(11) / 11, "same")
        if self.desk_range_cm:
            i = int(np.argmin(np.abs(rz - self.desk_range_cm)))
        else:
            far = np.flatnonzero(rz > 30)
            i = int(far[np.argmax(Ps[far])])
        # walk back to the echo's near edge (15 dB down)
        j = i
        while j > 0 and Ps[j] > Ps[i] * 10 ** (-15 / 10):
            j -= 1
        self.desk_edge_cm = float(rz[j])
        return float(rz[i])

    def beam(self, D, R):
        acc = np.zeros(self.UG.shape[:2])
        norms = [np.abs(D[m]).mean() + 1e-12 for m in range(len(self.pos))]
        for RR in (R - 0.03, R, R + 0.03):
            P = np.c_[(self.UG * RR).reshape(-1, 2), -(self.W * RR).reshape(-1)]
            r1 = np.linalg.norm(P, axis=1)
            s = 0
            for m, p in enumerate(self.pos):
                s = s + self.cal[m] * _sample(D[m], (r1 + np.linalg.norm(P - p, axis=1)) / C) / norms[m]
            acc += (np.abs(s) ** 2).reshape(acc.shape)
        acc[self.cone] = 0
        return acc

    def update(self, X):
        desk = self.desk_cm(X)
        if self.prev is None:
            self.prev = X
            return {"learning": False, "present": False, "warming": True, "desk_cm": round(desk, 1)}
        D = X - self.prev
        Xold, self.prev = self.prev, X
        E = (np.abs(D) ** 2).mean(0)
        Ez = E[self.zone]
        Es = np.convolve(Ez, np.ones(11) / 11, mode="same")      # ~5 cm: one echo length
        rz_ = self.r_cm[self.zone]
        # relative change: motion energy over the steady echo power at that range
        rel_db = 10 * np.log10(Es / (np.convolve(self.static, np.ones(11) / 11, "same") + 1e-20) + 1e-12)
        ok = (rz_ > self.min_range_cm) & (rz_ < desk - self.desk_margin_cm) & (rel_db > self.rel_min_db)
        geo = (rz_ > self.min_range_cm) & (rz_ < desk - self.desk_margin_cm)
        nz = np.median(Es[geo]) + 1e-20 if geo.sum() > 10 else np.median(Es) + 1e-20
        prof_db = 10 * np.log10(Es / nz + 1e-12)
        prof_db[~ok] = np.minimum(prof_db[~ok], 0.0)             # gated bins: never a target
        i = int(np.argmax(prof_db))   # strongest mover among the bins that pass the gates
        if self.pick == "nearest":     # or the nearest run over the threshold (hands sit above the desk clutter)
            above = np.flatnonzero(prof_db > MOTION_DB)
            if len(above):
                j = end = above[0]
                while end + 1 < len(prof_db) and prof_db[end + 1] > MOTION_DB:
                    end += 1
                i = j + int(np.argmax(prof_db[j:end + 1]))
        R, snr = self.r_cm[self.zone][i] / 100, float(prof_db[i])
        rz = self.r_cm[self.zone]
        idx = np.clip(np.searchsorted(rz, self.disp_edges), 0, len(rz) - 1)
        out = {"learning": False, "present": snr > MOTION_DB, "snr_db": round(snr, 1), "range_cm": round(R * 100, 1), "desk_cm": round(desk, 1), "desk_edge_cm": round(self.desk_edge_cm, 1), "rel_db": round(float(rel_db[i]), 1),
               "profile": {"r0": float(self.disp_edges[0]), "dr": 1.0, "db": [round(float(x), 1) for x in prof_db[idx]]}}
        if not out["present"]:
            self.last = None
            return out
        # relative direction map: movement power over steady echo power per direction
        imgD, imgS = self.beam(D, R), self.beam(Xold, R)
        img = imgD / (imgS + self.rel_reg * imgS.max() + 1e-20)
        img[self.cone] = 0
        k = np.unravel_index(int(img.argmax()), img.shape)
        ux, uy = float(self.U[k[0]]), float(self.U[k[1]])
        if self.yaw:  # array yaw calibration (rotation about the array normal, from the camera ground truth)
            c_, s_ = math.cos(self.yaw), math.sin(self.yaw)
            ux, uy = c_ * ux - s_ * uy, s_ * ux + c_ * uy
        uz = -math.sqrt(max(1 - ux * ux - uy * uy, 0))
        mx = img.max() + 1e-20
        out.update(x_cm=round(ux * R * 100, 1), y_cm=round(uy * R * 100, 1), z_cm=round(uz * R * 100, 1),
                   ux=round(ux, 3), uy=round(uy, 3),
                   image={"u0": float(self.U[0]), "du": self.du, "n": len(self.U),
                          "v": [int(255 * x) for x in np.clip(img / mx, 0, 1).ravel()]})
        self.last = (ux, uy)
        return out


def tilt_flu_to_desk(flu, th, ps):
    """head frame (forward, left, up) -> desk (R, F, z) for an extrusion pitched th (rad, array end tipping towards
    'forward') and turned ps (rad) on the desk. th = ps = 0 is the flat calibration pose (R = -f, F = -l)."""
    flu = np.asarray(flu, float)
    f, l, u = flu[..., 0], flu[..., 1], flu[..., 2]
    f2, u2 = f * math.cos(th) - u * math.sin(th), f * math.sin(th) + u * math.cos(th)
    R, Fw = -f2, -l
    c, s = math.cos(ps), math.sin(ps)
    return np.stack([c * R - s * Fw, s * R + c * Fw, u2], -1)


def tilt_desk_to_flu(d, th, ps):
    d = np.asarray(d, float)
    c, s = math.cos(ps), math.sin(ps)
    R0, F0 = c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]
    f2, l, u2 = -R0, -F0, d[..., 2]
    return np.stack([f2 * math.cos(th) + u2 * math.sin(th), l, -f2 * math.sin(th) + u2 * math.cos(th)], -1)


class BoxTracker:
    """Tilted-array tracker: motion summed onto desk points inside the mat; strongest point = hand."""

    def __init__(self, cfg, pos, cal):
        b = cfg["box3d"]
        self.cfg, self.b, self.cal = cfg, b, cal
        self.th, self.ps = math.radians(b["tilt_deg"]), math.radians(b["yaw_deg"])
        aR, aF = b.get("array_RF_cm", (0.0, 0.0))     # where the array sits over the desk frame (top-down pose)
        self.A = np.array([aR / 100, aF / 100, b["array_above_desk_cm"] / 100])
        st = b.get("step_cm", 4) / 100
        R0, R1 = b["R"]; F0, F1 = b["F"]; Z0, Z1 = b["z"]
        g = np.stack(np.meshgrid(np.arange(R0 / 100, R1 / 100, st), np.arange(F0 / 100, F1 / 100, st),
                                 np.arange(Z0 / 100, Z1 / 100, st), indexing="ij"), -1).reshape(-1, 3)
        self.G = g
        mic = tilt_flu_to_desk(np.array([arr_to_flu(cfg, p) for p in pos]), self.th, self.ps) + self.A
        r1 = np.linalg.norm(g - self.A, axis=1)
        self.taus = [(r1 + np.linalg.norm(g - m, axis=1)) / C for m in mic]
        self.hist, self.prev, self.learning = [], None, False

    def reset(self):
        self.prev = None          # the head moved: skip one difference (its own motion), keep the baseline

    def update(self, X):
        if self.prev is None:
            self.prev = X
            return {"learning": False, "present": False, "warming": True}
        D, self.prev = X - self.prev, X
        nm = [np.abs(D[m]).mean() + 1e-12 for m in range(len(D))]
        s = sum(self.cal[m] * _sample(D[m], self.taus[m]) / nm[m] for m in range(len(D)))
        Pw = np.abs(s) ** 2
        self.hist = (self.hist + [Pw])[-self.b.get("baseline_pings", 30):]
        if len(self.hist) < self.b.get("warm_pings", 6):
            return {"learning": False, "present": False, "warming": True}
        Z = 10 * np.log10(Pw / (np.median(np.array(self.hist), 0) + 1e-20) + 1e-12)
        i = int(np.argmax(Z))
        snr = float(Z[i])
        d = self.G[i] * 100
        out = {"learning": False, "present": snr > self.b.get("thresh_db", 6.0), "snr_db": round(snr, 1),
               "desk_RFz": [round(float(v), 1) for v in d]}
        flu = tilt_desk_to_flu(d - self.A * 100, self.th, self.ps)
        x, y, z = flu_to_arr(self.cfg, flu)
        out.update(x_cm=round(float(x), 1), y_cm=round(float(y), 1), z_cm=round(float(z), 1),
                   range_cm=round(float(np.linalg.norm(d - self.A * 100)), 1))
        return out


class LiveTracker:
    def __init__(self, pos, cal):
        self.pos, self.cal = pos, cal
        self.r_cm = C * (np.arange(N) - PRE) / FS / 2 * 100
        self.init = []
        self.bg = self.noise = self.zone = None
        self.prev_X, self.prev_step = None, 99.0
        self.last = None              # (ux, uy) of the last chosen peak
        self.k = 0
        UG = np.stack(np.meshgrid(UU, UU, indexing="ij"), -1)
        self.UG = UG
        self.W = np.sqrt(np.clip(1 - (UG ** 2).sum(-1), 0, 1))
        self.cone = (UG ** 2).sum(-1) >= MAX_U ** 2

    @property
    def learning(self):
        return self.bg is None

    def reset(self):
        pass

    def _setup(self):
        Xs = np.array(self.init)
        A = 20 * np.log10(np.abs(Xs).mean((0, 1)) + 1e-12)
        r = self.r_cm
        far = (r > 40) & (r < 130)
        lo_db, hi_db = A[far].min(), A[far].max()
        gap = np.argmin(np.where(far, A, np.inf))
        up = np.flatnonzero((np.arange(N) > gap) & (A > (lo_db + hi_db) / 2))
        self.desk_cm = float(r[up[0]]) if len(up) else 75.0
        self.zone_hi = min(ZONE_CM[1], self.desk_cm - DESK_MARGIN_CM)
        self.zone = (r > ZONE_CM[0]) & (r < self.zone_hi)
        self.noise = (np.abs(Xs - Xs.mean(0)) ** 2).mean((0, 1))
        self.nz = self.noise[self.zone].mean()
        self.bg = Xs.mean(0)
        self.recent = [Xs[-2], Xs[-1]]

    def beam_energy(self, D, R):
        acc = np.zeros(self.UG.shape[:2])
        norms = [np.abs(D[m]).mean() + 1e-12 for m in range(len(self.pos))]
        for RR in np.arange(R - HALF_M, R + HALF_M + 1e-9, STEP_M):
            P = np.c_[(self.UG * RR).reshape(-1, 2), -(self.W * RR).reshape(-1)]
            r1 = np.linalg.norm(P, axis=1)
            s = 0
            for m, p in enumerate(self.pos):
                s = s + self.cal[m] * _sample(D[m], (r1 + np.linalg.norm(P - p, axis=1)) / C) / norms[m]
            acc += (np.abs(s) ** 2).reshape(acc.shape)
        acc[self.cone] = 0
        return acc

    @staticmethod
    def peaks(img, n=6):
        mx = nd.maximum_filter(img, size=7)
        pk = np.argwhere((img == mx) & (img > 0))
        if not len(pk):
            return []
        v = img[pk[:, 0], pk[:, 1]]
        o = np.argsort(v)[::-1][:n]
        return [(UU[pk[i, 0]], UU[pk[i, 1]], v[i] / v[o[0]]) for i in o]

    def update(self, X):
        """one ping's frame_signals -> dict(present, range_cm, snr_db, x_cm, y_cm, z_cm, ...)"""
        self.k += 1
        if self.bg is None:
            self.init.append(X)
            if len(self.init) >= N_BG:
                self._setup()
            self.prev_X = X
            return {"learning": True, "need": N_BG - len(self.init)}
        step = 10 * np.log10((np.abs(X - self.prev_X) ** 2).mean(0)[self.zone].max() / self.nz)
        relearn = step < STILL_DB and self.prev_step < STILL_DB
        self.recent = (self.recent + [X])[-3:]
        if relearn:  # nothing moving for 2 pings: absorb the scene (incl. a still hand) into the background
            self.bg = np.mean(self.recent, 0)
        self.prev_X, self.prev_step = X, step
        D = X - self.bg
        E = (np.abs(D) ** 2).mean(0)
        s = 10 * np.log10(E[self.zone] / (self.noise[self.zone] + 1e-12))
        i = int(np.argmax(s))
        R, snr = self.r_cm[self.zone][i] / 100, float(s[i])
        out = {"learning": False, "present": snr > PRESENT_DB, "snr_db": round(snr, 1), "range_cm": round(R * 100, 1),
               "step_db": round(float(step), 1), "bg_relearned": bool(relearn), "desk_cm": round(self.desk_cm, 1)}
        if not out["present"]:
            self.last = None
            return out
        C_ = self.peaks(self.beam_energy(D, R))
        if not C_:
            out["present"] = False
            return out
        if self.last is None:
            ux, uy, sc = C_[0]
        else:
            ux, uy, sc = min(C_, key=lambda c: -math.log(c[2] + 1e-3) + LAM * min((c[0] - self.last[0]) ** 2 + (c[1] - self.last[1]) ** 2, 0.25))
        self.last = (ux, uy)
        uz = -math.sqrt(max(1 - ux * ux - uy * uy, 0))
        out.update(x_cm=round(ux * R * 100, 1), y_cm=round(uy * R * 100, 1), z_cm=round(uz * R * 100, 1),
                   ux=round(float(ux), 3), uy=round(float(uy), 3), peak_rel=round(float(sc), 2), n_peaks=len(C_))
        return out


AXES = {"+x": (0, 1), "-x": (0, -1), "+y": (1, 1), "-y": (1, -1)}


def aim_model(cfg, hand_cm, pan_now=None, pan_lim=(-180, 180), tilt_lim=(-180, 180)):
    """aim with the camera-fitted pointing model (cfg["point_model"], from the camera calibration): everything in the
    seat frame (R right, F forward, z up from the desk). Target (array frame) -> (R, F, z) -> pan/tilt."""
    m = cfg["point_model"]
    f, l, u = arr_to_flu(cfg, hand_cm)
    R, F, z = -f, -l, m["array_above_desk_cm"] + u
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
        opts.append((over > cfg.get("clamp_ok_deg", 30.0), over + cost, pan, tilt))
    _, _, pan, tilt = min(opts)
    return {"pan": pan, "tilt": tilt, "azimuth": az, "elevation": -off, "off_vertical": off, "horiz_cm": horiz,
            "pan_valid": horiz >= cfg["min_horizontal_cm"] and off >= 3.0, "desk_RF": [round(R, 1), round(F, 1)]}


def in_box(cfg, hand_cm):
    """the bounding box of possible target locations on the desk (seat frame, cm from under the array)"""
    b = cfg.get("target_box_RF")
    if not b:
        return True
    f, l, _ = arr_to_flu(cfg, hand_cm)
    return b["R"][0] <= -f <= b["R"][1] and b["F"][0] <= -l <= b["F"][1]


def aim(cfg, hand_cm, pan_now=None, pan_lim=(-180, 180), tilt_lim=(-180, 180)):
    b = cfg.get("box3d") or {}
    if b.get("enabled"):   # tilted demo pose: the target's desk point, aimed by the measured table (head.aim)
        from head.aim import _with_lut, desk_to_pantilt
        A = np.array([*b.get("array_RF_cm", (0.0, 0.0)), b["array_above_desk_cm"]])
        R, F, _ = tilt_flu_to_desk(arr_to_flu(cfg, hand_cm), math.radians(b["tilt_deg"]), math.radians(b["yaw_deg"])) + A
        a = desk_to_pantilt(_with_lut(cfg), float(R), float(F), 0.0, pan_now, pan_lim, tilt_lim)
        return {"pan": a["pan"], "tilt": a["tilt"], "pan_valid": True, "desk_RF": [round(float(R), 1), round(float(F), 1)],
                "source": a.get("source", "model"), "over_limit_deg": a["over_limit_deg"]}
    if cfg.get("point_model"):
        return aim_model(cfg, hand_cm, pan_now, pan_lim, tilt_lim)
    return aim_geom(cfg, hand_cm, pan_now, pan_lim, tilt_lim)


def aim_geom(cfg, hand_cm, pan_now=None, pan_lim=(-180, 180), tilt_lim=(-180, 180)):
    """target (x, y, z cm, array frame) -> (pan, tilt), choosing the solution with the least pan travel."""
    x, y, z = hand_cm
    i, sg = AXES[cfg["forward_axis"]]
    a = (x, y)
    fwd = sg * a[i]
    left = (-sg * a[1 - i]) if i == 1 else (sg * a[1 - i])  # left = up x forward (right-handed, z up)
    pf, pl, pu = cfg["pivot_from_array_cm"]
    f, l, u = fwd - pf, left - pl, z - pu
    horiz = math.hypot(f, l)
    az = math.degrees(math.atan2(l, f))
    el = math.degrees(math.atan2(u, horiz))
    off = 90.0 + el                      # degrees away from straight down
    down, ts, ps = cfg.get("tilt_down_deg", 0.0), cfg["tilt_sign"], cfg["pan_sign"]
    opts = []
    cands = [(az + w, 1) for w in (0, 360, -360)] + [((az + 180 if az <= 0 else az - 180) + w, -1) for w in (0, 360, -360)]
    for pan_az, sgn in cands:
        pan, tilt = cfg.get("pan_at_forward_deg", 0.0) + ps * pan_az, down + ts * sgn * off
        over = max(0.0, pan_lim[0] - pan, pan - pan_lim[1], tilt_lim[0] - tilt, tilt - tilt_lim[1])
        cost = abs(pan - pan_now) if pan_now is not None else abs(pan)
        opts.append((over > cfg.get("clamp_ok_deg", 30.0), over + cost, pan, tilt))
    _, _, pan, tilt = min(opts)   # a solution up to clamp_ok_deg past a limit is clamped there, not swapped for one behind
    return {"pan": pan, "tilt": tilt, "azimuth": az, "elevation": el, "off_vertical": off, "horiz_cm": horiz,
            "pan_valid": horiz >= cfg["min_horizontal_cm"] and off >= 3.0}


# frames: array (x, y, z) <-> head (forward, left, up) <-> world

def arr_to_flu(cfg, xyz):
    i, sg = AXES[cfg["forward_axis"]]
    a = (xyz[0], xyz[1])
    return np.array([sg * a[i], (-sg * a[1 - i]) if i == 1 else (sg * a[1 - i]), xyz[2]], float)


def flu_to_arr(cfg, flu):
    i, sg = AXES[cfg["forward_axis"]]
    a = [0.0, 0.0]
    a[i] = sg * flu[0]
    a[1 - i] = (-sg * flu[1]) if i == 1 else (sg * flu[1])
    return np.array([a[0], a[1], flu[2]], float)


def array_pose(cfg, angles, arm_cfg):
    """(A, f, u): array centre (X, Z cm) and the head frame's forward/up unit vectors in the world (X, Z) plane,
    from the IMU angles. None if an IMU is missing."""
    lk = cfg.get("lock", {})
    if not all(angles.get(n) is not None for n in ("lower", "upper", "head")):
        return None
    from arm import fk_clamped
    pts, _ = fk_clamped(angles["lower"], angles["upper"], arm_cfg)
    H = np.array(pts["H"], float) / 10.0
    th = math.radians(lk.get("pitch_sign", 1) * angles["head"] + lk.get("pitch_offset_deg", 0.0))  # + = array end down
    f = np.array([math.cos(th), -math.sin(th)])
    u = np.array([math.sin(th), math.cos(th)])
    al, au = lk.get("array_from_H_cm", [30.0, -3.0])
    return H + al * f + au * u, f, u


def flu_to_world(flu, pose):
    if pose is None:
        return np.array(flu, float)
    A, f, u = pose
    p = A + flu[0] * f + flu[2] * u
    return np.array([p[0], flu[1], p[1]])


def world_to_flu(w, pose):
    if pose is None:
        return np.array(w, float)
    A, f, u = pose
    d = np.array([w[0], w[2]]) - A
    return np.array([d @ f, w[1], d @ u])


# spot size from the activity

class SpotSizer:
    """Spot size from how spread out and how steady the movement is, as a zoom position."""

    def __init__(self, cfg):
        self.c = cfg.get("spot", {})
        self.hist, self.size = [], None

    def reset(self):
        self.hist, self.size = [], None

    def update(self, o, world, dist_cm):
        c = self.c
        img, R = o.get("image"), o.get("range_cm", 0)
        blob = 0.0
        if img:
            v = np.asarray(img["v"])
            area = (v > 128).sum() * img["du"] ** 2
            blob = 2 * math.sqrt(area / math.pi) * R              # blob diameter, cm
        self.hist = (self.hist + [np.asarray(world, float)])[-c.get("n_hist", 6):]
        jit = float(np.sqrt(((np.array(self.hist) - np.mean(self.hist, 0)) ** 2).sum(1).mean())) if len(self.hist) >= 3 else 0.0
        want = c.get("k_blob", 0.6) * blob + c.get("k_jitter", 2.0) * jit + c.get("margin_cm", 6.0)
        want = min(max(want, c.get("min_cm", 8.0)), c.get("max_cm", 60.0))
        a = c.get("smooth", 0.4)
        self.size = want if self.size is None else a * want + (1 - a) * self.size
        lab = ("focused (typing / writing)" if self.size < c.get("focused_below_cm", 18) else
               "hands moving" if self.size < c.get("wide_above_cm", 35) else "large movement")
        ang = 2 * math.degrees(math.atan2(self.size / 2, max(dist_cm, 1.0)))
        return {"blob_cm": round(blob, 1), "jitter_cm": round(jit, 1), "spot_cm": round(self.size, 1),
                "beam_deg": round(ang, 1), "activity": lab, "zoom": self.zoom_for(ang)}

    def zoom_for(self, ang):
        """beam full angle (deg) -> zoom mm, from the measured zoom points."""
        pts = sorted((p["zoom"], 2 * math.degrees(math.atan2(p["d_cm"] / 2, p["h_cm"]))) for p in self.c.get("zoom_points", []))
        if len(pts) >= 2:
            angs = [a for _, a in pts]
            i0, i1 = angs.index(min(angs)), angs.index(max(angs))
            br = pts[i0:i1 + 1] if i1 >= i0 else pts[i1:i0 + 1][::-1]
            zs, run, As = [], -1.0, []
            for z, a in br:  # cumulative max: monotonic angle along the branch
                run = max(run, a)
                zs.append(z)
                As.append(run)
            if len(zs) == 1 or As[-1] == As[0]:
                return zs[0]
            return float(np.interp(ang, As, zs))
        (z0, a0), (z1, a1) = self.c.get("zoom_cal", [[39.0, 40.0], [61.67, 15.0]])
        if a1 == a0:
            return z0
        t = (ang - a0) / (a1 - a0)
        return z0 + min(max(t, 0.0), 1.0) * (z1 - z0)
