"""Lamp head joints (pan, tilt, zoom) in joint units, with persistent last-known positions and soft limits."""
import csv
import json
import os
import time

from motors.stepper import ULN, install_safety, load_cfg as load_motor_cfg

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "head.json")
STATE = os.path.join(ROOT, "sessions", "head_state.json")
LOG = os.path.join(ROOT, "sessions", "head_log.csv")


def load_cfg():
    with open(CFG) as f:
        return json.load(f)


import threading as _threading
_STATE_LOCK = _threading.RLock()


def save_json(obj, path):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)


def load_state():
    if os.path.exists(STATE):
        with open(STATE) as f:
            return json.load(f)
    return {"axes": {}, "plugged": {}}


def per_unit(cfg, axis):
    """motor half-steps per joint unit (deg or mm)"""
    a = cfg["axes"][axis]
    hs = a.get("motor_half_steps_per_rev", cfg["motor_half_steps_per_rev"])
    if a["unit"] == "mm":
        return hs * a["gear"] / a["mm_per_barrel_rev"]
    return hs * a["gear"] / 360.0


def log(axis, frm, to, steps, secs, note):
    with _STATE_LOCK:
        _log(axis, frm, to, steps, secs, note)


def _log(axis, frm, to, steps, secs, note):
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    new = not os.path.exists(LOG)
    with open(LOG, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["pi_time_ns", "iso", "axis", "from", "to", "motor_half_steps", "secs", "note"])
        w.writerow([time.time_ns(), time.strftime("%Y-%m-%dT%H:%M:%S"), axis, round(frm, 3), round(to, 3),
                    steps, round(secs, 3), note])


class Head:
    def __init__(self):
        self.cfg = load_cfg()
        self.mcfg = load_motor_cfg()
        self.state = load_state()
        self.boards = {}
        install_safety(self.mcfg)

    def pos(self, axis):
        s = self.state["axes"].get(axis)
        return None if s is None else s["pos"]

    def set_pos(self, axis, value, note, ref=None):
        with _STATE_LOCK:   # goto_many moves axes from threads
            self._set_pos(axis, value, note, ref)

    def _set_pos(self, axis, value, note, ref=None):
        old = self.state["axes"].get(axis) or {}
        ref = old.get("ref", value) if ref is None else ref
        self.state["axes"][axis] = {"pos": round(value, 3), "ref": ref,
                                    "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "note": note}
        save_json(self.state, STATE)

    def board(self, axis):
        b = self.cfg["axes"][axis]["board"]
        plugged = self.state.get("plugged", {}).get(b)
        sharing = [x for x, a in self.cfg["axes"].items() if a["board"] == b]
        if len(sharing) > 1 and plugged != axis:
            raise RuntimeError(f"board {b} is shared by {sharing} and the state says {plugged!r} is plugged in. "
                               f"After swapping the motor plug run: python3 -m head plug {axis}")
        if b not in self.boards:
            self.boards[b] = ULN(self.mcfg, int(b.replace("uln", "")))
        return self.boards[b]

    def move(self, axis, delta, rate=None, ignore_limits=False, force=False, note="move", closed=None):
        """relative move in joint units; closed loop through the beam IMU when calibrated."""
        fb = None
        if closed is not False and not force and axis in ("pan", "tilt") and self.pos(axis) is not None:
            from .feedback import get_feedback
            fb = get_feedback()
        if fb is None or not fb.cfg[axis].get("enabled"):
            return self._move_open(axis, delta, rate, ignore_limits, force, note)
        return (self._move_pan if axis == "pan" else self._move_tilt)(fb, delta, rate, ignore_limits, note)

    def _fb_note(self, axis, frm, to, note):
        """the IMU says the axis is really at `to`: re-label it (limits unchanged) and log it"""
        self.set_pos(axis, to, note)
        log(axis, frm, to, 0, 0.0, note)
        print(f"head: {axis} {note}: {frm:+.2f} -> {to:+.2f}", flush=True)

    def _move_pan(self, fb, delta, rate, ignore_limits, note):
        """pan: gyro-measured rotation per move; re-label only when the IMU says the move fell short"""
        from .feedback import IMUFault, PoseChanged
        c = fb.cfg["pan"]
        target, d, now = self.pos("pan") + delta, delta, self.pos("pan")
        for i in range(c["max_corrections"] + 1):
            p = self.pos("pan")
            try:
                fb.begin()
            except IMUFault as e:
                fb.disable("pan", e)
                return self._move_open("pan", d, rate, ignore_limits, False, note)
            try:
                now = self._move_open("pan", d, rate, ignore_limits, False, note if i == 0 else f"{note} imu-correct")
            except BaseException:
                fb.abort()
                raise
            fb.travel["pan"] += abs(now - p)                    # every move counts towards the runaway allowance
            try:
                rot = fb.end_rotation()
            except IMUFault as e:
                fb.disable("pan", e)
                return now
            except PoseChanged as e:
                fb.skipped += 1
                print(f"head: pan reading skipped ({fb.skipped} in a row): {e}", flush=True)
                if fb.skipped >= 5:
                    fb.disable("pan", "5 unusable IMU readings in a row")
                return now
            fb.skipped = 0
            done, meas = now - p, c["gain"] * rot
            tol = c["tol_deg"] + c["tol_frac"] * abs(done)       # gain is only known to a few %
            lost = (done - meas) * (1 if done >= 0 else -1)     # > 0: fell short (skipped steps / backlash)
            if abs(done - meas) <= tol:
                # carry small shortfalls and correct once they add up
                if lost > 0:
                    fb.pending += done - meas
                if abs(fb.pending) <= c["tol_deg"]:
                    break
                if not fb.budget_ok("pan", fb.pending):
                    fb.disable("pan", f"corrections add up to {fb.relabelled['pan']:.1f} deg over "
                                      f"{fb.travel['pan']:.0f} deg of travel this run: check the head")
                    break
                self._fb_note("pan", now, now - fb.pending, f"imu: small skips add up to {fb.pending:+.2f} deg")
                now, fb.pending = now - fb.pending, 0.0
                d = target - now
                if abs(d) <= c["tol_deg"]:
                    break
                continue
            if lost < 0 or (meas * done < 0 and abs(meas) > tol):
                print(f"head: pan IMU says {meas:+.2f} for a {done:+.2f} move: more than sent, not trusted", flush=True)
                break
            if abs(done) > 2 and abs(meas) < (1 - c["max_rel_err"]) * abs(done):
                # barely moved: motor power off / stalled. Keep the step count (no re-label) and stop trusting it.
                fb.disable("pan", f"sent {done:+.1f} deg, IMU saw {meas:+.2f}: motor power? (position NOT corrected)")
                break
            if not fb.budget_ok("pan", lost):
                fb.disable("pan", f"corrections add up to {fb.relabelled['pan']:.1f} deg over {fb.travel['pan']:.0f} deg "
                                  f"of travel this run: check the head")
                break
            self._fb_note("pan", now, p + meas, f"imu: skipped {done - meas:+.2f} deg")
            now = p + meas
            d = target - now
            if abs(d) <= c["tol_deg"]:
                break
        return now

    def _move_tilt(self, fb, delta, rate, ignore_limits, note):
        """tilt: absolute angle from gravity after the move; bounded re-label, only in the fbcal arm pose"""
        from .feedback import IMUFault, PoseChanged
        c = fb.cfg["tilt"]
        target, d, now = self.pos("tilt") + delta, delta, self.pos("tilt")
        for i in range(c["max_corrections"] + 1):
            start = self.pos("tilt")
            now = self._move_open("tilt", d, rate, ignore_limits, False, note if i == 0 else f"{note} imu-correct")
            fb.travel["tilt"] += abs(now - start)
            time.sleep(fb.cfg["settle_secs"])
            try:
                meas = fb.tilt_now(self.pos("pan"))
            except IMUFault as e:
                fb.disable("tilt", e)
                break
            except PoseChanged as e:
                fb.disable("tilt", e)
                break
            err = meas - now
            if abs(err) <= c["tol_deg"]:
                break
            if abs(err) > c["max_jump_deg"]:
                print(f"head: tilt IMU says {meas:+.2f}, steps say {now:+.2f}: too far apart, not trusted "
                      f"(run `python3 -m head fbsync` if the IMU is right, or re-run fbcal)", flush=True)
                break
            if not fb.budget_ok("tilt", err):
                fb.disable("tilt", f"corrections add up to {fb.relabelled['tilt']:.1f} deg over {fb.travel['tilt']:.0f} deg "
                                   f"of travel this run: check the head")
                break
            self._fb_note("tilt", now, meas, f"imu: off by {err:+.2f} deg")
            now, d = meas, target - meas
            if abs(d) <= c["tol_deg"]:
                break
        return now

    def _move_open(self, axis, delta, rate=None, ignore_limits=False, force=False, note="move"):
        """relative move in joint units, step-counted only; position saved even if interrupted"""
        a = self.cfg["axes"][axis]
        p = self.pos(axis)
        if p is None:
            raise RuntimeError(f"{axis} position unknown: set it with `python3 -m head zero {axis} [value]`")
        target = p + delta
        lo, hi = a["cad_limits"] if ignore_limits else a["soft_limits"]
        if not force and not lo - 1e-3 <= target <= hi + 1e-3:  # a target clamped exactly to a limit must pass (float rounding)
            raise RuntimeError(f"{axis} target {target:.2f} outside {'CAD' if ignore_limits else 'soft'} limits [{lo}, {hi}]")
        k = per_unit(self.cfg, axis)
        n = round(delta * k * a["sign"])
        m = self.board(axis)
        p0, t0 = m.pos, time.perf_counter()
        try:
            m.step(n, rate or a["rate"], hold=a.get("hold", False), mode="half")
        finally:
            done = m.pos - p0
            now = p + done / (k * a["sign"])
            self.set_pos(axis, now, note if done == n else f"{note} INTERRUPTED")
            log(axis, p, now, done, time.perf_counter() - t0, note if done == n else note + " interrupted")
        return now

    def goto_many(self, want, rate=None, closed=None, note="goto"):
        """move several axes at once (pan/tilt closed loop). want = {axis: absolute target}."""
        import threading
        moves = {}
        for ax, v in want.items():
            if v is None:
                continue
            if self.pos(ax) is None:
                raise RuntimeError(f"{ax} position unknown: set it with `python3 -m head zero {ax} [value]`")
            lo, hi = self.cfg["axes"][ax]["soft_limits"]
            if not lo - 1e-3 <= v <= hi + 1e-3:
                raise RuntimeError(f"{ax} target {v:.2f} outside soft limits [{lo}, {hi}]")
            if abs(v - self.pos(ax)) > 1e-3:
                moves[ax] = v - self.pos(ax)
        boards = [self.cfg["axes"][ax]["board"] for ax in moves]
        if len(moves) <= 1 or len(set(boards)) < len(boards):     # nothing to overlap, or a shared board
            for ax in moves:
                self.move(ax, want[ax] - self.pos(ax), rate, note=note, closed=closed)
            return {ax: self.pos(ax) for ax in want}
        for ax in moves:
            self.board(ax)                                         # open the boards here, not in the threads
        fb = None
        if closed is not False and ("pan" in moves or "tilt" in moves):
            from .feedback import get_feedback
            fb = get_feedback()
        from .feedback import IMUFault, PoseChanged
        use_pan = bool(fb and fb.cfg["pan"].get("enabled") and "pan" in moves)
        p0 = {ax: self.pos(ax) for ax in moves}
        if use_pan:
            try:
                fb.begin()
            except IMUFault as e:
                fb.disable("pan", e)
                use_pan = False
        errs = []

        def run(ax):
            try:
                self._move_open(ax, moves[ax], rate, False, False, note + " (together)")
            except BaseException as e:  # noqa: BLE001
                errs.append(e)
        th = [threading.Thread(target=run, args=(ax,)) for ax in moves]
        try:
            for t in th:
                t.start()
            for t in th:
                t.join()
        except BaseException:
            if use_pan:
                fb.abort()
            raise
        if use_pan:
            try:
                tilt_moved = "tilt" in moves and fb.cfg["tilt"].get("hinge")
                rot = fb.end_rotation(fb.cfg["tilt"]["hinge"] if tilt_moved else None)
                c = fb.cfg["pan"]
                now = self.pos("pan")
                done, meas = now - p0["pan"], c["gain"] * rot
                fb.travel["pan"] += abs(done)
                tol = c["tol_deg"] + c["tol_frac"] * abs(done)
                lost = (done - meas) * (1 if done >= 0 else -1)
                if abs(done) > 2 and abs(meas) < (1 - c["max_rel_err"]) * abs(done):
                    fb.disable("pan", f"sent {done:+.1f} deg, IMU saw {meas:+.2f}: motor power? (position NOT corrected)")
                elif abs(done - meas) > tol and lost > 0 and meas * done > 0:
                    if fb.budget_ok("pan", lost):
                        self._fb_note("pan", now, p0["pan"] + meas, f"imu: skipped {done - meas:+.2f} deg (together)")
                    else:
                        fb.disable("pan", "corrections too large a share of the travel this run: check the head")
            except IMUFault as e:
                fb.disable("pan", e)
            except PoseChanged as e:
                print(f"head: pan reading skipped: {e}", flush=True)
        if errs:
            raise errs[0]
        # remainder per axis: tilt is measured absolutely (a 0-step move reads it), pan corrected if it fell short
        for ax in ("pan", "tilt"):
            if ax in moves and fb and fb.cfg[ax].get("enabled"):
                d = want[ax] - self.pos(ax)
                if ax == "tilt" or abs(d) > fb.cfg[ax]["tol_deg"]:
                    self.move(ax, d, rate, note=note + " imu-correct", closed=closed)
        return {ax: self.pos(ax) for ax in want}

    def goto(self, axis, value, rate=None, closed=None):
        if self.pos(axis) is None:
            raise RuntimeError(f"{axis} position unknown: set it with `python3 -m head zero {axis} [value]`")
        return self.move(axis, value - self.pos(axis), rate, note="goto", closed=closed)
