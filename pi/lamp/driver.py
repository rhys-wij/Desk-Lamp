"""COB driver: current (mA) -> PWM duty, with clamps, slew limit and zero on exit."""
import atexit
import csv
import fcntl
import json
import os
import signal
import sys
import threading
import time

from . import model, pwm

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "lamp.json")
LOG = os.path.join(ROOT, "sessions", "lamp_log.csv")
LOCK = "/tmp/lamp.lock"
CH = ("warm", "cool")
LOG_COLS = ["pi_time_ns", "iso", "brightness", "t", "kelvin_approx", "warm_req_mA", "cool_req_mA",
            "warm_mA", "cool_mA", "duty_w", "duty_c", "clamped", "source", "cal"]


def load_cfg(path=CFG):
    with open(path) as f:
        return json.load(f)


def save_cfg(cfg, path=CFG):
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    os.replace(tmp, path)


class Calib:
    """mA <-> duty % for one channel. I = slope * duty + intercept (intercept < 0: the R6 offset)."""

    def __init__(self, cfg, ch):
        cob = cfg["cobs"][cfg["cob"]]
        self.limit = cob["limit_ma_channel"] if (cfg.get("enabled") or {}).get(ch, True) else 0
        fit = (cfg.get("cal") or {}).get(f"{cfg['cob']}/{ch}")
        if fit and fit.get("r_s_ohm") == cob["r_s_ohm"] and fit.get("slope_ma_per_pct"):
            self.slope, self.icpt, self.src = fit["slope_ma_per_pct"], fit["intercept_ma"], "sweep"
        else:
            v = (cfg.get("v_ref_full") or {}).get(ch)
            self.src = "v_ref measured"
            if not v:
                r2 = cfg.get("r2_ohm") or cfg["r2_worst_ohm"]
                v = cfg["v_gpio"] * r2 / (cfg["r1_ohm"] + r2)
                self.src = "R2 assumed %d" % r2
            self.slope = v / cob["r_s_ohm"] * 1000 / 100  # mA per duty %
            self.icpt = -cob.get("offset_ma", cfg["offset_ma"])
        self.max_duty = 0.0 if self.limit <= 0 else max(0.0, min(100.0, (self.limit - self.icpt) / self.slope))

    def duty(self, ma):
        return 0.0 if ma <= 0 else min(self.max_duty, (ma - self.icpt) / self.slope)

    def ma(self, duty):
        return max(0.0, self.slope * duty + self.icpt)


# zero-on-exit
_open = []


def _zero_everything():
    for lamp in list(_open):
        try:
            lamp._raw_zero()
        except Exception:
            pass
    pwm.zero_all()


def install_safety():
    """Register atexit + signal handlers. Call from the main thread (signal handlers can only be set there)."""
    atexit.register(_zero_everything)
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        prev = signal.getsignal(s)

        def h(sig, frame, prev=prev):
            _zero_everything()
            if callable(prev) and prev not in (signal.SIG_IGN, signal.SIG_DFL):
                return prev(sig, frame)
            sys.exit(128 + sig)

        signal.signal(s, h)


class Lamp:
    def __init__(self, source="cli", cfg=None):
        self.cfg = cfg or load_cfg()
        f = self.cfg["pwm"]["freq_hz"]
        if not 100 <= f <= self.cfg["pwm"]["max_freq_hz"]:
            raise ValueError(f"PWM {f} Hz out of range (mic band starts at 20 kHz; max {self.cfg['pwm']['max_freq_hz']})")
        self._lockf = open(LOCK, "w")
        try:
            fcntl.flock(self._lockf, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("lamp is owned by another process (the service or a CLI hold); stop it or use the API")
        self.source = source
        self.cal = {c: Calib(self.cfg, c) for c in CH}
        cob = self.cfg["cobs"][self.cfg["cob"]]
        self.limit_total = cob["limit_ma_total"]
        self.chip = pwm.find_chip(self.cfg["pwm"]["chip"])
        self.ch = {c: pwm.Channel(self.chip, self.cfg["pwm"]["channel"][c], f) for c in CH}
        self.duty = {c: 0.0 for c in CH}
        self.state = dict(b=None, t=None, warm_mA=0.0, cool_mA=0.0, duty_w=0.0, duty_c=0.0, clamped=False)
        self._mx = threading.Lock()
        _open.append(self)

    # low level
    def _raw_zero(self):
        for c in CH:
            self.ch[c].set(0)
            self.duty[c] = 0.0

    def _write(self, duties):
        for c in CH:
            self.ch[c].set(duties[c] / 100)
            self.duty[c] = duties[c]

    def _ramp(self, target, ramp=True):
        if not ramp:
            return self._write(target)
        frac = self.cfg["ramp_frac_per_100ms"]
        while True:
            nxt, done = {}, True
            for c in CH:
                step = frac * max(self.cal[c].max_duty, 1.0) / 10  # per 10 ms tick
                d = target[c] - self.duty[c]
                nxt[c] = target[c] if abs(d) <= step else self.duty[c] + step * (1 if d > 0 else -1)
                done &= nxt[c] == target[c]
            self._write(nxt)
            if done:
                return
            time.sleep(0.01)

    # public
    def set_current_ma(self, warm, cool, b=None, t=None, source=None, ramp=True, max_duty_override=None):
        req = {"warm": float(warm), "cool": float(cool)}
        ma = {c: min(max(0.0, req[c]), self.cal[c].limit) for c in CH}
        if ma["warm"] + ma["cool"] > self.limit_total:
            k = self.limit_total / (ma["warm"] + ma["cool"])
            ma = {c: ma[c] * k for c in CH}
        clamped = any(abs(ma[c] - req[c]) > 1e-6 for c in CH)
        if clamped:
            print(f"lamp: clamped {req} -> {{warm: {ma['warm']:.1f}, cool: {ma['cool']:.1f}}} mA", file=sys.stderr)
        duty = {c: self.cal[c].duty(ma[c]) for c in CH}
        return self._apply(duty, req, b, t, clamped, source, ramp)

    def set_duty(self, warm, cool, source=None, ramp=True):
        """Raw duty %, still capped at each channel's max_duty."""
        req = {"warm": float(warm), "cool": float(cool)}
        duty = {c: min(max(0.0, req[c]), self.cal[c].max_duty) for c in CH}
        ma = {c: self.cal[c].ma(duty[c]) for c in CH}
        if ma["warm"] + ma["cool"] > self.limit_total:
            k = self.limit_total / (ma["warm"] + ma["cool"])
            duty = {c: self.cal[c].duty(ma[c] * k) for c in CH}
        clamped = any(abs(duty[c] - req[c]) > 1e-6 for c in CH)
        if clamped:
            print(f"lamp: duty clamped {req} -> {{warm: {duty['warm']:.2f}, cool: {duty['cool']:.2f}}} %", file=sys.stderr)
        req_ma = {c: self.cal[c].ma(req[c]) for c in CH}
        return self._apply(duty, req_ma, None, None, clamped, source, ramp)

    def set(self, b, t, source=None, ramp=True):
        w, c = model.mix(self.cfg, b, t)
        return self.set_current_ma(w, c, b=model.clip01(b), t=model.clip01(t), source=source, ramp=ramp)

    def off(self, source=None):
        return self._apply({c: 0.0 for c in CH}, {c: 0.0 for c in CH}, 0.0, None, False, source, ramp=False)

    def _apply(self, duty, req_ma, b, t, clamped, source, ramp):
        with self._mx:
            try:
                self._ramp(duty, ramp)
            except BaseException:
                self._raw_zero()
                raise
            self.state = dict(b=b, t=t, kelvin=None if t is None else model.kelvin(self.cfg, t),
                              warm_mA=round(self.cal["warm"].ma(duty["warm"]), 1),
                              cool_mA=round(self.cal["cool"].ma(duty["cool"]), 1),
                              duty_w=round(duty["warm"], 3), duty_c=round(duty["cool"], 3), clamped=clamped,
                              cal={c: self.cal[c].src for c in CH}, cob=self.cfg["cob"])
            self._log(req_ma, source or self.source)
            return dict(self.state)

    def _log(self, req_ma, source):
        s, now = self.state, time.time_ns()
        row = [now, time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(now / 1e9)) + ".%03d" % (now // 1_000_000 % 1000),
               s["b"], s["t"], s["kelvin"], round(req_ma["warm"], 1), round(req_ma["cool"], 1),
               s["warm_mA"], s["cool_mA"], s["duty_w"], s["duty_c"], int(s["clamped"]), source,
               "/".join(self.cal[c].src for c in CH)]
        os.makedirs(os.path.dirname(LOG), exist_ok=True)
        new = not os.path.exists(LOG)
        with open(LOG, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(LOG_COLS)
            w.writerow(row)

    def close(self):
        self._raw_zero()
        if self in _open:
            _open.remove(self)
        self._lockf.close()
