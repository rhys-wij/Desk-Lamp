"""28BYJ-48 steppers: two ULN2003 boards and one A4988. Coils are released after each move unless hold=True."""
import atexit
import csv
import json
import os
import signal
import subprocess
import sys
import time

import lgpio

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CFG = os.path.join(ROOT, "hardware", "motors.json")
LOG = os.path.join(ROOT, "sessions", "motor_log.csv")
HALF = [(1, 0, 0, 0), (1, 1, 0, 0), (0, 1, 0, 0), (0, 1, 1, 0), (0, 0, 1, 0), (0, 0, 1, 1), (0, 0, 0, 1), (1, 0, 0, 1)]


def load_cfg():
    with open(CFG) as f:
        return json.load(f)


_h = None
_open = []


def chip(cfg):
    global _h
    if _h is None:
        _h = lgpio.gpiochip_open(cfg["gpiochip"])
    return _h


def pin_levels(cfg):
    """(low pins, high pins) for the fully released state"""
    low = [p for m in cfg["uln"].values() for p in m["pins"]] + [m["en"] for m in cfg["uln"].values() if m.get("en") is not None]
    if not cfg["a4988"].get("enabled", True):
        return low, []
    return low + [cfg["a4988"]["step"], cfg["a4988"]["dir"]], [cfg["a4988"]["en"]]


def release_all(cfg=None):
    """Release every coil, even with no lgpio handle (also used by `motors off`)."""
    cfg = cfg or load_cfg()
    for m in list(_open):
        try:
            m.release()
        except Exception:
            pass
    global _h
    if _h is not None:
        try:
            lgpio.gpiochip_close(_h)
        except Exception:
            pass
        _h = None
    low, high = pin_levels(cfg)
    if low:
        subprocess.run(["pinctrl", "set", ",".join(map(str, low)), "op", "dl"], check=False)
    if high:
        subprocess.run(["pinctrl", "set", ",".join(map(str, high)), "op", "dh"], check=False)


def install_safety(cfg):
    atexit.register(release_all, cfg)
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        prev = signal.getsignal(s)

        def h(sig, frame, prev=prev):
            release_all(cfg)
            if callable(prev) and prev not in (signal.SIG_IGN, signal.SIG_DFL):
                return prev(sig, frame)
            sys.exit(128 + sig)

        signal.signal(s, h)


def log(motor, steps, rate, secs, note=""):
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    new = not os.path.exists(LOG)
    with open(LOG, "a", newline="") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["pi_time_ns", "iso", "motor", "steps", "rate_sps", "secs", "note"])
        w.writerow([time.time_ns(), time.strftime("%Y-%m-%dT%H:%M:%S"), motor, steps, rate, round(secs, 3), note])


class ULN:
    """ULN2003 board (or an L293D used as 4 low-side switches: invert + en), half-step sequence on IN1..IN4."""

    def __init__(self, cfg, n):
        self.cfg, self.name = cfg, f"uln{n}"
        b = cfg["uln"][str(n)]
        self.pins = b["pins"]
        self.invert, self.en = b.get("invert", False), b.get("en")
        self.per_rev = cfg["uln"][str(n)].get("half_steps_per_rev", cfg["half_steps_per_rev"])
        self.max_rate = cfg["rate"]["uln_max"]
        self.h = chip(cfg)
        if self.en is not None:
            lgpio.gpio_claim_output(self.h, self.en, 0)  # outputs off until a move
        lgpio.group_claim_output(self.h, self.pins, [0, 0, 0, 0])
        self.phase, self.pos = 0, 0
        _open.append(self)

    def _out(self, bits):
        if self.invert:
            bits = [1 - b for b in bits]
        self._raw(bits)

    def _raw(self, bits):
        lgpio.group_write(self.h, self.pins[0], sum(b << i for i, b in enumerate(bits)), 0xF)

    def step(self, n, rate=None, hold=False, mode=None, accel=None):
        """n half-steps at rate (half-steps/s). mode: half, full or wave; accel: trapezoidal ramp."""
        r = self.cfg["rate"]
        rate = min(rate or r["uln_default"], self.max_rate)
        mode = mode or r.get("uln_mode", "half")
        accel = r.get("uln_accel", 0) if accel is None else accel
        v0 = min(r.get("uln_start", rate), rate)
        d = 1 if n > 0 else -1
        inc = 1 if mode == "half" else 2
        if inc == 2:  # full = two-coil states (odd entries of HALF), wave = one-coil states (even)
            want = 1 if mode == "full" else 0
            if self.phase % 2 != want:
                self.phase = (self.phase + d) % 8
                self._out(HALF[self.phase])
        ticks, total = abs(n) // inc, abs(n)
        if self.en is not None:
            self._out(HALF[self.phase])  # energise the current phase first, then enable
            lgpio.gpio_write(self.h, self.en, 1)
        t0 = nxt = time.perf_counter()
        try:
            for k in range(ticks):
                self.phase = (self.phase + d * inc) % 8
                self._out(HALF[self.phase])
                self.pos += d * inc
                v = rate
                if accel:
                    done = k * inc
                    v = min(rate, (v0 * v0 + 2 * accel * done) ** 0.5, (v0 * v0 + 2 * accel * (total - done)) ** 0.5)
                nxt += inc / v
                s = nxt - time.perf_counter()
                if s > 0:
                    time.sleep(s)
        finally:
            if not hold:
                self.release()
        secs = time.perf_counter() - t0
        log(self.name, n, rate, secs, f"{mode}{' ramp' if accel else ''}{' hold' if hold else ''}")
        return secs

    def deg(self, a, rate=None, hold=False):
        return self.step(round(a / 360 * self.per_rev), rate, hold)

    def release(self):
        if self.en is not None:
            lgpio.gpio_write(self.h, self.en, 0)  # L293D outputs high-impedance
            self._raw((0, 0, 0, 0))
        else:
            self._out((0, 0, 0, 0))


class A4988:
    """A4988 STEP/DIR/EN (EN active low). STEP pulses timed by lgpio's C thread (no Python jitter)."""

    def __init__(self, cfg):
        a = cfg["a4988"]
        if not a.get("enabled", True):
            raise RuntimeError("A4988 is retired in hardware/motors.json (its pins belong to the L293D)")
        self.cfg, self.name = cfg, "a4988"
        self.step_pin, self.dir_pin, self.en_pin = a["step"], a["dir"], a["en"]
        self.per_rev = cfg["full_steps_per_rev"] * a["microstep"]
        self.max_rate = cfg["rate"]["a4988_max"] * a["microstep"]
        self.h = chip(cfg)
        lgpio.gpio_claim_output(self.h, self.step_pin, 0)
        lgpio.gpio_claim_output(self.h, self.dir_pin, 0)
        lgpio.gpio_claim_output(self.h, self.en_pin, 1)  # disabled
        self.pos = 0
        _open.append(self)

    def step(self, n, rate=None, hold=False):
        rate = min(rate or self.cfg["rate"]["a4988_default"], self.max_rate)
        if n == 0:
            return 0.0
        lgpio.gpio_write(self.h, self.dir_pin, 1 if n > 0 else 0)
        lgpio.gpio_write(self.h, self.en_pin, 0)
        time.sleep(0.002)  # driver wake-up + DIR setup
        half_us = max(2, int(500_000 / rate))
        t0 = time.perf_counter()
        try:
            lgpio.tx_pulse(self.h, self.step_pin, half_us, half_us, 0, abs(n))
            while lgpio.tx_busy(self.h, self.step_pin, lgpio.TX_PWM):
                time.sleep(0.005)
        finally:
            try:
                lgpio.tx_pulse(self.h, self.step_pin, 0, 0)  # stop the pulse train if still running
            except lgpio.error:
                pass  # already finished
            lgpio.gpio_write(self.h, self.step_pin, 0)
            if not hold:
                self.release()
        self.pos += n
        secs = time.perf_counter() - t0
        log(self.name, n, rate, secs, "hold" if hold else "")
        return secs

    def deg(self, a, rate=None, hold=False):
        return self.step(round(a / 360 * self.per_rev), rate, hold)

    def release(self):
        lgpio.gpio_write(self.h, self.en_pin, 1)
