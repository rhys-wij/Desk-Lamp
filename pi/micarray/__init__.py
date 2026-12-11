"""Mic array helpers: Pico serial, frame capture, per-slot bits, 40 kHz envelopes, session folders."""
import datetime
import glob
import json
import os
import sys
import time

import numpy as np
import serial
from scipy import signal

from .protocol import HEADER_LEN, crc_ok, read_frame

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))  # repo root (pi/micarray -> ..)
PDM_HZ = 3_125_000
WORD_HZ = 2 * PDM_HZ  # BOTH-edge: two words per clock
CLOCK_BIT = 27
DATA_PINS = list(range(13))  # GP0-12
POWER_PINS = list(range(16, 20))  # GP16-19 (GP20/21 = transmitter)
CLKTEST_PIN = 13
C_SOUND = 343.0
SLOTS = [(g, e) for g in DATA_PINS for e in "LR"]


def slot_name(gpio, edge):
    return f"GP{gpio}{edge}"


# serial

def open_pico(port=None):
    if port is None:
        ports = sorted(glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/pico"))
        if not ports:
            sys.exit("No Pico serial port found - is the USB plugged in?")
        port = ports[0]
    s = serial.Serial(port, 115200, timeout=2)
    time.sleep(0.2)
    s.reset_input_buffer()
    return s


def cmd(s, line, until=None, timeout=5.0, count=1):
    """Send one command, return reply lines up to the `count`-th starting with
    `until` (default: first line of any kind)."""
    s.reset_input_buffer()
    s.write((line + "\n").encode())
    out, hits, deadline = [], 0, time.monotonic() + timeout
    while time.monotonic() < deadline:
        r = s.readline().decode(errors="replace").strip()
        if not r:
            continue
        out.append(r)
        if r.startswith("ERR"):
            break
        if until is None or r.startswith(until):
            hits += 1
            if hits >= count:
                break
    return out


def capture(s, n_words=48000, trig_word=0, cycles=0, f0=None, f1=None):
    """One CAP frame. Returns (header, raw_bytes, words uint32 array).
    f0 / f1 (Hz, firmware >= 0.2.0): burst tone f0, or linear chirp f0 -> f1; default 40 kHz."""
    s.reset_input_buffer()
    arg = f"CAP {n_words}" + (f" {trig_word} {cycles}" if cycles else "")
    if cycles and f0:
        arg += f" {int(f0)} {int(f1 or f0)}"
    s.write((arg + "\n").encode())
    h, raw = read_frame(s, timeout_s=10)
    payload = raw[HEADER_LEN:]
    if not crc_ok(h, payload):
        raise IOError("frame CRC mismatch")
    return h, raw, np.frombuffer(payload, "<u4")


# per-slot data

def slot_bits(words, gpio, edge):
    """+/-1 bitstream of one slot at PDM_HZ and the word index of each sample."""
    clk = (words >> CLOCK_BIT) & 1
    idx = np.flatnonzero(clk == (0 if edge == "L" else 1))
    idx = idx[idx > 0]  # every sample keeps its preceding (other-edge) word
    bits = ((words[idx] >> gpio) & 1).astype(np.int8)
    return bits, idx


def slot_stats(words, gpio, edge):
    """density, toggle rate and held fraction of one slot (is the mic driving the line?)."""
    bits, idx = slot_bits(words, gpio, edge)
    prev_other = ((words[idx - 1] >> gpio) & 1).astype(np.int8)
    return dict(density=round(float(bits.mean()), 3),
                toggle=round(float((np.diff(bits) != 0).mean()), 3),
                held=round(float((bits == prev_other).mean()), 3),
                band_db=round(band_db(bits), 1))


def band_db(bits, lo=20000, hi=60000):
    """mean PSD (dB) of a slot's bitstream in [lo, hi)."""
    f, P = signal.welch(bits.astype(np.float32) * 2 - 1, fs=PDM_HZ, nperseg=4096)
    with np.errstate(divide="ignore"):
        return float(10 * np.log10(P[(f >= lo) & (f < hi)].mean()))


def classify(st):
    if st["density"] < 0.02:
        return "stuck-0"
    if st["density"] > 0.98:
        return "stuck-1"
    if st["held"] > 0.9:
        return "held"  # no tile drives this edge; partner tile probably fine
    if 0.25 <= st["density"] <= 0.75 and st["toggle"] > 0.2:
        if st.get("band_db", -200) > -100:
            return "noise"  # toggling but not noise-shaped: clock problem (ringing / timing)
        return "alive"
    return "odd"


def envelope(x, f0=40000, half_bw=5000):
    x = x.astype(np.float32) * 2 - 1
    sos = signal.butter(4, [f0 - half_bw, f0 + half_bw], btype="bandpass", fs=PDM_HZ, output="sos")
    env = np.abs(signal.hilbert(signal.sosfiltfilt(sos, x)))
    return signal.sosfiltfilt(signal.butter(2, 20000, fs=PDM_HZ, output="sos"), env)


def burst_metrics(words, gpio, edge, trig_word, win_us=(0, 1500)):
    """40 kHz envelope around a burst: peak_db over the floor, first_us at 20 dB over it."""
    bits, idx = slot_bits(words, gpio, edge)
    t_us = (idx - trig_word) / WORD_HZ * 1e6
    env = envelope(bits)
    pre = (t_us < -100) & (t_us > t_us[0] + 300)
    win = (t_us >= win_us[0]) & (t_us <= win_us[1])
    floor = float(np.median(env[pre])) + 1e-9
    peak = float(env[win].max())
    over = np.flatnonzero(win & (env > floor * 10))
    return dict(floor=floor, peak_db=round(20 * np.log10(peak / floor), 1),
                first_us=None if len(over) == 0 else round(float(t_us[over[0]]), 1),
                peak_us=round(float(t_us[win][np.argmax(env[win])]), 1))


def ensure_clean(s, slots=None, tries=5, n_words=32000):
    """power-cycle until every slot is a noise-shaped PDM stream. Returns (ok, attempts, bad_slots)."""
    slots = slots or [slot_name(g, e) for g, e in SLOTS]
    bad = []
    for i in range(1, tries + 1):
        cmd(s, "POWER CYCLE", timeout=3)
        _, _, w = capture(s, n_words)
        bad = [k for k in slots if band_db(slot_bits(w, int(k[2:-1]), k[-1])[0]) > -100]
        if not bad:
            return True, i, []
    return False, tries, bad


# sessions

def new_session(tag):
    d = os.path.join(ROOT, "sessions", f"{datetime.datetime.now():%Y-%m-%d_%H%M%S}_{tag}")
    os.makedirs(os.path.join(d, "derived"), exist_ok=True)
    return d


def write_session_docs(d, status, what, setup, results, caveats, files, use, index_summary, summary=None):
    """DESCRIPTION.md + sessions/INDEX.md row (+ summary.json) for one session."""
    name = os.path.basename(d)
    with open(os.path.join(d, "DESCRIPTION.md"), "w") as f:
        f.write(f"# {name}\n\n**Status:** {status}\n\n**What this is:** {what}\n\n**Setup:** {setup}\n\n"
                f"**Results:** {results}\n\n**Caveats:** {caveats}\n\n**Files:** {files}\n\n"
                f"**Use for the report:** {use}\n")
    if summary is not None:
        with open(os.path.join(d, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2, default=str)
    idx = os.path.join(ROOT, "sessions", "INDEX.md")
    with open(idx, "a") as f:
        f.write(f"| {name} | {status.split('.')[0]} | {index_summary} |\n")
