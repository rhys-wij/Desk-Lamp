"""Pan/tilt range allowed for automatic head moves (hardware/envelope.json)."""
import json
import os
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ENV = os.path.join(ROOT, "hardware", "envelope.json")


def load_envelope():
    try:
        with open(ENV) as f:
            e = json.load(f)
        return e if e.get("pan") and e.get("tilt") else None
    except (OSError, ValueError):
        return None


def save_envelope(pan, tilt, who="Control page"):
    e = {"pan": [float(min(pan)), float(max(pan))], "tilt": [float(min(tilt)), float(max(tilt))],
         "approved": f"{time.strftime('%Y-%m-%d %H:%M')} ({who})"}
    tmp = ENV + ".tmp"
    with open(tmp, "w") as f:
        json.dump(e, f, indent=2)
        f.write("\n")
    os.replace(tmp, ENV)
    return e


def clamp(axis, lo, hi):
    """intersect [lo, hi] with the approved envelope; RuntimeError if there is no approved envelope"""
    e = load_envelope()
    if e is None:
        raise RuntimeError("no approved auto-motion envelope: approve one on the Control page first")
    a, b = e[axis]
    lo, hi = max(lo, a), min(hi, b)
    if hi <= lo:
        raise RuntimeError(f"{axis}: the soft limits and the approved envelope {e[axis]} don't overlap")
    return lo, hi
