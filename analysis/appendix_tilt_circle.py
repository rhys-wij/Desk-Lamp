"""A12: head IMU gravity vector over the tilt sweep (circle fit; normal = hinge axis).

    .venv/bin/python analysis/appendix_tilt_circle.py -> appendix/figures/A12_tilt_circle.png
"""
import csv
import os

import numpy as np

from figstyle import BLUE, GREYS, ROOT, W1, plt, save, style

T = os.path.join(ROOT, "docs", "tests")
RUNS = [("fbcal_20261210_190142.csv", "19:01", GREYS[1], "s"),
        ("fbcal_20261210_193911.csv", "19:39 (raised)", BLUE, "o")]
EXTRA = "fbcal_samples_2026-12-10.csv"


def load(fn):
    rows = [r for r in csv.DictReader(open(os.path.join(T, fn))) if r.get("ax") and "/" not in r["ax"]]
    g = np.array([[float(r[k]) for k in ("ax", "ay", "az")] for r in rows])
    return g, np.array([float(r["tilt_label"]) for r in rows]), np.array([float(r["pan_label"]) for r in rows])


def circle(x, y):
    A = np.c_[x, y, np.ones_like(x)]
    D, E, F = np.linalg.lstsq(A, -(x * x + y * y), rcond=None)[0]
    cx, cy = -D / 2, -E / 2
    return cx, cy, np.sqrt(cx * cx + cy * cy - F)


def fit(g):
    """feedback.fit_tilt geometry: returns hinge, in-plane basis, circle, off-plane."""
    _, sv, vt = np.linalg.svd(g - g.mean(0))
    h = vt[-1] / np.linalg.norm(vt[-1])
    u = np.cross(h, [1, 0, 0] if abs(h[0]) < 0.9 else [0, 1, 0])
    u /= np.linalg.norm(u)
    v = np.cross(h, u)
    cx, cy, r = circle(g @ u, g @ v)
    return h, u, v, (cx, cy, r), sv[-1] / np.sqrt(len(g))


def main():
    style()
    fig, ax = plt.subplots(figsize=(W1, 3.1))
    tt = np.linspace(0, 2 * np.pi, 400)
    radii, offs = [], []
    for fn in [r[0] for r in RUNS] + [EXTRA]:
        g, tilt, pan = load(fn)
        h, u, v, (cx, cy, r), off = fit(g)
        print(f"{fn}: {len(g)} samples, {len(set(pan))} pan settings, hinge {np.round(h, 4)}, "
              f"radius {r:.3f} g, centre offset {np.hypot(cx, cy):.3f} g, off-plane {off:.3f} g")
        run = [x for x in RUNS if x[0] == fn]
        if not run:
            continue
        _, lab, col, mk = run[0]
        radii.append(r)
        offs.append(off)
        x, y = g @ u - cx, g @ v - cy  # centred, so the two runs overlay
        ax.plot(r * np.cos(tt), r * np.sin(tt), color=col, lw=0.6, alpha=0.7)
        ax.scatter(x, y, s=12, marker=mk, facecolor="none" if mk == "s" else col, edgecolor=col, lw=0.6,
                   label=f"{lab}: r {r:.3f} g, off-plane {off:.3f} g")
    ax.scatter([0], [0], marker="+", color=GREYS[0], s=30)
    ax.set_aspect("equal")
    ax.set_xlim(-1.15, 1.15)
    ax.set_ylim(-1.15, 1.6)
    ax.legend(frameon=False, loc="upper center", fontsize=6.5)
    ax.set_xlabel("in-plane axis 1 (g)")
    ax.set_ylabel("in-plane axis 2 (g)")
    ax.set_title(f"Head IMU gravity over the tilt sweep; normal = hinge axis\n"
                 f"radius {min(radii):.3f}–{max(radii):.3f} g, off-plane {min(offs):.3f}–{max(offs):.3f} g")
    save(fig, "A12_tilt_circle.png")


if __name__ == "__main__":
    main()
