"""SIMULATED far-field beam patterns: 20-mic spiral vs 5 x 4 grid.

    .venv/bin/python sim/array_beam_patterns.py -> sim/figures/A2_spiral_vs_grid.png
"""
import csv
import os
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "sim", "figures", "A2_spiral_vs_grid.png")
C = 343.0
BLUE = "#257de0"
NU = 801  # u-v grid points per axis


def style():
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 8, "axes.titlesize": 8,
        "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
        "legend.fontsize": 7, "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": "#dddddd", "grid.linewidth": 0.5,
        "savefig.dpi": 300,
    })


def spiral():
    with open(os.path.join(ROOT, "hardware", "mic_positions_v2.csv")) as f:
        rows = [r for r in csv.DictReader(f)][:20]
    xy = np.array([[float(r["port_x_mm"]), float(r["port_y_mm"])] for r in rows])
    n = np.arange(1, 21)
    r = 8.1 * np.sqrt(n + 4)
    th = np.radians((n - 1) * 137.508)
    rule = np.c_[r * np.cos(th), r * np.sin(th)]
    dev = np.hypot(*(xy - rule).T)
    print(f"spiral: {len(xy)} mics, max |file - rule| = {dev.max():.3f} mm "
          f"(r = 8.1*sqrt(n+4) mm, theta = (n-1)*137.508 deg)")
    return xy / 1000.0


def closest_pair(xy):
    d = np.hypot(*(xy[:, None, :] - xy[None, :, :]).transpose(2, 0, 1))
    return d[np.triu_indices(len(xy), 1)].min()


def grid(pitch):
    gx, gy = np.meshgrid((np.arange(5) - 2) * pitch, (np.arange(4) - 1.5) * pitch)
    return np.c_[gx.ravel(), gy.ravel()]


UV = np.linspace(-1, 1, NU)
U, V = np.meshgrid(UV, UV)
VIS = U**2 + V**2 <= 1
R_UV = np.hypot(U, V)


def power(xy, f):
    """|AF|^2 normalised to 1 at broadside."""
    k = 2 * np.pi * f / C
    ph = k * (np.outer(U[VIS], xy[:, 0]) + np.outer(V[VIS], xy[:, 1]))
    af = np.exp(1j * ph).sum(1) / len(xy)
    p = np.full(U.shape, np.nan)
    p[VIS] = np.abs(af) ** 2
    return p


def mainlobe_radius(p):
    """First null of the azimuthally averaged pattern (in u)."""
    bins = np.linspace(0, 1, 201)
    idx = np.digitize(R_UV[VIS], bins)
    prof = np.array([p[VIS][idx == i].mean() if np.any(idx == i) else np.nan
                     for i in range(1, len(bins))])
    for i in range(1, len(prof) - 1):
        if prof[i] <= prof[i - 1] and prof[i] < prof[i + 1]:
            return bins[i + 1]
    return 0.2


def psl_db(p, r_main):
    out = VIS & (R_UV > r_main)
    return 10 * np.log10(np.nanmax(p[out]))


def beamwidth_deg(p):
    """Full -3 dB width, from the radius where the mean radial cut falls to 0.5."""
    row = p[NU // 2, NU // 2:]  # cut along +u
    col = p[NU // 2:, NU // 2]  # cut along +v
    half = []
    for cut in (row, col):
        i = np.argmax(cut < 0.5)
        half.append(np.interp(0.5, [cut[i], cut[i - 1]], [UV[NU // 2 + i], UV[NU // 2 + i - 1]]))
    return 2 * np.degrees(np.arcsin(np.mean(half)))


def main():
    style()
    sp = spiral()
    pitch = closest_pair(sp)
    print(f"spiral closest pair = {pitch * 1000:.1f} mm -> grid pitch")
    gr = grid(pitch)

    res = {}
    freqs = np.linspace(36e3, 44e3, 9)
    for name, xy in (("grid", gr), ("spiral", sp)):
        p40 = power(xy, 40e3)
        rm = mainlobe_radius(p40)
        band = np.mean([power(xy, f) for f in freqs], axis=0)
        res[name] = dict(p40=p40, rm=rm, psl40=psl_db(p40, rm),
                         pslband=psl_db(band, mainlobe_radius(band)), bw=beamwidth_deg(p40))
        print(f"{name:6s}: PSL 40 kHz = {res[name]['psl40']:+.1f} dB, "
              f"PSL 36-44 kHz = {res[name]['pslband']:+.1f} dB, "
              f"-3 dB beam = {res[name]['bw']:.1f} deg, main-lobe null at u = {rm:.3f}")

    fig = plt.figure(figsize=(7, 2.6))
    # explicit [left, bottom, width, height] so equal-aspect panels don't collide
    rects = [[0.07, 0.15, 0.26, 0.7], [0.36, 0.15, 0.26, 0.7], [0.635, 0.15, 0.012, 0.7], [0.8, 0.2, 0.2, 0.6]]
    for j, (name, lab) in enumerate((("grid", "5 × 4 grid"), ("spiral", "20-mic spiral"))):
        ax = fig.add_axes(rects[j])
        db = 10 * np.log10(np.clip(res[name]["p40"], 1e-2, None))
        im = ax.imshow(db, extent=[-1, 1, -1, 1], origin="lower", cmap="Greys_r", vmin=-20, vmax=0)
        ax.add_patch(plt.Circle((0, 0), 1, fill=False, lw=0.5, color="#888888"))
        ax.set_title(f"{lab}: PSL {res[name]['psl40'] + 0:.1f} dB".replace("-0.0", "0.0"), color=BLUE if name == "spiral" else "black")
        ax.set_xlabel("u = sin θ cos φ")
        ax.set_xticks([-1, 0, 1])
        ax.set_yticks([-1, 0, 1])
        if j == 0:
            ax.set_ylabel("v = sin θ sin φ")
        else:
            ax.set_yticklabels([])
        ax.set_aspect("equal")
        ax.grid(False)
    cb = fig.colorbar(im, cax=fig.add_axes(rects[2]))
    cb.set_label("dB")
    cb.set_ticks([-20, -10, 0])

    ax = fig.add_axes(rects[3])
    ax.scatter(gr[:, 0] * 1000, gr[:, 1] * 1000, s=9, color="#999999", label="grid")
    ax.scatter(sp[:, 0] * 1000, sp[:, 1] * 1000, s=9, color=BLUE, label="spiral")
    ax.set_aspect("equal")
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title(f"Layouts (pitch {pitch * 1000:.1f} mm)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.28), ncol=2, frameon=False)

    fig.suptitle("SIMULATED far-field array factor, broadside, 40 kHz "
                 f"(36–44 kHz PSL: spiral {res['spiral']['pslband']:.1f} dB, "
                 f"grid {res['grid']['pslband']:.1f} dB)", y=1.02)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    fig.savefig(OUT, bbox_inches="tight")
    dst = os.path.join(ROOT, "appendix", "figures", os.path.basename(OUT))
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy(OUT, dst)
    print("wrote", os.path.relpath(OUT, ROOT), "and", os.path.relpath(dst, ROOT))


if __name__ == "__main__":
    main()
