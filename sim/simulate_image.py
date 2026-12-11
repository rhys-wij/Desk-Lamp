"""SIMULATED 3D echo image (delay-and-sum) of a mug and a book, from the real mic geometry.

    .venv/bin/python sim/simulate_image.py -> sim/figures/A3_simulated_3d_image.png
"""
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy import signal  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
C, F0, FS = 343.0, 40000.0, 390625.0
rng = np.random.default_rng(1)

with open(os.path.join(ROOT, "hardware", "mic_positions_v2.csv")) as f:
    rows = [r for r in csv.DictReader(f) if int(r["mic_id"]) <= 20]
MICS = np.array([[float(r["port_x_mm"]) / 1000, float(r["port_y_mm"]) / 1000, 0.0] for r in rows])

# burst: 20 cycles drive, transducer rings up/down with tau ~0.25 ms (like the measured burst)
t = np.arange(0, 2.0e-3, 1 / FS)
drive = (t < 20 / F0).astype(float)
ring = signal.lfilter([1 - np.exp(-1 / (FS * 2.5e-4))], [1, -np.exp(-1 / (FS * 2.5e-4))], drive)
PULSE = ring * np.sin(2 * np.pi * F0 * t)
N = int(FS * 8e-3)

H = 0.68
# scatterers: (position, amplitude, kind) - 'image' = flat-desk specular via mirror source
desk = [((0, 0, -2 * H), 1.0, "image")]
mug = [((0.15 + 0.04 * np.cos(a), 0.10 + 0.04 * np.sin(a), -H + 0.10), 0.35, "pt") for a in np.linspace(0, 2 * np.pi, 16, endpoint=False)]
book = [((x, y, -H + 0.04), 0.25, "pt") for x in (-0.25, -0.05) for y in (-0.18, -0.03)]  # corners/edges only:
# a flat book off-axis mirrors the ping away from the array, so mostly its edges come back


def simulate(scene, snr_db=45):
    out = np.zeros((len(MICS), N))
    for p, a, kind in scene:
        p = np.array(p)
        for m, mic in enumerate(MICS):
            if kind == "image":
                d, amp = np.linalg.norm(mic - p), a / np.linalg.norm(mic - p)
            else:
                r1, r2 = np.linalg.norm(p), np.linalg.norm(mic - p)
                d, amp = r1 + r2, a * 0.05 / (r1 * r2)
            k = d / C * FS
            i0 = int(k)
            frac_shift = np.interp(np.arange(len(PULSE)) - (k - i0), np.arange(len(PULSE)), PULSE, 0, 0)
            seg = out[m, i0:i0 + len(PULSE)]
            seg += amp * frac_shift[:len(seg)]
    out += rng.normal(0, np.abs(out).max() * 10 ** (-snr_db / 20), out.shape)
    return out


def image(sig, xs, ys, zs):
    an = signal.hilbert(sig, axis=1)
    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    P = np.stack([X, Y, Z], -1)
    r1 = np.linalg.norm(P, axis=-1)
    acc = np.zeros(X.shape, complex)
    for m, mic in enumerate(MICS):
        k = np.clip(np.round((r1 + np.linalg.norm(P - mic, axis=-1)) / C * FS).astype(int), 0, N - 1)
        acc += an[m][k] * r1
    return np.abs(acc)


xs = np.arange(-0.35, 0.351, 0.01)
ys = np.arange(-0.30, 0.301, 0.01)
zs = np.arange(-0.80, -0.399, 0.01)
base = simulate(desk)
scene = simulate(desk + mug + book)
I_full = image(scene, xs, ys, zs)
I_diff = image(scene - base, xs, ys, zs)

plt.rcParams.update({"font.size": 9})
fig = plt.figure(figsize=(14, 9.5))
fig.suptitle("SIMULATED, not measured: what a delay-and-sum 3D image from this 20-mic array looks like\n"
             "Scene (made up): array 68 cm above a desk, a mug (rim at x=15, y=10 cm, 10 cm tall), a book (x=-15, y=-10). "
             "Real geometry and burst shape.", x=0.01, ha="left")


def db(I):
    return 20 * np.log10(I / I.max() + 1e-6)


ext_xy = [xs[0] * 100, xs[-1] * 100, ys[0] * 100, ys[-1] * 100]
ext_xz = [xs[0] * 100, xs[-1] * 100, zs[0] * 100, zs[-1] * 100]
panels = [(I_full, "full echo image"), (I_diff, "minus empty-desk baseline (objects only)")]
for row, (I, name) in enumerate(panels):
    D = db(I)
    ax = fig.add_subplot(2, 3, 3 * row + 1)
    ax.imshow(D.max(2).T, origin="lower", extent=ext_xy, cmap="Blues", vmin=-30, vmax=0)
    ax.set_title(f"top view, {name}\n(max over height)", loc="left")
    ax.set_xlabel("x cm"); ax.set_ylabel("y cm")
    ax.add_patch(plt.Circle((15, 10), 4, fill=False, ls="--", color="#c55a11", lw=1))
    ax.add_patch(plt.Rectangle((-25, -18), 20, 15, fill=False, ls="--", color="#c55a11", lw=1))
    ax = fig.add_subplot(2, 3, 3 * row + 2)
    im = ax.imshow(D.max(1).T, origin="lower", extent=ext_xz, cmap="Blues", vmin=-30, vmax=0, aspect="auto")
    ax.set_title(f"side view, {name}\n(max over y)", loc="left")
    ax.set_xlabel("x cm"); ax.set_ylabel("height z cm (array at 0)")
    ax.axhline(-68, color="#c55a11", ls="--", lw=1)
    fig.colorbar(im, ax=ax, label="dB re image max", shrink=0.8)
    ax = fig.add_subplot(2, 3, 3 * row + 3, projection="3d")
    sel = D > -9
    Xg, Yg, Zg = np.meshgrid(xs, ys, zs, indexing="ij")
    ax.scatter(Xg[sel] * 100, Yg[sel] * 100, Zg[sel] * 100, c=D[sel], cmap="Blues", vmin=-12, vmax=0, s=6)
    ax.scatter(MICS[:, 0] * 100, MICS[:, 1] * 100, MICS[:, 2] * 100, color="#c55a11", s=6)
    ax.set_xlim(-35, 35); ax.set_ylim(-30, 30); ax.set_zlim(-80, 0)
    ax.set_title(f"3D voxels within 9 dB of max\n{name} (orange = mics)", loc="left")
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.view_init(elev=18, azim=-60)

fig.tight_layout()
out = os.path.join(ROOT, "sim", "figures", "A3_simulated_3d_image.png")
os.makedirs(os.path.dirname(out), exist_ok=True)
fig.savefig(out, dpi=300)
import shutil  # noqa: E402
shutil.copy(out, os.path.join(ROOT, "appendix", "figures", os.path.basename(out)))
print(out)
