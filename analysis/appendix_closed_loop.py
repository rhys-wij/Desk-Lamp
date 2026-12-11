"""A11: open-loop step error, and desk error before vs after the closed loop.

    .venv/bin/python analysis/appendix_closed_loop.py -> appendix/figures/A11_closed_loop.png
"""
import ast
import csv
import os

import numpy as np

from figstyle import BLUE, GREYS, ROOT, W2, plt, save, style

T = os.path.join(ROOT, "docs", "tests")
RUNS = [("fbcheck_20261210_190429.csv", "19:04 (before fix)", GREYS[1]),
        ("fbcheck_20261210_194150.csv", "19:41", BLUE)]
FIT = os.path.join(T, "pointcal_fit_2026-12-10_1942_raised.txt")
POSES = os.path.join(T, "pointcal_poses_2026-12-10_1942_raised.csv")
OPEN_LOOP_CM = 11.0  # earlier calibration run, open-loop (step-count) labels


def main():
    style()
    fig, (a, b) = plt.subplots(1, 2, figsize=(W2, 2.6))

    for k, (fn, lab, col) in enumerate(RUNS):
        p = os.path.join(T, fn)
        if not os.path.exists(p):
            continue
        rows = list(csv.DictReader(open(p)))
        for j, ax_name in enumerate(("pan", "tilt")):
            d = np.abs([float(r["diff"]) for r in rows if r["axis"] == ax_name])
            x = j + (k - 0.5) * 0.3
            a.scatter(np.full(len(d), x) + np.linspace(-0.05, 0.05, len(d)), d, s=10, color=col,
                      label=lab if j == 0 else None)
            a.plot([x - 0.1, x + 0.1], [np.median(d)] * 2, color=col, lw=1.5)
            print(f"{fn} {ax_name}: n={len(d)} median {np.median(d):.2f} deg, max {d.max():.2f} deg")
    a.set_xticks([0, 1], ["pan", "tilt"])
    a.set_xlim(-0.6, 1.6)
    a.set_ylabel("|step count − IMU| per move (deg)")
    a.set_title("Open-loop error the IMU loop removes")
    a.legend(frameon=False)

    txt = open(FIT).read()
    err = np.array(ast.literal_eval(txt.split("per pose err")[1].strip().splitlines()[0]))
    tilt = np.array([float(r["tilt"]) for r in csv.DictReader(open(POSES))])
    graze = (tilt < -55) & (err > 20)  # the 4 grazing outliers the robust fit discarded
    fit_med = float(txt.split("median")[1].split("cm")[0])
    keep = err[~graze]
    print(f"pointcal fit: {len(err)} poses, {graze.sum()} grazing (tilt {sorted(set(np.round(tilt[graze])))}), "
          f"errors {err[graze].tolist()} cm")
    print(f"median all {np.median(err):.1f} cm, median excl. grazing {np.median(keep):.1f} cm, "
          f"75th pct excl. {np.percentile(keep, 75):.1f} cm; fit file header: {txt.splitlines()[0]}")

    rng = np.random.default_rng(0)
    b.bar(0, OPEN_LOOP_CM, width=0.5, color=GREYS[2])
    b.text(0, OPEN_LOOP_CM + 0.4, f"{OPEN_LOOP_CM:.1f} cm\n(median)", ha="center", va="bottom", fontsize=6.5)
    b.scatter(1 + rng.uniform(-0.12, 0.12, len(keep)), keep, s=10, color=BLUE)
    b.plot([0.75, 1.25], [fit_med] * 2, color=BLUE, lw=1.5)
    b.text(1.3, fit_med, f"median {fit_med:.1f} cm\n(fit; dots rounded\nto 1 cm)", va="center", fontsize=6.5, color=BLUE)
    top = 16
    for e in err[graze]:
        b.scatter(1 + rng.uniform(-0.12, 0.12), top - 0.6, marker="^", s=14, color=GREYS[0])
    b.text(1, top + 0.2, f"{graze.sum()} grazing poses at tilt −57° ({err[graze].min():.0f}–{err[graze].max():.0f} cm), excluded",
           ha="center", va="bottom", fontsize=6.5, color=GREYS[0])
    b.set_ylim(0, top + 2.5)
    b.set_xlim(-0.5, 2.0)
    b.set_xticks([0, 1], ["open loop\n(labels from steps)", f"closed loop\n({len(err)} poses, 19:42)"])
    b.set_ylabel("spot error on the desk (cm)")
    b.set_title("Pointing error before vs after the closed loop")

    fig.tight_layout()
    save(fig, "A11_closed_loop.png")


if __name__ == "__main__":
    main()
