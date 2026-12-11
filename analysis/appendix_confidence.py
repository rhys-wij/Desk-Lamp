"""A8: MVDR confidence vs position error, per ping.

    .venv/bin/python analysis/appendix_confidence.py -> appendix/figures/A8_confidence_vs_error.png
"""
import csv
import os

import numpy as np

from figstyle import BLUE, GREYS, ROOT, W1, plt, save, style

CSV = os.path.join(ROOT, "analysis", "figures", "sonar_study", "per_ping.csv")


def load(variant):
    out = []
    for r in csv.DictReader(open(CSV)):
        if r["variant"] != variant:
            continue
        try:
            c, e = float(r["conf"]), float(r["err_cm"])
        except ValueError:
            continue
        if np.isfinite(c) and np.isfinite(e):
            out.append((c, e))
    return np.array(out)


def quarters(a):
    """Median error of the most and least confident quarter, by rank."""
    o = a[np.argsort(-a[:, 0])]
    n = len(o) // 4
    return np.median(o[:n, 1]), np.median(o[-n:, 1]), n


def main():
    style()
    mv = load("MVDR / Capon")
    das = load("live v6 (diff1, live gates, DAS-rel)")
    top, bot, n = quarters(mv)
    dtop, dbot, _ = quarters(das)
    q = np.quantile(mv[:, 0], [0.25, 0.75])
    print(f"MVDR pings {len(mv)}: most confident quarter (n={n}) median {top:.1f} cm, "
          f"least confident {bot:.1f} cm; all {np.median(mv[:, 1]):.1f} cm")
    print(f"live DAS-rel: most confident quarter {dtop:.1f} cm, least {dbot:.1f} cm")

    fig, ax = plt.subplots(figsize=(W1, 2.6))
    ax.scatter(mv[:, 0], mv[:, 1], s=5, color=GREYS[1], alpha=0.6, lw=0, label="MVDR ping")
    for lo, hi, med, lab in ((q[1], mv[:, 0].max(), top, "most confident ¼"), (mv[:, 0].min(), q[0], bot, "least confident ¼")):
        ax.plot([lo, hi], [med, med], color=BLUE, lw=2)
        ax.text(np.sqrt(lo * hi), med + 1.5, f"{lab}\n{med:.1f} cm", ha="center", va="bottom", fontsize=6.5,
                color=BLUE, bbox=dict(facecolor="white", edgecolor="none", alpha=0.8, pad=1))
    ax.axvline(q[0], color=GREYS[2], lw=0.6, ls=":")
    ax.axvline(q[1], color=GREYS[2], lw=0.6, ls=":")
    ax.set_xscale("log")
    ax.set_xticks([1, 2, 3, 5, 10], ["1", "2", "3", "5", "10"])
    ax.set_xlabel("MVDR image sharpness (peak / median, log)")
    ax.set_ylabel("error vs camera (cm)")
    ax.set_ylim(0, min(80, mv[:, 1].max() + 5))
    ax.set_title(f"MVDR confidence predicts accuracy ({len(mv)} pings, 6 sessions)")
    save(fig, "A8_confidence_vs_error.png")


if __name__ == "__main__":
    main()
