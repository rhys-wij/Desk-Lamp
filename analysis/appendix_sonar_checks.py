"""A9: synthetic-echo phase test and hand coherence, from analysis/figures/sonar_study/diag.json.

    .venv/bin/python analysis/appendix_sonar_checks.py -> appendix/figures/A9_sonar_checks.png
"""
import collections
import json
import os

import numpy as np

from figstyle import BLUE, GREYS, ROOT, W2, plt, save, style

DIAG = os.path.join(ROOT, "analysis", "figures", "sonar_study", "diag.json")


def main():
    style()
    d = json.load(open(DIAG))
    print("diag.json keys:", {k: len(v) for k, v in d.items()})

    fig, (a, b) = plt.subplots(1, 2, figsize=(W2, 2.6), gridspec_kw={"width_ratios": [1, 1.2]})

    # left: synthetic echo
    labels = ["0", "10", "20", "30", "45", "60", "90", "random"]
    keys = [0, 10, 20, 30, 45, 60, 90, "uniform"]
    for meth, col, mk in (("das", GREYS[1], "s"), ("mvdr", BLUE, "o")):
        y = [next(s["median_cm"] for s in d["synthetic"] if s["phase_err_deg"] == k and s["method"] == meth)
             for k in keys]
        a.plot(range(len(keys)), y, marker=mk, ms=3.5, lw=1, color=col, label=meth.upper())
        print(f"synthetic {meth}:", dict(zip(labels, y)))
    a.set_yscale("log")
    a.set_xticks(range(len(keys)), labels)
    a.set_xlabel("added per-mic phase error (deg)")
    a.set_ylabel("median position error (cm)")
    a.set_yticks([1, 3, 10, 30], ["1", "3", "10", "30"])
    a.axhline(0.9, color=GREYS[2], lw=0.6, ls=":")
    a.text(7, 0.82, "0.9 cm with no added error", fontsize=6.5, color=GREYS[0], va="top", ha="right")
    a.set_ylim(0.6, 45)
    a.legend(frameon=False, loc="upper left", bbox_to_anchor=(0, 0.85))
    a.set_title("Synthetic point echo through the real pipeline")

    # right: hand coherence per session
    by = collections.defaultdict(list)
    for r in d["coherence"]:
        by[r["session"]].append(r)
    sess = sorted(by)
    rng = np.random.default_rng(0)
    for i, s in enumerate(sess):
        ft = np.array([r["focus_true"] for r in by[s]])
        fr = np.array([r["focus_random_med"] for r in by[s]])
        b.scatter(i - 0.12 + rng.uniform(-0.06, 0.06, len(ft)), ft, s=3, color=BLUE, alpha=0.35, lw=0)
        b.scatter(i + 0.12 + rng.uniform(-0.06, 0.06, len(fr)), fr, s=3, color=GREYS[1], alpha=0.35, lw=0)
        b.plot([i - 0.25, i + 0.01], [np.median(ft)] * 2, color=BLUE, lw=1.5)
        b.plot([i - 0.01, i + 0.25], [np.median(fr)] * 2, color=GREYS[0], lw=1.5)
        print(f"coherence {s}: n={len(ft)} hand median {np.median(ft):.3f}, random median {np.median(fr):.3f}, "
              f"true beats random {np.mean([r['true_beats_random'] for r in by[s]]):.2f}")
    b.axhspan(0.82, 0.90, color=GREYS[2], alpha=0.5, lw=0)
    b.text(len(sess) - 0.5, 0.86, "desk echo 0.82–0.90", ha="right", va="center", fontsize=6.5)
    b.axhline(0.58, color=GREYS[0], lw=0.8, ls="--")
    b.text(len(sess) - 0.5, 0.60, "desk, shuffled mics 0.58", ha="right", va="bottom", fontsize=6.5)
    b.set_xticks(range(len(sess)), [s[11:17] for s in sess], rotation=0)
    b.set_xlabel("session (start time)")
    b.set_ylabel("focus (plane-wave coherence)")
    b.set_ylim(0, 1)
    b.scatter([], [], s=8, color=BLUE, label="hand at camera position")
    b.scatter([], [], s=8, color=GREYS[1], label="random desk points")
    b.legend(frameon=False, loc="upper right", bbox_to_anchor=(1, 0.56))
    b.set_title("Echo coherence")

    fig.suptitle("Checks: code and array are fine; the hand's echo is incoherent", y=1.02)
    fig.tight_layout()
    save(fig, "A9_sonar_checks.png")


if __name__ == "__main__":
    main()
