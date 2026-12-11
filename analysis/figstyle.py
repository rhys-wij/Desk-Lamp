"""Shared look for the appendix figures (same as the report figures)."""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
APPX = os.path.join(ROOT, "appendix", "figures")
BLUE = "#257de0"
GREYS = ["#444444", "#888888", "#bbbbbb"]
W1, W2 = 3.5, 7.0  # single / double column, inches


def style():
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 8, "axes.titlesize": 8,
        "axes.labelsize": 8, "xtick.labelsize": 7, "ytick.labelsize": 7,
        "legend.fontsize": 7, "axes.spines.top": False, "axes.spines.right": False,
        "axes.grid": True, "grid.color": "#dddddd", "grid.linewidth": 0.5,
        "savefig.dpi": 300,
    })


def save(fig, name):
    os.makedirs(APPX, exist_ok=True)
    path = os.path.join(APPX, name)
    fig.savefig(path, bbox_inches="tight")
    print("wrote", os.path.relpath(path, ROOT))
    return path
