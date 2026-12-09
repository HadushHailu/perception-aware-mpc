"""Standalone scientific figures from saved estimator-study analysis JSON."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


COLORS = {"F-N": "#666666", "F-D": "#d88a12", "A-P": "#087f8c", "A-VB": "#a23b72"}


def plot(folder):
    folder = Path(folder)
    report = json.loads((folder / "analysis.json").read_text())
    curves = json.loads((folder / "curves.json").read_text())
    reliability = json.loads((folder / "reliability.json").read_text())
    out = folder / "figures"
    out.mkdir(exist_ok=False)
    plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False, "svg.fonttype": "none"})
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    entries = [row for row in curves if row["condition"] == "S2"]
    for row in entries:
        times = np.array(row["time_s"])
        mask = times >= 1.
        for ax, field in zip(axes.flat, ["coverage95", "rmse_mm", "mean_volume95_mm3", "median_noise_scale"]):
            values = row["coverage"]["0.95"] if field == "coverage95" else row[field]
            ax.plot(times[mask], np.asarray(values)[mask], label=row["method"], color=COLORS[row["method"]], linewidth=1.8)
    axes[0, 0].axhline(.95, color="black", linestyle="--", linewidth=1, label="Nominal 95%")
    axes[0, 0].set_ylim(0, 1.03)
    times = np.array(entries[0]["time_s"])
    injected = np.where((times >= 4.) & (times < 7.), 16., 1.)
    axes[1, 1].step(times, injected, where="post", color="black", linestyle="--", linewidth=1, label="Injected (evaluator only)")
    titles = ["Joint position coverage across 300 seeds", "Position estimation error", "Uncertainty-region size", "Noise adaptation"]
    labels = ["Empirical coverage", "RMSE (mm)", "Mean 95% ellipsoid volume (mm³)", "Median variance scale / VB channel mean"]
    for ax, title, label in zip(axes.flat, titles, labels):
        ax.axvspan(4, 7, color="#e7b649", alpha=.15)
        ax.axvspan(5, 6.2, color="#53769a", alpha=.22)
        ax.set(xlabel="Simulated capture time (s)", ylabel=label, title=title, xlim=(1, 11.9))
        ax.grid(alpha=.2)
    axes[0, 0].legend(fontsize=8, loc="lower right")
    axes[1, 1].legend(fontsize=8, loc="upper right")
    fig.suptitle("S2: noise increase [4,7) s and camera outage [5,6.2) s\nSynthetic estimator-only study; no robot trajectory", fontsize=12)
    for suffix in ("png", "svg"):
        fig.savefig(out / f"S2_evolution.{suffix}", dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(12, 4), constrained_layout=True)
    for axis, ax in enumerate(axes):
        maximum = 0.
        for method, color in COLORS.items():
            rows = [r for r in reliability if r["condition"] == "S2" and r["method"] == method and r["axis"] == axis and r["samples"]]
            x = np.array([r["RMV_mm"] for r in rows])
            y = np.array([r["RMSE_mm"] for r in rows])
            ax.plot(x, y, "o-", label=method, color=color, markersize=4)
            if len(x):
                maximum = max(maximum, float(max(x.max(), y.max())))
        ax.plot([0, maximum * 1.05], [0, maximum * 1.05], "k--", linewidth=1)
        ax.set(xlabel="Root mean predicted variance (mm)", ylabel="Observed RMSE (mm)", title=f"Grasp axis {'xyz'[axis]}")
        ax.grid(alpha=.2)
        ax.set_aspect("equal", adjustable="box")
    axes[0].legend(fontsize=8)
    fig.suptitle("S2 uncertainty-conditioned reliability\nDevelopment-frozen bins; repeated samples are grouped by seed for inference", fontsize=11)
    for suffix in ("png", "svg"):
        fig.savefig(out / f"S2_reliability.{suffix}", dpi=180)
    plt.close(fig)
    (out / "render.json").write_text(json.dumps(dict(matplotlib_version=matplotlib.__version__,
        study_id=report["study_id"], source="analysis.json, curves.json, reliability.json", scientific_scope=report["scientific_scope"]), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    plot(parser.parse_args().folder)
