"""Descriptive scientific figures for a single retired-seed admission block."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(directory):
    directory = Path(directory)
    report = json.loads((directory / "report.json").read_text())
    output = directory / "figures"
    output.mkdir(exist_ok=False)
    runs = report["runs"]
    selected = "S2" if any(r["condition"] == "S2" for r in runs) else runs[-1]["condition"]
    colors = {"D-F": "#4c72b0", "D-A": "#55a868", "G-F": "#c44e52", "G-A": "#8172b3"}
    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True, constrained_layout=True)
    for run in runs:
        if run["condition"] != selected:
            continue
        name = run["pipeline"]
        case = directory / selected / name
        with gzip.open(case / "calibration_updates.json.gz", "rt") as stream:
            rows = [r for r in json.load(stream) if r["held"]]
        belief = [r for r in json.loads((case / "belief.json").read_text()) if r["held"]]
        times = [r["time_s"] for r in rows]
        style = dict(color=colors[name], label=name, lw=1.35)
        axes[0].plot(times, [np.sqrt(r["squared_error_m2"]) * 1000 for r in rows], **style)
        axes[1].plot(times, [r["nees"] for r in rows], **style)
        if (case / "noise_adaptation.json").exists():
            scale_rows = json.loads((case / "noise_adaptation.json").read_text())["grasp"]
            st = np.array([r["capture_time_s"] for r in scale_rows])
            scales = [1. if not len(st) or t < st[0] else scale_rows[max(0, np.searchsorted(st, t + 1e-8, side="right") - 1)]["variance_scale"] for t in times]
        else:
            scales = np.ones(len(times))
        axes[2].plot(times, scales, **style)
        axes[3].plot([r["time_s"] for r in belief],
                     [max(v for m in r["object_constraint_tightening_m"] for v in m) * 1000 for r in belief], **style)
    axes[1].axhline(7.814727903, color="black", ls="--", lw=1, label="95% 3D threshold")
    for ax, label in zip(axes, ("Position error (mm)", "Position NEES", "Learned R scale", "Max recorded margin (mm)")):
        ax.set_ylabel(label)
        ax.grid(alpha=.2)
        if selected != "S0":
            ax.axvspan(4, 7, color="#e2b24e", alpha=.15)
            if selected == "S2":
                ax.axvspan(5, 6.2, color="gray", alpha=.2)
    axes[0].legend(ncol=4)
    axes[1].set_yscale("log")
    axes[1].text(.99, .96, "Dashed: nominal 95% threshold", transform=axes[1].transAxes,
                 ha="right", va="top", fontsize=9)
    axes[-1].set_xlabel("Simulation time (s); held-object updates only")
    fig.suptitle(f"{selected}: retired seed 901/1001 — descriptive admission evidence\nSynthetic camera poses; world P includes encoder floor; physics pauses during solves\nAmber: increased noise; gray: scheduled camera outage", fontsize=11)
    for ext in ("png", "svg"):
        fig.savefig(output / f"{selected}_evolution.{ext}", dpi=180)
    plt.close(fig)
    labels = [r["condition"] + "\n" + r["pipeline"] for r in runs]
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True, constrained_layout=True)
    for ax, field, ylabel in zip(axes,
            ("placement_error_xy_mm", "minimum_forbidden_clearance_mm", "optimizer_timing"),
            ("Placement error (mm)", "Min forbidden clearance (mm)", "Optimizer p95 (ms)")):
        values = [r[field]["p95_ms"] if field == "optimizer_timing" else r[field] or 0 for r in runs]
        ax.bar(np.arange(len(runs)), values, color=[colors[r["pipeline"]] for r in runs])
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", alpha=.2)
    axes[0].axhline(10, color="black", ls="--", lw=1)
    axes[1].axhline(1, color="black", ls="--", lw=1)
    axes[-1].set_xticks(np.arange(len(runs)), labels)
    fig.suptitle("Admission outcomes — one retired seed pair, no population ranking\nZero optimizer rejections; dashed lines: 10 mm placement and 1 mm clearance gates", fontsize=12)
    for ext in ("png", "svg"):
        fig.savefig(output / f"outcomes.{ext}", dpi=180)
    plt.close(fig)
    digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    (output / "render.json").write_text(json.dumps(dict(source_sha256=digest(Path(__file__)),
        report_sha256=digest(directory / "report.json"), matplotlib=matplotlib.__version__,
        scope="Single retired-seed admission; no error bars, inferential comparison or new robot executions"), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    plot(parser.parse_args().directory)
