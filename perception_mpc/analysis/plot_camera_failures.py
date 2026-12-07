"""Plot the completed camera noise/dropout study using system matplotlib."""
import json
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR","/tmp/perception_mpc_matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from perception_mpc.paths import ROOT, CONFIG_DIR
STUDY=ROOT/"results/camera_failure_study"
METHODS=["visual-nmpc","belief-fixed","belief-adaptive"]
LABELS=["Visual deterministic","Fixed uncertainty","Adaptive uncertainty"]
COLORS=["#536473","#cd711d","#00848b"]
SCENARIOS=["nominal_sensing","noise_only","dropout_only","noise_and_dropout"]
TITLES=["Nominal","6× noise","1.2 s dropout","Noise + dropout"]


def plot(directory=STUDY,raw_directory=ROOT/"outputs/camera_failure_study",output=ROOT/"outputs/figures"):
    output.mkdir(parents=True,exist_ok=True)
    have_raw=all((raw_directory/"noise_and_dropout/seed_7"/method/name).exists()
                 for method in METHODS for name in ["tracking_evaluation_posthoc.json","belief.json","result.json"])
    summary=json.loads((directory/"summary.json").read_text())
    lookup={(r["scenario"],r["controller"]):r for r in summary}
    fig,axes=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
    x=np.arange(len(SCENARIOS))
    width=.24
    for i,(method,label,color) in enumerate(zip(METHODS,LABELS,COLORS)):
        rows=[lookup[(scenario,method)] for scenario in SCENARIOS]
        axes[0,0].bar(x+(i-1)*width,[r["placement_error_mm_mean"] for r in rows],width,
                      yerr=[r["placement_error_mm_std"] or 0 for r in rows],label=label,color=color,capsize=3)
        axes[0,1].bar(x+(i-1)*width,[r["optimizer_failures_mean"] for r in rows],width,label=label,color=color)
        if not have_raw:
            continue
        path=raw_directory/"noise_and_dropout/seed_7"/method
        errors=json.loads((path/"tracking_evaluation_posthoc.json").read_text())
        beliefs=json.loads((path/"belief.json").read_text())
        axes[1,0].plot([r["time_s"] for r in errors],[1000*r["tracking_error_m"] for r in errors],label=label,color=color)
        result=json.loads((path/"result.json").read_text())
        contacts=result.get("collision_events",[])
        if contacts:
            first=min(event["first_time_s"] for event in contacts)
            value=np.interp(first,[r["time_s"] for r in errors],[1000*r["tracking_error_m"] for r in errors])
            axes[1,0].scatter([first],[value],marker="x",s=65,color=color,zorder=10)
            axes[1,0].annotate("collision",(first,value),xytext=(7,7),textcoords="offset points",fontsize=8,color=color)
        axes[1,1].plot([r["time_s"] for r in beliefs],[1000*max(r["tightening_m"]) for r in beliefs],label=label,color=color)
    reference=lookup.get(("encoder_reference","nmpc"))
    if reference:
        axes[0,0].axhline(reference["placement_error_mm_mean"],ls="--",color="#aaa",label="Encoder-only reference")
    for axis in axes[0]:
        axis.set_xticks(x)
        axis.set_xticklabels(TITLES,fontsize=9)
    axes[0,0].set(title="Placement error: mean ± seed SD (3 trials)",ylabel="Horizontal error [mm]")
    axes[0,1].set(title="Mean failed optimizer updates per episode",ylabel="Failed updates / 140")
    axes[1,0].set(title="Combined stress: object tracking, seed 7",xlabel="Time [s]",ylabel="Reference tracking error [mm]")
    axes[1,1].set(title="Combined stress: planned extra clearance, seed 7",xlabel="Time [s]",ylabel="Added margin [mm]")
    for axis in axes[1] if have_raw else []:
        axis.axvspan(4,7,color="#dec08b",alpha=.18,label="Noise increased")
        axis.axvspan(5,6.2,color="#ab6b6b",alpha=.18,label="Both cameras absent")
    for axis in axes.flat:
        axis.grid(axis="y",alpha=.18)
        handles,_=axis.get_legend_handles_labels()
        if handles:axis.legend(fontsize=8)
    if not have_raw:
        for axis in axes[1]:
            axis.set_axis_off()
            axis.text(.5,.5,"Raw episode histories are not included.\nSee docs/REPRODUCING.md.",
                      ha="center",va="center",transform=axis.transAxes)
    fig.suptitle("Camera noise/dropout pilot — matched seeds, common 10 Hz control",fontsize=14)
    fig.savefig(output/"comparison.png",dpi=160)
    fig.savefig(output/"comparison.svg")
    plt.close(fig)
    print(output/"comparison.png")


if __name__=="__main__":
    plot()
