"""Plot saved MPC trajectories with matplotlib (system Python is supported)."""
import argparse
import csv
import json
import os
from pathlib import Path

os.environ.setdefault("MPLCONFIGDIR","/tmp/perception_mpc_matplotlib")
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from perception_mpc.paths import ROOT, CONFIG_DIR


def plot(directories,output):
    fig,axes=plt.subplots(2,2,figsize=(12,8),constrained_layout=True)
    colors=["#596675","#d66a16","#007f86"]
    scene=json.loads((directories[0]/"scene_config.json").read_text())
    for obstacle in scene["obstacles"]:
        pos=np.array(obstacle["position_xy"])
        size=np.array(obstacle["size"][:2])
        axes[0,0].add_patch(Rectangle(pos-size/2,*size,color="#adb5c1",alpha=.65))
    target=scene["target"]
    size=np.array(target["size_xy"])
    axes[0,0].add_patch(Rectangle(np.array(target["position_xy"])-size/2,*size,color="#4fbc6f",alpha=.2))
    for directory,color in zip(directories,colors):
        result=json.loads((directory/"result.json").read_text())
        label=result["controller"].replace("kinematic_nmpc","deterministic MPC").replace("belief-","")+" MPC" if result["controller"]!="kinematic_nmpc" else "deterministic MPC"
        rows=list(csv.DictReader((directory/"trajectory.csv").open()))
        time=np.array([float(row["time_s"]) for row in rows])
        x,y,z=[np.array([float(row["object_"+key]) for row in rows]) for key in ["x","y","z"]]
        axes[0,0].plot(x,y,color=color,label=label,lw=1.6)
        axes[0,1].plot(time,(z-scene["table"]["height"])*100,color=color,label=label)
        path=directory/"belief.json"
        if path.exists():
            beliefs=json.loads(path.read_text())
            bt=np.array([b["time_s"] for b in beliefs])
            margin=np.array([max(b["tightening_m"]) for b in beliefs])
            axes[1,0].plot(bt,margin*1000,color=color,label=label)
            tracking=[np.sqrt(np.linalg.eigvalsh(np.array(b["tracking_covariances"][0]))[-1])*1000 for b in beliefs]
            estimation=[np.sqrt(np.linalg.eigvalsh(np.array(b["future_estimation_covariances"][0]))[-1])*1000 for b in beliefs]
            axes[1,1].plot(bt,tracking,color=color,label=label+" tracking")
            axes[1,1].plot(bt,estimation,color=color,ls="--",alpha=.7,label=label+" estimation")
    axes[0,0].set(title="Object trajectory (XY projection)",xlabel="World X [m]",ylabel="World Y [m]")
    axes[0,0].set_aspect("equal",adjustable="datalim")
    axes[0,1].axhline(max(o["size"][2] for o in scene["obstacles"])*100,color="#999999",ls=":",label="Tallest obstacle")
    axes[0,1].set(title="Object center height",xlabel="Time [s]",ylabel="Above tabletop [cm]")
    axes[1,0].set(title="Maximum planned clearance tightening",xlabel="Time [s]",ylabel="Added margin [mm]")
    axes[1,1].set(title="One-step forecast: distinct covariance blocks",xlabel="Time [s]",ylabel="Largest-axis standard deviation [mm]")
    for axis in [axes[0,1],axes[1,0],axes[1,1]]:
        axis.axvspan(4,7,color="#d9b872",alpha=.13)
        axis.axvspan(5,5.6,color="#b66060",alpha=.13)
    for axis in axes.flat:
        axis.grid(alpha=.18)
        axis.legend(fontsize=8,loc="best")
    fig.suptitle("Integrated MPC pilot — one sensor seed; approximate covariance forecast",fontsize=13)
    output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(output,dpi=160)
    fig.savefig(output.with_suffix(".svg"))
    plt.close(fig)
    print(output)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs",nargs="+",type=Path,default=[ROOT/"outputs/nmpc_transport_uncertain",ROOT/"outputs/belief-adaptive_transport",ROOT/"outputs/belief-predictive_transport"])
    parser.add_argument("--output",type=Path,default=ROOT/"outputs/mpc_comparison.png")
    args=parser.parse_args()
    plot(args.runs,args.output)
