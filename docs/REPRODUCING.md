# Reproduction

Set up Python 3.12 from the root README and use OPENBLAS_NUM_THREADS=1. The runtime
requires neither ROS nor plotting. The previous dependency freeze inherited ROS
packages from the shell; the current lock excludes those unrelated packages.

## Current runs

```bash
python -m perception_mpc --controller scripted --output outputs/runs/scripted
python -m perception_mpc.experiments.compare_camera_failures
python -m perception_mpc.experiments.compare_dropout_pause
python -m perception_mpc.experiments.compare_joint_mpc
python -m perception_mpc.experiments.compare_camera_delay
python -m perception_mpc.experiments.compare_delay_covariance
```

The pause study requires the newly completed camera-failure baseline. New
comparisons use outputs/runs/ to preserve previous local archives. New manifests
hash all production modules, configs, runtime dependency lists and declared
protocol inputs, and snapshot their repository-relative paths. Changed manifests
reject reuse: choose a fresh output directory/version for changed sources.

## Historical evidence

results/ includes original summaries, manifests and available original source
snapshots. Their hashes describe the former flat code, not this package layout.
Raw trajectories, belief logs, rendered images and full episode files remain in
the ignored local outputs/ tree.

Snapshots are retained for audit; old flat imports are not current package
modules. Exact historical reruns additionally need their configuration/task
settings, assets, dependencies and original source layout. Current module runs
are new experiments, not replacements for frozen findings. Original protocol
and result documents keep their historical command examples.

## Analysis and rendering

```bash
python -m pip install -r requirements-plot.txt
python -m perception_mpc.analysis.plot_camera_failures
```

The camera comparison plot reads results/camera_failure_study/summary.json and
writes outputs/figures/. Full trajectory analysis requires raw local logs.
Rendering needs EGL/OpenGL; physics tests and non-viewer control do not invoke a
renderer. Offline solver runtime does not advance physics, so task success does
not establish real-time operation.
