# Perception-Aware MPC for Robotic Manipulation

MuJoCo research prototype for a Franka Panda transporting an object around obstacles
using noisy, missing, or delayed camera pose observations. Controllers include
kinematic NMPC, adaptive belief MPC, observation-loss pausing, and experimental
joint motion–covariance optimization.

This project investigates extensions related to PAS-MPC. It is **not a PAS-MPC
reproduction**, and current experiments do not establish superiority over it.
The latest 300 ms delay comparison had collisions in every episode.
See [research findings](docs/README.md).

## Setup

Python 3.12 on Linux is the tested environment. Run commands from this checkout's
root. ROS is not required. Pinned Panda assets are included.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-lock.txt
export OPENBLAS_NUM_THREADS=1
```

`requirements.txt` lists direct dependencies; the lock records runtime versions.
Optional plotting dependencies are in `requirements-plot.txt`. This project runs
from a source checkout: keep `configs/` and `vendor/` beside the Python package.
No package installation is needed.

## Run

```bash
# Adaptive MPC with observation-loss pausing, without a window.
python -m perception_mpc

# View the controller or the static scene.
./launch_controller.sh
./launch.sh

# Experimental joint optimization using the 10 Hz task configuration.
python -m perception_mpc --controller belief-joint --task configs/joint_task_config.json

# RGB-D previews and scene validation; requires EGL support.
MUJOCO_GL=egl python -m perception_mpc.simulation.run_scene --headless
```

Use `python -m perception_mpc --help` for options. The default task has a 20 ms
period; this is a configured period, **not an achieved real-time rate**. Joint
optimization exceeds its compute budget. Viewers need a graphical desktop;
physics tests do not need a renderer.

## Layout

```text
perception_mpc/
  controllers/      NMPC, belief MPC, joint optimization, dropout pause
  estimation/       Pose filtering, timestamp replay, covariance propagation
  simulation/       Scene builder, synthetic cameras, episode execution
  experiments/      Matched comparisons and diagnostic probes
  analysis/         Tracking analysis and figures
  paths.py          Checkout-relative assets and configuration
  provenance.py     New-run source hashes and snapshots
configs/            Scene, task, controller and sensor settings
tests/              Automated checks
docs/               Architecture, protocols and findings
results/            Compact historical outcomes and original source snapshots
vendor/             Pinned Panda assets and upstream license
outputs/            Local generated logs/images; ignored by Git
models/             Generated MJCF; ignored by Git
.github/workflows/  Automated tests
```

## Test

```bash
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -t . -v
```

GitHub Actions runs the same suite with Python 3.12 after publication. CI has not
yet run remotely. See [contributing](CONTRIBUTING.md).

## Experiments

```bash
python -m perception_mpc.experiments.compare_camera_failures
python -m perception_mpc.experiments.compare_dropout_pause
python -m perception_mpc.experiments.compare_joint_mpc
python -m perception_mpc.experiments.compare_camera_delay
python -m perception_mpc.experiments.compare_delay_covariance
```

New studies write to `outputs/runs/`. The pause comparison requires the completed
camera-failure baseline from the first command. Changed manifests reject reuse.
Historical results remain in [results/](results/README.md); raw archives remain
local under `outputs/`. Read [reproduction instructions](docs/REPRODUCING.md).

## Model scope

- Observations are synthetic poses, not estimates extracted from RGB-D images.
- Transport starts with an ideal known welded grasp; release disables the weld.
- MPC uses kinematic prediction and approximate collision proxies.
- Estimation, tracking, and cross covariance are distinct. Joint mode differentiates
  covariance through motion and camera quality.
- Delay forecasts omit frames already in flight at horizon start. Mean prediction
  remains constant velocity.
- Gaussian clearance tightening is not a validated safety guarantee.

The original code has no selected distribution license yet. Panda assets retain
upstream Apache-2.0 licensing; see [third-party notices](THIRD_PARTY_NOTICES.md).
See [GitHub publishing instructions](docs/GITHUB.md).
