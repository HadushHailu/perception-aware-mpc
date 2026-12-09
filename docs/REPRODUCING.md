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
python -m perception_mpc.experiments.compare_grasp_prediction
python -m perception_mpc.experiments.calibrate_motion_covariance
python -m perception_mpc.experiments.compare_grasp_mpc
python -m perception_mpc.experiments.compare_directional_constraints
python -m perception_mpc.experiments.compare_passage_widths
python -m perception_mpc.experiments.compare_feasibility
```

The pause study requires the newly completed camera-failure baseline. New
comparisons use outputs/runs/ to preserve previous local archives. New manifests
hash all production modules, configs, runtime dependency lists and declared
protocol inputs, and snapshot their repository-relative paths. Changed manifests
reject reuse: choose a fresh output directory/version for changed sources.

The hidden-grasp and motion-calibration diagnostics refuse all output reuse.
For a rerun, pass a fresh `--output` path. Motion covariance fitting, coverage
calibration, and validation execute in that order on disjoint configured seeds.
The frozen calibrated model is saved and hashed before validation. Neither
diagnostic changes MPC or measures placement success. See the
[calibration protocol](MOTION_CALIBRATION_SPEC.md).

The closed-loop hidden-grasp MPC study uses the frozen covariance model already
archived in results/. It does not rerun calibration. Its 30 episodes use a tighter
10 mm placement threshold and new paired seeds; see [protocol](GRASP_MPC_SPEC.md).
Use a fresh `--output` path or `--resume` with identical sources/configuration.

The directional comparison runs 18 new episodes with the same calibrated
covariance and nominal risk parameter for both projections. Only object clearance
projection changes. See [protocol](DIRECTIONAL_CONSTRAINTS_SPEC.md); use a fresh
output directory or matching-manifest `--resume`.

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

The passage study uses three public openings and common reference waypoints.
It validates all seeded resets before either policy moves and requires actual
through-opening traversal. Its v1 fixture was invalid at reset and is preserved
as a diagnostic; the corrected comparison writes to passage_width_v2. See
[protocol](PASSAGE_WIDTH_SPEC.md). No recalibration or risk sweep is performed.

The [feasibility/recovery pilot](FEASIBILITY_RECOVERY_SPEC.md) fixes 18 episodes
before viewing new outcomes: three paired grasp/sensor seeds, nominal and combined
sensing, and the old directional controller plus two opt-in increments. It uses
the same 140 mm passage and frozen covariance model. A fresh output or unchanged
manifest is required; `--resume` cannot mix controller versions. Failures and
early terminations stay in the denominator. Raw candidate plans and recovery
logs remain under outputs/runs/feasibility_recovery_v1.
The [completed findings](FEASIBILITY_RECOVERY_RESULTS.md) and compact archive
retain all 18 outcomes, including early stops; the new variants did not improve
task completion.

## Original literature setup

The independent [Messerer benchmark](MESSERER_BENCHMARK_SPEC.md) uses
`requirements-literature-lock.txt` in `.venv-literature`. Its dependencies are
optional and do not change the main MuJoCo environment. The original author
code is bundled unmodified with MIT licensing and pinned hashes in vendor/ofsmpc.
Run `python -m perception_mpc.experiments.compare_messerer` using that environment.
The 100-episode study uses identical noise draws across five methods and writes
JSON trajectories, timings, failures and manifests under outputs/runs/.

## Shared Franka literature comparison

The [Franka protocol](FRANKA_LITERATURE_SPEC.md) adapts the pinned author planner
to our robot and transport task under a shared estimator/pause/release stack.
Use a separate `.venv-franka-benchmark` with
`requirements-franka-benchmark.txt` and a C compiler. The main MuJoCo environment
stays unchanged. The runner first requires five converged sensor-driven updates
on a retired seed, then evaluates twelve fresh paired episodes on three pinned
CPUs. Methods run serially within each pair; compiled functions are copied into
independent worker processes. No controller history or gain initialization carries
over between episodes. Parallel runtime measurements are not isolated worst-case
execution bounds.

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest tests.test_franka_reference -v
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_franka_literature
```

Precheck and study manifests refuse changed-source reuse. Choose a fresh output
for changed inputs, or `--resume` with identical code/configuration and runtime.
The reference has different soft constraint and process-model assumptions;
inspect the protocol before describing this as a state-of-the-art comparison.

### Completed matched Franka reference pilot

Version 2 uses `configs/franka_literature_v2_study_config.json` and
`configs/franka_reference_v2_config.json`. It requires the optional shared
MuJoCo/CasADi runtime from `requirements-franka-benchmark.txt`. Run:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_franka_literature \
  --settings configs/franka_literature_v2_study_config.json \
  --output outputs/runs/franka_literature_v2_reproduction
```

The full nominal retired-seed task must pass before paired trials start. Use a
new output directory; the completed archive is `results/franka_literature_v2`.
The exact figure script is `results/franka_literature_v2/analysis_scripts/plot_franka_v2.py`;
it uses matplotlib and reads that archive from the repository root. Interpret
results with `docs/FRANKA_LITERATURE_RESULTS.md`, including numerical adaptation,
risk-model differences, paused-physics timing and small-sample limitations.

### Joint directional motion, information and feedback validation

Use the same optional runtime. The default configuration optimizes future 3x3
task-space matrices; `full_joint` exposes all future 7x10 gains and is an
experimental alternative. The original directional baseline remains available.

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest tests.test_joint_directional_mpc

env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_joint_directional \
  --settings configs/joint_directional_validation_config.json \
  --output outputs/runs/joint_directional_reproduction
```

Choose a fresh output path. `--smoke-only` runs startup gates without placement
trials. A full run first requires nominal and combined-fault gates to pass, then
executes four matched episodes using the retired 901/1001 pair. Current settings
include development tuning on that pair; it is not held-out evidence. Source,
configuration and full covariance/gain forecasts are saved for replay. Check
`STATUS.json`, `report.json`, `joint_policy.json`, solver residuals and full-update
timing before interpreting results. Compilation and full solves can take minutes.
See [model](JOINT_DIRECTIONAL_SPEC.md) and [results](JOINT_DIRECTIONAL_RESULTS.md).

### Recording and replay

Add `--record` to an experiment invocation to capture evaluator-only full
integration state and original delivered observations. Audit and render it after
the run with `python -m perception_mpc.simulation.replay`. See
[recording instructions](RECORDING_AND_REPLAY.md) for the complete validation,
headless MP4/PNG commands, timing boundaries and artifact/version requirements.

### Deadline-aware execution and common scoring

Pass `--deadline-config configs/deadline_execution_config.json` to opt into
wall-paced physics with one asynchronous planner. Recompute the common endpoint
score with `python -m perception_mpc.analysis.episode_score EPISODE`.
See [execution contract](DEADLINE_EXECUTION_SPEC.md) for the admission runner,
actual completion/age rules, buffering, shutdown and soft real-time scope, and
[admission results](DEADLINE_EXECUTION_RESULTS.md) for full versus short cases.
