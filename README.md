# Perception-Aware MPC for Robotic Manipulation

**Latest completed evaluation:** [480-episode paired multitask study](results/covariance_multitask_evaluation_analysis_v1/REPORT.md) covering passage transport, precision placement, and stacking in 30 seed blocks. Online covariance adaptation reduces severe undercoverage but remains conservative. Under combined faults, precision success improves from 6/30 to 18/30 as a secondary result; passage remains 27/30 and the stacking difference is inconclusive. See the [IEEE manuscript](paper/main.pdf) and [editable source](paper/main.tex).

The repository includes implementation, configurations, tests, research documentation, and compact result summaries. Raw episode recordings, large trajectory arrays, generated binaries, environments, and LaTeX build files remain local. Some historical audit tests and figure-regeneration scripts require those local artifacts; a source checkout alone does not include every archived experiment. The earlier studies below are development history, not additional independent evidence for the current paper.

**Validation status (2026-12-09):** the 337-test local suite has two known historical freeze-audit errors: `test_completed_estimator_archive_is_unchanged` and `test_prepare_freezes_without_robot_or_MPC_calls` reject source changes since earlier frozen studies. The guards and frozen hashes remain unchanged. Run tests with both `OPENBLAS_NUM_THREADS=1` and `OMP_NUM_THREADS=1`. Historical archive-dependent tests additionally require local experiment artifacts excluded from this source release.

MuJoCo research prototype for a Franka Panda transporting an object around obstacles
using noisy, missing, or delayed camera pose observations. Controllers include
kinematic NMPC, adaptive belief MPC, observation-loss pausing, and experimental
joint motion–covariance optimization.

This project studies perception-aware manipulation under sensing uncertainty.
Current experiments do not yet establish robustness under camera delay.
Earlier 300 ms delay comparisons had collisions in every episode. A new
[unknown-grasp MPC pilot](docs/GRASP_MPC_RESULTS.md) achieved collision-free
precision placement in 9/9 trials per motion-informed variant; this remains a
small simulation study, not a safety guarantee.
See [research findings](docs/README.md) and the
[related-work review](docs/LITERATURE_REVIEW.md).

The active [study plan](docs/COVARIANCE_CALIBRATION_STUDY_PLAN.md) evaluates
covariance calibration using fixed/adaptive camera-noise estimation and
deterministic/Gaussian MPC on one fixed-base task. The plan defers joint-belief
optimization and new published-controller reconstructions. The twelve-case
[manipulation admission](docs/COVARIANCE_MANIPULATION_ADMISSION_RESULTS.md)
passes, and the separately frozen
[fresh manipulation evaluation is complete](docs/COVARIANCE_MANIPULATION_EVALUATION_RESULTS.md).
All 240 prelisted episodes were retained: twenty paired seed blocks, four
pipelines and three sensing conditions. Adaptation reduces S2 fault-window
position RMSE from 5.165 to 1.764 mm, but produces conservative covariance and
no strict-task success improvement. Each pipeline has 18/20 strict successes
per condition; all physical failures precede the noise change. Independent
audits, paired intervals, figures and comparison/failure videos are archived.

A [follow-up safety-sensitive setup validation](docs/COVARIANCE_SAFETY_SETUP_RESULTS.md)
is **not admitted**: two retained nominal attempts stop before passage or
placement. An opt-in adapter fixes inconsistent gripper-plane acceptance and
passes regression checks, but the continuation reaches solver iteration limits
before any object chance constraint becomes active. No adaptive/fault case or
larger batch has started; partial positive clearance does not validate the task.

A [wider-passage payload fixture](docs/COVARIANCE_PAYLOAD_SETUP_RESULTS.md) now
completes one nominal episode: 140 solves, zero rejections and 11.871 mm minimum
forbidden mesh clearance. Payload constraints become active with positive
gripper slack, but earlier approach gripper constraints bind. Its frozen
whole-transport isolation gate therefore fails; no fault cases or margin-only
probes run. This is engineering progress, with no new manipulation-benefit claim.

The [saved-state covariance mechanism check](docs/COVARIANCE_MARGIN_CHECK_RESULTS.md)
passes: fourfold object covariance moves the planned payload 4.387 mm away from
the limiting wall. Both fixed/adaptive fault checks complete with zero rejected
plans and actual passage-overlapping outages. Adaptation lowers noisy-window
RMSE from 5.728 to 2.010 mm in this reused pair; both tasks succeed, with no
clear manipulation advantage. This is bounded engineering evidence.

The [fresh paired payload evaluation](docs/COVARIANCE_PAYLOAD_EVALUATION_PREPARATION.md)
is now frozen: 30 seed pairs, two estimators and two sensing conditions, for
120 episodes. Calibration is primary, manipulation outcomes secondary. Seeds,
case order, missing-data rules and analysis are fixed; all cases remain pending.
Collection and analysis runners require qualification before execution.

The [frozen estimator-only evaluation](docs/COVARIANCE_ESTIMATOR_STUDY_V2_RESULTS.md)
is complete: 900 streams and four estimators. Paired noise adaptation improves
fault-window coverage and error, but near-nominal pooled coverage hides
transient undercoverage. No manipulation improvement has yet been established.

The [dedicated calibration setup](docs/COVARIANCE_CALIBRATION_SETUP.md) now
passes stationary Franka physics, two-camera visibility and explicit zero-delay
noise/outage wiring checks. Saved scene views and a reproducible preparation
command are available. All twelve retired-seed full-task admission cases now
complete with zero optimizer rejections. Adaptation improves fault-window
estimation in this block, but does not improve placement or completion.

The [four-estimator implementation](docs/COVARIANCE_ESTIMATOR_QUALIFICATION.md)
passes bounded equation, outage and saved-camera replay checks. This includes
a development-fitted fixed model and a linear published VB-AKF candidate.
Qualification is separate from the subsequent frozen estimator study; no additional
robot episodes or controller changes were made.

The opt-in `belief-grasp-joint-directional` adds motion-dependent covariance,
known-delayed future camera updates and optimized future task-space feedback
matrices. It requires the optional CasADi/MuJoCo runtime. See
[the model and limitations](docs/JOINT_DIRECTIONAL_SPEC.md) and
[engineering validation](docs/JOINT_DIRECTIONAL_RESULTS.md).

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

# Prepare the calibration-study fixture and camera-fault wiring, without MPC.
MUJOCO_GL=egl python -m perception_mpc.experiments.prepare_covariance_setup \
  --output outputs/covariance_calibration_setup
```

Add `--record` to an experiment to save full MuJoCo replay state and original
delivered observations. Generate videos and stills afterward, outside controller
timing; see [recording and replay](docs/RECORDING_AND_REPLAY.md).

For asynchronous wall-paced execution, pass
`--deadline-config configs/deadline_execution_config.json`. See the
[execution contract](docs/DEADLINE_EXECUTION_SPEC.md) and
[retired-seed admission results](docs/DEADLINE_EXECUTION_RESULTS.md).

The [common-model paired pilot](docs/COMMON_MODEL_RESULTS.md) compares deterministic,
frozen Gaussian and joint belief MPC under shared prediction and solver settings.
Its offline results are distinct from deadline execution admission.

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
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -m unittest discover -s tests -t . -v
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

# Held-object prediction with an unknown grasp displacement; MPC is unchanged.
python -m perception_mpc.experiments.compare_grasp_prediction
python -m perception_mpc.experiments.calibrate_motion_covariance

# Closed-loop placement/collision comparison under hidden grasp offsets.
python -m perception_mpc.experiments.compare_grasp_mpc

# Directional Gaussian projection versus the same calibrated spectral buffers.
python -m perception_mpc.experiments.compare_directional_constraints

# Narrow passages, true traversal scoring and constraint activity.
python -m perception_mpc.experiments.compare_passage_widths

# Fresh paired feasibility/recovery pilot, with optional full-arm envelopes.
python -m perception_mpc.experiments.compare_feasibility

# Shared Franka task with an adapted published output-feedback planner.
# Requires the optional requirements-franka-benchmark.txt environment.
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.experiments.compare_franka_literature \
  --settings configs/franka_literature_v2_study_config.json \
  --output outputs/runs/franka_literature_v2_reproduction
```

New studies write to `outputs/runs/`. The pause comparison requires the completed
camera-failure baseline from the first command. Changed manifests reject reuse.
Historical results remain in [results/](results/README.md); raw archives remain
local under `outputs/`. Read [reproduction instructions](docs/REPRODUCING.md).
The prediction/calibration diagnostics refuse output reuse; select a new
`--output` directory when rerunning them. Motion calibration uses disjoint fit,
calibration and validation trials; see its [protocol](docs/MOTION_CALIBRATION_SPEC.md).
Its [validation results](docs/MOTION_CALIBRATION_RESULTS.md) show improved
long-horizon coverage but insufficient generalization to faster motion.

## Model scope

- Observations are synthetic poses, not estimates extracted from RGB-D images.
- Transport starts with an ideal welded grasp; release disables the weld.
  Defaults retain the known grasp. The new hidden-grasp study and optional
  `--grasp-seed` reset introduce an unknown translation.
- MPC uses kinematic prediction and approximate collision proxies.
- Estimation, tracking, and cross covariance are distinct. Joint mode differentiates
  covariance through motion and camera quality.
- Original belief controllers use a constant-velocity mean and omit initial
  in-flight frames in future covariance forecasts. Experimental `belief-grasp-*`
  controllers estimate a local grasp displacement and propagate it through robot
  FK; their forecast buffers remain heuristic and under-validated.
- The optional `belief-grasp-directional` controller projects that same covariance
  along candidate clearance normals. The comparison keeps risk allocation fixed;
  it does not establish calibrated whole-robot collision probabilities.
  The [paired comparison](docs/DIRECTIONAL_CONSTRAINTS_RESULTS.md) reduced margins
  by 17.5% without meaningful task improvement and increased computation.
- In the [passage study](docs/PASSAGE_WIDTH_RESULTS.md), directional projection
  reduced narrow-opening rejections and recorded collisions, but strict success
  remained only 1/6 at 140 mm. New opt-in `belief-grasp-feasible-solver` and
  `belief-grasp-feasible` modes add bounded retries, sampled path checks and
  recovery handling; the latter also constrains all robot collision geometries.
  See the [feasibility protocol](docs/FEASIBILITY_RECOVERY_SPEC.md). These sampled
  kinematic checks do not certify dynamic braking or continuous-time safety.
  The [fresh 18-episode pilot](docs/FEASIBILITY_RECOVERY_RESULTS.md) is negative:
  baseline task completion was 6/6, versus 0/6 for each new variant. Strict
  success remained 0/6 for all methods; the variants remain opt-in.
- Gaussian clearance tightening is not a validated safety guarantee.

The original code has no selected distribution license yet. Panda assets retain
upstream Apache-2.0 licensing; see [third-party notices](THIRD_PARTY_NOTICES.md).
See [GitHub publishing instructions](docs/GITHUB.md).

## External literature benchmark

The [Messerer benchmark](docs/MESSERER_BENCHMARK_SPEC.md) runs the authors’
pinned nonholonomic-robot example and original three MPC baselines in a separate
optional environment. Two variants transfer our clearance projections onto the
author output-feedback model. These are mechanism comparisons, not the full
Franka controller. See the protocol for exact scope and reproduction commands.

The [100-episode results](docs/MESSERER_BENCHMARK_RESULTS.md) do not show
an overall advantage: directional transfer matched the reference at 19/20
completed runs without boundary violations; spectral transfer achieved 17/20.

The [completed shared-Franka pilot](docs/FRANKA_LITERATURE_RESULTS.md) compares
our directional controller with a regularized adaptation of the published
output-feedback planner. Both achieved 4/4 strict task successes with no recorded
collisions across nominal and combined faults. Mean logged optimizer time was
37.94 ms versus 1,082.25 ms. This two-seed transfer pilot does not establish broad
SOTA superiority; reference planning exceeded the 100 ms budget and physics
paused during solves. Complete raw evidence is in `results/franka_literature_v2`.
