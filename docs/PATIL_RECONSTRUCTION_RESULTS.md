# Patil planar-arm reconstruction: geometry and MPC milestone

**Follow-up:** the [closed-loop validation](PATIL_CLOSED_LOOP_VALIDATION.md) now
records one completed fixed-camera case and a rotating-camera iteration-limit
failure. The initial-plan-only status below describes this earlier milestone.

**8 December 2026.** The three-link visibility geometry, SQP/homotopy planner,
estimator adapter and shrinking-horizon runner are implemented. Both repaired
initial planning calls pass their mathematical acceptance checks. **Closed-loop
behavior after the repair is unvalidated.** The reference is not admitted for
the paper comparison or transfer to Franka.

The method target is [Patil et al., ICRA 2014](https://rll.berkeley.edu/~sachin/papers/Patil-ICRA2014.pdf),
Sections III–V, VI-B and Algorithm 1. The
[parameter manifest](../configs/patil_2014_admission.json) separates known source
settings from the [frozen reconstruction choices](../configs/patil_2014_reconstruction_v1.json).
The [first numerical-core record](PATIL_REFERENCE_IMPLEMENTATION.md) remains
historical evidence. Exact author geometry, numerical settings and licensed
experiment code are still unrecovered; this is an independent reconstruction.

## Implemented behavior

- [`patil_geometry.py`](../perception_mpc/benchmarks/patil_geometry.py): relative
  joint forward kinematics, opaque rectangular links, a finite triangular camera
  frustum, and angular event rays that split the visible region into convex cells.
  Signed distance uses the exterior boundary, excluding internal cell edges.
  Edge-intersection events handle overlapping adjacent link rectangles.
- Local negative-observation conditioning selects an exterior witness using the
  estimated object location, then one excluding face per visible cell. The
  resulting convex intersection lies outside the visible region. It never uses
  the true object location. Sequential Gaussian moment matching remains an
  approximation and the convex mode choice is a declared reconstruction.
- [`patil_mpc.py`](../perception_mpc/benchmarks/patil_mpc.py): candidate-dependent
  visibility and covariance throughout the horizon, the covariance-trace and
  effort objective, hard joint/velocity bounds and a terminal mean target box.
  Controls are the optimization variables; belief dynamics are integrated exactly
  instead of introducing independent principal-root decision variables.
- The inner loop uses convex QP steps, a box trust region, terminal L1 slacks,
  damped Lagrangian BFGS and an actual/predicted merit-reduction test. Final
  feasibility never accepts the terminal slacks as task satisfaction. Each new
  homotopy stage resets the trust region and penalty; each replan resets the
  initial visibility slope.
- Algorithm 1's slope multiplication and forward reintegration precede the
  binary-agreement audit. The source-derived multiplier is 3 and the initial
  horizon is 12 intervals. The runner applies the first action and retains only
  the remaining controls, with no appended interval.
- [`validate_patil_reconstruction.py`](../perception_mpc/experiments/validate_patil_reconstruction.py)
  keeps true state and random streams in the simulator. The controller retains
  public model/solver settings only. Completed geometric non-detection, camera
  outage and packet loss have separate semantics. The native-model cases use
  reliable completed acquisition and independent Gaussian noise; delay/dropout
  comparisons are not part of this milestone.

The controls-only transcription, geometry, cost weights, limits, physical step,
initialization and SQP details are declared choices. They preserve the targeted
belief equations and objective form, but do not establish numerical equivalence
to the authors' implementation. This is planar kinematic reaching; no MuJoCo
contact, physical grasp, collision-risk certificate or Franka transfer is implied.

## Bounded attempts and numerical repair

The frozen protocol allowed exactly two native-model engineering attempts: fixed
camera and rotating camera. Both original attempts failed in the first planning
call with QRQP's `Failed to calculate search direction`. **No command was
applied and no closed-loop episode completed.** Both failures and their original
source snapshots are preserved in
[`patil_native_reconstruction_v1`](../results/patil_native_reconstruction_v1/summary.json).
The settings were not retuned and these cases were not rerun as full episodes.

Two deterministic optimizer-only replays captured the failed convex subproblems.
An independent solve found them feasible, with maximum inequality errors below
2e-13. The initial independent solver's small-cost stopping rule was insufficient
for a strict stationarity check. The repair therefore adds feasible active-set
polishing with dependent working rows removed by pivoted QR, followed by
nonnegative-dual, stationarity and complementarity checks. It solves the same
quadratic objective and linear inequalities without adding a variance floor or
changing the task objective. A fallback is rejected if any certificate check
fails. The fixed-camera QP is retained as a regression fixture with provenance.

Fallback engineering tolerances are 1e-7 primal error and 1e-5 stationarity and
complementarity, with at most the already bounded 1,000 QP iterations. Active-row
and rank tolerances are implementation conventions visible in the code. They
are not recovered source settings or relaxed outer task constraints.

After repair, exactly two saved-initial-belief planning calls were made, without
plant stepping, new camera frames or any simulated commands:

| Saved initial belief | Plan status | Homotopy stages | Maximum constraint violation | Binary-agreement error | Planning wall time |
| --- | --- | --- | --- | --- | --- |
| Fixed camera | Accepted | 5 | 0 | 0.0066771 | 5.45 s |
| Rotating camera | Accepted | 5 | 0 | 0.0066771 | 8.22 s |

The target binary tolerance was 0.03. Six and seven QPs respectively used the
fallback; their maximum stationarity residual was below 4.3e-14. Both initial
plans predict object covariance trace decreasing from 0.0288 to approximately
7.26e-5 m² under maximum-likelihood future observations. **That is a prediction,
not measured estimation accuracy, observed uncertainty reduction or task success.**
The times include the reconstruction's solver work and are not real-time evidence
or a hardware-matched comparison with the source paper.

The [replay archive](../results/patil_initial_plan_replay_v1/summary.json) preserves
the repaired source snapshots, full plans and stage logs.

![Predicted planar beliefs; no commands applied](../results/patil_initial_plan_replay_v1/predicted_beliefs.png)

The figure shows predicted arm poses and Gaussian object contours. Orange is
evaluator-only target truth, used for visualization, never planning. Similar
paths in these two initial plans do not establish the value of camera rotation.

## Verification and remaining admission

All **27 targeted checks** pass: 14 original belief-core checks and 13 new
geometry/solver/integration checks. The new checks include more than 1,200
independent ray/decomposition classifications across 16 poses, complete-rollout
finite differences for objective/constraint gradients, covariance integration,
local-complement exclusion, a known convex optimum, captured-QP certificates,
dropout semantics, public configuration isolation and rejection of late or
nonconverged plans. See the
[test report](../results/patil_initial_plan_replay_v1/targeted_tests.json).

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m unittest discover \
  -s tests -p 'test_patil*.py' -v
```

The bounded attempts and repair replay are reproducible with their **archived
source snapshots**. Current code includes the repair and will not reproduce the
original QRQP-only failure behavior. A current-code planner-only replay can be
run into a new output directory:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_reconstruction \
  --replay-initial-plans outputs/runs/patil_native_reconstruction_v1 \
  --output outputs/runs/NEW_INITIAL_PLAN_REPLAY
```

The next admission milestone is a separately bounded closed-loop validation of
the repaired controller: verify shrinking-horizon replanning, actual detections,
informative non-detections and final reaching. Then audit original-task behavior
and define the Franka transfer. No comparative evaluation batch, camera-fault
sweep or superiority claim is admitted by the present evidence. The independent
published Gaussian CC-MPC selection gap remains open.
