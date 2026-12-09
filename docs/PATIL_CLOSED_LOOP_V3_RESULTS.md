# Patil closed-loop v3: QP repair active, SQP completion still fails

Follow-up: the [offline directional/source audit](PATIL_DIRECTIONAL_AUDIT.md)
identifies unrepresented nearby shadow-feature changes and a trust radius that
stays unchanged after tiny accepted steps. Covariance and local value checks
agree. It adds no optimizer calls, controller changes or robot episodes.

**8 December 2026 — both frozen cases stopped before actuation.** The repaired
QP admission rule passes the former failure points, but both initial plans
reach the unchanged 40-iteration limit at visibility slope 27. Neither plan
meets the sampled-branch convergence criteria, so neither case applies a
command or completes reaching. Full closed-loop controller behavior remains
unvalidated.

The [prepared v3 protocol](../configs/patil_closed_loop_validation_v3.json) was
executed once, sequentially, with the same seeds, initial beliefs, geometry,
noise, objective, bounds and tolerances as before. All five numerical-module
hashes match the [verified QP repair](PATIL_QP_ACCEPTANCE_REPAIR.md). Limits
remain 12 intervals, 40 SQP iterations per stage, nine homotopy stages, 60 s
per plan and 900 s total. No sources or settings were changed during the run;
there were no retries, extra episodes or outcome-dependent tuning.

| Case | Seed | Applied steps | Planner result | Planner wall time | Failed slope / iterations |
| --- | --- | --- | --- | --- | --- |
| Fixed camera | 330001 | 0/12 | `inner_iteration_limit` | 15.004 s | 27 / 40 |
| Rotating camera | 330002 | 0/12 | `inner_iteration_limit` | 20.955 s | 27 / 40 |

Both true tip errors remain at the initial **181.254 mm**. Object mean error
remains 98.489 mm and object covariance trace remains 0.0288 m². There are no
new observations or posterior updates. These unchanged initial values are not
achieved task accuracy or uncertainty reduction. Total runner wall time,
including logging, is 36.264 s. Simulation time stays at zero. The wall-time
cap was not the stopping condition.

## What changed relative to the previous failure

The [v2 run](PATIL_CLOSED_LOOP_REVALIDATION.md) stopped when the original
unsuccessful SLSQP status vetoed an independently verified polished QP point.
In v3, the same control iterates at those failure points reproduce exactly:
zero maximum difference from the saved legacy capture. The fixed-camera
fallback at zero-based iteration 37 and rotating-camera fallback at iteration
38 are now admitted through their polished certificates, despite the earlier
unsuccessful SLSQP status. Their subsequent nonlinear SQP trial steps are
accepted. This confirms that the repaired admission rule is active in the
full planner.

The fixed-camera plan has one admitted fallback; the rotating-camera plan has
two, including one whose original SLSQP status was already successful. The
previous independently audited full QP captures remain preserved. This run
records each fallback's certificate metrics and decisions, but does not add
another full-matrix QP capture.

Both plans converge at slopes **1, 3 and 9**, using 29, 11 and 16 SQP
iterations respectively, then exhaust 40 iterations at slope 27. The new stop
is a full-stage convergence failure after QP admission, not another rejection
by the old SLSQP-status gate.

## Why the final steps cannot count as convergence

The last recorded model is at the pretrial controls of zero-based iteration 39.
For both cases its diagnostics are approximately:

| Quantity | Observed | Convergence requirement |
| --- | --- | --- |
| Sampled-branch physical stationarity residual | 4.7991e-4 loss/(rad/s) | At most 1e-5 |
| Full QP direction max norm | 9.5982e-3 rad/s | Below 1e-4, or sufficiently small predicted improvement |
| Predicted full model improvement | 1.2747e-5 | Below 1e-7 for the alternative small-model check |
| Sampling radius | 1e-7 rad | At most 1e-7 rad |
| Accepted backtracking fraction | 1/32768 | Actual-merit acceptance only |
| Accepted control increment max norm | 2.9291e-7 rad/s | Does not replace model/stationarity checks |
| Actual merit improvement | 7.7801e-10 | Positive trial improvement does not certify convergence |

The finite sampled stationarity residual is about **48 times** its tolerance.
Neither small-model condition passes. The tiny accepted increment follows from
heavy backtracking; it does not demonstrate that no useful direction remains.
The controller correctly keeps `stationary=false` and `small_model_step=false`,
then rejects the incomplete plan at the iteration limit.

The returned candidate includes this last accepted increment, so it differs
slightly from the last pretrial model/certificate. The offline inspection
audits these separately; it does not attach a pretrial stationarity certificate
to the changed returned candidate. The returned candidates remain feasible
but their binary sensing mismatches are approximately **0.37027**, above 0.03.
Homotopy has not completed. These logs identify small-step progress in the
visibility-stage solve; they do not yet establish its underlying model defect
or show that a larger iteration budget would resolve it.

## Independent checks and test provenance

The [closed-loop audit](../perception_mpc/analysis/audit_patil_closed_loop.py)
passes source-hash and rejection/scoring integrity checks for both traces.
With zero applied commands, actual plant/sensor replay, measurement updates,
informative non-detection, shrinking-horizon replanning and accepted-plan audit
coverage are not exercised. Empty accepted-plan lists do not validate behavior.

The [saved-stop inspector](../perception_mpc/analysis/inspect_patil_plan_stops.py)
runs no optimizer, plant or sensor. It independently reconstructs both rejected
candidates' mean dynamics, constraints, objective and information-form forecast
covariance. Maximum discrepancies across the cases are:

- Covariance: **1.31e-18**.
- Objective: **4.44e-16**.
- Constraints: **8.88e-16**.
- Mean dynamics: **6.67e-16**.

All six declared-converged intermediate stage certificates pass their finite
sampled checks. The final pretrial residuals recompute as 4.7990864581e-4 and
4.7990865378e-4, agreeing with their recorded values. Convex weights, physical
normal multipliers, feasibility and sampling neighborhoods pass; stationarity
and the small-model condition fail, as the controller reports. These remain
finite local-model checks, not exact Clarke stationarity or global proofs.

Preflight verified that all sources from the **67-test passing repair
validation** remain unchanged. That test report is reused with explicit
provenance; the suite was not needlessly rerun for unchanged numerical code.
The new offline inspector is exercised on both saved failures and cross-checks
their recorded residuals. No numerical controller code changed in this turn.

## Evidence, accounting and next work

The [v3 archive](../results/patil_closed_loop_validation_v3/summary.json)
contains raw candidate/stage traces, frozen input/source snapshots, preflight
and referenced test receipts, source checks, independent candidate/stopping
audits, stills, MP4 and SHA-256 checksums. The immutable protocol's
`prepared_not_executed` field describes its preparation state; the run summary
and pre-run freeze receipt record this subsequent execution.

![Initial states at the iteration-limit stops](../results/patil_closed_loop_validation_v3/recorded_trajectories.png)

![Unchanged initial uncertainty and rejected planning calls](../results/patil_closed_loop_validation_v3/uncertainty_and_errors.png)

The [MP4](../results/patil_closed_loop_validation_v3/closed_loop_recording.mp4)
is a one-second static stop record, eight frames, because neither arm moved.
Repeated still panels show the same recorded step zero. Drawn visibility and
object truth are evaluator-only views; the Gaussian contour is a model contour,
not empirical coverage. This is planar kinematic reaching without physical
grasping, MuJoCo contacts, collision-risk certification or real-time execution.

This run adds two attempted episodes, zero completed episodes and zero applied
steps. Cumulative counts are now **eight attempted episodes, one completed
episode and 13 applied steps**. The seven separate diagnostic planner replays,
three saved-stage validations and two captured-QP validations are unchanged.
All earlier failed archives remain preserved. Reused engineering seeds provide
no independent success-rate estimate or controller-family comparison.

Before another closed-loop run, inspect the saved slope-27 sampled visibility
models and actual-merit line searches: compare their directional predictions
with the true reconstructed objective near the shadow boundaries, and explain
why useful model directions produce only tiny accepted increments. This can
start from the saved traces without another robot episode. Define a bounded
numerical correction/validation only after that mechanism is understood.

Published comparator admission, source-fidelity/departure review, informative
closed-loop non-detection coverage, real-time readiness, Franka transfer and the
independent published Gaussian CC-MPC role remain open. No comparison was run.

The executed commands, requiring fresh output directories for any reproduction:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_reconstruction \
  --closed-loop-protocol configs/patil_closed_loop_validation_v3.json \
  --output outputs/runs/patil_closed_loop_validation_v3
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.audit_patil_closed_loop \
  --run outputs/runs/patil_closed_loop_validation_v3
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.inspect_patil_plan_stops \
  --run outputs/runs/patil_closed_loop_validation_v3
MPLCONFIGDIR=/tmp/patil-closed-loop-v3-mpl python3 \
  -m perception_mpc.analysis.plot_patil_closed_loop \
  --run outputs/runs/patil_closed_loop_validation_v3
```
