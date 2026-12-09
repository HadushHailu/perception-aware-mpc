# Patil numerical safeguards: implementation and bounded replay

Follow-up: [sampled-branch model resolves the captured planning failure](PATIL_NONSMOOTH_RESOLUTION.md).
The saved full replan now passes with 57 targeted tests and an independent audit.
This earlier failed safeguard version remains preserved as development evidence.

**8 December 2026 — safeguard tests pass; planning convergence remains unresolved.**
The stopping rule now requires a physical first-order residual check. Bounded
backtracking and visibility-feature-aware curvature updates are implemented.
The single saved-problem replay was rejected with `trust_region_stalled` at the
first homotopy stage. This is not a repaired full planning result or comparator
admission. No robot episodes or commands were added.

This follows the [convergence diagnosis](PATIL_MECHANISM_DIAGNOSTIC.md).
The [protocol](../configs/patil_solver_safeguards_v1.json) freezes the saved prior,
11-interval warm start, base settings, numerical safeguards and a budget of one
planning replay. The replay output and sources are in
[the archive](../results/patil_solver_safeguards_v1/summary.json).

## Implementation

Changes are confined to the Patil reconstruction's numerical machinery:

- A small model step or small predicted improvement can establish convergence
  only when the candidate is feasible and its physical first-order residual is
  at most **1e-5 loss/(rad/s)**. Nonnegative multipliers fit the gradients of
  active physical state, actuator and terminal constraints. Artificial trust
  bounds are excluded. The active-constraint tolerance is 1e-7. Failure to
  compute a residual cannot establish convergence.
- Every QP direction can be tested at fractions **1, 1/2, 1/4 and 1/8**, in that
  order. Each fraction uses the original actual merit function and the quadratic
  model evaluated at that fraction. Acceptance still requires the unchanged
  actual/predicted ratio of 0.1. No accepted shortened step expands the trust
  radius. Each additional evaluation is subject to the same planning deadline.
- Visibility polygons carry nearest-feature metadata: frustum sides, physical
  arm/far-plane surfaces and radial shadow edges. Collinear event subdivision
  does not by itself change a physical feature label. Distance, visibility and
  polygon construction are unchanged.
- When an accepted step changes the nearest visibility-boundary feature at a
  predicted state, its secant update is skipped. The previous positive-definite
  curvature model is retained. A derivative jump is therefore not inserted as
  smooth curvature by that update. Other accepted steps retain damped BFGS.
- Failure below the minimum trust radius returns `trust_region_stalled`, with
  no accepted plan. Logs retain stationarity residuals, every tested fraction,
  feature changes, distance-linearization errors and curvature-update decisions.

These are declared numerical reconstruction choices, not recovered author
settings. They do not smooth away the original piecewise visibility geometry or
provide a nonsmooth optimality certificate. In particular, a local smooth KKT
residual can remain nonzero at a legitimate nonsmooth stationary point. Such a
point is conservatively rejected until the applicable stationarity condition is
validated; the new rule does not claim that a residual above tolerance proves
an available descent direction.

## Tests and saved-problem outcome

**All 42 targeted tests pass**, including seven new checks:

1. Tiny trust radii and tiny predicted improvements cannot declare convergence
   while the physical gradient residual remains nonzero.
2. An oversized curvature matrix cannot establish convergence through a small
   step alone.
3. A constant objective and a known constrained optimum at an actuator bound can
   converge.
4. A known piecewise objective rejects its worsening full step, accepts its
   improving half-step, uses the correctly scaled merit model and skips the
   cross-feature secant update.
5. A deadline during backtracking returns without advancing the candidate.
6. Event subdivision preserves physical feature identity and signed distance.
7. Surface feature labels correspond to the actual arm or frustum edge.

The previous belief, sensing, geometry, gradient, QP and trace-audit tests also
pass. At the original saved final candidate, the new code exactly reproduces
the old objective, predicted states, covariances, constraints and visibility
distances: all recorded maximum discrepancies are **zero**. The additional
feature metadata therefore did not change that physical prediction.

The one new replay returned:

| Measure | Outcome |
| --- | --- |
| Status | `trust_region_stalled`; plan rejected |
| Visibility slope reached | 1 |
| SQP iterations | 28 of maximum 40 |
| Converged homotopy stages | 0 |
| Accepted trials | 19 |
| Accepted shortened steps | 14 |
| Secant updates skipped for feature changes | 16 |
| Wall time | 2.668 s; 60 s limit |
| Final objective at slope 1 | 0.4644870710 |
| Final maximum constraint violation | 0 |
| Final physical first-order residual | 6.7187e-4; tolerance 1e-5 |

At the last iteration, step infinity norm was 1.7166e-5 rad/s and predicted
reduction was 6.6176e-8. Both satisfy the old small-step/improvement thresholds.
The physical first-order residual exceeds its new tolerance by about 67 times,
so the new rule does not label this point converged. All four trial fractions
increased actual merit while changing the nearest feature at predicted state 5.
The trust-radius contraction then crossed the unchanged 1e-5 rad/s minimum.

The previous code passed slope 1 using a trust-limited small-step flag and later
failed at slope 27. The new earlier stop exposes an uncertified stage rather
than establishing a new trajectory-quality ranking. Objectives at slopes 1 and
27 must not be compared as though they were the same optimization problem.

![Recorded safeguards and remaining stall](../results/patil_solver_safeguards_v1/safeguard_replay.png)

Final actuator and plan-constraint checks pass. Independent information-form
recursion agrees with every predicted covariance. There are no converged stages
to certify in this replay; the summary's all-converged-stages integrity check is
vacuous and does not count as a planning pass. `validation_passed` is false.

## Scope and remaining work

The 40-iteration, 60-second and minimum-radius limits, homotopy settings, physical
model, sensing, cost and terminal constraints were unchanged. There were no
post-outcome retries or parameter changes. The rejected candidate never actuated.
Original failures and prior closed-loop evidence remain preserved.

Backtracking and secant safeguards help some steps but do not resolve the
nonsmooth visibility stall. The remaining numerical task is to characterize the
local active visibility branches and validate an appropriate nonsmooth
stationarity/step model, such as a constrained bundle model, on known objectives
before another saved-problem validation. A change to the likelihood or objective
would need to be labelled a different reconstruction. Raising limits or relaxing
the residual check would not resolve the missing stationarity justification.

No new full robot episode or comparison batch is admitted. Cumulative robot
counts remain four attempted episodes, one completed episode and 13 applied
steps. This adds one saved-problem replay, for two diagnostic replays plus the
two earlier initial-plan replays. Informative non-detection remains validated by
the scripted mechanism, without new closed-loop branch coverage. Source fidelity
and the independent published Gaussian CC-MPC reference role remain open.

Run once in a fresh directory:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_solver_safeguards \
  --output outputs/runs/patil_solver_safeguards_v1
MPLCONFIGDIR=/tmp/patil-safeguards-mpl python3 \
  -m perception_mpc.analysis.plot_patil_solver_safeguards \
  --run outputs/runs/patil_solver_safeguards_v1 \
  --output outputs/runs/patil_solver_safeguards_v1/safeguard_replay.png
```
