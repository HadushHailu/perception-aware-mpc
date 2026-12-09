# Patil reconstruction: captured visibility stall resolved

Follow-up: [two-case closed-loop revalidation](PATIL_CLOSED_LOOP_REVALIDATION.md)
failed on both initial QP fallbacks before actuation. The saved-problem result
below remains valid, but the replacement solver is not closed-loop validated.
The new evidence is preserved without tuning or retries.

**8 December 2026 — saved numerical validation passed.** A structured sampled-
branch SQP model resolves the saved rotating-camera planning failure. The full
11-interval replan is accepted in **21.816 s**, within its unchanged 60 s limit.
All five optimized stages pass the finite-neighborhood first-order check; an
independent algebraic audit passes. **57 targeted tests pass.**

This is a resolution of the captured planning problem. The new numerical solver
has not yet been validated in another full closed-loop robot episode. Published
comparator admission and real-time operation are not established.

## What was wrong and what changed

The [previous safeguard replay](PATIL_SOLVER_SAFEGUARDS.md) correctly rejected a
tiny trust-region step that lacked a stationarity check. Its local geometry
stencil could cross nearby shadow-edge branches, mixing slopes that did not
describe the tested motion. Backtracking helped some steps but did not resolve
this piecewise geometry. A single smooth-gradient residual also cannot certify
all legitimate nonsmooth corner minima.

The [new numerical module](../perception_mpc/benchmarks/patil_nonsmooth.py)
separates the smooth covariance response from the piecewise visibility response:

1. Reverse Riccati differentiation computes the objective sensitivity to each
   predicted signed distance. This uses `I-C*Lambda` and supports semidefinite
   covariances without an inverse prior, jitter or a positive variance floor.
2. At each future pose, deterministic axis/diagonal samples find nearby visibility
   features. A central-difference stencil is used only when its nearest-feature
   set is unchanged on both sides. Multiple candidate points are tried for each
   feature; a bad first representative cannot erase a later valid slope.
3. A QP epigraph retains the sampled slopes separately. Each future pose has its
   own epigraph term. State/actuator constraints remain hard, and terminal L1
   slacks remain unacceptable as final task feasibility.
4. Actual merit decides step acceptance through bounded backtracking, with at
   most 16 halvings. Smooth single-branch secants may update the curvature;
   sampled or changing branches do not insert a derivative jump into BFGS.
5. Convergence requires feasibility, a small model step/improvement, normalized
   nonnegative branch weights, physical normal multipliers and a residual below
   **1e-5 loss/(rad/s)**. The sampling neighborhood must first shrink from 1e-3
   to **1e-7 rad in pose max norm**. Trust-region bounds are excluded from the
   physical stationarity residual. A small trust region alone cannot certify it.

This is an independent numerical extension informed by
[Curtis and Overton's constrained SQP/gradient-sampling formulation](https://cs.nyu.edu/~overton/papers/pdffiles/sqpgs.pdf).
Their treatment motivates sampling nearby smooth gradients rather than
requiring a gradient at a corner. Our deterministic, structured samples and
fixed finite stopping neighborhood are declared reconstruction choices; the
random-sampling convergence theorem is not claimed for this implementation.
No author implementation was incorporated.

The signed-distance geometry, sensing likelihood, covariance recursion, physical
model, objective, terminal constraints and base configuration are unchanged.
The outer limits remain **40 SQP iterations per stage, nine homotopy stages and
60 seconds per planning call**. The numerical step model and derivative sampling
changed explicitly; this was not an increase of those outer limits.

## Bounded validation and preserved failures

Each version froze its sources before one saved-stage solve and at most one
full saved-problem replay. The full replay was conditional on the saved-stage
check passing. No robot commands, sensor frames or new robot episodes were used.

| Frozen version | Saved stalled stage | Full original replan | Finding |
| --- | --- | --- | --- |
| v1 | Passed, 11 iterations | Stalled at slope 1 | First representative could be unusable and hide another valid slope |
| v2 | Passed, 11 iterations | Stopped at slope 27 after passing 1, 3, 9 | Overstrict check demanded a gradient at every observed feature point, including a corner |
| v3 | Passed, 11 iterations | **Accepted** | Try all representatives; use valid smooth samples and record unusable points |

Both fixes have regression tests: a captured public estimated state proves the
first-representative omission, and an explicit `abs(x)` geometry proves that a
nonsmooth center must not prevent sampling its smooth neighboring slopes.
The failed source snapshots and results are retained in
[v1](../results/patil_nonsmooth_validation_v1/summary.json) and
[v2](../results/patil_nonsmooth_validation_v2/summary.json). Versions changed
code for demonstrated defects; no physical settings, numerical tolerances or
outer budgets were tuned between these validation versions. Each version had no
post-outcome rerun of its frozen code.

The successful [v3 protocol](../configs/patil_nonsmooth_validation_v3.json) and
[raw/derived archive](../results/patil_nonsmooth_validation_v3/summary.json)
record the original prior and warm start by SHA-256.

| Optimized visibility slope | SQP iterations | Independently checked sampled-branch residual |
| --- | --- | --- |
| 1 | 24 | 3.8370e-6 |
| 3 | 32 | 4.4869e-6 |
| 9 | 10 | 6.3126e-6 |
| 27 | 29 | 7.9675e-6 |
| 81 | 19 | 9.7631e-6 |

Each stage reaches the final sampling radius of 1e-7 rad and satisfies the 1e-5
residual tolerance. The source-style post-multiplier audit is at **slope 243**;
that slope is audited, not separately optimized. Its binary sensing mismatch is
**0.0035373**, below the unchanged 0.03 tolerance. The accepted candidate has zero
maximum constraint violation and respects actuator limits. Total optimizer time
is 21.816 s, and the separate saved-stage check takes 2.103 s.

## Independent checks and numerical meaning

The [offline audit](../perception_mpc/analysis/audit_patil_nonsmooth.py) runs no
optimizer or plant. It independently reconstructs mean dynamics, forward
kinematics, constraint Jacobians, information-form covariance propagation and
the complete objective. Recorded convex/physical multipliers are checked by
direct algebra against the reconstructed constraints.

Maximum discrepancies for the accepted plan are:

- Predicted covariance: **5.42e-20**.
- Objective: **5.55e-17**.
- Constraints: **8.88e-16**.
- Mean dynamics: **4.44e-16**.

At the old saved candidate, objective, states, covariance, constraints and signed
distances reproduce exactly (all maximum differences zero). The 57 tests include
the previous 42, independent covariance sensitivity and semidefinite-prior
checks, known constrained corner minima, an improving tangential direction,
coarse-neighborhood rejection, the two demonstrated sampling defects and three
certificate-tampering checks. Altered convex weights, physical multipliers or
neighborhood claims are rejected.

These are **finite sampled local-model certificates**, not exact Clarke
stationarity or global optimality proofs. Covariance sensitivities are held at
the current trajectory while nearby geometry slopes are sampled. The radius,
finite differences, sample poses, exclusions, weights and residuals are recorded
so that numerical accuracy is visible. In v3, one unusable observed feature point
was excluded during slope 27; no usable gradient was fabricated for it. Only
actual merit-decreasing trial steps were accepted.

![Accepted saved planning problem](../results/patil_nonsmooth_validation_v3/accepted_plan.png)

The bottom-right panel is a predicted mean trajectory, with a model Gaussian
95% object contour. It is not an executed robot trajectory, a physical grasp or
an empirical uncertainty-coverage result. It contains no hidden object truth.

## Practical status and next validation

The captured planning failure is resolved, and the sampled-branch solver is now
the public Patil controller's inner solver. Cumulative robot counts remain four
attempted episodes, one completed episode and 13 applied control steps. This
work adds three saved-stage solves and three full saved-problem replays, with
the two failed development versions retained.

The 21.8-second solve is well above the declared 0.25-second control interval.
This establishes numerical completion under a paused-plant engineering budget,
not real-time MPC readiness. One captured problem gives no success-rate,
robustness or controller-family ranking. The numerical extension also needs an
explicit source-fidelity/departure review before it can serve as an admitted
published comparator.

Next, freeze and run a bounded fixed/rotating-camera closed-loop revalidation
with these sources before Franka transfer or comparative experiments. Those
episodes have not been run here. Informative non-detection remains covered by
the scripted sensor mechanism, without new closed-loop branch coverage. Exact
author parameters and the independent published Gaussian CC-MPC role remain
open.

To reproduce in fresh output directories:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_nonsmooth \
  --protocol configs/patil_nonsmooth_validation_v3.json \
  --output outputs/runs/patil_nonsmooth_validation_v3
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.analysis.audit_patil_nonsmooth \
  --run outputs/runs/patil_nonsmooth_validation_v3
MPLCONFIGDIR=/tmp/patil-nonsmooth-mpl python3 \
  -m perception_mpc.analysis.plot_patil_nonsmooth \
  --run outputs/runs/patil_nonsmooth_validation_v3 \
  --output outputs/runs/patil_nonsmooth_validation_v3/accepted_plan.png
```
