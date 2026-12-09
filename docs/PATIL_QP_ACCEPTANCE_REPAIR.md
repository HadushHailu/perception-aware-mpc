# Patil QP capture, independent verification and acceptance repair

Follow-up: [v3 closed-loop validation](PATIL_CLOSED_LOOP_V3_RESULTS.md) executes
the prepared protocol once. Both repaired QP gates pass their former failure
points, but both initial plans then reach the slope-27 SQP iteration limit
without convergence. No commands are applied. The numerical repair below is
preserved; full closed-loop completion remains unvalidated.

**8 December 2026 — both captured QPs verified and the fallback admission rule
repaired.** The two initial-plan failures from the
[closed-loop revalidation](PATIL_CLOSED_LOOP_REVALIDATION.md) reproduce exactly.
Complete QP records now show that active-set polishing produced valid convex-QP
primal/dual certificates, despite the earlier unsuccessful SLSQP seed status.
The repaired fallback accepts these same polished solutions. **67 targeted tests
pass. No new closed-loop episodes, commands or sensor frames were added.**

## Frozen capture under the original rule

The [capture protocol](../configs/patil_qp_capture_v1.json) permits exactly two
planner-only calls, one for each saved initial belief, with the unchanged 60 s
planning cap and 40-iteration stage limit. Before replay, an AST comparison
verifies that the only change to the archived numerical solver is an optional
diagnostic observer assignment/call. The original admission rule is retained
throughout capture. No outcome-dependent retry or tuning is performed.

Both calls stop at slope 27 as before: iteration 38 for the fixed camera and
39 for the rotating camera. All stage statuses and iteration counts match their
saved failures. Final control arrays match **exactly**, with maximum error zero.
The planner-only calls take 14.333 s and 20.756 s respectively.

Each captured NPZ retains the unmodified Hessian, linear objective, constraint
matrix, bounds, seed, QRQP primal/dual results, raw SLSQP point/multipliers,
polished point and complete nonnegative multipliers. JSON metadata retains both
backend statuses, polishing iterations and the original rejection. Infinite
bounds stay IEEE infinities in NPZ; they are not replaced by large finite values.

| Captured QP | Variables | Linear lower constraints | Full multipliers, including variable bounds |
| --- | --- | --- | --- |
| Fixed camera | 52 | 90 | 194 |
| Rotating camera | 64 | 115 | 243 |

The [capture archive](../results/patil_qp_capture_v1/summary.json) includes the
original instrumented sources and saved inputs. These remain separate from the
subsequently repaired sources.

## Independent verification

The [offline checker](../perception_mpc/analysis/audit_patil_qp.py) imports neither
the controller nor its admission checker and invokes no optimizer. For
`min 0.5*xᵀHx + gᵀx`, subject to `Ax ≥ b` and `l ≤ x ≤ u`, it independently
checks the recorded point and multipliers, ordered as linear/lower/upper:

- Correct dimensions and finite matrix, objective, primal and dual values.
- Consistent bounds, symmetric positive semidefinite Hessian to declared
  floating-point roundoff, and zero multipliers for absent infinite-bound rows.
- Primal feasibility and nonnegative multipliers.
- Stationarity `Hx + g - Aᵀλ - μ_lower + μ_upper = 0`.
- Complementarity for every finite linear and variable-bound constraint.

| Independently recomputed quantity | Fixed camera | Rotating camera | Admission maximum |
| --- | --- | --- | --- |
| Primal violation | 2.7653e-12 | 1.1064e-12 | 1e-7 |
| Stationarity residual | 1.8617e-14 | 1.4211e-14 | 1e-5 |
| Complementarity | 2.7653e-12 | 1.1061e-12 | 1e-5 |
| Hessian symmetry error | 0 | 0 | 1e-12 × max(1, max abs H) |
| Minimum Hessian eigenvalue | 0 | 0 | At least minus the roundoff tolerance |
| Negative multipliers / absent-row multipliers | None / zero | None / zero | 1e-10 sign/zero tolerance |

Both pass. The zero Hessian eigenvalues belong to the semidefinite QP, including
linear auxiliary variables; no positive-definite perturbation is added.
These are finite-tolerance convex-QP KKT checks, not exact nonlinear/global
trajectory certificates. They establish the missing evidence behind the small
residuals previously reported only by the backend.

## Corrected acceptance rule

Previously, the fallback required `SLSQP.success` as well as the polished
residual checks. Both SLSQP runs reported status 8, positive directional
derivative, before active-set polishing. Their unsuccessful status continued
to veto the different, polished solution.

The [controller](../perception_mpc/benchmarks/patil_mpc.py) now admits a fallback
through a [complete polished-point certificate](../perception_mpc/benchmarks/patil_qp_certificate.py).
SLSQP supplies the starting point; its success flag and status remain recorded.
After polishing, NNLS reconstructs the full nonnegative multiplier vector,
including bound multipliers. Raw SLSQP multipliers are recorded when available
but are not required to certify the polished point. Both the point and its
certificate must pass; a successful seed flag cannot override a failed check.
The fallback returns bound multipliers with the same sign convention as QRQP.

The original primal **1e-7**, stationarity **1e-5** and complementarity **1e-5**
thresholds are unchanged. Additional data, Hessian and dual-validity checks
make the admission conditions explicit. They do not modify the QP matrices,
regularize covariance, relax physical constraints or increase solver budgets.
QRQP's existing successful-result path is unchanged; this repair targets its
fallback path. Nonlinear merit, sampled-branch stationarity, visibility homotopy,
full-plan feasibility and wall-time checks still apply after any admitted QP.

## Bounded repair validation and regressions

The [repair protocol](../configs/patil_qp_repair_v1.json) freezes the new sources
before one solve of each captured QP. Both pass the repaired admission rule and
the independent checker. Their matrices, bounds, polished primal vectors and
complete multipliers reproduce the original captures **exactly**. Maximum
differences are zero. The two QP calls take 0.059 s and 0.097 s; these are
individual captured-QP timings, not full MPC replan times.

The [repair archive](../results/patil_qp_repair_v1/summary.json) preserves the new
sources, complete solved QPs, statuses, audits and test results. Its **67 passing
tests** include nine new regressions covering both real captured certificates,
bound violations, negative multipliers, spurious infinite-bound multipliers,
nonstationarity, noncomplementarity, indefinite/asymmetric Hessians, invalid
data, an unsuccessful seed yielding a valid polished bound optimum, and a
successful seed with an invalid polished result. The captured-QP unit checks
are algebraic; the two declared fixture solves are recorded separately.

Cumulative reconstruction counts remain **six attempted robot episodes, one
completed episode and 13 applied control steps**. This work adds two full
planner-only diagnostic replays (seven cumulatively) and two separately recorded
captured-QP solver validations. The three previous saved-stage validations
remain unchanged. All earlier failed archives are preserved.

## Next validation and practical limits

The specific fallback acceptance defect is resolved on both complete captured
QPs. Neither full initial plan has been rerun with the repaired policy, so later
SQP/homotopy completion and closed-loop reaching remain unvalidated. The
[prepared v3 closed-loop protocol](../configs/patil_closed_loop_validation_v3.json)
pins all five numerical modules and retains the same two engineering cases,
seeds, physical settings, tolerances and limits. It has **not been executed**.

That bounded two-case run is the next milestone. Source-fidelity/departure
review, informative closed-loop non-detection coverage, real-time readiness,
Franka transfer and the independent published Gaussian CC-MPC role remain open.
No published comparator or comparative performance claim is admitted.

To validate the repaired captured QPs in a fresh output directory:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_qp_repair \
  --protocol configs/patil_qp_repair_v1.json \
  --output outputs/runs/patil_qp_repair_v1
```

The capture protocol pins the legacy instrumented sources and deliberately
rejects the subsequently repaired controller. Reproducing that earlier capture
requires restoring its archived source snapshot in a separate checkout; do not
overwrite the repaired working files or prior evidence.
