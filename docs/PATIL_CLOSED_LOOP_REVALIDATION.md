# Patil sampled-branch solver: closed-loop revalidation

Follow-up: [complete QP capture and admission repair](PATIL_QP_ACCEPTANCE_REPAIR.md)
now independently verifies both polished QPs and resolves the stale-status
admission defect. Both captured QP solves pass and 67 tests pass. No new
closed-loop episodes have been run; the failure record below is preserved.

**8 December 2026 — failed before actuation in both cases.** The frozen
sampled-branch solver resolves the previously saved rotating-camera replan,
but it does not pass the two-case closed-loop revalidation. Both initial plans
stop on a QP fallback failure at visibility slope 27. No command or sensor frame
is applied, and neither reaching task completes.

The [v2 protocol](../configs/patil_closed_loop_validation_v2.json) pins all four
numerical modules to the accepted [saved-problem validation](PATIL_NONSMOOTH_RESOLUTION.md).
Physical settings, objective, sensing likelihood, seeds, tolerances and outer
limits are unchanged: 12 intervals, 40 SQP iterations per stage, nine homotopy
stages, 60 s per plan and 900 s total. Exactly two engineering cases were
attempted once, sequentially, with no retries or outcome-dependent tuning.
Runner changes only add source-pin checks and source snapshots.

| Case | Seed | Applied steps | Outcome | Planner time | Failed slope / stage iterations |
| --- | --- | --- | --- | --- | --- |
| Fixed camera | 330001 | 0/12 | Initial plan rejected: `qp_failure` | 14.892 s | 27 / 38 |
| Rotating camera | 330002 | 0/12 | Initial plan rejected: `qp_failure` | 20.162 s | 27 / 39 |

Both true tip errors remain at their initial **181.254 mm**. Object mean error
remains 98.489 mm and object covariance trace remains 0.0288 m². These are
unchanged initial conditions, not achieved endpoint accuracy or posterior
improvement. Total runner time, including logging, is 35.356 s. The plant clock
stays at zero; the wall cap is not what stopped these cases.

## What the failure identifies

Both plans converge at slopes 1, 3 and 9, then fail within slope 27. QRQP reports
`Failed to calculate search direction`. The same-QP SLSQP fallback reports
`Positive directional derivative for linesearch`. Active-set polishing then
records the following residuals:

| Logged QP quantity | Fixed camera | Rotating camera | Required maximum |
| --- | --- | --- | --- |
| Primal violation | 2.7653e-12 | 1.1064e-12 | 1e-7 |
| Stationarity residual | 1.8617e-14 | 1.4211e-14 | 1e-5 |
| Complementarity | 2.7653e-12 | 1.1061e-12 | 1e-5 |

The frozen `solve_qp` acceptance predicate additionally requires the **original
SLSQP success flag**, even after polishing has changed the solution and produced
these residuals. That flag is false, so the candidate is rejected. This reveals
an acceptance-policy issue worth diagnosing; it does not establish that the
rejected QP is usable. The failed QP matrices, polished primal vector and full
dual vector were not recorded. Its logged residuals therefore cannot be
independently reconstructed from this archive. No solution is retrospectively
accepted, and acceptance checks were not relaxed during this run.

The saved 11-interval rotating replan and these 12-interval initial plans are
different numerical problems. Passing the saved failure did not establish that
the replacement solver would handle all earlier plans. Compared with the
previous solver's [v1 engineering run](PATIL_CLOSED_LOOP_VALIDATION.md), this is
a regression in initial-plan completion. It supports neither a controller-family
ranking nor a claim that the physical task is infeasible.

## Verification and coverage

**58 targeted tests pass**, including the new source-drift rejection check.
All frozen source hashes match, including the four pinned numerical modules.
The offline trace audit confirms that rejected plans caused no actuation and
that both cases are scored incomplete. Its checks for applied commands,
measurement replay and actual covariance updates are **not exercised** here.
An empty accepted-plan certificate list is not evidence of controller success.

The [failure audit](../perception_mpc/analysis/summarize_patil_closed_loop_failure.py)
independently checks the rejected plans' mean dynamics, constraint Jacobians,
information-form covariance forecasts and objectives. Across both cases, maximum
discrepancies are 2.28e-18 for covariance, 4.44e-16 for objective, 8.88e-16 for
constraints and 2.22e-16 for mean dynamics. All six declared-converged stage
certificates pass; their residuals lie between 3.65e-6 and 6.41e-6 at the final
1e-7 rad sampling radius, below the 1e-5 residual tolerance.

Neither complete plan passes acceptance. The final candidate binary sensing
mismatches are about 0.37027, above the 0.03 tolerance, and the slope-27 stage
never converges. Intermediate stage certificates do not certify those unfinished
plans. All certificates retain their finite sampled local-model scope; exact
Clarke stationarity and global optimality are not established.

There are **zero new applied control steps, detections, informative negative
updates or completed episodes**. Cumulative reconstruction counts are now six
attempted episodes, one completed episode and 13 applied steps. Earlier results
and all failed development versions remain preserved. Diagnostic planner replay
counts remain five, with three saved-stage solver validations. These reused
engineering cases are not independent performance samples.

## Recorded evidence and reproduction

The [archive summary](../results/patil_closed_loop_validation_v2/summary.json)
contains full candidate/stage logs, priors, frozen sources, independent audits,
test results and checksums. Supplemental verification sources are identified as
captured after execution, separately from the original pre-run receipt.

![Recorded states at the initial-plan stops](../results/patil_closed_loop_validation_v2/recorded_trajectories.png)

![Initial conditions and rejected planning times](../results/patil_closed_loop_validation_v2/uncertainty_and_errors.png)

The [MP4](../results/patil_closed_loop_validation_v2/closed_loop_recording.mp4)
is a **one-second static failure record** (eight frames), because neither arm
moved. Repeated still panels are the same recorded step zero, not an executed
trajectory. Evaluator visibility and object truth are drawing inputs only;
the controller does not receive hidden truth. The blue contour is a model
Gaussian 95% contour, not empirical uncertainty coverage. This remains planar
kinematic reaching without physical grasping, MuJoCo contacts or collision-risk
certification.

Use a fresh output directory; existing outputs cannot be overwritten:

```bash
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python \
  -m perception_mpc.experiments.validate_patil_reconstruction \
  --closed-loop-protocol configs/patil_closed_loop_validation_v2.json \
  --output outputs/runs/patil_closed_loop_validation_v2
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.audit_patil_closed_loop \
  --run outputs/runs/patil_closed_loop_validation_v2
env -u PYTHONPATH OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
  .venv-franka-benchmark/bin/python -m perception_mpc.analysis.summarize_patil_closed_loop_failure \
  --run outputs/runs/patil_closed_loop_validation_v2
MPLCONFIGDIR=/tmp/patil-closed-loop-v2-mpl python3 \
  -m perception_mpc.analysis.plot_patil_closed_loop \
  --run outputs/runs/patil_closed_loop_validation_v2
```

## Next bounded work

Capture the failed QP's complete matrices, bounds, seed, polished primal/dual
vectors and solver statuses in a planner-only diagnostic. Independently check
convexity, finite values, primal/dual feasibility, stationarity and
complementarity. Define and regression-test how the polished result is admitted
when SLSQP's earlier status is unsuccessful, retaining all numerical thresholds
and the requirement for an actual certificate. Do not infer acceptance from the
small residual logs alone. Then freeze a new version before any further
two-case closed-loop attempt.

Published comparator admission, source-fidelity/departure review, informative
closed-loop non-detection coverage, real-time readiness and Franka transfer
remain open. The independent published Gaussian CC-MPC comparator role also
remains unfilled. No comparative batch was run.
