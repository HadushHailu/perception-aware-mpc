# Saved-stage sampling and trust feedback correction

The bounded numerical correction is implemented, but **neither saved stage
converged**. The correction retains nearby visibility branches found at rejected
trial points and contracts the trust radius after heavy backtracking. Both
terminal QRQP calls nevertheless report success while returning a direction
that increases the local merit model and branch weights that fail the existing
simplex check. Full controller completion remains unvalidated.

This concerns our independent reconstruction and custom numerical extension.
It is not evidence of a failure in the published Patil algorithm or a comparison
between Gaussian chance-constrained MPC and belief-space MPC.

## Frozen scope and implementation

The [protocol](../configs/patil_globalization_validation_v1.json) was frozen
after 76 targeted tests passed and before either saved-stage solve. Exactly one
solve started from the original alpha-27 stage-entry controls in each v3 initial
plan: fixed camera, then rotating camera. Trust radius, curvature and sampling
were reset as at the original stage entry. Each standalone solve retained the
40-iteration limit and a 60-second ceiling. The latter is a standalone ceiling,
not the unused time from the original full plan. Both solves finished below five
seconds.

The physical configuration SHA-256 remains
`45476daf52ab91c8c0b28b7983d79ee319a4cc85ace8e2c7423f4418f6e9ce14`.
The objective, state/control bounds, feasibility and stationarity tolerances,
homotopy settings and outer limits were unchanged. No full-plan calls, new
robot episodes, controls or sensor frames were produced.

The correction in `patil_globalization.py` and `patil_nonsmooth.py`:

- Keeps the nearest public predicted state for each observed feature set and
  future pose, with at most eight points per pose and a maximum 1e-3 rad distance.
  It retains points, recomputing geometry gradients and covariance sensitivities
  for each new model. It does not reuse old objective gradients or evaluator truth.
- Includes retained points only inside the model's recorded radius. The radius
  expands to contain eligible retained points; refinement prunes points beyond
  the smaller radius. The final certificate still requires a 1e-7 rad radius.
- After an accepted fraction at most 0.25, caps the next trust radius at twice
  the accepted control increment, bounded below by the original 1e-5 rad/s
  minimum. A small trust radius cannot replace physical stationarity.
- Gives newly retained trial branches a model rebuild before declaring a stale
  model stalled, within the same existing iteration budget.

The new tests check nearest-point retention, input copying, memory bounds,
nonlocal/changed-object exclusion, radius pruning, the actual saved shadow
crossing, trust feedback and continued corner convergence. The existing corner,
tangential-descent, physical-bound, covariance and QP tests also pass.

## Results

| Saved alpha-27 stage | Fixed camera | Rotating camera |
| --- | ---: | ---: |
| Status | `nonstationary_no_bundle_descent` | `nonstationary_no_bundle_descent` |
| SQP iterations | 18 | 16 |
| Solver wall time | 4.595 s | 4.092 s |
| Accepted steps | 16 | 14 |
| Short-step trust contractions | 4 | 4 |
| Newly retained rejected-trial feature sets | 1 | 1 |
| Models using a retained noncenter feature point | 3 | 1 |
| Final recorded sampling radius | 7.253e-4 rad | 7.253e-4 rad |
| Required final sampling radius | 1e-7 rad | 1e-7 rad |
| Last branch-weight simplex error | 2.212e-5 | 2.212e-5 |
| Allowed simplex error | 1e-6 | 1e-6 |
| Last predicted merit reduction | -1.626e-5 | -1.584e-5 |
| Saved-stage validation passed | No | No |

The raw summary's `models_using_retained_points` includes the current center
stored in memory. The noncenter counts above, derived separately from the saved
records, distinguish actual extra feature points.

Returned losses are 3.2429727472 and 3.2435891851, versus original last-pretrial
losses of 3.2429667210 and 3.2435830312. These are engineering replays from the
same public stage entries, with different trajectories and failure conditions.
Fewer iterations or shorter stops do not establish an improvement in controller
performance. The two policy changes were tested together; this is not an
ablation that identifies either change's independent effect.

![Saved-stage traces](../results/patil_globalization_validation_v1/saved_stage_validation.png)

## Independent checks and remaining failure

Both returned candidates pass physical feasibility, separate camera-ray
membership and the independent forecast checks. The information-form covariance
recursion agrees within 1.85e-18; objective, constraint and mean-dynamics errors
are below 9e-16. Every recorded model sample lies inside its declared radius.
Visibility geometry is shared, so this is not an independent geometry proof.

The terminal branch weights fail the existing simplex gate, so the production
residual is explicitly absent. The independent algebra audit rejects both
certificates. Combining the recorded invalid weights with the physical normals
gives residuals 8.127e-4 and 8.211e-4, also above 1e-5. Those numbers are
diagnostics, not valid convex-gradient stationarity certificates. The sampling
neighborhood also remains much larger than the final permitted radius.

The final QRQP metadata says success, but predicted merit reductions are
negative. Thus the returned directions do not descend in the recorded local
model. Complete terminal QP primal/dual arrays were not captured on this path;
the evidence does not yet identify a particular backend or multiplier-extraction
defect. No convergence threshold, cut normalization or acceptance rule was
relaxed to admit these results.

## Reporting interruption and recovery

The first solve was saved before postprocessing crashed: the auditor subtracted
an absent residual from a number. The
[reporting-only amendment](../configs/patil_globalization_postprocessing_amendment_v1.json)
made absent residuals fail the audit and allowed reuse of that saved result.
It pins the completed fixed-camera input/result hashes and permits changes only
to the auditor and runner. Numerical controller sources and settings did not
change. The fixed-camera solve was not repeated; the rotating-camera case was
then attempted once.

The expanded 78-test suite passed before that remaining solve. Two added tests
check absent-residual reporting and rejection of a recovery amendment that tries
to change numerical solver code. Both original 76-test evidence and later
78-test evidence are preserved, alongside the original source snapshot and the
amended reporting sources.

## Decision

The proposed correction is insufficient under the frozen limits. Preserve this
failed validation and keep comparator admission locked. Before another plan or
closed-loop run, capture and independently certify these terminal epigraph QPs,
including complete cut/primal/dual data and the zero-direction reference. Resolve
the disagreement between backend success, simplex weights and model descent
before changing the model policy further. Source/artifact fidelity qualification
and the independent published Gaussian CC-MPC reference remain separate open
requirements.

Cumulative reconstruction counts are eight attempted episodes, one completed
episode, 13 applied controls, seven later diagnostic full-plan replays, **five
saved-stage solver validations** and two captured-QP validation solves. This
milestone adds exactly two saved-stage solves and zero new episodes.

The [archive](../results/patil_globalization_validation_v1/) includes all inputs,
iterations, independent audits, original and amended source receipts, test logs,
derived findings and checksums. Frozen protocols reject changed source hashes;
restore their matching source snapshots before replay, or create a separately
named protocol for current code. Recovery uses the explicit amendment and reads
the completed fixed-camera result rather than rerunning it. No new execution is
needed to inspect or plot the saved traces:

```bash
python3 -m perception_mpc.analysis.plot_patil_globalization \
  --run results/patil_globalization_validation_v1 --derive-only
MPLCONFIGDIR=/tmp/patil-globalization-mpl python3 \
  -m perception_mpc.analysis.plot_patil_globalization \
  --run results/patil_globalization_validation_v1
```

Use a separate copy for regenerated derived files to preserve archive checksums.
